/**
 * @file    ydlidar_tmini.c
 * @brief   YDLIDAR T-mini Plus parser and front-sector target extractor.
 */

#include "ydlidar_tmini.h"

#include <math.h>
#include <string.h>

#define YDLIDAR_HEADER_SIZE   10U
#define YDLIDAR_SAMPLE_SIZE   3U
#define YDLIDAR_ANGLE_UNITS   64.0f   /* raw angle unit = 1/64 degree */
#define YDLIDAR_MAX_ANGLE     (360.0f * YDLIDAR_ANGLE_UNITS)
#define YDLIDAR_MAX_STEP_CDEG (10.0f * YDLIDAR_ANGLE_UNITS)
#define YDLIDAR_PACKET_TIMEOUT_MS 500U

typedef struct {
    float    sum;
    uint16_t count;
    int16_t  first_rel;
    int16_t  last_rel;
} cluster_acc_t;

static void clear_scan(ydlidar_t *lidar)
{
    memset(lidar->bins, 0, sizeof(lidar->bins));
    lidar->scan_active = false;
}

static bool checksum_ok(const uint8_t *p, uint8_t lsn)
{
    uint16_t cs = 0x55AAU;
    uint16_t i;

    cs ^= (uint16_t)p[2] | ((uint16_t)p[3] << 8); /* CT, LSN */
    cs ^= (uint16_t)p[4] | ((uint16_t)p[5] << 8); /* FSA raw  */
    cs ^= (uint16_t)p[6] | ((uint16_t)p[7] << 8); /* LSA raw  */

    for (i = 0; i < lsn; ++i) {
        const uint8_t *s = &p[YDLIDAR_HEADER_SIZE + i * YDLIDAR_SAMPLE_SIZE];
        cs ^= (uint16_t)s[0];
        cs ^= (uint16_t)s[1] | ((uint16_t)s[2] << 8);
    }

    return cs == ((uint16_t)p[8] | ((uint16_t)p[9] << 8));
}

static void close_cluster(const ydlidar_t *lidar, const cluster_acc_t *acc,
                          bool *found, float *best_mean, float *best_angle,
                          uint16_t *best_count, uint16_t *valid_clusters)
{
    float mean;

    if (acc->count < lidar->min_cluster_bins) {
        return;
    }
    if (lidar->max_cluster_bins != 0U &&
        acc->count > lidar->max_cluster_bins) {
        return;
    }

    mean = acc->sum / (float)acc->count;
    if (mean < lidar->min_dist_m || mean > lidar->max_dist_m) {
        return;
    }

    (*valid_clusters)++;

    if (!*found || mean < *best_mean) {
        *found       = true;
        *best_mean   = mean;
        *best_angle  = ((float)acc->first_rel + (float)acc->last_rel) * 0.5f;
        *best_count  = acc->count;
    }
}

/**
 * Build clusters of adjacent 1-degree bins. A cluster is broken when there is
 * an angular gap, a large range jump, or an invalid/out-of-window bin.
 */
static void extract_target(ydlidar_t *lidar)
{
    cluster_acc_t acc;
    bool     in_cluster = false;
    bool     found      = false;
    float    best_mean  = 0.0f;
    float    best_angle = 0.0f;
    uint16_t best_count = 0;
    uint16_t valid_clusters = 0;
    int      half;
    int      off;
    int      rel;

    half = (int)(lidar->sector_half_deg + 0.5f);
    if (half < 0) {
        half = 0;
    } else if (half > 180) {
        half = 180;
    }

    off = (int)(lidar->forward_offset_deg >= 0.0f
                    ? lidar->forward_offset_deg + 0.5f
                    : lidar->forward_offset_deg - 0.5f);
    off %= 360;
    if (off < 0) {
        off += 360;
    }

    memset(&acc, 0, sizeof(acc));

    for (rel = -half; rel <= half; ++rel) {
        int idx = off + rel;
        const ydlidar_bin_t *bin;
        float d;

        while (idx < 0) {
            idx += 360;
        }
        while (idx >= 360) {
            idx -= 360;
        }

        bin = &lidar->bins[idx];
        d = (float)bin->dist_mm / 1000.0f;

        if (bin->dist_mm == 0U || d < lidar->min_dist_m ||
            d > lidar->max_dist_m ||
            (lidar->filter_flags && (bin->flag == 2U || bin->flag == 3U))) {
            if (in_cluster) {
                close_cluster(lidar, &acc, &found, &best_mean, &best_angle,
                              &best_count, &valid_clusters);
                in_cluster = false;
            }
            continue;
        }

        if (!in_cluster) {
            memset(&acc, 0, sizeof(acc));
            acc.first_rel = (int16_t)rel;
            acc.last_rel  = (int16_t)rel;
            acc.sum       = d;
            acc.count     = 1U;
            in_cluster    = true;
        } else {
            float mean = acc.sum / (float)acc.count;
            float gap_deg = (float)(rel - acc.last_rel);

            if (gap_deg > lidar->cluster_gap_deg ||
                fabsf(d - mean) > lidar->cluster_gap_m) {
                close_cluster(lidar, &acc, &found, &best_mean, &best_angle,
                              &best_count, &valid_clusters);
                memset(&acc, 0, sizeof(acc));
                acc.first_rel = (int16_t)rel;
                acc.last_rel  = (int16_t)rel;
                acc.sum       = d;
                acc.count     = 1U;
            } else {
                acc.last_rel = (int16_t)rel;
                acc.sum += d;
                acc.count++;
            }
        }
    }

    if (in_cluster) {
        close_cluster(lidar, &acc, &found, &best_mean, &best_angle,
                      &best_count, &valid_clusters);
    }

    lidar->raw_clusters = valid_clusters;

    if (found) {
        lidar->raw_valid     = true;
        lidar->raw_dist_m    = best_mean;
        lidar->raw_angle_deg = best_angle;
        lidar->raw_bins      = best_count;
    } else {
        lidar->raw_valid  = false;
        lidar->raw_dist_m = 0.0f;
        lidar->raw_angle_deg = 0.0f;
        lidar->raw_bins   = 0U;
    }
}

/** Apply debounce, EMA, and dropout hold after a revolution is complete. */
static void update_filter(ydlidar_t *lidar)
{
    if (lidar->raw_valid) {
        if (!lidar->filtered_valid) {
            lidar->target_dist_m    = lidar->raw_dist_m;
            lidar->target_angle_deg = lidar->raw_angle_deg;
            lidar->filtered_valid   = true;
            lidar->good_frames      = 1U;
        } else {
            float a = lidar->ema_alpha;
            if (a < 0.05f) {
                a = 0.05f;
            } else if (a > 1.0f) {
                a = 1.0f;
            }
            lidar->target_dist_m =
                a * lidar->raw_dist_m + (1.0f - a) * lidar->target_dist_m;
            lidar->target_angle_deg =
                a * lidar->raw_angle_deg + (1.0f - a) * lidar->target_angle_deg;
            if (lidar->good_frames < 255U) {
                lidar->good_frames++;
            }
        }

        lidar->target_bins  = lidar->raw_bins;
        lidar->last_target_ms = lidar->now_ms;
        lidar->target_valid =
            (lidar->good_frames >= lidar->debounce_frames);
    } else {
        if (lidar->good_frames > 0U) {
            lidar->good_frames--;
        }

        if (!lidar->filtered_valid ||
            (uint32_t)(lidar->now_ms - lidar->last_target_ms) >
                lidar->target_hold_ms) {
            lidar->filtered_valid = false;
            lidar->target_valid   = false;
            lidar->target_bins    = 0U;
        }
    }
}

static void finalize_scan(ydlidar_t *lidar)
{
    if (!lidar->scan_active) {
        return;
    }

    lidar->scan_active = false;
    lidar->scans++;

    extract_target(lidar);
    update_filter(lidar);
}

static void process_packet(ydlidar_t *lidar, const uint8_t *p)
{
    uint8_t  ct      = p[2];
    uint8_t  lsn     = p[3];
    uint16_t fsa_raw = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
    uint16_t lsa_raw = (uint16_t)p[6] | ((uint16_t)p[7] << 8);
    float    fsa     = (float)(fsa_raw >> 1);
    float    lsa     = (float)(lsa_raw >> 1);
    float    interval = 0.0f;
    uint8_t  i;

    if ((ct & 0x01U) != 0U) {
        if (lidar->scan_active) {
            finalize_scan(lidar);
        }
        clear_scan(lidar);
        lidar->scan_active  = true;
        lidar->scan_start_ms = lidar->now_ms;
        lidar->scan_id++;
    } else if (!lidar->scan_active) {
        /* First packet after startup/resync may not be a ring-start packet.
         * Accumulate it, then finalize when the real ring-start arrives. */
        clear_scan(lidar);
        lidar->scan_active  = true;
        lidar->scan_start_ms = lidar->now_ms;
        lidar->scan_id++;
    }

    if (lsn > 1U) {
        float span = lsa - fsa;
        if (span < 0.0f) {
            span += YDLIDAR_MAX_ANGLE;
        }
        interval = span / (float)(lsn - 1U);
        if (interval < 0.0f || interval > YDLIDAR_MAX_STEP_CDEG) {
            interval = lidar->last_interval_cdeg;
        } else {
            lidar->last_interval_cdeg = interval;
        }
    }

    for (i = 0; i < lsn; ++i) {
        const uint8_t *s = &p[YDLIDAR_HEADER_SIZE + (uint16_t)i * YDLIDAR_SAMPLE_SIZE];
        uint16_t raw_dist = (uint16_t)s[1] | ((uint16_t)s[2] << 8);
        uint16_t dist_mm  = raw_dist >> 2;
        uint8_t  flag     = s[1] & 0x03U;
        float    angle;
        int      bin_idx;
        ydlidar_bin_t *bin;

        if (dist_mm == 0U) {
            continue;
        }

        angle = fsa + interval * (float)i;
        while (angle >= YDLIDAR_MAX_ANGLE) {
            angle -= YDLIDAR_MAX_ANGLE;
        }
        while (angle < 0.0f) {
            angle += YDLIDAR_MAX_ANGLE;
        }

        bin_idx = (int)((angle + 0.5f) / YDLIDAR_ANGLE_UNITS);
        bin_idx %= 360;
        if (bin_idx < 0) {
            bin_idx += 360;
        }

        bin = &lidar->bins[bin_idx];
        if (bin->dist_mm == 0U || dist_mm < bin->dist_mm) {
            bin->dist_mm   = dist_mm;
            bin->intensity = s[0];
            bin->flag      = flag;
        }
        if (bin->count < 255U) {
            bin->count++;
        }
    }
}

void ydlidar_set_defaults(ydlidar_t *lidar)
{
    lidar->forward_offset_deg = 0.0f;
    lidar->sector_half_deg    = 60.0f;
    lidar->min_dist_m         = 1.0f;
    lidar->max_dist_m         = 8.0f;
    lidar->cluster_gap_deg    = 3.0f;
    lidar->cluster_gap_m      = 0.8f;
    lidar->min_cluster_bins   = 6U;
    lidar->max_cluster_bins   = 35U;
    lidar->debounce_frames    = 3U;
    lidar->ema_alpha          = 0.35f;
    lidar->target_hold_ms     = 300U;
    lidar->filter_flags       = true;
    lidar->strict_angle_bit   = true;
}

void ydlidar_init(ydlidar_t *lidar, ydlidar_write_fn write, void *user)
{
    memset(lidar, 0, sizeof(*lidar));
    ydlidar_set_defaults(lidar);
    lidar->last_interval_cdeg = YDLIDAR_ANGLE_UNITS; /* fallback: 1 deg */
    lidar->write      = write;
    lidar->write_user = user;
}

void ydlidar_send(ydlidar_t *lidar, uint8_t cmd)
{
    uint8_t buf[2];
    buf[0] = 0xA5U;
    buf[1] = cmd;
    if (lidar->write != 0) {
        lidar->write(buf, 2U, lidar->write_user);
    }
}

void ydlidar_start(ydlidar_t *lidar)
{
    ydlidar_send(lidar, 0x60U);
}

void ydlidar_stop(ydlidar_t *lidar)
{
    ydlidar_send(lidar, 0x65U);
}

void ydlidar_feed(ydlidar_t *lidar, const uint8_t *data, uint16_t len,
                  uint32_t now_ms)
{
    if (data == 0 || len == 0U) {
        return;
    }

    /* The UART port may hand over a DMA block larger than one packet.
     * Split it so the internal packet buffer can never overflow. */
    if (len > (uint16_t)sizeof(lidar->rx)) {
        while (len > 0U) {
            uint16_t take = (len > (uint16_t)sizeof(lidar->rx))
                                ? (uint16_t)sizeof(lidar->rx)
                                : len;
            ydlidar_feed(lidar, data, take, now_ms);
            data += take;
            len = (uint16_t)(len - take);
        }
        return;
    }

    lidar->now_ms        = now_ms;
    lidar->last_packet_ms = now_ms;
    lidar->bytes_in += len;

    if ((uint32_t)lidar->rx_len + len > sizeof(lidar->rx)) {
        lidar->packets_bad++;
        lidar->rx_len = 0U;
    }

    memcpy(&lidar->rx[lidar->rx_len], data, len);
    lidar->rx_len = (uint16_t)(lidar->rx_len + len);

    for (;;) {
        uint16_t header = 0xFFFFU;
        uint16_t i;
        uint8_t  lsn;
        uint16_t total;
        bool     ok;

        for (i = 0; i + 1U < lidar->rx_len; ++i) {
            if (lidar->rx[i] == 0xAAU && lidar->rx[i + 1U] == 0x55U) {
                header = i;
                break;
            }
        }

        if (header == 0xFFFFU) {
            /* Keep a trailing 0xAA: the 0x55 may arrive in the next chunk. */
            if (lidar->rx_len > 0U && lidar->rx[lidar->rx_len - 1U] == 0xAAU) {
                lidar->rx[0] = 0xAAU;
                lidar->rx_len = 1U;
            } else {
                lidar->rx_len = 0U;
            }
            break;
        }

        if (header > 0U) {
            memmove(lidar->rx, &lidar->rx[header],
                    (size_t)(lidar->rx_len - header));
            lidar->rx_len = (uint16_t)(lidar->rx_len - header);
        }

        if (lidar->rx_len < YDLIDAR_HEADER_SIZE) {
            break;
        }

        lsn = lidar->rx[3];
        if (lsn == 0U) {
            lidar->packets_bad++;
            memmove(lidar->rx, &lidar->rx[1], (size_t)(lidar->rx_len - 1U));
            lidar->rx_len--;
            continue;
        }

        total = (uint16_t)(YDLIDAR_HEADER_SIZE + (uint16_t)lsn * YDLIDAR_SAMPLE_SIZE);
        if (lidar->rx_len < total) {
            break;
        }

        ok = checksum_ok(lidar->rx, lsn);
        if (ok && lidar->strict_angle_bit) {
            /* FSA/LSA low bit is the angle check bit and is fixed to 1. */
            if ((lidar->rx[4] & 0x01U) == 0U ||
                (lidar->rx[6] & 0x01U) == 0U) {
                ok = false;
            }
        }

        if (!ok) {
            lidar->packets_bad++;
            memmove(lidar->rx, &lidar->rx[1], (size_t)(lidar->rx_len - 1U));
            lidar->rx_len--;
            continue;
        }

        lidar->packets_ok++;
        process_packet(lidar, lidar->rx);

        memmove(lidar->rx, &lidar->rx[total],
                (size_t)(lidar->rx_len - total));
        lidar->rx_len = (uint16_t)(lidar->rx_len - total);
    }
}

void ydlidar_tick(ydlidar_t *lidar, uint32_t now_ms)
{
    lidar->now_ms = now_ms;

    if (lidar->last_packet_ms != 0U &&
        (uint32_t)(now_ms - lidar->last_packet_ms) > YDLIDAR_PACKET_TIMEOUT_MS) {
        if (lidar->scan_active) {
            clear_scan(lidar);
        }
        if (lidar->filtered_valid &&
            (uint32_t)(now_ms - lidar->last_target_ms) >
                lidar->target_hold_ms) {
            lidar->filtered_valid = false;
            lidar->target_valid   = false;
            lidar->target_bins    = 0U;
        }
    } else if (lidar->filtered_valid &&
               (uint32_t)(now_ms - lidar->last_target_ms) >
                   lidar->target_hold_ms) {
        lidar->filtered_valid = false;
        lidar->target_valid   = false;
        lidar->target_bins    = 0U;
    }

    if (lidar->scan_active &&
        (uint32_t)(now_ms - lidar->scan_start_ms) > 1000U) {
        /* A revolution should never take this long (6-12 Hz). */
        clear_scan(lidar);
    }
}

bool ydlidar_target(const ydlidar_t *lidar, float *dist_m, float *angle_deg,
                    uint16_t *bins)
{
    if (!lidar->target_valid) {
        if (dist_m != 0) {
            *dist_m = 0.0f;
        }
        if (angle_deg != 0) {
            *angle_deg = 0.0f;
        }
        if (bins != 0) {
            *bins = 0U;
        }
        return false;
    }
    if (dist_m != 0) {
        *dist_m = lidar->target_dist_m;
    }
    if (angle_deg != 0) {
        *angle_deg = lidar->target_angle_deg;
    }
    if (bins != 0) {
        *bins = lidar->target_bins;
    }
    return true;
}

const char *ydlidar_health_bit_name(uint8_t bit)
{
    switch (bit) {
    case 0: return "Sensor";
    case 1: return "Encoder";
    case 2: return "WiFiPower";
    case 3: return "LaserPD";
    case 4: return "LaserLD";
    case 5: return "Data";
    default: return "Reserved";
    }
}
