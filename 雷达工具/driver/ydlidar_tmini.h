/**
 * @file    ydlidar_tmini.h
 * @brief   YDLIDAR T-mini Plus parser and front-sector target extractor.
 *
 * Portable C99 driver. No STM32 HAL dependency in this file. The application
 * supplies a UART write callback and feeds received bytes into ydlidar_feed().
 *
 * Protocol (T-mini Plus, 230400 8N1):
 *   System command: A5 60 = start scan, A5 65 = stop scan.
 *   Point packet:   AA 55 CT LSN FSA(2) LSA(2) CS(2) S0(3) ... S(LSN-1)(3)
 *                   sample = intensity(1) + distance/flag(2, little endian)
 *                   distance_mm = ((b2 << 8) | b1) >> 2
 *                   flag        = b1 & 0x03   (2/3 = interference, reject)
 *                   angle_deg   = ((raw_angle >> 1) / 64.0)
 *   Checksum: 16-bit XOR of PH, CT/LSN, FSA, LSA, and all samples.
 *
 * The driver keeps a 1-degree nearest-return map for one revolution, then
 * extracts the nearest valid cluster inside a configurable front sector.
 * Output is debounced and EMA-filtered for direct use by the launcher.
 */

#ifndef YDLIDAR_TMINI_H
#define YDLIDAR_TMINI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define YDLIDAR_RING_BINS          360U
#define YDLIDAR_PACKET_MAX_POINTS  255U
#define YDLIDAR_PACKET_MAX_SIZE    (10U + 3U * YDLIDAR_PACKET_MAX_POINTS)

/** UART transmit callback: send exactly len bytes, blocking or queued. */
typedef void (*ydlidar_write_fn)(const uint8_t *data, uint16_t len, void *user);

/** One 1-degree bin. dist_mm == 0 means no return in this bin. */
typedef struct {
    uint16_t dist_mm;
    uint8_t  intensity;
    uint8_t  flag;
    uint8_t  count;
} ydlidar_bin_t;

typedef struct {
    /* ---- tuning ---- */
    float    forward_offset_deg;  /**< mechanical 0 deg in lidar frame      */
    float    sector_half_deg;     /**< half width of front sector, 0..180   */
    float    min_dist_m;          /**< ignore closer returns (self/mount)   */
    float    max_dist_m;          /**< ignore farther returns               */
    float    cluster_gap_deg;     /**< max angular gap inside one cluster   */
    float    cluster_gap_m;       /**< max range jump inside one cluster    */
    uint8_t  min_cluster_bins;    /**< reject thin objects; 6 is a good start */
    uint16_t max_cluster_bins;    /**< reject walls/background; 35 is a good start */
    uint8_t  debounce_frames;     /**< consecutive scans before target valid */
    float    ema_alpha;           /**< 0..1, higher = faster/noisier        */
    uint32_t target_hold_ms;      /**< hold last target through dropouts    */
    bool     filter_flags;        /**< reject flag 2/3 (interference)       */
    bool     strict_angle_bit;    /**< require angle LSB check bit == 1     */

    /* ---- parser ---- */
    uint8_t  rx[YDLIDAR_PACKET_MAX_SIZE];
    uint16_t rx_len;
    float    last_interval_cdeg;  /**< last good angle step, 1/64 deg       */
    uint32_t packets_ok;
    uint32_t packets_bad;
    uint32_t bytes_in;

    /* ---- current revolution ---- */
    ydlidar_bin_t bins[YDLIDAR_RING_BINS];
    uint32_t scan_id;
    uint32_t scan_start_ms;
    bool     scan_active;
    uint32_t last_packet_ms;

    /* ---- last completed scan (raw, before temporal filter) ---- */
    bool     raw_valid;
    float    raw_dist_m;
    float    raw_angle_deg;
    uint16_t raw_bins;
    uint16_t raw_clusters;

    /* ---- output after debounce / EMA / hold ---- */
    bool     target_valid;        /**< safe to use for launcher control     */
    bool     filtered_valid;      /**< filter still holds a value           */
    float    target_dist_m;
    float    target_angle_deg;
    uint16_t target_bins;
    uint8_t  good_frames;
    uint32_t last_target_ms;

    /* ---- misc ---- */
    uint32_t now_ms;
    uint32_t scans;
    ydlidar_write_fn write;
    void    *write_user;
} ydlidar_t;

/** Set all tuning fields to safe defaults and clear state. */
void ydlidar_init(ydlidar_t *lidar, ydlidar_write_fn write, void *user);

/** Change only tuning fields to defaults (keeps parser/output state). */
void ydlidar_set_defaults(ydlidar_t *lidar);

/** Send one 2-byte system command, e.g. 0x60 start, 0x65 stop. */
void ydlidar_send(ydlidar_t *lidar, uint8_t cmd);

/** Convenience wrappers. Stop first, wait >=100 ms, then start. */
void ydlidar_start(ydlidar_t *lidar);
void ydlidar_stop(ydlidar_t *lidar);

/**
 * Feed received UART bytes. Call from the main loop, not from the UART ISR.
 * @param now_ms monotonic millisecond tick.
 */
void ydlidar_feed(ydlidar_t *lidar, const uint8_t *data, uint16_t len,
                  uint32_t now_ms);

/** Call every 10-20 ms. Handles packet timeout and target hold expiry. */
void ydlidar_tick(ydlidar_t *lidar, uint32_t now_ms);

/**
 * Read the debounced target.
 * @return true if target_valid. dist_m and angle_deg are then valid.
 */
bool ydlidar_target(const ydlidar_t *lidar, float *dist_m, float *angle_deg,
                    uint16_t *bins);

/** Human-readable name of a scan health bit (for logs). */
const char *ydlidar_health_bit_name(uint8_t bit);

#ifdef __cplusplus
}
#endif

#endif /* YDLIDAR_TMINI_H */
