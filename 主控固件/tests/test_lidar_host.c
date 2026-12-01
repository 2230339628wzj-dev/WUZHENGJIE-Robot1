/**
 * Host-side unit test for ydlidar_tmini.c
 * Build: gcc -std=c99 -Wall -Wextra -O2 test_host.c ydlidar_tmini.c -lm -o test_host
 */

#include "ydlidar_tmini.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_failures++; \
    } \
} while (0)

static void write_sink(const uint8_t *data, uint16_t len, void *user)
{
    (void)data;
    (void)len;
    (void)user;
}

static uint16_t packet_checksum(const uint8_t *p, uint8_t lsn)
{
    uint16_t cs = 0x55AAU;
    uint16_t i;
    cs ^= (uint16_t)p[2] | ((uint16_t)p[3] << 8);
    cs ^= (uint16_t)p[4] | ((uint16_t)p[5] << 8);
    cs ^= (uint16_t)p[6] | ((uint16_t)p[7] << 8);
    for (i = 0; i < lsn; ++i) {
        const uint8_t *s = &p[10 + 3 * i];
        cs ^= (uint16_t)s[0];
        cs ^= (uint16_t)s[1] | ((uint16_t)s[2] << 8);
    }
    return cs;
}

/* Build a packet whose angles are start_deg + i degrees. */
static uint16_t build_packet(uint8_t *buf, uint8_t ct, uint16_t start_deg,
                             const uint16_t *dist_mm, const uint8_t *flags,
                             uint16_t n)
{
    uint16_t fsa_raw = (uint16_t)((start_deg * 64U) << 1) | 1U;
    uint16_t lsa_raw = (uint16_t)(((start_deg + n - 1U) * 64U) << 1) | 1U;
    uint16_t cs;
    uint16_t i;

    buf[0] = 0xAA;
    buf[1] = 0x55;
    buf[2] = ct;
    buf[3] = (uint8_t)n;
    buf[4] = (uint8_t)(fsa_raw & 0xFFU);
    buf[5] = (uint8_t)(fsa_raw >> 8);
    buf[6] = (uint8_t)(lsa_raw & 0xFFU);
    buf[7] = (uint8_t)(lsa_raw >> 8);

    for (i = 0; i < n; ++i) {
        uint16_t raw = (uint16_t)((dist_mm[i] << 2) | (flags[i] & 0x03U));
        uint8_t *s = &buf[10 + 3 * i];
        s[0] = 100;
        s[1] = (uint8_t)(raw & 0xFFU);
        s[2] = (uint8_t)(raw >> 8);
    }

    cs = packet_checksum(buf, (uint8_t)n);
    buf[8] = (uint8_t)(cs & 0xFFU);
    buf[9] = (uint8_t)(cs >> 8);
    return (uint16_t)(10U + 3U * n);
}

static void feed_slow(ydlidar_t *lidar, const uint8_t *data, uint16_t len,
                      uint32_t *t)
{
    uint16_t i;
    for (i = 0; i < len; ++i) {
        ydlidar_feed(lidar, &data[i], 1U, (*t)++);
    }
}

static void test_manual_sample_packet(void)
{
    static const uint8_t sample[] = {
        0xAA, 0x55, 0x20, 0x13, 0x95, 0xA9, 0x63, 0x00, 0x5A, 0xE8,
        0x01, 0x08, 0xB9, 0x01, 0xAC, 0xB8, 0x01, 0xF8, 0xB6, 0x01,
        0x88, 0xB5, 0x01, 0x58, 0xAE, 0x01, 0xC0, 0xAB, 0x01, 0x04,
        0xAA, 0x01, 0x78, 0xA9, 0x01, 0x34, 0xA9, 0x01, 0xC4, 0xAD,
        0x01, 0x34, 0xAF, 0x01, 0x78, 0xAE, 0x01, 0x2C, 0xAD, 0x01,
        0x02, 0x00, 0x00, 0x62, 0xAD, 0x01, 0x60, 0xAD, 0x01, 0xF0,
        0xAB, 0x01, 0x88, 0xAD, 0x01, 0xFE, 0xAD
    };
    ydlidar_t lidar;
    uint32_t t = 0;
    int i;

    ydlidar_init(&lidar, write_sink, NULL);
    for (i = 0; i < (int)sizeof(sample); ++i) {
        ydlidar_feed(&lidar, &sample[i], 1U, t++);
    }

    CHECK(lidar.packets_ok == 1U);
    CHECK(lidar.packets_bad == 0U);
    CHECK(lidar.bins[339].dist_mm == 11842U); /* 339.16 deg -> bin 339 */
    CHECK(lidar.bins[340].dist_mm == 11819U); /* 340.36 deg */
}

static void test_large_block(void)
{
    static const uint8_t sample[] = {
        0xAA, 0x55, 0x20, 0x13, 0x95, 0xA9, 0x63, 0x00, 0x5A, 0xE8,
        0x01, 0x08, 0xB9, 0x01, 0xAC, 0xB8, 0x01, 0xF8, 0xB6, 0x01,
        0x88, 0xB5, 0x01, 0x58, 0xAE, 0x01, 0xC0, 0xAB, 0x01, 0x04,
        0xAA, 0x01, 0x78, 0xA9, 0x01, 0x34, 0xA9, 0x01, 0xC4, 0xAD,
        0x01, 0x34, 0xAF, 0x01, 0x78, 0xAE, 0x01, 0x2C, 0xAD, 0x01,
        0x02, 0x00, 0x00, 0x62, 0xAD, 0x01, 0x60, 0xAD, 0x01, 0xF0,
        0xAB, 0x01, 0x88, 0xAD, 0x01, 0xFE, 0xAD
    };
    uint8_t block[2000 + sizeof(sample)];
    ydlidar_t lidar;

    memset(block, 0, sizeof(block));
    memcpy(&block[2000], sample, sizeof(sample));

    ydlidar_init(&lidar, write_sink, NULL);
    ydlidar_feed(&lidar, block, (uint16_t)sizeof(block), 0U);
    CHECK(lidar.packets_ok == 1U);
    CHECK(lidar.packets_bad == 0U);
    CHECK(lidar.bins[339].dist_mm == 11842U);
}

static void test_bad_checksum(void)
{
    uint8_t pkt[64];
    uint16_t dist[1] = { 3000 };
    uint8_t flags[1] = { 0 };
    uint16_t n;
    ydlidar_t lidar;
    uint32_t t = 0;

    ydlidar_init(&lidar, write_sink, NULL);
    n = build_packet(pkt, 0x20, 0, dist, flags, 1);
    pkt[8] ^= 0xFFU;
    ydlidar_feed(&lidar, pkt, n, t++);
    CHECK(lidar.packets_ok == 0U);
    CHECK(lidar.packets_bad >= 1U);
}

static void test_synthetic_target(void)
{
    ydlidar_t lidar;
    uint32_t t = 0;
    uint8_t pkt[800];
    uint16_t dist[32];
    uint8_t flags[32];
    uint16_t n;
    int rev;
    int chunk;
    int i;

    ydlidar_init(&lidar, write_sink, NULL);
    lidar.min_dist_m = 1.0f;
    lidar.max_dist_m = 8.0f;
    lidar.sector_half_deg = 60.0f;
    lidar.debounce_frames = 3U;

    for (rev = 0; rev < 5; ++rev) {
        /* Ring-start packet at 0 deg. */
        dist[0] = 3000;
        flags[0] = 0;
        n = build_packet(pkt, 0x21, 0, dist, flags, 1);
        feed_slow(&lidar, pkt, n, &t);

        /* 1..359 deg, 20 points per packet. */
        for (chunk = 1; chunk < 360; chunk += 20) {
            int count = 360 - chunk;
            if (count > 20) {
                count = 20;
            }
            for (i = 0; i < count; ++i) {
                int a = chunk + i;
                int human = (a <= 10 || a >= 350);
                dist[i] = human ? 3000U : 6000U;
                flags[i] = 0;
            }
            n = build_packet(pkt, 0x20, (uint16_t)chunk, dist, flags,
                             (uint16_t)count);
            feed_slow(&lidar, pkt, n, &t);
        }
    }

    CHECK(lidar.packets_bad == 0U);
    CHECK(lidar.scans >= 3U);
    CHECK(lidar.raw_valid);
    CHECK(fabsf(lidar.raw_dist_m - 3.0f) < 0.05f);
    CHECK(fabsf(lidar.raw_angle_deg) < 1.5f);
    CHECK(lidar.target_valid);
    CHECK(fabsf(lidar.target_dist_m - 3.0f) < 0.10f);
    CHECK(fabsf(lidar.target_angle_deg) < 1.5f);
    CHECK(lidar.target_bins >= 10U);
}

static void test_flag_filter(void)
{
    ydlidar_t lidar;
    uint32_t t = 0;
    uint8_t pkt[800];
    uint16_t dist[32];
    uint8_t flags[32];
    uint16_t n;
    int rev;
    int chunk;
    int i;

    ydlidar_init(&lidar, write_sink, NULL);

    for (rev = 0; rev < 5; ++rev) {
        dist[0] = 3000;
        flags[0] = 2;                 /* interference flag */
        n = build_packet(pkt, 0x21, 0, dist, flags, 1);
        feed_slow(&lidar, pkt, n, &t);

        for (chunk = 1; chunk < 360; chunk += 20) {
            int count = 360 - chunk;
            if (count > 20) {
                count = 20;
            }
            for (i = 0; i < count; ++i) {
                dist[i] = 3000U;
                flags[i] = 2U;
            }
            n = build_packet(pkt, 0x20, (uint16_t)chunk, dist, flags,
                             (uint16_t)count);
            feed_slow(&lidar, pkt, n, &t);
        }
    }

    CHECK(lidar.raw_clusters == 0U);
    CHECK(!lidar.raw_valid);
    CHECK(!lidar.target_valid);
}

static void test_target_hold(void)
{
    ydlidar_t lidar;
    uint32_t t = 0;
    uint8_t pkt[800];
    uint16_t dist[32];
    uint8_t flags[32];
    uint16_t n;
    int chunk;
    int i;

    ydlidar_init(&lidar, write_sink, NULL);
    lidar.target_hold_ms = 300U;
    lidar.max_cluster_bins = 0U;   /* full-circle test cluster, disable wall filter */

    for (i = 0; i < 5; ++i) {
        dist[0] = 3000;
        flags[0] = 0;
        n = build_packet(pkt, 0x21, 0, dist, flags, 1);
        feed_slow(&lidar, pkt, n, &t);
        for (chunk = 1; chunk < 360; chunk += 20) {
            int count = 360 - chunk;
            if (count > 20) {
                count = 20;
            }
            for (int k = 0; k < count; ++k) {
                dist[k] = 3000U;
                flags[k] = 0;
            }
            n = build_packet(pkt, 0x20, (uint16_t)chunk, dist, flags,
                             (uint16_t)count);
            feed_slow(&lidar, pkt, n, &t);
        }
    }

    CHECK(lidar.target_valid);

    /* Simulate that the last target was seen "now", then test the hold. */
    lidar.last_target_ms = t;
    lidar.filtered_valid = true;
    lidar.target_valid = true;
    ydlidar_tick(&lidar, t + 100U);
    CHECK(lidar.target_valid);   /* still inside 300 ms hold */
    ydlidar_tick(&lidar, t + 400U);
    CHECK(!lidar.target_valid);  /* hold expired */
}

/* Feed one complete revolution where by_bin[i] is the range (mm) in bin i. */
static void feed_scan(ydlidar_t *lidar, uint32_t *t, const uint16_t *by_bin)
{
    uint8_t pkt[800];
    uint16_t dist[32];
    uint8_t flags[32];
    uint16_t n;
    int chunk;
    int i;

    dist[0] = by_bin[0];
    flags[0] = 0;
    n = build_packet(pkt, 0x21, 0, dist, flags, 1);
    feed_slow(lidar, pkt, n, t);

    for (chunk = 1; chunk < 360; chunk += 20) {
        int count = 360 - chunk;
        if (count > 20) {
            count = 20;
        }
        for (i = 0; i < count; ++i) {
            dist[i] = by_bin[chunk + i];
            flags[i] = 0;
        }
        n = build_packet(pkt, 0x20, (uint16_t)chunk, dist, flags,
                         (uint16_t)count);
        feed_slow(lidar, pkt, n, t);
    }
}

/* Windowed ranging: the answer to "how far is the thing at this bearing",
 * which the nearest-cluster path cannot give. */
static void test_window_range(void)
{
    ydlidar_t lidar;
    uint32_t t = 0;
    uint16_t by_bin[360];
    float r;
    uint16_t bins;
    uint16_t spread;
    int i;

    ydlidar_init(&lidar, write_sink, NULL);
    lidar.min_dist_m = 1.0f;
    lidar.max_dist_m = 4.5f;      /* 6 m background must be filtered out */
    lidar.debounce_frames = 1U;

    CHECK(ydlidar_bins_last(&lidar) == NULL);   /* nothing yet */

    /* Two people plus a far object; everything else is background. */
    for (i = 0; i < 360; ++i) {
        by_bin[i] = 6000U;
    }
    for (i = 0; i <= 10; ++i)  { by_bin[i] = 3000U; }    /* 0..10 deg  */
    for (i = 20; i <= 30; ++i) { by_bin[i] = 2000U; }    /* 20..30 deg */
    for (i = 90; i <= 100; ++i) { by_bin[i] = 4000U; }   /* 90..100    */
    for (i = 350; i < 360; ++i) { by_bin[i] = 3000U; }   /* 前/后绕回  */

    feed_scan(&lidar, &t, by_bin);
    feed_scan(&lidar, &t, by_bin);      /* 第二圈开始时第一圈才 finalize */

    CHECK(ydlidar_bins_last(&lidar) != NULL);
    CHECK(lidar.bins_last[5].dist_mm == 3000U);

    /* 目标 A：中心 5°，半宽 4° */
    CHECK(ydlidar_window_range(&lidar, 5.0f, 4.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 3.0f) < 0.01f);
    CHECK(bins == 9U);
    CHECK(spread == 0U);

    /* 目标 B：中心 25°，半宽 4° —— 和 A 分开，说明两人可分 */
    CHECK(ydlidar_window_range(&lidar, 25.0f, 4.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 2.0f) < 0.01f);
    CHECK(bins == 9U);

    /* 空旷方向：只有 6 m 背景，超出 max_dist → 无有效回波 */
    CHECK(!ydlidar_window_range(&lidar, 60.0f, 4.0f, &r, &bins, &spread));
    CHECK(bins == 0U);
    CHECK(r == 0.0f);

    /* 跨越 0° 的回绕：中心 355°、半宽 8° 应同时含 350..359 和 0..3 */
    CHECK(ydlidar_window_range(&lidar, 355.0f, 8.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 3.0f) < 0.01f);
    CHECK(bins == 14U);

    /* 单个近处野值单独成团：旧实现会退回全窗中位数（3.0 m，9 个点），
     * 让人背后的墙冒充满意度通过感知层。现在只报最近一团，
     * 单点就报单点（bins=1），由上层 ROBOT_PERC_MIN_BINS 丢弃。 */
    by_bin[1] = 1500U;
    feed_scan(&lidar, &t, by_bin);
    feed_scan(&lidar, &t, by_bin);
    CHECK(ydlidar_window_range(&lidar, 5.0f, 4.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 1.5f) < 0.01f);
    CHECK(bins == 1U);
    CHECK(spread == 0U);

    /* forward_offset_deg 生效：把它设成 90，机器人正前方应读到 bin 90 */
    lidar.forward_offset_deg = 90.0f;
    CHECK(ydlidar_window_range(&lidar, 0.0f, 4.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 4.0f) < 0.01f);
}

/* 近处的人（4 个回波）和背后的墙（十几个回波）同时在窗里：
 * 最近一团必须是人；只有墙时仍正常报墙。 */
static void test_window_near_cluster_beats_wall(void)
{
    ydlidar_t lidar;
    uint32_t t = 0;
    uint16_t by_bin[360];
    float r;
    uint16_t bins;
    uint16_t spread;
    int i;

    ydlidar_init(&lidar, write_sink, NULL);
    lidar.min_dist_m = 1.0f;
    lidar.max_dist_m = 4.5f;
    lidar.debounce_frames = 1U;

    for (i = 0; i < 360; ++i) {
        by_bin[i] = 6000U;
    }
    for (i = 0; i <= 3; ++i)   { by_bin[i] = 1500U; }   /* 人：0..3，4 点 */
    for (i = 4; i <= 25; ++i)  { by_bin[i] = 3400U; }   /* 墙：4..25，22 点 */
    for (i = 50; i <= 70; ++i) { by_bin[i] = 3400U; }   /* 另一段只有墙 */

    feed_scan(&lidar, &t, by_bin);
    feed_scan(&lidar, &t, by_bin);

    /* 0..15 里同时有近团和墙：最近一团优先 */
    CHECK(ydlidar_window_range(&lidar, 5.0f, 10.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 1.5f) < 0.01f);
    CHECK(bins == 4U);

    /* 只有墙的方向：照常报墙（已知边界，靠上层连续性确认兜底） */
    CHECK(ydlidar_window_range(&lidar, 60.0f, 4.0f, &r, &bins, &spread));
    CHECK(fabsf(r - 3.4f) < 0.01f);
    CHECK(bins == 9U);
}

int main(void)
{
    test_manual_sample_packet();
    test_large_block();
    test_bad_checksum();
    test_synthetic_target();
    test_flag_filter();
    test_target_hold();
    test_window_range();
    test_window_near_cluster_beats_wall();

    if (g_failures == 0) {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    printf("%d TEST(S) FAILED\n", g_failures);
    return 1;
}
