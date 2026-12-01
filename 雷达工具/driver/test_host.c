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

int main(void)
{
    test_manual_sample_packet();
    test_large_block();
    test_bad_checksum();
    test_synthetic_target();
    test_flag_filter();
    test_target_hold();

    if (g_failures == 0) {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    printf("%d TEST(S) FAILED\n", g_failures);
    return 1;
}
