/**
 * Host test for the v1/v2 dual-header frame codec.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_comm_v2.c \
 *       ../App/comm_protocol.c -I../App -o test_comm_v2
 */

#include "comm_protocol.h"

#include <stdio.h>
#include <string.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static int feed(CommParser_t *p, const uint8_t *buf, uint16_t n,
                CommFrame_t *last)
{
    int count = 0;
    uint16_t i;

    for (i = 0U; i < n; ++i) {
        CommFrame_t f;
        if (Comm_ParserFeedByte(p, buf[i], &f)) {
            count++;
            if (last != NULL) {
                *last = f;
            }
        }
    }
    return count;
}

static void test_v2_roundtrip(void)
{
    const uint8_t pl[4] = { 0x34U, 0x12U, 0x21U, 0x43U };
    uint8_t buf[COMM_FRAME_V2_MAX];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Comm_BuildFrameV2(COMM_SRC_APP, 9U, COMM_CMD_CHASSIS_VEL, pl, 4U, buf);
    CHECK(n == 11U);
    CHECK(buf[0] == COMM_HEADER_0);
    CHECK(buf[1] == COMM_HEADER_1_V2);
    CHECK(buf[2] == COMM_SRC_APP);
    CHECK(buf[3] == 9U);
    CHECK(buf[4] == COMM_CMD_CHASSIS_VEL);
    CHECK(buf[5] == 4U);
    CHECK(buf[6] == 0x34U);
    CHECK(buf[9] == 0x43U);
    CHECK(buf[n - 1U] == Comm_Crc8(&buf[2], (uint16_t)(n - 3U)));

    Comm_ParserInit(&p);
    CHECK(feed(&p, buf, n, &out) == 1);
    CHECK(out.src == COMM_SRC_APP);
    CHECK(out.seq == 9U);
    CHECK(out.cmd == COMM_CMD_CHASSIS_VEL);
    CHECK(out.len == 4U);
    CHECK(out.payload[0] == 0x34U);
    CHECK(out.payload[3] == 0x43U);
    CHECK(out.arg == 0x34U);
}

static void test_v2_empty_payload(void)
{
    uint8_t buf[COMM_FRAME_V2_MAX];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Comm_BuildFrameV2(COMM_SRC_APP, 1U, COMM_CMD_STOP, NULL, 0U, buf);
    CHECK(n == 7U);
    CHECK(buf[5] == 0U);
    CHECK(buf[6] == Comm_Crc8(&buf[2], 4U));

    Comm_ParserInit(&p);
    CHECK(feed(&p, buf, n, &out) == 1);
    CHECK(out.cmd == COMM_CMD_STOP);
    CHECK(out.len == 0U);
    CHECK(out.arg == 0U);
}

static void test_v2_max_payload(void)
{
    uint8_t pl[COMM_PAYLOAD_MAX];
    uint8_t buf[COMM_FRAME_V2_MAX];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;
    uint8_t i;

    for (i = 0U; i < COMM_PAYLOAD_MAX; ++i) {
        pl[i] = (uint8_t)(0x40U + i);
    }
    n = Comm_BuildFrameV2(COMM_SRC_BENCH, 12U, COMM_CMD_AIM_SET, pl,
                          COMM_PAYLOAD_MAX, buf);
    CHECK(n == COMM_FRAME_V2_MAX);

    Comm_ParserInit(&p);
    CHECK(feed(&p, buf, n, &out) == 1);
    CHECK(out.len == COMM_PAYLOAD_MAX);
    CHECK(memcmp(out.payload, pl, COMM_PAYLOAD_MAX) == 0);
}

/* v1 and v2 frames must coexist on one stream, in either order. */
static void test_v1_v2_mixed(void)
{
    const uint8_t pl[2] = { 1U, 2U };
    uint8_t stream[COMM_FRAME_V2_MAX + COMM_FRAME_SIZE];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Comm_BuildFrameV2(COMM_SRC_APP, 2U, COMM_CMD_AIM_SELECT, pl, 2U, stream);
    Comm_BuildFrame(COMM_SRC_VOICE, 3U, COMM_CMD_SET_SPIN, 1U, &stream[n]);

    Comm_ParserInit(&p);
    CHECK(feed(&p, stream, (uint16_t)(n + COMM_FRAME_SIZE), &out) == 2);
    CHECK(out.src == COMM_SRC_VOICE);
    CHECK(out.cmd == COMM_CMD_SET_SPIN);
    CHECK(out.arg == 1U);
    CHECK(out.len == 0U);
}

/* A v2 frame that fails CRC must not dispatch, and the next v1 frame must
 * still come through. */
static void test_v2_bad_crc_then_v1(void)
{
    const uint8_t pl[4] = { 1U, 2U, 3U, 4U };
    uint8_t stream[COMM_FRAME_V2_MAX + COMM_FRAME_SIZE];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Comm_BuildFrameV2(COMM_SRC_APP, 4U, COMM_CMD_AIM_SET, pl, 4U, stream);
    stream[n - 1U] ^= 0x55U;                       /* corrupt the CRC */
    Comm_BuildFrame(COMM_SRC_VOICE, 5U, COMM_CMD_STOP, 0U, &stream[n]);

    Comm_ParserInit(&p);
    CHECK(feed(&p, stream, (uint16_t)(n + COMM_FRAME_SIZE), &out) == 1);
    CHECK(out.cmd == COMM_CMD_STOP);
    CHECK(out.src == COMM_SRC_VOICE);
}

/* An impossible LEN must drop the frame immediately, so the very next v1
 * frame parses without further loss. */
static void test_v2_impossible_len(void)
{
    const uint8_t bad[6] = { 0xAAU, 0x56U, 0x00U, 0x05U, 0x30U, 0xFFU };
    uint8_t v1[COMM_FRAME_SIZE];
    uint8_t stream[6U + COMM_FRAME_SIZE];
    CommParser_t p;
    CommFrame_t out;

    Comm_BuildFrame(COMM_SRC_APP, 6U, COMM_CMD_HEARTBEAT, 0U, v1);
    memcpy(stream, bad, 6U);
    memcpy(&stream[6], v1, COMM_FRAME_SIZE);

    Comm_ParserInit(&p);
    CHECK(feed(&p, stream, (uint16_t)sizeof(stream), &out) == 1);
    CHECK(out.cmd == COMM_CMD_HEARTBEAT);
}

/* A bare 'X' outside a frame is a STOP from the gateway. */
static void test_stop_token(void)
{
    CommParser_t p;
    CommFrame_t out;

    Comm_ParserInit(&p);
    CHECK(feed(&p, (const uint8_t[]){ COMM_STOP_TOKEN }, 1U, &out) == 1);
    CHECK(out.src == COMM_SRC_GATEWAY);
    CHECK(out.cmd == COMM_CMD_STOP);
    CHECK(out.len == 0U);
}

/* 'X' inside a payload is data, not a token. */
static void test_stop_token_inside_payload(void)
{
    const uint8_t pl[2] = { COMM_STOP_TOKEN, COMM_STOP_TOKEN };
    uint8_t buf[COMM_FRAME_V2_MAX];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Comm_BuildFrameV2(COMM_SRC_APP, 7U, COMM_CMD_AIM_SET, pl, 2U, buf);

    Comm_ParserInit(&p);
    CHECK(feed(&p, buf, n, &out) == 1);
    CHECK(out.cmd == COMM_CMD_AIM_SET);
    CHECK(out.len == 2U);
    CHECK(out.payload[0] == COMM_STOP_TOKEN);
    CHECK(out.payload[1] == COMM_STOP_TOKEN);
}

/* Only one-shot commands are deduplicated; streamed commands never are. */
static void test_dedup_scope(void)
{
    CommDedup_t d;
    CommFrame_t f;

    Comm_DedupInit(&d);

    f = (CommFrame_t){ .src = COMM_SRC_APP, .seq = 1U,
                       .cmd = COMM_CMD_CHASSIS_VEL };
    CHECK(Comm_DedupCheck(&d, &f, 0U));
    CHECK(Comm_DedupCheck(&d, &f, 10U));
    CHECK(Comm_DedupCheck(&d, &f, 20U));

    f = (CommFrame_t){ .src = COMM_SRC_APP, .seq = 2U, .cmd = COMM_CMD_FIRE };
    CHECK(Comm_DedupCheck(&d, &f, 100U));
    CHECK(!Comm_DedupCheck(&d, &f, 200U));
    CHECK(Comm_DedupCheck(&d, &f, 1200U));

    f = (CommFrame_t){ .src = COMM_SRC_BENCH, .seq = 3U,
                       .cmd = COMM_CMD_RESET_ESTOP };
    CHECK(Comm_DedupCheck(&d, &f, 0U));
    CHECK(!Comm_DedupCheck(&d, &f, 1U));

    /* FEED_RUN toggles the pair, so a retransmit must not toggle twice. */
    f = (CommFrame_t){ .src = COMM_SRC_VOICE, .seq = 4U,
                       .cmd = COMM_CMD_FEED_RUN };
    CHECK(Comm_DedupCheck(&d, &f, 2000U));
    CHECK(!Comm_DedupCheck(&d, &f, 2100U));
    CHECK(Comm_DedupCheck(&d, &f, 3000U));

    /* The accumulators have side effects too: an ACK timeout retransmit of
     * the same SEQ must not add the step twice. */
    f = (CommFrame_t){ .src = COMM_SRC_VOICE, .seq = 5U,
                       .cmd = COMM_CMD_FEED_LEVEL_NUDGE };
    CHECK(Comm_DedupCheck(&d, &f, 4000U));
    CHECK(!Comm_DedupCheck(&d, &f, 4300U));
    CHECK(Comm_DedupCheck(&d, &f, 5500U));

    f = (CommFrame_t){ .src = COMM_SRC_VOICE, .seq = 7U,
                       .cmd = COMM_CMD_LAUNCH_DUTY_NUDGE };
    CHECK(Comm_DedupCheck(&d, &f, 6000U));
    CHECK(!Comm_DedupCheck(&d, &f, 6100U));

    f = (CommFrame_t){ .src = COMM_SRC_VOICE, .seq = 8U,
                       .cmd = COMM_CMD_RESET_DEFAULTS };
    CHECK(Comm_DedupCheck(&d, &f, 7000U));
    CHECK(!Comm_DedupCheck(&d, &f, 7050U));

    /* Jogs are one-shot too: the ACK-timeout retransmit reuses the SEQ, and
     * executing it again would pitch another 300 cdeg / jog the chassis again. */
    f = (CommFrame_t){ .src = COMM_SRC_VOICE, .seq = 10U,
                       .cmd = COMM_CMD_GIMBAL_JOG };
    CHECK(Comm_DedupCheck(&d, &f, 8000U));
    CHECK(!Comm_DedupCheck(&d, &f, 8200U));
    CHECK(!Comm_DedupCheck(&d, &f, 8400U));
    CHECK(Comm_DedupCheck(&d, &f, 9100U));   /* window expired */

    f = (CommFrame_t){ .src = COMM_SRC_VOICE, .seq = 11U,
                       .cmd = COMM_CMD_CHASSIS_JOG };
    CHECK(Comm_DedupCheck(&d, &f, 9200U));
    CHECK(!Comm_DedupCheck(&d, &f, 9400U));
    /* A genuinely repeated word arrives with a new SEQ and must still run. */
    f.seq = 12U;
    CHECK(Comm_DedupCheck(&d, &f, 9600U));

    /* Per-source slots are independent. */
    Comm_DedupInit(&d);
    f = (CommFrame_t){ .src = COMM_SRC_APP, .seq = 7U,
                       .cmd = COMM_CMD_SET_SPIN };
    CHECK(Comm_DedupCheck(&d, &f, 0U));
    f.src = COMM_SRC_VOICE;
    CHECK(Comm_DedupCheck(&d, &f, 0U));
    f.src = COMM_SRC_APP;
    CHECK(!Comm_DedupCheck(&d, &f, 1U));
}

int main(void)
{
    test_v2_roundtrip();
    test_v2_empty_payload();
    test_v2_max_payload();
    test_v1_v2_mixed();
    test_v2_bad_crc_then_v1();
    test_v2_impossible_len();
    test_stop_token();
    test_stop_token_inside_payload();
    test_dedup_scope();

    if (g_fail == 0) {
        printf("COMM V2 TESTS PASSED\n");
        return 0;
    }
    printf("%d COMM V2 TEST(S) FAILED\n", g_fail);
    return 1;
}
