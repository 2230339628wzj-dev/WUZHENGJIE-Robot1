/**
 * Cross-check the handheld firmware's frame codec against the F407's.
 *
 * The two sides are written independently, so this test builds frames with the
 * handheld's code and parses them with the flight controller's code (and vice
 * versa). If either side's CRC, field order or framing drifts, this fails.
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_voice_codec.c \
 *       ../App/comm_protocol.c \
 *       ../../ESP32_Voice_Remote/ican_frame.c \
 *       ../../ESP32_Voice_Remote/voice_frame.c \
 *       -I../App -I../../ESP32_Voice_Remote -o test_voice_codec
 */

#include "comm_protocol.h"
#include "ican_frame.h"
#include "voice_frame.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static int feed(CommParser_t* p, const uint8_t* buf, uint16_t n,
                CommFrame_t* last)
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

/* What the handheld sends must be what the flight controller understands. */
static void test_v1_handheld_to_f407(void)
{
    uint8_t f[ICAN_V1_SIZE];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Ican_BuildV1(ICAN_SRC_VOICE, 0x2AU, ICAN_CMD_SET_SPIN, 2U, f);
    CHECK(n == ICAN_V1_SIZE);
    CHECK(f[0] == 0xAAU && f[1] == 0x55U);
    CHECK(f[6] == Comm_Crc8(&f[2], 4U));   /* same CRC as the F407's */

    Comm_ParserInit(&p);
    CHECK(feed(&p, f, n, &out) == 1);
    CHECK(out.src == COMM_SRC_VOICE);
    CHECK(out.seq == 0x2AU);
    CHECK(out.cmd == COMM_CMD_SET_SPIN);
    CHECK(out.arg == 2U);
}

static void test_v2_handheld_to_f407(void)
{
    uint8_t f[ICAN_V2_MAX];
    uint8_t pl[3];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    pl[0] = 5U;                 /* count */
    pl[1] = 0xDCU;              /* period 1500 = 0x05DC, little endian */
    pl[2] = 0x05U;

    n = Ican_BuildV2(ICAN_SRC_VOICE, 7U, ICAN_CMD_REPEAT, pl, 3U, f);
    CHECK(n == 10U);            /* 6 + 3 + 1 */

    Comm_ParserInit(&p);
    CHECK(feed(&p, f, n, &out) == 1);
    CHECK(out.cmd == COMM_CMD_REPEAT);
    CHECK(out.len == 3U);
    CHECK(out.payload[0] == 5U);
    CHECK((uint16_t)(out.payload[1] | (out.payload[2] << 8)) == 1500U);
}

/* "启动送球" travels as a v1 FEED_RUN with arg=1. */
static void test_feed_run_frame(void)
{
    uint8_t f[ICAN_V1_SIZE];
    CommParser_t p;
    CommFrame_t out;
    uint8_t n;

    n = Ican_BuildV1(ICAN_SRC_VOICE, 0x55U, ICAN_CMD_FEED_RUN, 1U, f);
    CHECK(n == ICAN_V1_SIZE);

    Comm_ParserInit(&p);
    CHECK(feed(&p, f, n, &out) == 1);
    CHECK(out.src == COMM_SRC_VOICE);
    CHECK(out.cmd == COMM_CMD_FEED_RUN);
    CHECK(out.arg == 1U);

    n = Ican_BuildV1(ICAN_SRC_VOICE, 0x56U, ICAN_CMD_FEED_RUN, 0U, f);
    Comm_ParserInit(&p);
    CHECK(feed(&p, f, n, &out) == 1);
    CHECK(out.arg == 0U);
}

/* And what the flight controller answers must be what the handheld parses. */
static void test_ack_f407_to_handheld(void)
{
    uint8_t f[COMM_FRAME_SIZE];
    IcanAckParser_t p;
    uint16_t i;
    bool got = false;

    Comm_BuildFrame(COMM_SRC_VOICE, 7U, COMM_CMD_ACK,
                    COMM_STATUS_PENDING_CONFIRM, f);

    IcanAck_Init(&p);
    for (i = 0U; i < COMM_FRAME_SIZE; ++i) {
        if (IcanAck_Feed(&p, f[i])) {
            got = true;
            CHECK(p.src == ICAN_SRC_VOICE);
            CHECK(p.seq == 7U);
            CHECK(p.status == ICAN_STATUS_PENDING_CONFIRM);
        }
    }
    CHECK(got);
}

/* A frame for someone else must not be mistaken for ours. */
static void test_ack_source_is_reported(void)
{
    uint8_t f[COMM_FRAME_SIZE];
    IcanAckParser_t p;
    uint16_t i;
    bool got = false;

    Comm_BuildFrame(COMM_SRC_APP, 9U, COMM_CMD_ACK, COMM_STATUS_OK, f);

    IcanAck_Init(&p);
    for (i = 0U; i < COMM_FRAME_SIZE; ++i) {
        if (IcanAck_Feed(&p, f[i])) {
            got = true;
            CHECK(p.src == 0U);   /* reported as-is; the caller filters */
        }
    }
    CHECK(got);
}

/* CI1302 frames: AA 55 | type | id | FB */
static void test_ci1302_frames(void)
{
    static const uint8_t cmd[] = { 0xAAU, 0x55U, 0x00U, 0x06U, 0xFBU };
    static const uint8_t func[] = { 0xAAU, 0x55U, 0x03U, 0x00U, 0xFBU };
    static const uint8_t bad[] = { 0xAAU, 0x55U, 0x00U, 0x06U, 0x00U };
    VoiceParser_t p;
    uint8_t type = 0U;
    uint8_t id = 0U;
    uint16_t i;
    bool got;

    Voice_Init(&p);
    got = false;
    for (i = 0U; i < sizeof(cmd); ++i) {
        got = Voice_Feed(&p, cmd[i], &type, &id);
    }
    CHECK(got);
    CHECK(type == VOICE_TYPE_COMMAND);
    CHECK(id == 0x06U);

    Voice_Init(&p);
    got = false;
    for (i = 0U; i < sizeof(func); ++i) {
        got = Voice_Feed(&p, func[i], &type, &id);
    }
    CHECK(got);
    CHECK(type == 0x03U);        /* functional word, not a command */
    CHECK(id == 0x00U);

    Voice_Init(&p);
    for (i = 0U; i < sizeof(bad); ++i) {
        CHECK(!Voice_Feed(&p, bad[i], &type, &id));
    }
}

/* Playback request the handheld would send to the module. */
static void test_speak_frame(void)
{
    uint8_t f[VOICE_SIZE];

    CHECK(Voice_BuildSpeak(0x67U, f) == VOICE_SIZE);
    CHECK(f[0] == 0xAAU);
    CHECK(f[1] == 0x55U);
    CHECK(f[2] == 0xFFU);
    CHECK(f[3] == 0x67U);
    CHECK(f[4] == 0xFBU);
}

/* 被动播报触发：命令词行的接收协议，B3 必须是 0x00。 */
static void test_replay_frame(void)
{
    uint8_t f[VOICE_SIZE];

    CHECK(Voice_BuildReplay(0x01U, f) == VOICE_SIZE);
    CHECK(f[0] == 0xAAU);
    CHECK(f[1] == 0x55U);
    CHECK(f[2] == 0x00U);
    CHECK(f[3] == 0x01U);
    CHECK(f[4] == 0xFBU);
}

/* A→B 私有事件 AA 55 01 seq 7E 01 CRC：不上 F407 线，只让 B 播报。 */
static void test_phone_event_frame(void)
{
    uint8_t f[ICAN_V1_SIZE];
    IcanAckParser_t p;
    IcanAck_Init(&p);

    f[0] = 0xAAU;
    f[1] = 0x55U;
    f[2] = ICAN_SRC_VOICE;
    f[3] = 0x33U;
    f[4] = ICAN_CMD_PHONE_EVENT;
    f[5] = 1U;
    f[6] = Ican_Crc8(&f[2], 4U);

    {
        uint16_t i;
        bool got = false;
        for (i = 0U; i < ICAN_V1_SIZE; ++i) {
            got = IcanAck_Feed(&p, f[i]);
        }
        CHECK(got);
        CHECK(p.cmd == ICAN_CMD_PHONE_EVENT);
        CHECK(p.src == ICAN_SRC_VOICE);
        CHECK(p.seq == 0x33U);
        CHECK(p.status == 1U);
    }

    /* CRC 坏掉的事件帧必须丢弃。 */
    IcanAck_Init(&p);
    f[6] ^= 0xFFU;
    {
        uint16_t i;
        for (i = 0U; i < ICAN_V1_SIZE; ++i) {
            CHECK(!IcanAck_Feed(&p, f[i]));
        }
    }
}

int main(void)
{
    test_v1_handheld_to_f407();
    test_v2_handheld_to_f407();
    test_feed_run_frame();
    test_ack_f407_to_handheld();
    test_ack_source_is_reported();
    test_ci1302_frames();
    test_speak_frame();
    test_replay_frame();
    test_phone_event_frame();

    if (g_fail == 0) {
        printf("VOICE CODEC TESTS PASSED\n");
        return 0;
    }
    printf("%d VOICE CODEC TEST(S) FAILED\n", g_fail);
    return 1;
}