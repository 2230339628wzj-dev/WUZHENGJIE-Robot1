/**
 * Host test for the ESP32/voice frame parser.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_comm_protocol.c \
 *       ../App/comm_protocol.c -I../App -o test_comm_protocol
 */

#include "comm_protocol.h"
#include "launcher_tb6612.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

int main(void)
{
    uint8_t frame[COMM_FRAME_SIZE];
    uint8_t bad[COMM_FRAME_SIZE];
    CommParser_t parser;
    CommFrame_t out;
    CommDedup_t dedup;
    uint16_t i;

    Comm_BuildFrame(COMM_SRC_VOICE, 7U, COMM_CMD_SET_SPIN, SPIN_TOP, frame);
    CHECK(frame[0] == COMM_HEADER_0);
    CHECK(frame[1] == COMM_HEADER_1);
    CHECK(frame[6] == Comm_Crc8(&frame[2], 4U));

    Comm_ParserInit(&parser);
    for (i = 0; i < COMM_FRAME_SIZE; ++i) {
        bool got = Comm_ParserFeedByte(&parser, frame[i], &out);
        if (i < COMM_FRAME_SIZE - 1) {
            CHECK(!got);
        } else {
            CHECK(got);
        }
    }
    CHECK(out.src == COMM_SRC_VOICE);
    CHECK(out.seq == 7U);
    CHECK(out.cmd == COMM_CMD_SET_SPIN);

    /* Bad CRC must be rejected, then parser must resync. */
    for (i = 0; i < COMM_FRAME_SIZE; ++i) {
        bad[i] = frame[i];
    }
    bad[6] ^= 0x55U;
    Comm_ParserInit(&parser);
    for (i = 0; i < COMM_FRAME_SIZE; ++i) {
        (void)Comm_ParserFeedByte(&parser, bad[i], &out);
    }
    for (i = 0; i < COMM_FRAME_SIZE; ++i) {
        bool got = Comm_ParserFeedByte(&parser, frame[i], &out);
        if (i == COMM_FRAME_SIZE - 1) {
            CHECK(got);
        }
    }

    /* Garbage before the header. */
    Comm_ParserInit(&parser);
    (void)Comm_ParserFeedByte(&parser, 0x00U, &out);
    (void)Comm_ParserFeedByte(&parser, 0xAAU, &out);
    (void)Comm_ParserFeedByte(&parser, 0xAAU, &out);
    for (i = 0; i < COMM_FRAME_SIZE; ++i) {
        bool got = Comm_ParserFeedByte(&parser, frame[i], &out);
        if (i == COMM_FRAME_SIZE - 1) {
            CHECK(got);
        }
    }

    /* Duplicate suppression. */
    Comm_DedupInit(&dedup);
    {
        CommFrame_t f = { .src = COMM_SRC_VOICE, .seq = 7U,
                          .cmd = COMM_CMD_SET_SPIN, .arg = (uint8_t)SPIN_TOP };
        CHECK(Comm_DedupCheck(&dedup, &f, 1000U));
        CHECK(!Comm_DedupCheck(&dedup, &f, 1100U));
        CHECK(Comm_DedupCheck(&dedup, &f, 2100U));
        f.seq = 8U;
        CHECK(Comm_DedupCheck(&dedup, &f, 2200U));
    }

    if (g_fail == 0) {
        printf("COMM TESTS PASSED\n");
        return 0;
    }
    printf("%d COMM TEST(S) FAILED\n", g_fail);
    return 1;
}
