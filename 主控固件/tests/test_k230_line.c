/**
 * Host test for the K230 line protocol and the legacy single-character path.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_k230_line.c ../App/k230_app.c \
 *       stub_bsp.c -I../App -I../BSP -o test_k230_line
 */

#include "k230_app.h"
#include "robot_config.h"

#include <stdio.h>
#include <string.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

#define LINE_BUF 160U

/* Build "ICAN,...*hh\n" with the checksum the firmware expects. */
static uint16_t build_line(uint8_t *out, const char *body)
{
    static const char hex[] = "0123456789ABCDEF";
    const char *p;
    uint16_t n = 0U;
    uint8_t cs = 0U;

    for (p = body; *p != '\0'; ++p) {
        out[n++] = (uint8_t)*p;
        cs ^= (uint8_t)*p;
    }
    out[n++] = (uint8_t)'*';
    out[n++] = (uint8_t)hex[cs >> 4];
    out[n++] = (uint8_t)hex[cs & 0x0FU];
    out[n++] = (uint8_t)'\n';
    return n;
}

static void feed_str(const char *s, uint32_t now_ms)
{
    K230_FeedBytes((const uint8_t *)s, (uint16_t)strlen(s), now_ms);
}

static bool near(float a, float b)
{
    float d = a - b;

    if (d < 0.0f) {
        d = -d;
    }
    return d < 0.002f;
}

/* The heartbeat exists so that "no traffic" means something. */
static void test_heartbeat(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0xFFU;
    uint32_t age = 0U;
    uint16_t n;

    K230_Init();
    CHECK(!K230_LinkAlive(0U));

    n = build_line(buf, "ICAN,HB");
    K230_FeedBytes(buf, n, 0U);

    CHECK(K230_GetLinesOk() == 1U);
    CHECK(K230_GetLinesBad() == 0U);
    CHECK(K230_LinkAlive(0U));
    CHECK(K230_LinkAlive(ROBOT_K230_LINK_LOSS_MS - 1U));
    CHECK(!K230_LinkAlive(ROBOT_K230_LINK_LOSS_MS));

    /* A heartbeat proves liveness but carries no targets. */
    CHECK(!K230_GetTracks(tracks, &count, &age));
    CHECK(count == 0U);
}

static void test_two_tracks(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0U;
    uint32_t age = 0U;
    uint16_t n;

    K230_Init();
    n = build_line(buf, "ICAN,TK,2,3,14,512,443,81,930,7,29,211,470,62,880");
    K230_FeedBytes(buf, n, 50U);

    CHECK(K230_GetTracks(tracks, &count, &age));
    CHECK(count == 2U);
    CHECK(age == 0U);

    CHECK(tracks[0].id == 3U);
    CHECK(tracks[0].hits == 14U);
    CHECK(near(tracks[0].u, 0.512f));
    CHECK(near(tracks[0].v, 0.443f));
    CHECK(near(tracks[0].area, 0.081f));
    CHECK(near(tracks[0].conf, 0.930f));

    CHECK(tracks[1].id == 7U);
    CHECK(tracks[1].hits == 29U);
    CHECK(near(tracks[1].u, 0.211f));
    CHECK(near(tracks[1].v, 0.470f));
    CHECK(near(tracks[1].area, 0.062f));
    CHECK(near(tracks[1].conf, 0.880f));
}

/* A line arriving one byte per poll must still parse. */
static void test_split_across_feeds(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0U;
    uint16_t n;
    uint16_t i;

    K230_Init();
    n = build_line(buf, "ICAN,TK,1,9,5,400,500,100,900");
    for (i = 0U; i < n; ++i) {
        K230_FeedBytes(&buf[i], 1U, (uint32_t)i);
    }

    CHECK(K230_GetLinesOk() == 1U);
    CHECK(K230_GetTracks(tracks, &count, NULL));
    CHECK(count == 1U);
    CHECK(tracks[0].id == 9U);
}

static void test_bad_checksum_recovers(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0U;
    uint16_t n;

    K230_Init();
    n = build_line(buf, "ICAN,TK,1,1,2,100,200,30,40");
    buf[n - 2U] = (uint8_t)'0';   /* corrupt the low checksum digit */
    K230_FeedBytes(buf, n, 0U);

    CHECK(K230_GetLinesBad() >= 1U);
    CHECK(!K230_GetTracks(tracks, &count, NULL));

    n = build_line(buf, "ICAN,TK,1,2,3,300,400,50,60");
    K230_FeedBytes(buf, n, 10U);

    CHECK(K230_GetTracks(tracks, &count, NULL));
    CHECK(count == 1U);
    CHECK(tracks[0].id == 2U);
}

static void test_missing_checksum(void)
{
    K230_Init();
    feed_str("ICAN,HB\n", 0U);
    CHECK(K230_GetLinesBad() == 1U);
    CHECK(!K230_LinkAlive(0U));
}

/* The provincial script must keep working unchanged. */
static void test_legacy_path_still_works(void)
{
    uint8_t buf[LINE_BUF];
    uint8_t region = 0U;
    uint32_t age = 0U;
    uint16_t n;

    K230_Init();
    feed_str("3", 0U);
    CHECK(K230_GetRegion(&region, &age));
    CHECK(region == 3U);

    feed_str("e", 5U);
    CHECK(K230_GetVertical() == 4U);

    n = build_line(buf, "ICAN,HB");
    K230_FeedBytes(buf, n, 10U);
    CHECK(K230_GetLinesOk() == 1U);

    /* A line must not disturb the legacy state. */
    CHECK(K230_GetRegion(&region, &age));
    CHECK(region == 3U);
    CHECK(K230_GetVertical() == 4U);

    feed_str("7", 15U);
    CHECK(!K230_GetRegion(&region, &age));
}

/* A truncated line must not swallow the rest of the stream forever. */
static void test_truncated_line_times_out(void)
{
    uint8_t region = 0U;
    uint32_t age = 0U;

    K230_Init();
    feed_str("ICAN,TK,1,5", 0U);            /* no newline */

    K230_FeedBytes(NULL, 0U, 50U);          /* too early to expire */
    CHECK(K230_GetLinesBad() == 0U);

    K230_FeedBytes(NULL, 0U, 200U);         /* past the timeout */
    CHECK(K230_GetLinesBad() == 1U);
    CHECK(K230_GetLinesOk() == 0U);

    feed_str("4", 210U);
    CHECK(K230_GetRegion(&region, &age));
    CHECK(region == 4U);
}

static void test_too_many_targets(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0U;
    uint16_t n;

    K230_Init();
    n = build_line(buf, "ICAN,TK,1,11,1,100,100,10,900");
    K230_FeedBytes(buf, n, 0U);

    n = build_line(buf, "ICAN,TK,3,1,1,1,1,1,1,2,2,2,2,2,2,3,3,3,3,3,3");
    K230_FeedBytes(buf, n, 10U);

    CHECK(K230_GetLinesBad() == 1U);
    CHECK(K230_GetTracks(tracks, &count, NULL));
    CHECK(count == 1U);
    CHECK(tracks[0].id == 11U);
}

/* Zero targets is a valid report: the camera looked and saw nobody. */
static void test_zero_tracks(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0xFFU;
    uint16_t n;

    K230_Init();
    n = build_line(buf, "ICAN,TK,1,4,2,600,400,90,800");
    K230_FeedBytes(buf, n, 0U);
    CHECK(K230_GetTracks(tracks, &count, NULL));
    CHECK(count == 1U);

    n = build_line(buf, "ICAN,TK,0");
    K230_FeedBytes(buf, n, 10U);

    CHECK(K230_GetTracks(tracks, &count, NULL) == false);
    CHECK(count == 0U);
    CHECK(K230_LinkAlive(10U));   /* the link is fine, there is just nobody */
}

static void test_crlf(void)
{
    uint8_t buf[LINE_BUF];
    uint16_t n;

    K230_Init();
    n = build_line(buf, "ICAN,HB");
    buf[n - 1U] = (uint8_t)'\r';
    buf[n] = (uint8_t)'\n';
    ++n;
    K230_FeedBytes(buf, n, 0U);

    CHECK(K230_GetLinesOk() == 1U);
    CHECK(K230_GetLinesBad() == 0U);
}

/* An over-long line is dropped without overflowing, and the next one parses. */
static void test_runaway_line(void)
{
    uint8_t buf[LINE_BUF];
    uint8_t junk[150];
    uint16_t n;

    K230_Init();
    feed_str("I", 0U);
    memset(junk, 'A', sizeof(junk));
    K230_FeedBytes(junk, (uint16_t)sizeof(junk), 0U);

    CHECK(K230_GetLinesBad() >= 1U);

    n = build_line(buf, "ICAN,HB");
    K230_FeedBytes(buf, n, 10U);
    CHECK(K230_GetLinesOk() == 1U);
    CHECK(K230_LinkAlive(10U));
}

/* Pin the exact bytes the K230 script emits (视觉识别.py `_send_line`). If its
 * checksum or field order changes, this test and the script must move together. */
static void test_python_wire_format(void)
{
    uint8_t buf[LINE_BUF];
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0U;
    uint16_t n;

    K230_Init();

    n = build_line(buf, "ICAN,HB");
    CHECK(memcmp(buf, "ICAN,HB*23\n", n) == 0);

    n = build_line(buf, "ICAN,TK,1,1,37,512,443,81,0");
    CHECK(memcmp(buf, "ICAN,TK,1,1,37,512,443,81,0*22\n", n) == 0);

    K230_FeedBytes(buf, n, 0U);
    CHECK(K230_GetTracks(tracks, &count, NULL));
    CHECK(count == 1U);
    CHECK(tracks[0].id == 1U);
    CHECK(tracks[0].hits == 37U);
    CHECK(near(tracks[0].u, 0.512f));

    /* 双目标行，字节与 视觉识别.py 的 _send_track() 完全一致：
     * "ICAN,TK," + n + 每目标 ",id,hits,u,v,area,0" */
    n = build_line(buf, "ICAN,TK,2,1,12,300,420,90,0,2,7,610,410,60,0");
    CHECK(memcmp(buf, "ICAN,TK,2,1,12,300,420,90,0,2,7,610,410,60,0*17\n", n) == 0);

    K230_FeedBytes(buf, n, 10U);
    CHECK(K230_GetTracks(tracks, &count, NULL));
    CHECK(count == 2U);
    CHECK(tracks[0].id == 1U);
    CHECK(tracks[0].hits == 12U);
    CHECK(tracks[1].id == 2U);
    CHECK(tracks[1].hits == 7U);
    CHECK(near(tracks[1].u, 0.610f));
}

/* The feed call reports whether anything usable arrived: that is the signal
 * app_main uses to keep the perception link alive. */
static void test_rx_event(void)
{
    uint8_t buf[LINE_BUF];
    uint16_t n;

    K230_Init();

    /* neither a line nor a legacy state character */
    CHECK(!K230_FeedBytes((const uint8_t *)"zz", 2U, 0U));

    /* the 10 Hz heartbeat is what makes silence meaningful */
    n = build_line(buf, "ICAN,HB");
    CHECK(K230_FeedBytes(buf, n, 10U));

    /* the provincial script still counts: degraded when the target is still,
     * but not dead */
    CHECK(K230_FeedBytes((const uint8_t *)"4", 1U, 20U));

    /* a line that fails its checksum is not liveness */
    n = build_line(buf, "ICAN,TK,1,1,2,100,200,30,40");
    buf[n - 5U] ^= 0x01U;
    CHECK(!K230_FeedBytes(buf, n, 30U));
}

int main(void)
{
    test_heartbeat();
    test_two_tracks();
    test_split_across_feeds();
    test_bad_checksum_recovers();
    test_missing_checksum();
    test_legacy_path_still_works();
    test_truncated_line_times_out();
    test_too_many_targets();
    test_zero_tracks();
    test_crlf();
    test_runaway_line();
    test_python_wire_format();
    test_rx_event();

    if (g_fail == 0) {
        printf("K230 LINE TESTS PASSED\n");
        return 0;
    }
    printf("%d K230 LINE TEST(S) FAILED\n", g_fail);
    return 1;
}
