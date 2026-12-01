/**
 * @file    k230_app.c
 * @brief   K230 视觉链路（USART3）：新 ASCII 行协议 + 旧单字符协议并存。
 *
 * ============================================================================
 * 一、★★ 两套协议共存，靠首字节区分
 * ============================================================================
 *   旧（省赛）：'0'..'6' 横向分区、'a'..'g' 纵向分区、'7' = 无目标
 *              一个字符就是一个事件，没有校验、没有时间戳。
 *
 *   新（国赛）：以 'I' 开头的 ASCII 行，'\n' 结尾，带校验和：
 *       ICAN,HB*<hh>\n                                     心跳 / 无目标
 *       ICAN,TK,<n>[,<id>,<hits>,<u>,<v>,<area>,<conf>]*<hh>\n   最多 2 个目标
 *
 *   分派规则：**只有以 'I' 开头的序列进新行解析器，其余走旧单字符路径**。
 *   这样换不换 K230 脚本，F407 都能工作。
 *
 * ============================================================================
 * 二、★★ 为什么新协议强调"10 Hz 无条件心跳"
 * ============================================================================
 *   旧协议只在**数值变化时**才发。于是"目标静止不动"和"K230 挂了"
 *   两种情况在 F407 看来**完全一样**——都是没有数据。
 *
 *   沉默不携带任何信息，所以无法用它判断链路死活。
 *
 *   新协议要求每 100 ms 无条件发一行 ICAN,HB（哪怕没有目标）。
 *   有了心跳，"沉默"才第一次变得有意义：300 ms 没收到就是真失联。
 *
 * ============================================================================
 * 三、行协议的字段（全部是千分整数，两端都不用解析浮点）
 * ============================================================================
 *   u, v      归一化中心坐标（0..1000），u=500 就是画面正中
 *   area      框面积（千分比），越大 = 越近
 *   hits      这条轨迹累计命中的帧数（封顶 255），漏检不清零；
 *             所以它是"资历"而不是"连续命中"
 *   conf      置信度（0..1000）；K230 侧的 person_kp_postprocess 不输出
 *             置信度，实际恒发 0，表示"未上报"，不能当成 0 分使用
 *   id        稳定轨迹 ID：同一目标保持不变（回收池复用后才发给新目标）
 *
 *   ★ 用**连续归一化坐标**而不是 7 区索引，是因为：
 *     省赛的分区表 s_region_angle[] 是线性的，而 RATIO_LIST 是非线性的，
 *     导致画面中场偏差可达约 8°，还被量化到 10° —— 伺服没法建在这上面。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. 校验和 `<hh>` 是 `*` 之前所有字符的 XOR（两位十六进制）。
 * 2. **半截行超时**（ROBOT_K230_LINE_TIMEOUT_MS，100 ms）：
 *    115200 下一行远小于 10 ms 就该收完。超过 100 ms 还没见到 '\n'，
 *    说明这行被截断了，必须丢掉，否则解析器会把后面的数据全吞进这一行。
 * 3. 本文件不碰硬件，输入是 BSP_UART 的字节，输出是 K230_Track_t 数组，
 *    所以主机测试能完全覆盖（tests/test_k230_line.c）。
 */

#include "k230_app.h"
#include "bsp_uart.h"
#include "robot_config.h"

#include <stddef.h>

#define K230_LINE_MAX     96U   /* 一行最长多少字节（超出即判非法） */
#define K230_TRACK_FIELDS 6U    /* 每个目标 6 个字段：id,hits,u,v,area,conf */

static uint8_t  s_region = 0xFFU;    /* 旧协议：横向分区。0xFF = 还没收到过 */
static uint8_t  s_vertical = 0xFFU;  /* 旧协议：纵向分区 */
static uint32_t s_last_ms;           /* 旧协议最后一次收到字符的时刻 */
static uint32_t s_now_ms;

/* ---- 行解析状态 ---- */
static char     s_line[K230_LINE_MAX];
static uint8_t  s_line_len;
static bool     s_in_line;           /* 是否正在拼一行 */
static uint32_t s_last_byte_ms;      /* 本行最后一个字节的时刻（判半截行超时） */
static uint32_t s_last_line_ms;      /* 最后一整行的时刻 */
static bool     s_have_line;

/* ---- 解析结果 ---- */
static K230_Track_t s_tracks[K230_TRACK_MAX];
static uint8_t  s_track_count;
static bool     s_rx_event;          /* 本次轮询是否收到了新行（给 LinkGuard 用） */
static uint32_t s_lines_ok;          /* 好行计数（调试用） */
static uint32_t s_lines_bad;         /* 坏行计数：持续增长说明校验/波特率有问题 */
static bool     s_last_had_tracks;   /* 最后一条被接受的行是不是 TK 行 */

/* ------------------------------------------------------------ primitives -- */

static int8_t hex_digit(char c)
{
    if (c >= '0' && c <= '9') {
        return (int8_t)(c - '0');
    }
    if (c >= 'a' && c <= 'f') {
        return (int8_t)(c - 'a' + 10);
    }
    if (c >= 'A' && c <= 'F') {
        return (int8_t)(c - 'A' + 10);
    }
    return -1;
}

static uint8_t line_checksum(const char *s, uint8_t n)
{
    uint8_t cs = 0U;
    uint8_t i;

    for (i = 0U; i < n; ++i) {
        cs ^= (uint8_t)s[i];
    }
    return cs;
}

/* Reads a decimal integer and advances *pp past it. */
static bool parse_uint(const char **pp, uint16_t *out)
{
    const char *p = *pp;
    uint32_t v = 0U;
    bool any = false;

    while (*p >= '0' && *p <= '9') {
        v = v * 10U + (uint32_t)(*p - '0');
        if (v > 0xFFFFU) {
            return false;
        }
        ++p;
        any = true;
    }

    if (!any) {
        return false;
    }
    *pp = p;
    *out = (uint16_t)v;
    return true;
}

static uint8_t sat_u8(uint16_t v)
{
    return (v > 0xFFU) ? 0xFFU : (uint8_t)v;
}

static float permille(uint16_t v)
{
    return (float)v / 1000.0f;
}

/* --------------------------------------------------------------- tracks -- */

static bool parse_tracks(const char *p)
{
    K230_Track_t tmp[K230_TRACK_MAX];
    uint16_t n;
    uint8_t i;

    if (*p != ',') {
        return false;
    }
    ++p;
    if (!parse_uint(&p, &n) || n > K230_TRACK_MAX) {
        return false;
    }

    for (i = 0U; i < (uint8_t)n; ++i) {
        uint16_t f[K230_TRACK_FIELDS];
        uint8_t k;

        for (k = 0U; k < K230_TRACK_FIELDS; ++k) {
            if (*p != ',') {
                return false;
            }
            ++p;
            if (!parse_uint(&p, &f[k])) {
                return false;
            }
        }

        tmp[i].id   = sat_u8(f[0]);
        tmp[i].hits = sat_u8(f[1]);
        tmp[i].u    = permille(f[2]);
        tmp[i].v    = permille(f[3]);
        tmp[i].area = permille(f[4]);
        tmp[i].conf = permille(f[5]);
    }

    /* Commit only once the whole line parsed, so a truncated frame cannot
     * leave half of one target's fields next to the previous target. */
    for (i = 0U; i < (uint8_t)n; ++i) {
        s_tracks[i] = tmp[i];
    }
    s_track_count = (uint8_t)n;
    return true;
}

/* ---------------------------------------------------------- line dispatch -- */

static void process_line(char *line, uint8_t len)
{
    char *star = NULL;
    uint8_t i;

    if (len < 7U || line[0] != 'I' || line[1] != 'C' || line[2] != 'A' ||
        line[3] != 'N' || line[4] != ',') {
        s_lines_bad++;
        return;
    }

    for (i = 5U; i < len; ++i) {
        if (line[i] == '*') {
            star = &line[i];
            break;
        }
    }
    if (star == NULL || (uint8_t)(star - line) + 2U >= len) {
        s_lines_bad++;
        return;
    }

    {
        uint8_t want = line_checksum(line, (uint8_t)(star - line));
        int8_t hi = hex_digit(star[1]);
        int8_t lo = hex_digit(star[2]);

        if (hi < 0 || lo < 0 || want != (uint8_t)((hi << 4) | lo)) {
            s_lines_bad++;
            return;
        }
    }

    *star = '\0';
    s_last_line_ms = s_now_ms;
    s_have_line = true;
    s_rx_event = true;

    if (line[5] == 'H' && line[6] == 'B' && line[7] == '\0') {
        s_last_had_tracks = false;   /* heartbeat: liveness only, tracks stale */
        s_lines_ok++;
        return;
    }

    if (line[5] == 'T' && line[6] == 'K') {
        if (!parse_tracks(&line[7])) {
            s_lines_bad++;
            return;
        }
        s_last_had_tracks = true;
        s_lines_ok++;
        return;
    }

    s_last_had_tracks = false;
    s_lines_ok++;   /* unknown but well-formed type: ignore it quietly */
}

/* ------------------------------------------------------------- legacy path -- */

static void handle_legacy_char(uint8_t ch, uint32_t now_ms)
{
    if (ch >= (uint8_t)'0' && ch <= (uint8_t)'6') {
        s_region = (uint8_t)(ch - (uint8_t)'0');
    } else if (ch >= (uint8_t)'a' && ch <= (uint8_t)'g') {
        s_vertical = (uint8_t)(ch - (uint8_t)'a');
    } else if (ch == (uint8_t)'7') {
        s_region = 0xFFU;
        s_vertical = 0xFFU;
    } else {
        return;   /* debug text and anything else */
    }

    s_last_ms = now_ms;
    s_rx_event = true;
}

static void expire_partial_line(uint32_t now_ms)
{
    if (s_in_line && (uint32_t)(now_ms - s_last_byte_ms) >
                         ROBOT_K230_LINE_TIMEOUT_MS) {
        s_in_line = false;
        s_line_len = 0U;
        s_lines_bad++;
    }
}

static void feed_byte(uint8_t ch, uint32_t now_ms)
{
    if (ch == (uint8_t)'\r') {
        return;
    }

    if (ch == (uint8_t)'\n') {
        if (s_in_line) {
            s_in_line = false;
            process_line(s_line, s_line_len);
            s_line_len = 0U;
        }
        return;
    }

    if (!s_in_line) {
        if (ch == (uint8_t)'I') {
            s_in_line = true;
            s_line_len = 0U;
            s_line[s_line_len++] = (char)ch;
            s_last_byte_ms = now_ms;
            return;
        }
        handle_legacy_char(ch, now_ms);
        return;
    }

    if (s_line_len >= (K230_LINE_MAX - 1U)) {
        /* Runaway line: drop it rather than overflow the buffer. */
        s_in_line = false;
        s_line_len = 0U;
        s_lines_bad++;
        return;
    }

    s_line[s_line_len++] = (char)ch;
    s_last_byte_ms = now_ms;
}

/* ------------------------------------------------------------- public API -- */

void K230_Init(void)
{
    s_region = 0xFFU;
    s_vertical = 0xFFU;
    s_last_ms = 0U;
    s_now_ms = 0U;

    s_line_len = 0U;
    s_in_line = false;
    s_last_byte_ms = 0U;
    s_last_line_ms = 0U;
    s_have_line = false;

    s_track_count = 0U;
    s_rx_event = false;
    s_lines_ok = 0U;
    s_lines_bad = 0U;
    s_last_had_tracks = false;
}

bool K230_FeedBytes(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    uint16_t i;

    s_now_ms = now_ms;
    s_rx_event = false;
    expire_partial_line(now_ms);

    for (i = 0U; i < len; ++i) {
        feed_byte(data[i], now_ms);
    }
    return s_rx_event;
}

bool K230_Poll(uint32_t now_ms)
{
    uint8_t batch[32];
    uint16_t n = 0U;
    uint8_t ch;

    while (n < (uint16_t)sizeof(batch) &&
           BSP_UART_ReadByte(BSP_UART_K230, &ch)) {
        batch[n++] = ch;
    }

    return K230_FeedBytes(batch, n, now_ms);
}

bool K230_GetTracks(K230_Track_t *out, uint8_t *count, uint32_t *age_ms)
{
    uint8_t i;

    if (!s_have_line || s_track_count == 0U) {
        if (count != NULL) {
            *count = 0U;
        }
        return false;
    }

    if (out != NULL) {
        for (i = 0U; i < s_track_count; ++i) {
            out[i] = s_tracks[i];
        }
    }
    if (count != NULL) {
        *count = s_track_count;
    }
    if (age_ms != NULL) {
        *age_ms = (uint32_t)(s_now_ms - s_last_line_ms);
    }
    return true;
}

bool K230_LinkAlive(uint32_t now_ms)
{
    if (!s_have_line) {
        return false;
    }
    return (uint32_t)(now_ms - s_last_line_ms) < ROBOT_K230_LINK_LOSS_MS;
}

bool K230_GetRegion(uint8_t *region, uint32_t *age_ms)
{
    if (s_region > 6U) {
        return false;
    }
    if (region != NULL) {
        *region = s_region;
    }
    if (age_ms != NULL) {
        *age_ms = (uint32_t)(s_now_ms - s_last_ms);
    }
    return true;
}

uint8_t K230_GetVertical(void)
{
    return s_vertical;
}

bool K230_LastLineHadTracks(void)
{
    return s_last_had_tracks;
}

uint32_t K230_GetLinesOk(void)
{
    return s_lines_ok;
}

uint32_t K230_GetLinesBad(void)
{
    return s_lines_bad;
}

/* ------------------------------------------------------------- downstream -- */

static char hex_char(uint8_t v)
{
    int d = (int)(v & 0x0FU);

    return (char)((d < 10) ? ('0' + d) : ('A' + (d - 10)));
}

void K230_SendLine(const char *body)
{
    char out[40];
    uint8_t n = 0U;
    uint8_t cs;

    if (body == NULL) {
        return;
    }

    while (body[n] != '\0') {
        /* 30 字符是这条下行协议的上限。超长多半是调用方写错了；截断照发
         * 会送出一条看似合法、内容却缺尾的帧，直接拒绝更容易被发现。 */
        if (n >= 30U) {
            return;
        }
        out[n] = body[n];
        ++n;
    }
    if (n == 0U) {
        return;
    }

    cs = line_checksum(body, n);
    out[n++] = '*';
    out[n++] = hex_char((uint8_t)(cs >> 4));
    out[n++] = hex_char(cs);
    out[n++] = '\n';

    BSP_UART_Send(BSP_UART_K230, (const uint8_t *)out, n);
}

void K230_SendMode(bool dual)
{
    K230_SendLine(dual ? "ICAN,MD,1" : "ICAN,MD,0");
}

void K230_SendSwitch(void)
{
    K230_SendLine("ICAN,SW");
}
