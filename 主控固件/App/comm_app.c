/**
 * @file    comm_app.c
 * @brief   comm_app.h 的实现：一个解析器 + 一个去重表 + 两种发送。
 *
 * ============================================================================
 * 一、数据结构很简单
 * ============================================================================
 *   s_parser  协议解析器（逐字节喂，攒够一帧就吐出来）
 *   s_dedup   去重表（记住最近接受过的帧，用于识别重发）
 *
 * ============================================================================
 * 二、★ Comm_Poll 的返回值怎么读
 * ============================================================================
 *   false                  → 没有新帧
 *   true + *duplicate=false → 正常帧，执行 + 回 ACK
 *   true + *duplicate=true  → 重复帧，**只回 ACK，不再执行**
 *
 * 这个区分是防"多发一颗球"的关键，细节见头文件。
 *
 * ============================================================================
 * 三、★ 文本摇杆行（手机 App）
 * ============================================================================
 * 手机 App 只说纯文本，实测摇杆行有两种写法（2026-11-23 手机截图确认）：
 *   长格式 `[joystick,LX,LY,RX,RY]`；勾选"数据包使用短格式"时是 `[j,LX,LY,RX,RY]`。
 * 每轴 ∈ [-100,100]。网关是纯字节透传，所以这一行直接落到本函数里。这里把它
 * 解析成一个合成的 CHASSIS_VEL 帧（src=APP、seq=0、len=4），走和二进制帧完全相同的
 * 派发路径，不另开执行路径。
 *
 * 映射：左杆 LY = 前进/后退，右杆 RX = 转向（正 = 右转）。
 * 合成：left = LY + RX 的差速，right = LY − RX；满量程见 robot_config。
 *
 * 规矩：
 *   - 只有协议解析器空闲（HUNT）时才收集文本；二进制帧体绝不会被当文本。
 *   - 0xAA（帧头）和 0x58（STOP 令牌）优先：半截文本行直接放弃。
 *   - 行以 '[' 开始；完整可解析的摇杆行在 ']' 处成帧，'\n'/'\r' 也是行尾
 *     （App 实测不一定追加换行）。最长 31 字节；超长整行丢弃。
 *   - 不认识的行限频打印 `[APP] line=...`，用来第一次确认 App 的真实格式。
 *   - 合成帧不过去重表：CHASSIS_VEL 是流式命令，每帧都要刷新死区。
 *
 * ============================================================================
 * 四、★ 文本按钮 `[V,TOKEN]`（手机 App 调用语音功能）
 * ============================================================================
 * 江协 App 只能配文本按钮，所以语音的 22 条控制词各配一个 token
 * （彩蛋词不做）。这一行和摇杆行走同一条收集器，只是换成合成
 * SET_SPIN / FIRE / CHASSIS_JOG 等**既有命令**，不新增协议字节。
 *
 * 规矩：
 *   - 合成帧 src=APP、seq=0，不进去重表（文本没有 SEQ，重传无法识别）；
 *     防双击靠**每个 token 各自的冷却**：FIRE 1000 ms，其余 250 ms。
 *   - 冷却内的重复行被吞掉，**不算未知行**，不打印 `[APP] line=`。
 *   - `[V,TOP]` 和 `[V,TOP` + 换行两种行尾都认；token 只收大写字母。
 */

#include "comm_app.h"
#include "bsp_uart.h"
#include "robot_config.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define TEXT_LINE_MAX   32U    /* 含 '['，不含行尾 */
#define TEXT_LOG_MS     1000U

static CommParser_t s_parser;   /* 协议解析器状态 */
static CommDedup_t  s_dedup;    /* 去重表 */

static char     s_line[TEXT_LINE_MAX];
static uint8_t  s_line_len;     /* 0 = 不在文本行中 */
static bool     s_line_overflow;
static uint32_t s_text_log_ms;
static bool     s_text_log_used;

static uint32_t s_rx_bytes;     /* USART1 累计收到的字节数（调试） */
static uint32_t s_text_frames;  /* 文本摇杆行成功合成的帧数（调试） */

/* 文本按钮 [V,TOKEN] 的每-token 冷却（与摇杆同一条收集器）。 */
#if ROBOT_APP_FEED_TEST_TOKEN
#define VCMD_EXTRA   1U
#else
#define VCMD_EXTRA   0U
#endif
#define VCMD_COUNT  (22U + VCMD_EXTRA)
static uint32_t s_vcmd_ms[VCMD_COUNT];
static bool     s_vcmd_used[VCMD_COUNT];

/** @brief 初始化：解析器、去重表和文本行收集器都清零。 */
void Comm_Init(void)
{
    uint8_t i;

    Comm_ParserInit(&s_parser);
    Comm_DedupInit(&s_dedup);

    s_line_len = 0U;
    s_line_overflow = false;
    s_text_log_used = false;
    s_text_log_ms = 0U;
    s_rx_bytes = 0U;
    s_text_frames = 0U;

    for (i = 0U; i < VCMD_COUNT; ++i) {
        s_vcmd_used[i] = false;
        s_vcmd_ms[i] = 0U;
    }
}

static int16_t clamp_vel(int32_t v)
{
    if (v > ROBOT_CHASSIS_VEL_MAX_MMPS) return (int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS;
    if (v < -ROBOT_CHASSIS_VEL_MAX_MMPS) return (int16_t)-ROBOT_CHASSIS_VEL_MAX_MMPS;
    return (int16_t)v;
}

/** @brief 从 line[*pos] 读一个十进制整数（允许前导空格和 +/-）；不改越界。 */
static bool parse_int(const char *line, uint8_t len, uint8_t *pos, int *out)
{
    uint8_t p = *pos;
    bool neg = false;
    uint16_t v = 0U;
    uint8_t digits = 0U;

    while (p < len && line[p] == ' ') {
        ++p;
    }
    if (p < len && (line[p] == '-' || line[p] == '+')) {
        neg = (line[p] == '-');
        ++p;
    }
    while (p < len && line[p] >= '0' && line[p] <= '9') {
        v = (uint16_t)(v * 10U + (uint16_t)(line[p] - '0'));
        if (v > 100U) {
            return false;   /* 摇杆只有 -100..100，101 以上一定是坏行 */
        }
        ++digits;
        ++p;
    }
    if (digits == 0U) {
        return false;
    }

    *out = neg ? -(int)v : (int)v;
    *pos = p;
    return true;
}

/** @brief line[0..len) 是否以 prefix 开头。 */
static bool line_has_prefix(const char *line, uint8_t len, const char *prefix)
{
    uint8_t n = (uint8_t)strlen(prefix);
    uint8_t i;

    if (len < n) {
        return false;
    }
    for (i = 0U; i < n; ++i) {
        if (line[i] != prefix[i]) {
            return false;
        }
    }
    return true;
}

/**
 * @brief  把一行 `[joystick,LX,LY,RX,RY]` / `[j,LX,LY,RX,RY]` 解析成合成的
 *         CHASSIS_VEL 帧。
 * @return true = 是合法摇杆行，out 已填好
 *
 * 映射：LY > 0 前进；RX > 0 右转（左轮加、右轮减）。
 * 符号常量 ROBOT_CHASSIS_APP_TURN_SIGN 留作台架方向修正。
 */
static bool parse_joystick_line(const char *line, uint8_t len, CommFrame_t *out)
{
    static const char prefix_long[] = "[joystick,";
    static const char prefix_short[] = "[j,";
    int vals[4];
    int32_t fwd;
    int32_t turn;
    int16_t left;
    int16_t right;
    uint8_t p;
    uint8_t i;

    if (line_has_prefix(line, len, prefix_long)) {
        p = (uint8_t)(sizeof(prefix_long) - 1U);
    } else if (line_has_prefix(line, len, prefix_short)) {
        p = (uint8_t)(sizeof(prefix_short) - 1U);
    } else {
        return false;
    }
    for (i = 0U; i < 4U; ++i) {
        if (!parse_int(line, len, &p, &vals[i])) {
            return false;
        }
        if (i < 3U) {
            while (p < len && line[p] == ' ') {
                ++p;
            }
            if (p >= len || line[p] != ',') {
                return false;
            }
            ++p;
        }
    }

    while (p < len && line[p] == ' ') {
        ++p;
    }
    if (p < len && line[p] == ']') {
        ++p;
    }
    while (p < len && line[p] == ' ') {
        ++p;
    }
    if (p != len) {
        return false;   /* 尾部有多余内容 */
    }

    for (i = 0U; i < 4U; ++i) {
        if (vals[i] < -100 || vals[i] > 100) {
            return false;
        }
    }

    fwd = (int32_t)vals[1] * ROBOT_CHASSIS_APP_FWD_FULL_MMPS / 100;
    turn = (int32_t)vals[2] * ROBOT_CHASSIS_APP_TURN_FULL_MMPS / 100 *
           ROBOT_CHASSIS_APP_TURN_SIGN;
    left = clamp_vel(fwd + turn);
    right = clamp_vel(fwd - turn);

    memset(out, 0, sizeof(*out));
    out->src = COMM_SRC_APP;
    out->seq = 0U;
    out->cmd = COMM_CMD_CHASSIS_VEL;
    out->len = 4U;
    out->payload[0] = (uint8_t)((uint16_t)left & 0xFFU);
    out->payload[1] = (uint8_t)((uint16_t)left >> 8);
    out->payload[2] = (uint8_t)((uint16_t)right & 0xFFU);
    out->payload[3] = (uint8_t)((uint16_t)right >> 8);
    out->arg = out->payload[0];   /* 与 v2 帧约定一致 */
    return true;
}

/** 一条文本按钮的定义；v2 命令用 p0/p1/p2 组负载，v1 只用 arg。 */
typedef struct {
    const char *name;
    uint8_t     cmd;
    uint8_t     arg;          /* v1 参数 */
    uint8_t     len;          /* 0 = v1；2/4/5 = v2 负载长度 */
    int16_t     p0;
    int16_t     p1;
    uint8_t     p2;
    uint32_t    cooldown_ms;
} vcmd_def_t;

#define VCMD_COOL  ROBOT_APP_CMD_COOLDOWN_MS
#define VCMD_FCOOL ROBOT_APP_CMD_FIRE_COOLDOWN_MS

/* 顺序即冷却表的索引，改表时同步 VCMD_COUNT。 */
static const vcmd_def_t s_vcmd_table[VCMD_COUNT] = {
    /* 旋球档位 */
    { "TOP",     COMM_CMD_SET_SPIN,          1U, 0U, 0, 0, 0U, VCMD_COOL },
    { "BACK",    COMM_CMD_SET_SPIN,          2U, 0U, 0, 0, 0U, VCMD_COOL },
    { "LEFT",    COMM_CMD_SET_SPIN,          3U, 0U, 0, 0, 0U, VCMD_COOL },
    { "RIGHT",   COMM_CMD_SET_SPIN,          4U, 0U, 0, 0, 0U, VCMD_COOL },
    /* 参数复位 / 发射 / 停止 */
    { "DEF",     COMM_CMD_RESET_DEFAULTS,    0U, 0U, 0, 0, 0U, VCMD_COOL },
    { "FIRE",    COMM_CMD_FIRE,              0U, 0U, 0, 0, 0U, VCMD_FCOOL },
    { "STOP",    COMM_CMD_STOP,              0U, 0U, 0, 0, 0U, VCMD_COOL },
    /* 送球档位 ±10% */
    { "FAST",    COMM_CMD_FEED_LEVEL_NUDGE,  0U, 2U,
      (int16_t)ROBOT_FEED_RATE_LEVEL_STEP_PCT, 0, 0U, VCMD_COOL },
    { "SLOW",    COMM_CMD_FEED_LEVEL_NUDGE,  0U, 2U,
      -(int16_t)ROBOT_FEED_RATE_LEVEL_STEP_PCT, 0, 0U, VCMD_COOL },
    /* 发射占空比偏移 ±50‰ */
    { "PRESSUP", COMM_CMD_LAUNCH_DUTY_NUDGE, 0U, 2U,
      (int16_t)ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE, 0, 0U, VCMD_COOL },
    { "PRESDN",  COMM_CMD_LAUNCH_DUTY_NUDGE, 0U, 2U,
      -(int16_t)ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE, 0, 0U, VCMD_COOL },
    /* 底盘点动：CHASSIS_JOG(int16 L, int16 R, u8 时长×100 ms) */
    { "FWD",     COMM_CMD_CHASSIS_JOG,       0U, 5U,
      ROBOT_APP_CMD_JOG_FWD_MMPS, ROBOT_APP_CMD_JOG_FWD_MMPS,
      ROBOT_APP_CMD_LONG_100MS, VCMD_COOL },
    { "BCK",     COMM_CMD_CHASSIS_JOG,       0U, 5U,
      -ROBOT_APP_CMD_JOG_FWD_MMPS, -ROBOT_APP_CMD_JOG_FWD_MMPS,
      ROBOT_APP_CMD_LONG_100MS, VCMD_COOL },
    { "TL",      COMM_CMD_CHASSIS_JOG,       0U, 5U,
      -ROBOT_APP_CMD_JOG_TURN_MMPS, ROBOT_APP_CMD_JOG_TURN_MMPS,
      ROBOT_APP_CMD_TURN_100MS, VCMD_COOL },
    { "TR",      COMM_CMD_CHASSIS_JOG,       0U, 5U,
      ROBOT_APP_CMD_JOG_TURN_MMPS, -ROBOT_APP_CMD_JOG_TURN_MMPS,
      ROBOT_APP_CMD_TURN_100MS, VCMD_COOL },
    { "NL",      COMM_CMD_CHASSIS_JOG,       0U, 5U,
      -ROBOT_APP_CMD_JOG_TURN_MMPS, ROBOT_APP_CMD_JOG_TURN_MMPS,
      ROBOT_APP_CMD_SHORT_100MS, VCMD_COOL },
    { "NR",      COMM_CMD_CHASSIS_JOG,       0U, 5U,
      ROBOT_APP_CMD_JOG_TURN_MMPS, -ROBOT_APP_CMD_JOG_TURN_MMPS,
      ROBOT_APP_CMD_SHORT_100MS, VCMD_COOL },
    /* 云台俯仰：GIMBAL_JOG(int16 yaw, int16 pitch, 0.01°) */
    { "PU",      COMM_CMD_GIMBAL_JOG,        0U, 4U,
      0, (int16_t)ROBOT_AIM_MANUAL_PITCH_MAX_CDEG, 0U, VCMD_COOL },
    { "PD",      COMM_CMD_GIMBAL_JOG,        0U, 4U,
      0, -(int16_t)ROBOT_AIM_MANUAL_PITCH_MAX_CDEG, 0U, VCMD_COOL },
    /* 模式切换 */
    { "DUAL",    COMM_CMD_DUAL_MODE,         1U, 0U, 0, 0, 0U, VCMD_COOL },
    { "SINGLE",  COMM_CMD_DUAL_MODE,         0U, 0U, 0, 0, 0U, VCMD_COOL },
    { "SWITCH",  COMM_CMD_SWITCH_TARGET,     0U, 0U, 0, 0, 0U, VCMD_COOL },
#if ROBOT_APP_FEED_TEST_TOKEN
    /* 台架专用：直接启动送球两路，不做瞄准联锁；停止用 [V,STOP]。 */
    { "FEED",    COMM_CMD_FEED_RUN,          1U, 0U, 0, 0, 0U, VCMD_COOL }
#endif
};

typedef enum {
    VCMD_NOT_MINE = 0,   /* 不是 [V,...]，交给摇杆/未知行逻辑 */
    VCMD_FRAME,          /* 合法且未在冷却中，out 已填好 */
    VCMD_SKIP            /* 合法但冷却中：已吞掉，不要再打印未知行 */
} vcmd_result_t;

/** @brief 文本按钮：限频打印命中的 token；冷却命中换个标记，不混进未知行。 */
static void log_vcmd(const char *name, bool cooled, uint32_t now_ms)
{
#if ROBOT_DEBUG_ENABLE
    char buf[40];
    int n;

    if (s_text_log_used && (uint32_t)(now_ms - s_text_log_ms) < TEXT_LOG_MS) {
        return;
    }
    s_text_log_used = true;
    s_text_log_ms = now_ms;

    n = snprintf(buf, sizeof(buf), "[APP] vcmd %s%s\r\n",
                 cooled ? "cool " : "", name);
    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) {
            n = (int)sizeof(buf) - 1;
        }
        BSP_UART_Send(BSP_UART_DEBUG, (const uint8_t *)buf, (uint16_t)n);
    }
#else
    (void)name;
    (void)cooled;
    (void)now_ms;
#endif
}

static void vcmd_to_frame(const vcmd_def_t *def, CommFrame_t *out)
{
    memset(out, 0, sizeof(*out));
    out->src = COMM_SRC_APP;
    out->seq = 0U;             /* 文本没有序号；靠每-token 冷却防双击 */
    out->cmd = def->cmd;
    out->arg = def->arg;
    out->len = def->len;

    if (def->len >= 2U) {
        out->payload[0] = (uint8_t)((uint16_t)def->p0 & 0xFFU);
        out->payload[1] = (uint8_t)((uint16_t)def->p0 >> 8);
        out->arg = out->payload[0];   /* 与 v2 帧约定一致 */
    }
    if (def->len >= 4U) {
        out->payload[2] = (uint8_t)((uint16_t)def->p1 & 0xFFU);
        out->payload[3] = (uint8_t)((uint16_t)def->p1 >> 8);
    }
    if (def->len >= 5U) {
        out->payload[4] = def->p2;
    }
}

/**
 * @brief  解析一行 `[V,TOKEN]`（也接受不带 ']' 的 `[V,TOKEN` + 换行）。
 *
 * 冷却按 token 独立计时：FIRE 1 s，其余 250 ms，防止 App 按钮连点。
 * 命中的行不再进 `[APP] line=` 未知行日志。
 */
static vcmd_result_t parse_vcmd_line(const char *line, uint8_t len,
                                     CommFrame_t *out, uint32_t now_ms)
{
    static const char prefix[] = "[V,";
    uint8_t p;
    uint8_t start;
    uint8_t name_len;
    uint8_t i;

    if (!line_has_prefix(line, len, prefix)) {
        return VCMD_NOT_MINE;
    }
    p = (uint8_t)(sizeof(prefix) - 1U);
    start = p;
    while (p < len && line[p] >= 'A' && line[p] <= 'Z') {
        ++p;
    }
    name_len = (uint8_t)(p - start);
    if (name_len == 0U) {
        return VCMD_NOT_MINE;
    }
    if (p < len && line[p] == ']') {
        ++p;
    }
    while (p < len && line[p] == ' ') {
        ++p;
    }
    if (p != len) {
        return VCMD_NOT_MINE;   /* 尾部有多余内容 */
    }

    for (i = 0U; i < VCMD_COUNT; ++i) {
        const vcmd_def_t *def = &s_vcmd_table[i];

        if ((uint8_t)strlen(def->name) != name_len ||
            strncmp(line + start, def->name, name_len) != 0) {
            continue;
        }
        if (s_vcmd_used[i] &&
            (uint32_t)(now_ms - s_vcmd_ms[i]) < def->cooldown_ms) {
            log_vcmd(def->name, true, now_ms);
            return VCMD_SKIP;
        }
        vcmd_to_frame(def, out);
        s_vcmd_used[i] = true;
        s_vcmd_ms[i] = now_ms;
        log_vcmd(def->name, false, now_ms);
        return VCMD_FRAME;
    }
    return VCMD_NOT_MINE;   /* 合法外壳但不认识的 token，按未知行处理 */
}

/**
 * @brief  成功解析的摇杆行：限频打印原始行和换算后的左右速度。
 *
 * 只为第一次对接 App 时确认"App 到底发了什么数值"。确认完可以删。
 */
static void log_text_frame(const char *line, uint8_t len,
                           const CommFrame_t *f, uint32_t now_ms)
{
#if ROBOT_DEBUG_ENABLE
    char printable[TEXT_LINE_MAX];
    char buf[TEXT_LINE_MAX + 40U];
    int16_t left = (int16_t)((uint16_t)f->payload[0] |
                             ((uint16_t)f->payload[1] << 8));
    int16_t right = (int16_t)((uint16_t)f->payload[2] |
                              ((uint16_t)f->payload[3] << 8));
    uint8_t i;
    int n;

    if (s_text_log_used && (uint32_t)(now_ms - s_text_log_ms) < TEXT_LOG_MS) {
        return;
    }
    s_text_log_used = true;
    s_text_log_ms = now_ms;

    for (i = 0U; i < len; ++i) {
        char c = line[i];
        printable[i] = (c >= 0x20 && c < 0x7F) ? c : '.';
    }
    printable[len] = '\0';
    n = snprintf(buf, sizeof(buf), "[APP] ok=%s L=%d R=%d\r\n",
                 printable, (int)left, (int)right);
    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) {
            n = (int)sizeof(buf) - 1;
        }
        BSP_UART_Send(BSP_UART_DEBUG, (const uint8_t *)buf, (uint16_t)n);
    }
#else
    (void)line;
    (void)len;
    (void)f;
    (void)now_ms;
#endif
}

/** @brief 不认识的行：限频 1 s 打印一次，用来确认 App 的真实文本格式。 */
static void log_dropped_line(const char *line, uint8_t len, bool overflow,
                             uint32_t now_ms)
{
#if ROBOT_DEBUG_ENABLE
    char printable[TEXT_LINE_MAX];
    char buf[TEXT_LINE_MAX + 24U];
    uint8_t i;
    int n;

    if (s_text_log_used && (uint32_t)(now_ms - s_text_log_ms) < TEXT_LOG_MS) {
        return;
    }
    s_text_log_used = true;
    s_text_log_ms = now_ms;

    if (overflow) {
        n = snprintf(buf, sizeof(buf), "[APP] line too long\r\n");
    } else {
        for (i = 0U; i < len; ++i) {
            char c = line[i];
            printable[i] = (c >= 0x20 && c < 0x7F) ? c : '.';
        }
        printable[len] = '\0';
        n = snprintf(buf, sizeof(buf), "[APP] line=%s\r\n", printable);
    }
    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) {
            n = (int)sizeof(buf) - 1;
        }
        BSP_UART_Send(BSP_UART_DEBUG, (const uint8_t *)buf, (uint16_t)n);
    }
#else
    (void)line;
    (void)len;
    (void)overflow;
    (void)now_ms;
#endif
}

/**
 * @brief  从网关链路取下一帧。
 *
 * 实现是"一直读字节直到拼出一帧"：
 *   每读一个字节喂给解析器，凑满一帧就返回。
 *   一帧都拼不出来就把这一轮收到的字节全部消化掉，返回 false。
 *
 * ★ 一次调用最多返回**一帧**。主循环里应当用 while 反复调，
 *   把缓冲里积压的帧都取完，否则会把延迟一路累积下去。
 */
bool Comm_Poll(CommFrame_t *out, uint32_t now_ms, bool *duplicate)
{
    uint8_t byte;

    while (BSP_UART_ReadByte(BSP_UART_ESP32, &byte)) {
        CommFrame_t frame;
        vcmd_result_t vcmd;

        s_rx_bytes++;

        /* ★ 文本行只在二进制解析器空闲时收集：帧体里的字节永远走二进制。 */
        if (s_parser.state == COMM_PARSE_HUNT) {
            if (byte == COMM_HEADER_0 || byte == COMM_STOP_TOKEN) {
                /* 帧头 / 帧外 STOP 优先，半截文本行作废。 */
                s_line_len = 0U;
                s_line_overflow = false;
            } else if (byte == '[') {
                /* 新行开始；如果上一行还没等到换行，直接作废重来。
                 * 这样 App 即使不发 \r\n，下一帧也能把上一帧顶掉。 */
                s_line[0] = '[';
                s_line_len = 1U;
                s_line_overflow = false;
                continue;
            } else if (s_line_len == 0U) {
                continue;   /* HUNT 下的其他散字节本来就会被忽略 */
            } else if (byte == '\n' || byte == '\r') {
                uint8_t n = s_line_len;
                bool overflow = s_line_overflow;

                s_line_len = 0U;
                s_line_overflow = false;
                if (!overflow) {
                    if (parse_joystick_line(s_line, n, &frame)) {
                        s_text_frames++;
                        log_text_frame(s_line, n, &frame, now_ms);
                        if (out != NULL) {
                            *out = frame;
                        }
                        if (duplicate != NULL) {
                            *duplicate = false;   /* 流式帧不去重 */
                        }
                        return true;
                    }
                    vcmd = parse_vcmd_line(s_line, n, &frame, now_ms);
                    if (vcmd == VCMD_FRAME) {
                        if (out != NULL) {
                            *out = frame;
                        }
                        if (duplicate != NULL) {
                            *duplicate = false;   /* 文本没有 SEQ，不进去重表 */
                        }
                        return true;
                    }
                    if (vcmd == VCMD_SKIP) {
                        continue;   /* 冷却中的按钮：已吞掉，不算未知行 */
                    }
                }
                log_dropped_line(s_line, n, overflow, now_ms);
                continue;
            } else if (!s_line_overflow && s_line_len < TEXT_LINE_MAX - 1U) {
                s_line[s_line_len++] = (char)byte;

                /* ★ App 不保证追加换行（实测 2026-11-23：连 "TEST" 都是裸 4 字节）。
                 *   一条完整、可解析的摇杆行在 ']' 处就地成帧，不必等 \r\n。
                 *   ']' 之后的散字节在 HUNT 状态本来就会被忽略；下一行的 '['
                 *   也会重新开始收集，所以不产生粘行。 */
                if (byte == ']') {
                    uint8_t n = s_line_len;

                    if (parse_joystick_line(s_line, n, &frame)) {
                        s_text_frames++;
                        log_text_frame(s_line, n, &frame, now_ms);
                        s_line_len = 0U;
                        s_line_overflow = false;
                        if (out != NULL) {
                            *out = frame;
                        }
                        if (duplicate != NULL) {
                            *duplicate = false;   /* 流式帧不去重 */
                        }
                        return true;
                    }
                    vcmd = parse_vcmd_line(s_line, n, &frame, now_ms);
                    if (vcmd != VCMD_NOT_MINE) {
                        s_line_len = 0U;
                        s_line_overflow = false;
                        if (vcmd == VCMD_FRAME) {
                            if (out != NULL) {
                                *out = frame;
                            }
                            if (duplicate != NULL) {
                                *duplicate = false;
                            }
                            return true;
                        }
                        continue;   /* 冷却中的按钮 */
                    }
                }
                continue;
            } else {
                s_line_overflow = true;   /* 丢弃到行尾 */
                continue;
            }
        }

        if (Comm_ParserFeedByte(&s_parser, byte, &frame)) {
            /* Comm_DedupCheck 返回 true 表示"是新帧"，
             * 取反后 dup = true 表示"是重复帧" */
            bool dup = !Comm_DedupCheck(&s_dedup, &frame, now_ms);

            if (out != NULL) {
                *out = frame;
            }
            if (duplicate != NULL) {
                *duplicate = dup;
            }
            return true;
        }
    }
    return false;
}

/**
 * @brief  回一帧 ACK。
 *
 * ★ ACK 永远是 v1 七字节格式，状态码塞在 ARG 字段里。
 *   这样老手机 App（只认识 v1）也能看懂"成功/失败"。
 *
 * ★ 这是阻塞发送（HAL_UART_Transmit），7 字节约 0.6 ms，
 *   放在 10 ms 档里发是安全的；不要在一次循环里连发很多帧。
 */
void Comm_SendAck(uint8_t src, uint8_t seq, uint8_t status)
{
    uint8_t frame[COMM_FRAME_SIZE];

    Comm_BuildFrame(src, seq, COMM_CMD_ACK, status, frame);
    BSP_UART_Send(BSP_UART_ESP32, frame, COMM_FRAME_SIZE);
}

/**
 * @brief  发一帧 v2 负载帧（遥测、查询响应等）。
 *
 * @param  len 负载长度；超过 COMM_PAYLOAD_MAX 时 Comm_BuildFrameV2 会把
 *             长度钳到上限再构帧（保护 out 不被写爆），所以发出去的永远是
 *             一个完整、校验合法的帧，不会出现半帧。
 */
void Comm_SendPayload(uint8_t src, uint8_t seq, uint8_t cmd,
                      const uint8_t *payload, uint8_t len)
{
    uint8_t frame[COMM_FRAME_V2_MAX];
    uint8_t n = Comm_BuildFrameV2(src, seq, cmd, payload, len, frame);

    BSP_UART_Send(BSP_UART_ESP32, frame, n);
}

uint32_t Comm_RxBytes(void)
{
    return s_rx_bytes;
}

uint32_t Comm_TextFrames(void)
{
    return s_text_frames;
}
