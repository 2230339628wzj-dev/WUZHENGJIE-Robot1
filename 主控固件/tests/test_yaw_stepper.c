/**
 * Host test for the ZDT X42S yaw stepper driver.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_yaw_stepper.c ../App/yaw_stepper.c \
 *       -I../App -lm -o test_yaw_stepper
 *
 * Frame expectations come straight out of the ZDT X42S manual (ch. 5), which
 * prints worked examples; those are used verbatim below.
 */

#include "robot_config.h"
#include "yaw_stepper.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

/* ---------------- 发送捕获 ---------------- */

static uint8_t  g_tx[64][16];
static uint8_t  g_tx_len[64];
static int      g_tx_n;

static void capture(const uint8_t *data, uint16_t len)
{
    if (g_tx_n < 64 && len <= 16U) {
        memcpy(g_tx[g_tx_n], data, len);
        g_tx_len[g_tx_n] = (uint8_t)len;
        g_tx_n++;
    }
}

static void tx_reset(void)
{
    g_tx_n = 0;
}

static bool tx_is(int i, const uint8_t *want, uint8_t len)
{
    if (i >= g_tx_n || g_tx_len[i] != len) {
        return false;
    }
    return memcmp(g_tx[i], want, len) == 0;
}

/* ---------------- 组帧：手册里的例子 ---------------- */

static void test_position_frame_matches_manual(void)
{
    uint8_t f[13];
    /* addr 1, CCW, 1500 RPM, acc 0, 32000 pulses, mode 0, sync 0 */
    static const uint8_t want[] = { 0x01, 0xFD, 0x01, 0x05, 0xDC, 0x00, 0x00,
                                    0x00, 0x7D, 0x00, 0x00, 0x00, 0x6B };

    CHECK(Yaw_BuildPos(f, 1U, false, 1500U, 0U, 32000, 0U, false) == 13U);
    CHECK(memcmp(f, want, sizeof(want)) == 0);

    /* CW sets the direction byte to 00 */
    CHECK(Yaw_BuildPos(f, 1U, true, 1500U, 0U, 32000, 0U, false) == 13U);
    CHECK(f[2] == 0x00U);
}

static void test_other_frames(void)
{
    uint8_t f[16];

    {
        static const uint8_t want[] = { 0x01, 0x36, 0x6B };
        CHECK(Yaw_BuildReadPos(f, 1U) == 3U);
        CHECK(memcmp(f, want, sizeof(want)) == 0);
    }
    {
        /* manual example: trigger collision homing */
        static const uint8_t want[] = { 0x01, 0x9A, 0x02, 0x00, 0x6B };
        CHECK(Yaw_BuildHome(f, 1U, 2U, false) == 5U);
        CHECK(memcmp(f, want, sizeof(want)) == 0);
    }
    {
        static const uint8_t want[] = { 0x01, 0xFE, 0x98, 0x00, 0x6B };
        CHECK(Yaw_BuildStop(f, 1U, false) == 5U);
        CHECK(memcmp(f, want, sizeof(want)) == 0);
    }
    {
        static const uint8_t want[] = { 0x01, 0x3B, 0x6B };
        CHECK(Yaw_BuildReadFlags(f, 1U) == 3U);
        CHECK(memcmp(f, want, sizeof(want)) == 0);
    }
    {
        static const uint8_t want[] = { 0x01, 0xF3, 0xAB, 0x01, 0x00, 0x6B };
        CHECK(Yaw_BuildEnable(f, 1U, true, false) == 6U);
        CHECK(memcmp(f, want, sizeof(want)) == 0);
    }
    {
        /* 单圈零点设置：01 93 88 01 6B */
        static const uint8_t want[] = { 0x01, 0x93, 0x88, 0x01, 0x6B };
        CHECK(Yaw_BuildSetZero(f, 1U, true) == 5U);
        CHECK(memcmp(f, want, sizeof(want)) == 0);
    }

    /* 越界参数一律拒绝 */
    CHECK(Yaw_BuildPos(f, 1U, true, 3001U, 0U, 0, 0U, false) == 0U);
    CHECK(Yaw_BuildHome(f, 1U, 6U, false) == 0U);
}

/* ---------------- 角度 <-> 脉冲 ---------------- */

static void test_angle_conversion(void)
{
    /* 3200 pulses per rev: 90 deg = 800 pulses */
    CHECK(Yaw_DegToPulses(90.0f) == 800);
    CHECK(Yaw_DegToPulses(-90.0f) == -800);
    CHECK(Yaw_DegToPulses(0.0f) == 0);
    CHECK(Yaw_DegToPulses(360.0f) == 3200);

    CHECK(fabsf(Yaw_PulsesToDeg(800) - 90.0f) < 0.001f);
    CHECK(fabsf(Yaw_PulsesToDeg(-800) + 90.0f) < 0.001f);

    /* round trip */
    CHECK(fabsf(Yaw_PulsesToDeg(Yaw_DegToPulses(37.5f)) - 37.5f) < 0.05f);
}

/* ---------------- 回复解析 ---------------- */

static void test_reply_parsing(void)
{
    uint8_t reply[8];
    float deg = 999.0f;

    /* 16384/65536 = 四分之一圈 = 90° */
    reply[0] = 1U; reply[1] = 0x36U; reply[2] = 0x00U;
    reply[3] = 0x00U; reply[4] = 0x00U; reply[5] = 0x40U; reply[6] = 0x00U;
    reply[7] = 0x6B;
    CHECK(Yaw_ParsePos(reply, 8U, &deg));
    CHECK(fabsf(deg - 90.0f) < 0.01f);

    /* 负号位：同一位置读成 -90 */
    reply[2] = 0x01U;
    CHECK(Yaw_ParsePos(reply, 8U, &deg));
    CHECK(fabsf(deg + 90.0f) < 0.01f);

    /* 半截帧必须拒绝 */
    CHECK(!Yaw_ParsePos(reply, 5U, &deg));

    /* 应答码 */
    {
        uint8_t ack[4] = { 0x01, 0xFD, 0x02, 0x6B };
        CHECK(Yaw_ParseCode(ack, 4U) == 0x02U);
        ack[2] = 0xEE;
        CHECK(Yaw_ParseCode(ack, 4U) == 0xEEU);
        /* 位置回复不是应答码 */
        reply[1] = 0x36U;
        CHECK(Yaw_ParseCode(reply, 8U) == 0U);
    }
}

/* ---------------- 运行时状态机 ---------------- */

static void setup(uint32_t t0)
{
    tx_reset();
    Yaw_Init(capture, t0);
}

static void feed_pos(uint32_t t, bool neg, uint32_t raw);

static void feed_home_done(uint32_t t)
{
    uint8_t f[4] = { 0x01, 0x9A, 0x9F, 0x6B };
    Yaw_OnFrame(f, 4U, t);
    /* 0x9F alone is not enough: the state machine now requires the following
     * position reply to confirm that the axis is really near zero. */
    feed_pos(t, false, 0U);
}

static void feed_pos(uint32_t t, bool neg, uint32_t raw)
{
    uint8_t f[8];

    f[0] = 0x01U;
    f[1] = 0x36U;
    f[2] = neg ? 0x01U : 0x00U;
    f[3] = (uint8_t)(raw >> 24);
    f[4] = (uint8_t)(raw >> 16);
    f[5] = (uint8_t)(raw >> 8);
    f[6] = (uint8_t)raw;
    f[7] = 0x6B;
    Yaw_OnFrame(f, 8U, t);
}

/* 数一数发出去过几帧回零（5 字节、功能码 0x9A）。 */
static int count_home_frames(void)
{
    int i;
    int n = 0;

    for (i = 0; i < g_tx_n; i++) {
        if (g_tx_len[i] == 5U && g_tx[i][1] == YAW_ZDT_FUNC_HOME) {
            n++;
        }
    }
    return n;
}

/* 开机不能立刻发回零：驱动器还没醒，那一帧必丢。要等它回过一次话。
 * 而且使能和回零不能挤在同一拍——驱动器会把两帧当一包拒掉。 */
static void test_boot_homes_only_after_handshake(void)
{
    setup(0U);

    Yaw_Task(10U);
    Yaw_Task(50U);
    CHECK(count_home_frames() == 0);   /* 驱动器没回过话，不发 */
    CHECK(!Yaw_HasFault());
    CHECK(!Yaw_IsHomed());

    feed_pos(60U, false, 0U);          /* 握手：驱动器回了一帧位置 */
    Yaw_Task(60U);                     /* 这一拍只发使能 */
    CHECK(count_home_frames() == 0);
    Yaw_Task(70U);                     /* 下一拍才发回零 */
    CHECK(count_home_frames() == 1);

    feed_home_done(80U);
    CHECK(Yaw_IsHomed());
}

/* 0x9F 只表示驱动器说“动作结束”，还必须用编码器确认位置真的在零点。
 * 这条防止驱动器把上电位置当成零点后直接报完成。 */
static void test_home_done_requires_position_verify(void)
{
    uint8_t f[4] = { 0x01, 0x9A, 0x9F, 0x6B };

    setup(0U);
    CHECK(Yaw_RequestHome(10U));
    Yaw_OnFrame(f, 4U, 20U);
    CHECK(!Yaw_IsHomed());       /* 只有 0x9F：不能算回零 */
    feed_pos(21U, false, 0U);    /* 位置确认：接近 0 */
    CHECK(Yaw_IsHomed());
}

/* 回零超时之后不能永久卡死：自动重试，次数有上限。
 * 每次重试要跨三拍：轮询一拍 → 使能一拍 → 回零一拍。 */
static void test_fault_auto_retries_homing(void)
{
    uint32_t t;
    int i;

    setup(0U);
    feed_pos(10U, false, 0U);
    Yaw_Task(10U);                     /* 发使能 */
    Yaw_Task(20U);                     /* 发回零 */
    CHECK(count_home_frames() == 1);

    /* 一直等不到 0x9F → 超时判故障 */
    t = ROBOT_YAW_HOME_TIMEOUT_MS + 40U;
    feed_pos(t, false, 0U);
    Yaw_Task(t);
    CHECK(Yaw_HasFault());
    CHECK(!Yaw_IsHomed());

    /* 隔 RETRY_MS 自动重来一次 */
    t += ROBOT_YAW_HOME_RETRY_MS + 10U;
    feed_pos(t, false, 0U);
    Yaw_Task(t);                       /* 这一拍先发轮询 */
    Yaw_Task(t + 10U);                 /* 补使能 */
    Yaw_Task(t + 20U);                 /* 再补回零 */
    t += 20U;
    CHECK(!Yaw_HasFault());            /* 重试本身会清故障 */
    CHECK(count_home_frames() == 2);
    CHECK(Yaw_GetHomeTries() == 2U);

    /* 一直失败：重试到上限就停手，不再无休止地驱动机械 */
    for (i = 0; i < (int)ROBOT_YAW_HOME_MAX_TRIES + 4; i++) {
        t += ROBOT_YAW_HOME_TIMEOUT_MS + 20U;
        feed_pos(t, false, 0U);
        Yaw_Task(t);                   /* 超时判故障（同拍先发轮询） */
        t += ROBOT_YAW_HOME_RETRY_MS + 10U;
        feed_pos(t, false, 0U);
        Yaw_Task(t);                   /* 使能 */
        Yaw_Task(t + 10U);             /* 回零 */
        t += 10U;
    }
    CHECK(Yaw_GetHomeTries() == ROBOT_YAW_HOME_MAX_TRIES);
    CHECK(count_home_frames() == (int)ROBOT_YAW_HOME_MAX_TRIES);
    CHECK(Yaw_HasFault());
}

/* 没回零之前不许动：位置未知时"大概在这儿"是最坏的一种自信。
 * 回零之后，位置帧也要避开刚发过的轮询，留到下一拍发。 */
static void test_refuses_before_homing(void)
{
    uint8_t f[13];

    setup(0U);
    CHECK(!Yaw_IsHomed());
    CHECK(!Yaw_IsAtTarget());   /* 未回零的轴永远不算"到位" */

    tx_reset();
    (void)Yaw_SetAngleDeg(10.0f);
    Yaw_Task(10U);
    CHECK(g_tx_n == 0);   /* 未回零时不该发位置指令 */

    CHECK(Yaw_RequestHome(20U));
    CHECK(tx_is(0, (const uint8_t[]){ 0x01, 0x9A, ROBOT_YAW_HOME_MODE, 0x00, 0x6B }, 5U));

    feed_home_done(30U);
    CHECK(Yaw_IsHomed());

    tx_reset();
    CHECK(Yaw_SetAngleDeg(10.0f));
    CHECK(g_tx_n == 0);   /* 上一拍刚读过位置：本拍不能挤成两帧 */
    Yaw_Task(40U);        /* 下一拍补发位置帧 */
    CHECK(Yaw_BuildPos(f, 1U, true, ROBOT_YAW_RPM, ROBOT_YAW_ACC,
                       Yaw_DegToPulses(10.0f), 1U, false) == 13U);
    CHECK(tx_is(0, f, 13U));
}

/* 到位是量出来的：位置读回来落在窗口里、并且稳住了才算到。 */
static void test_at_target_needs_measurement(void)
{
    uint32_t t;

    setup(0U);
    CHECK(Yaw_RequestHome(10U));
    feed_home_done(20U);

    CHECK(Yaw_SetAngleDeg(30.0f));
    CHECK(!Yaw_IsAtTarget());          /* 还没动 */

    /* 命令发出去了，但位置还没到 */
    t = 30U;
    feed_pos(t, false, 0U);
    Yaw_Task(t);
    CHECK(!Yaw_IsAtTarget());

    /* 位置到达 30°，先不满足稳定时间 */
    t = 1000U;
    feed_pos(t, false, (uint32_t)(30.0f / 360.0f * 65536.0f + 0.5f));
    Yaw_Task(t);
    CHECK(!Yaw_IsAtTarget());

    /* 稳住够久才算到位 */
    t += ROBOT_YAW_SETTLE_MS + 10U;
    feed_pos(t, false, (uint32_t)(30.0f / 360.0f * 65536.0f + 0.5f));
    Yaw_Task(t);
    CHECK(Yaw_IsAtTarget());
    CHECK(fabsf(Yaw_GetMeasuredDeg() - 30.0f) < 0.5f);
}

/* 软限位：越界要钳住并报告。 */
static void test_soft_limits(void)
{
    setup(0U);
    CHECK(Yaw_RequestHome(10U));
    feed_home_done(20U);

    CHECK(!Yaw_SetAngleDeg(ROBOT_YAW_MAX_DEG + 30.0f));
    CHECK(fabsf(Yaw_GetTargetDeg() - ROBOT_YAW_MAX_DEG) < 0.001f);

    CHECK(!Yaw_SetAngleDeg(ROBOT_YAW_MIN_DEG - 30.0f));
    CHECK(fabsf(Yaw_GetTargetDeg() - ROBOT_YAW_MIN_DEG) < 0.001f);

    CHECK(Yaw_SetAngleDeg(5.0f));
}

/* 驱动器不回话 → 掉线；掉线时不许声称到位。 */
static void test_reply_watchdog(void)
{
    uint32_t t;

    setup(0U);
    CHECK(Yaw_RequestHome(10U));
    feed_home_done(20U);
    feed_pos(30U, false, 0U);

    CHECK(Yaw_IsOnline(30U));
    t = 30U + ROBOT_YAW_REPLY_TIMEOUT_MS + 1U;
    CHECK(!Yaw_IsOnline(t));
    CHECK(!Yaw_IsAtTarget());
}

/* 回零迟迟没回音 → 判故障，而不是一直等。 */
static void test_home_timeout(void)
{
    setup(0U);
    CHECK(Yaw_RequestHome(10U));

    Yaw_Task(20U);
    CHECK(!Yaw_IsHomed());

    Yaw_Task(ROBOT_YAW_HOME_TIMEOUT_MS + 20U);
    CHECK(Yaw_HasFault());
    CHECK(!Yaw_IsHomed());

    Yaw_ClearFault();
    CHECK(!Yaw_HasFault());
}

/* 驱动器报参数错 → 置故障，且不再发位置指令。 */
static void test_drive_error_sets_fault(void)
{
    uint8_t err[4] = { 0x01, 0xFD, 0xE2, 0x6B };

    setup(0U);
    CHECK(Yaw_RequestHome(10U));
    feed_home_done(20U);

    Yaw_OnFrame(err, 4U, 30U);
    CHECK(Yaw_HasFault());

    tx_reset();
    (void)Yaw_SetAngleDeg(10.0f);
    CHECK(g_tx_n == 0);   /* 故障状态下不该继续发位置指令 */
}

/* 别的地址的回复必须忽略。 */
static void test_foreign_address_ignored(void)
{
    uint8_t f[4] = { 0x02, 0x9A, 0x9F, 0x6B };

    setup(0U);
    (void)Yaw_RequestHome(0U);
    Yaw_OnFrame(f, 4U, 10U);
    CHECK(!Yaw_IsHomed());
}

/* 0x3B 的标志字节可能正好等于 0x9F 或 0xE2，绝不能被当成动作结果。 */
static void test_flags_reply_is_not_a_status_code(void)
{
    uint8_t f[4] = { 0x01, 0x3B, 0x9F, 0x6B };

    setup(0U);
    Yaw_OnFrame(f, 4U, 10U);
    CHECK(!Yaw_IsHomed());          /* 标志位里的 0x9F 不是"回零完成" */
    /* 0x9F 的 bit3 是 Org_CF；它是回零失败标志，不是 0x9F 状态码。 */
    CHECK(Yaw_HasFault());
    CHECK(Yaw_GetFlags() == 0x9FU);

    setup(0U);
    f[2] = 0x03U;                   /* Cal_Rdy + Enc_Rdy，正常 */
    Yaw_OnFrame(f, 4U, 20U);
    CHECK(!Yaw_HasFault());
    CHECK(Yaw_GetFlags() == 0x03U);
}

/* 驱动器掉线（急停切断 VM 就是这样）之后，位置参考没了：
 * 回零标记必须作废，而且它回来时要自动重新回零。 */
static void test_drive_loss_invalidates_homing(void)
{
    uint32_t t;
    int i;
    bool got_home_cmd;

    setup(0U);
    CHECK(Yaw_RequestHome(10U));
    feed_home_done(20U);
    CHECK(Yaw_IsHomed());

    /* 超过应答超时：掉线。这一拍会先发一次轮询，所以使能要等下一拍。 */
    t = 20U + ROBOT_YAW_REPLY_TIMEOUT_MS + 10U;
    Yaw_Task(t);
    CHECK(!Yaw_IsHomed());
    CHECK(!Yaw_IsAtTarget());

    /* 它回来了：应该自动再要一次回零，而不是继续当成已回零 */
    tx_reset();
    feed_pos(t + 10U, false, 0U);
    Yaw_Task(t + 10U);              /* 发使能 */
    Yaw_Task(t + 20U);              /* 下一拍发回零 */

    got_home_cmd = false;
    for (i = 0; i < g_tx_n; i++) {
        if (g_tx_len[i] == 5U && g_tx[i][1] == 0x9AU) {
            got_home_cmd = true;
        }
    }
    CHECK(got_home_cmd);
    CHECK(!Yaw_IsHomed());          /* 回零还没完成 */

    feed_home_done(t + 30U);
    CHECK(Yaw_IsHomed());
}

/* 原始捕获必须绕开拼帧：连不属于本机地址的噪声字节也要原样留下来。
 * 并且只保留最近 YAW_CAP_LEN 个字节——开机那一段是悬空噪声。 */
static void test_rx_capture(void)
{
    const uint8_t *cap = NULL;
    const uint8_t *tx = NULL;
    static const uint8_t stream[] = { 0xFF, 0x01, 0x00, 0xEE, 0x6B };
    uint16_t i;

    setup(0U);
    for (i = 0; i < sizeof(stream); i++) {
        Yaw_FeedByte(stream[i], 10U);
    }
    CHECK(Yaw_GetCapture(&cap) == sizeof(stream));
    CHECK(cap != NULL);
    CHECK(memcmp(cap, stream, sizeof(stream)) == 0);
    CHECK(Yaw_GetRxTotal() == sizeof(stream));

    /* 超过缓冲长度后只保留最近的 YAW_CAP_LEN 个 */
    for (i = 0; i < (uint16_t)(YAW_CAP_LEN * 2U); i++) {
        Yaw_FeedByte((uint8_t)(i & 0x7FU), 20U);
    }
    CHECK(Yaw_GetCapture(&cap) == YAW_CAP_LEN);
    for (i = 0; i < YAW_CAP_LEN; i++) {
        uint8_t want = (uint8_t)((YAW_CAP_LEN * 2U - YAW_CAP_LEN + i) & 0x7FU);
        CHECK(cap[i] == want);
    }

    /* 发送侧同样有捕获：Init 会发一帧使能 */
    CHECK(Yaw_GetTxCapture(&tx) >= 6U);
    CHECK(tx != NULL);
    CHECK(tx[0] == 0x01U && tx[1] == 0xF3U);
}

int main(void)
{
    test_position_frame_matches_manual();
    test_other_frames();
    test_angle_conversion();
    test_reply_parsing();
    test_refuses_before_homing();
    test_at_target_needs_measurement();
    test_soft_limits();
    test_reply_watchdog();
    test_home_timeout();
    test_drive_error_sets_fault();
    test_foreign_address_ignored();
    test_flags_reply_is_not_a_status_code();
    test_drive_loss_invalidates_homing();
    test_boot_homes_only_after_handshake();
    test_home_done_requires_position_verify();
    test_fault_auto_retries_homing();
    test_rx_capture();

    if (g_fail == 0) {
        printf("YAW STEPPER TESTS PASSED\n");
        return 0;
    }
    printf("%d YAW STEPPER TEST(S) FAILED\n", g_fail);
    return 1;
}