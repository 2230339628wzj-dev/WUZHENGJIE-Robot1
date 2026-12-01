/**
 * @file    app_main.c
 * @brief   整机主调度：任务分档、命令派发、发射前置校验、调试输出。
 *
 * ============================================================================
 * 一、★★ 协作式分档调度（没有 RTOS）
 * ============================================================================
 * 主循环是一个 while(1)，靠"到点才执行"的方式把工作分成四档：
 *
 *   周期      做什么                                         为什么是这个周期
 *   --------  ---------------------------------------------  ------------------
 *   1 ms      Safety_Task（急停采样与锁存）                   急停要最快响应
 *   10 ms     链路守卫、雷达、K230、命令突发、底盘、           见下面说明
 *             发射轮斜坡、发球序列、瞄准
 *   200 ms    遥测帧（24 字节，发给网关）                     手机 5 Hz 刷新够了
 *   1 s       调试文本行                                      人眼看得清就行
 *
 * ★★ 为什么命令轮询放在 10 ms 档而不是 100 ms 档：
 *   速度死区是 200 ms。如果用 100 ms 档轮询，最坏情况下要 100 ms 才发现
 *   新帧，再叠加 8 条阻塞 ACK（每条约 0.6 ms）的排队时间，
 *   200 ms 的死线就保不住了。10 ms 档留了 20 倍余量。
 *
 * ★ 所谓"协作式"：没有任何任务会被抢占。所以**任何一个函数阻塞太久，
 *   都会拖累所有其它档**。主循环里所有阻塞调用必须有明确上界
 *   （已知最长的是 BSP_UART_Send 发 31 字节遥测，约 2.7 ms）。
 *
 * ============================================================================
 * 二、一次命令从进来到执行经过哪些关
 * ============================================================================
 *   Comm_Poll() 取到一帧
 *     ↓ 去重（重传的话只回 ACK，不再执行）
 *     ↓ FireAuth_NoteCommand()  按白名单决定要不要取消语音待确认
 *     ↓ LinkGuard_NoteCommand() 刷新链路活性
 *     ↓ 按 SRC 检查来源权限（手机/台架可直接发，语音只能请求，网关永不发）
 *     ↓ 按 CMD 分派到各模块
 *     ↓ 回 ACK（带状态码）
 *
 * ★ 发射（FIRE）额外要过"前置校验"，见下。
 *
 * ============================================================================
 * 三、★★ 发射前置校验（app_fire_precheck）
 * ============================================================================
 *   任何一条不满足都回 NOT_READY / OUT_OF_RANGE，**绝不发射**：
 *     ├ 急停未锁存
 *     ├ 命令链路未失联 且 感知链路未失联（两条独立）
 *     ├ 模式层面允许（对台模式必须已 ARM）
 *     ├ 感知层锁定了目标，且目标不歧义
 *     ├ 距离在 [FIRE_MIN_DIST_M, FIRE_MAX_DIST_M] 内
 *     ├ 雷达 bin 数达标
 *     ├ 云台**实测**已到位并稳定
 *     └ 偏航已回零且驱动器无故障
 *
 * ★ 语音请求时跑一次（确认前），确认或手机直接执行时再跑一次。
 *   送球要等四路发射轮按斜坡到速并稳定后才启动（见 app_feed_wait_task）。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. **不要在 UART 中断里调用任何 App 层的 Poll**。解析一包雷达数据最多
 *    775 字节，必须放主循环。
 * 2. 调试行是阻塞发送，1 Hz 一次、约 100 多字节，是主循环里最长的
 *    单次阻塞之一。加字段时留意总长度，别把 IWDG（1 s）喂狗窗口吃掉。
 * 3. 手机 App 兼容文本行（ROBOT_APP_TEXT_ENABLE）是给只认省赛格式的
 *    App 用的，字段名沿用省赛但含义按本机重定义。
 * 4. 本文件依赖太多模块，不适合主机测试；所以真正的逻辑都抽到了
 *    link_guard / fire_auth / repeat / launch_mode 等可测模块里。
 */

#include "app_main.h"

#include "aim_control.h"
#include "yaw_stepper.h"
#include "bsp_encoder.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "bsp_uart.h"
#include "chassis_at8236.h"
#include "comm_app.h"
#include "fire_auth.h"
#include "fire_seq.h"
#include "feed_run.h"
#include "k230_app.h"
#include "launch_mode.h"
#include "launcher_tb6612.h"
#include "lidar_app.h"
#include "link_guard.h"
#include "perception.h"
#include "pusher_tb6612.h"
#include "repeat.h"
#include "robot_config.h"
#include "safety.h"
#include "servo.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* A 50 Hz command stream needs one frame per 10 ms tick; the rest of this
 * budget absorbs a burst after a BLE reconnect. */
#define APP_COMM_FRAME_BURST    8U
#define APP_TELEM_PERIOD_MS     200U
#define APP_TELEM_SIZE          24U
#define APP_TELEM_PROTO_VER     2U

static bool s_link_lost = true;
static bool s_shot_aborted_reported;
static uint8_t s_telem_seq;

/* 语音底盘点动：命令自带时长，F407 到点刹车。
 * s_jog_end_ms 在点动结束后留作冷却计时的起点。 */
static bool s_jog_active;
static bool s_jog_used;
static uint32_t s_jog_end_ms;

/* 首次「发射」先等四路发射轮到速并稳定，再启动送球。
 * 不阻塞主循环：等待期间每 10 ms 查一次 Launcher_IsReady()。 */
static bool     s_feed_pending;
static uint32_t s_feed_wait_ms;

static void app_debug(const char *fmt, ...)
{
#if ROBOT_DEBUG_ENABLE
    /* ★ 320 是估算的上限：B10 最长的一行（计数器全是 5 位数）
     *   约 280 字节，256 会把末尾的 R 字段和换行截掉，两行粘在一起。
     *   以后再加字段，先估算长度；vsnprintf 不会溢出，但会静默截断。
     *   B10 末尾又加了 rx/tf 两个 10 位数、fd/pd/lv 三个占空比字段，这里留到 448。 */
    char buf[448];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) {
            n = (int)sizeof(buf) - 1;
        }
        BSP_UART_Send(BSP_UART_DEBUG, (const uint8_t *)buf, (uint16_t)n);
    }
#else
    (void)fmt;
#endif
}

#if ROBOT_DEBUG_ENABLE
static const char *const k_pending_cfg_names[] = {
#define ROBOT_CFG_NAME(name) #name,
    ROBOT_PENDING_CFG_LIST(ROBOT_CFG_NAME)
#undef ROBOT_CFG_NAME
};

static void app_debug_pending_cfg(void)
{
    uint8_t i;
    uint8_t n = (uint8_t)(sizeof(k_pending_cfg_names) /
                          sizeof(k_pending_cfg_names[0]));

    app_debug("CFG pending=%u\r\n", (unsigned)ROBOT_CFG_PENDING_COUNT);
    for (i = 0U; i < n; ++i) {
        app_debug("  pending %s\r\n", k_pending_cfg_names[i]);
    }
}
#endif

/* ------------------------------------------------------- status payload -- */

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void put_i16(uint8_t *p, int16_t v)
{
    put_u16(p, (uint16_t)v);
}

static uint16_t sat_u16(uint32_t v)
{
    return (v > 0xFFFFU) ? 0xFFFFU : (uint16_t)v;
}

/*
 * QUERY_RESP / TELEMETRY payload, 24 bytes, little endian:
 *   [0]      protocol version
 *   [1]      flags: 0 launcher-running, 1 estop, 2 motion, 3 fire-allowed,
 *                   4 lidar-lock, 5 k230-target, 6 table-mode, 7 table-armed
 *   [2]      spin mode
 *   [3]      K230 horizontal region (0xFF none)
 *   [4..5]   lidar angle, tenths of a degree
 *   [6..7]   lidar distance, mm
 *   [8..9]   lidar cluster bins
 *   [10..11] K230 frame age, ms
 *   [12..13] command-link silence, ms
 *   [14..15] velocity-setpoint silence, ms
 *   [16..17] perception-link silence, ms
 *   [18..19] left encoder delta
 *   [20..21] right encoder delta
 *   [22]     pending calibration count
 *   [23]     K230 vertical region (0xFF none)
 */
static void app_build_status(uint8_t *pl, uint32_t now_ms)
{
    float dist_m = 0.0f;
    float angle_deg = 0.0f;
    uint16_t bins = 0U;
    uint8_t region = 0xFFU;
    uint32_t age = 0U;
    bool lidar_ok = LidarApp_GetTarget(&dist_m, &angle_deg, &bins);
    bool k230_ok = K230_GetRegion(&region, &age);
    uint8_t flags = 0U;

    if (Launcher_IsEnabled()) {
        flags |= 0x01U;   /* 发射轮正在常转 */
    }
    if (Safety_IsEstop()) {
        flags |= 0x02U;
    }
    if (LinkGuard_MotionAllowed()) {
        flags |= 0x04U;
    }
    if (LinkGuard_FireAllowedEx(!Perception_IsVisionOnly())) {
        flags |= 0x08U;
    }
    if (lidar_ok) {
        flags |= 0x10U;
    }
    if (k230_ok) {
        flags |= 0x20U;
    }
    if (LaunchMode_Get() == LAUNCH_MODE_TABLE) {
        flags |= 0x40U;
    }
    if (LaunchMode_IsArmed(now_ms)) {
        flags |= 0x80U;
    }

    pl[0] = APP_TELEM_PROTO_VER;
    pl[1] = flags;
    pl[2] = (uint8_t)Launcher_GetMode();
    pl[3] = k230_ok ? region : 0xFFU;
    put_i16(&pl[4], (int16_t)(angle_deg * 10.0f));
    put_u16(&pl[6], (uint16_t)(dist_m * 1000.0f));
    put_u16(&pl[8], bins);
    put_u16(&pl[10], sat_u16(age));
    put_u16(&pl[12], sat_u16(LinkGuard_CommandSilenceMs()));
    put_u16(&pl[14], sat_u16(LinkGuard_VelocitySilenceMs()));
    put_u16(&pl[16], sat_u16(LinkGuard_PerceptionSilenceMs()));
    put_i16(&pl[18], Chassis_GetLeftSpeed());
    put_i16(&pl[20], Chassis_GetRightSpeed());
    pl[22] = (uint8_t)ROBOT_CFG_PENDING_COUNT;
    pl[23] = k230_ok ? K230_GetVertical() : 0xFFU;
}

static void app_send_telemetry(uint8_t cmd, uint8_t src, uint8_t seq,
                               uint32_t now_ms)
{
    uint8_t pl[APP_TELEM_SIZE];

    app_build_status(pl, now_ms);
    Comm_SendPayload(src, seq, cmd, pl, (uint8_t)APP_TELEM_SIZE);
}

/* ------------------------------------------------- 手机 App 的兼容文本行 -- */
/*
 * App 是跟着省赛固件做的，只认 BT_SendStatus() 那种纯文本，不认 AA55 帧。
 * 键名照抄省赛格式，含义按本机重新定义：
 *   S1 = K230 横向区域（0..6，99 = 无目标）
 *   S2 = 旋球档位
 *   S3 = 发射轮共模占空比
 *   AX = 恒 0，本机没有独立的发射主轴
 *   L/R = 左右编码器增量（10 ms 窗口）
 *   TO = 链路失联窗口（ms）
 *   FD = 送球占空比
 */
static void app_send_app_text(void)
{
#if ROBOT_APP_TEXT_ENABLE
    char buf[80];
    uint8_t region = 0xFFU;
    bool k230_ok = K230_GetRegion(&region, NULL);
    int n = snprintf(buf, sizeof(buf),
                     "[A] S1:%d S2:%d S3:%d AX:%d L:%d R:%d TO:%d FD:%d\r\n",
                     k230_ok ? (int)region : 99,
                     (int)Launcher_GetMode(),
                     (int)Launcher_GetCommonDuty(),
                     0,
                     (int)Chassis_GetLeftSpeed(),
                     (int)Chassis_GetRightSpeed(),
                     (int)ROBOT_LINK_LOSS_MS,
                     (int)(FeedRun_IsOn() ? FeedRun_GetFeederDuty() : 0U));

    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) {
            n = (int)sizeof(buf) - 1;
        }
        BSP_UART_Send(BSP_UART_ESP32, (const uint8_t *)buf, (uint16_t)n);
    }
#endif
}

/* ------------------------------------------------------------ fire logic -- */

/* Lidar query handed to the perception layer. Keeps perception.c free of
 * hardware calls so the whole fusion path runs under the host tests. */
static bool app_range_query(float center_deg, float half_deg, float *range_m,
                            uint16_t *bins, void *user)
{
    (void)user;
    return LidarApp_GetWindow(center_deg, half_deg, range_m, bins, NULL);
}

/* Fire at the locked target only.
 *
 * This used to be "K230 zone must agree with the nearest lidar cluster", which
 * happily followed whichever person was biggest on screen — that is how a
 * passer-by stole the lock. The perception layer now decides who the subject
 * is (dwell + bearing stability + lidar confirmation), and a target that has
 * not earned that is simply not on the list. */
/* Why the last app_fire_precheck() call refused. Debug only: the ACK status
 * byte stays the same, this only tells the operator which interlock opened. */
enum {
    APP_PR_OK = 0,
    APP_PR_TABLE = 1,
    APP_PR_YAW = 2,
    APP_PR_NO_TARGET = 3,
    APP_PR_AMBIGUOUS = 4,
    APP_PR_LIMITS = 5,
    APP_PR_NOT_AIMED = 6,
    APP_PR_BALLISTICS = 7,
    APP_PR_RANGE = 8,
    APP_PR_NOT_RUN = 255
};
static uint8_t s_precheck_reason = APP_PR_NOT_RUN;

#if !ROBOT_FEED_PUSH_TEST
static bool app_target_ok(float *dist_m, float *angle_deg, uint16_t *bins,
                          uint8_t *reason)
{
    PerceptionTarget_t t;

    if (!Perception_GetPrimary(&t)) {
        *reason = APP_PR_NO_TARGET;
        return false;
    }
    if (t.ambiguous) {
        /* Two people the sensors cannot separate: aiming would put the ball
         * somewhere between them. */
        *reason = APP_PR_AMBIGUOUS;
        return false;
    }

    *dist_m = t.range_m;
    *angle_deg = t.bearing_deg;
    *bins = t.bins;

#if (ROBOT_VISION_FIRE_ENABLE && !ROBOT_PERC_USE_RADAR)
    /* No radar in this build: use the configured fixed target distance. This is
     * an assumption for a fixed-range target, not a measurement. K230 still
     * has to provide a valid, unambiguous target. */
    *dist_m = ROBOT_VISION_FIRE_RANGE_M;
    *bins = ROBOT_VISION_FIRE_BINS;
#endif

    return true;
}
#endif /* !ROBOT_FEED_PUSH_TEST */

/* Why a fire request would or would not be accepted. */
static uint8_t app_fire_precheck(void)
{
#if ROBOT_FEED_PUSH_TEST
    /* 台架自检独占供弹/推球：真实 FIRE 一律拒绝，避免两套时序抢电机。 */
    s_precheck_reason = APP_PR_NOT_RUN;
    return COMM_STATUS_NOT_READY;
#else
    float dist_m = 0.0f;
    float angle_deg = 0.0f;
    uint16_t bins = 0U;
    SafetyTarget_t target;

    if (LaunchMode_Get() == LAUNCH_MODE_TABLE) {
        /* The table solver is not calibrated yet. Refusing is the fail-safe
         * default: a machine that cannot prove the trajectory clears the net
         * must not serve. TableBallistics_Solve() replaces this body. */
        s_precheck_reason = APP_PR_TABLE;
        return COMM_STATUS_NOT_READY;
    }

    /* Yaw is a homed, closed-loop axis. Before homing its absolute direction is
     * unknown, and a faulted drive may not be moving at all -- either way the
     * ball leaves in a direction nobody can predict, so this is checked before
     * anything about the target. */
    if (!Yaw_IsHomed() || Yaw_HasFault()) {
        s_precheck_reason = APP_PR_YAW;
        return COMM_STATUS_NOT_READY;
    }

    if (!app_target_ok(&dist_m, &angle_deg, &bins, &s_precheck_reason)) {
        return COMM_STATUS_NOT_READY;
    }
    if (!AimControl_TargetInLimits()) {
        /* The bearing was clamped: the shot is outside the gimbal's travel. */
        s_precheck_reason = APP_PR_LIMITS;
        return COMM_STATUS_OUT_OF_RANGE;
    }
    if (!AimControl_IsAimed()) {
        /* The head is still slewing. Firing now would throw the ball wherever
         * the muzzle happened to be pointing at that instant. */
        s_precheck_reason = APP_PR_NOT_AIMED;
        return COMM_STATUS_NOT_READY;
    }

    if (!ROBOT_ALLOW_UNCALIBRATED_PITCH && !AimControl_IsBallisticsReady()) {
        /* Empty table: there is no measured pitch for this range. Refusing is
         * the documented fail-safe; the build switch exists so the bench can
         * still fire before the sweep is done. */
        s_precheck_reason = APP_PR_BALLISTICS;
        return COMM_STATUS_NOT_READY;
    }

    target.target_valid = true;
    target.distance_m = dist_m;
    target.bins = bins;

    if (!Safety_CanFire(&target)) {
        s_precheck_reason = APP_PR_RANGE;
        return COMM_STATUS_OUT_OF_RANGE;
    }

    /* Every check passed: this shot is really going to happen, so load the
     * wheels with the speed this distance calls for. Doing it here (rather than
     * every tick in the aim loop) is what lets the first shot after a STOP
     * spin up while app_feed_wait_task waits for Launcher_IsReady(). */
    AimControl_ArmLaunchDuty();
    s_precheck_reason = APP_PR_OK;

    return COMM_STATUS_OK;
#endif /* ROBOT_FEED_PUSH_TEST */
}

/* Run one authorised action. From this round on, "fire" means "start the
 * launcher wheels, then the feed once they reach speed, and keep both running";
 * stopping is a separate command. All the interlocks still gate the start. */
static uint8_t app_execute_request(const FireAuth_Request_t *req,
                                   uint32_t now_ms)
{
    uint8_t st = app_fire_precheck();

    (void)req;   /* only FIRE_AUTH_REQ_SHOT reaches here now */

    if (st != COMM_STATUS_OK) {
        return st;
    }

    if (s_feed_pending) {
        /* 等待中的重发：不要重置计时，也不重复启动。 */
        return COMM_STATUS_BUSY;
    }

    LaunchMode_RefreshArm(now_ms);

    /* 先起发射轮；送球由 app_feed_wait_task 等到 Launcher_IsReady() 再启。 */
    Launcher_Run();
    s_feed_pending = true;
    s_feed_wait_ms = now_ms;
    return COMM_STATUS_OK;
}

/* 等待期间被 STOP / 急停 / 失联打断：撤销这次发射，不要晚一拍把球送出去。 */
static void app_feed_wait_cancel(void)
{
    s_feed_pending = false;
}

/* 每 10 ms：发射轮到速即启动送球；超时就放弃这次发射。
 * ACK 在等待开始时已经回了 OK，失败只体现在调试行和"没有出球"。 */
static void app_feed_wait_task(uint32_t now_ms)
{
    if (!s_feed_pending) {
        return;
    }

    if (Launcher_IsReady(now_ms)) {
        s_feed_pending = false;
        /* 到速期间目标可能已丢失/超时，或者被 STOP/急停打断。确认那一刻
         * 合格不代表现在合格，供弹前必须再复核一次，否则会打出一颗在
         * 出球瞬间已经不满足联锁的球。 */
        if (app_fire_precheck() != COMM_STATUS_OK) {
            Launcher_Stop();
            app_debug("FR abort gate r=%u\r\n", (unsigned)s_precheck_reason);
            return;
        }
        if (!FeedRun_Start()) {
            Launcher_Stop();
            return;
        }
        app_debug("FR on fd=%d pd=%d\r\n",
                  (int)FeedRun_GetFeederDuty(),
                  (int)FeedRun_GetPusherDuty());
    } else if ((uint32_t)(now_ms - s_feed_wait_ms) >=
               ROBOT_LAUNCH_READY_TIMEOUT_MS) {
        s_feed_pending = false;
        Launcher_Stop();
        app_debug("FR abort wait\r\n");
    }
}

#if ROBOT_FEED_PUSH_TEST
static void app_feed_push_test_abort(const char *why);
#endif

/* v2 载荷里的 int16 一律小端。 */
static int16_t app_payload_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint8_t app_handle_command(const CommFrame_t *frame, uint32_t now_ms,
                                  bool *ack_out)
{
    uint8_t status = COMM_STATUS_NOT_READY;
    bool send_ack = true;

    *ack_out = false;

    FireAuth_NoteCommand(frame->cmd);

    switch (frame->cmd) {
    case COMM_CMD_SET_SPIN:
        if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY; /* never change spin mid-shot */
        } else if (frame->arg >= (uint8_t)SPIN_MODE_COUNT) {
            status = COMM_STATUS_BAD_ARG;
        } else {
            status = Launcher_SetSpin((SpinMode_t)frame->arg)
                         ? COMM_STATUS_OK
                         : COMM_STATUS_REJECT;
        }
        break;

    case COMM_CMD_LAUNCH_DUTY:
        if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY; /* never change wheel speed mid-shot */
        } else if (!Launcher_SetCommonDuty((int16_t)((uint16_t)frame->arg * 10U))) {
            /* Out of the calibrated band. Refused rather than clamped, because a
             * clamp would flatten the spin differential instead of reporting. */
            status = COMM_STATUS_OUT_OF_RANGE;
        } else {
            status = COMM_STATUS_OK;
        }
        break;

    case COMM_CMD_CHASSIS_JOG: {
        int16_t left;
        int16_t right;
        uint32_t dur_ms;

        if (frame->len != 5U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (frame->src == COMM_SRC_GATEWAY) {
            status = COMM_STATUS_REJECT;   /* 网关只做桥，不能直接驱动机构 */
        } else if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY;
        } else if (frame->payload[4] == 0U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (s_jog_active ||
                   (s_jog_used &&
                    (uint32_t)(now_ms - s_jog_end_ms) <
                        ROBOT_CHASSIS_JOG_COOLDOWN_MS)) {
            /* 不叠加、不延长：一次语音只能触发一次固定时长的点动。 */
            status = COMM_STATUS_BUSY;
        } else {
            left = app_payload_i16(&frame->payload[0]);
            right = app_payload_i16(&frame->payload[2]);

            if (left > (int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS) {
                left = (int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS;
            }
            if (left < -(int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS) {
                left = -(int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS;
            }
            if (right > (int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS) {
                right = (int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS;
            }
            if (right < -(int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS) {
                right = -(int16_t)ROBOT_CHASSIS_JOG_MAX_MMPS;
            }

            dur_ms = (uint32_t)frame->payload[4] * 100U;
            if (dur_ms > ROBOT_CHASSIS_JOG_MAX_MS) {
                dur_ms = ROBOT_CHASSIS_JOG_MAX_MS;
            }

            Chassis_SetOpenLoop(
                (int16_t)((int32_t)left * 1000 / ROBOT_CHASSIS_NOMINAL_MMPS),
                (int16_t)((int32_t)right * 1000 / ROBOT_CHASSIS_NOMINAL_MMPS));
            s_jog_active = true;
            s_jog_used = true;
            s_jog_end_ms = now_ms + dur_ms;
            status = COMM_STATUS_OK;
            app_debug("CJ on L=%d R=%d t=%u\r\n", (int)left, (int)right,
                      (unsigned)dur_ms);
        }
        break;
    }

    case COMM_CMD_CHASSIS_VEL: {
        int16_t left;
        int16_t right;
        static uint32_t last_err_ms;

        /* 流式命令不回 ACK：10 Hz 的二进制 ACK 会灌进 App 的文本流。 */
        send_ack = false;

        if (frame->len != 4U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (frame->src == COMM_SRC_GATEWAY) {
            status = COMM_STATUS_REJECT;   /* 网关只做桥，不能直接驱动机构 */
        } else if (FireSeq_IsActive() || s_jog_active) {
            /* 发球中点动/摇杆都不许抢底盘；语音点动优先，摇杆这一帧丢掉
             * 也没关系，100 ms 后还有下一帧。 */
            status = COMM_STATUS_BUSY;
        } else {
            left = app_payload_i16(&frame->payload[0]);
            right = app_payload_i16(&frame->payload[2]);

            if (left > (int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS) {
                left = (int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS;
            }
            if (left < -(int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS) {
                left = -(int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS;
            }
            if (right > (int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS) {
                right = (int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS;
            }
            if (right < -(int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS) {
                right = -(int16_t)ROBOT_CHASSIS_VEL_MAX_MMPS;
            }

            /* 开环：和语音点动同一条路径。闭环的 counts/m 与 PI 增益还是
             * 占位值，手机推杆会推不动（目标只有个位数 counts），所以
             * ROBOT_ENC_COUNTS_PER_M 标定完成前先走开环。 */
            Chassis_SetOpenLoop(
                (int16_t)((int32_t)left * 1000 / ROBOT_CHASSIS_NOMINAL_MMPS),
                (int16_t)((int32_t)right * 1000 / ROBOT_CHASSIS_NOMINAL_MMPS));
            status = COMM_STATUS_OK;
        }

        if (status != COMM_STATUS_OK &&
            (uint32_t)(now_ms - last_err_ms) >= 1000U) {
            last_err_ms = now_ms;
            app_debug("CV reject=%u\r\n", (unsigned)status);
        }
        break;
    }

    case COMM_CMD_GIMBAL_JOG: {
        int16_t yaw_cdeg;
        int16_t pitch_cdeg;

        if (frame->len != 4U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (frame->src == COMM_SRC_GATEWAY) {
            status = COMM_STATUS_REJECT;
        } else if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY;   /* 发球中途不要改俯仰 */
        } else {
            yaw_cdeg = app_payload_i16(&frame->payload[0]);
            pitch_cdeg = app_payload_i16(&frame->payload[2]);
            if (yaw_cdeg != 0) {
                status = COMM_STATUS_BAD_ARG;   /* yaw 仍由自动瞄准负责 */
            } else if (pitch_cdeg == 0) {
                status = COMM_STATUS_BAD_ARG;
            } else {
                if (pitch_cdeg > ROBOT_AIM_MANUAL_PITCH_MAX_CDEG) {
                    pitch_cdeg = ROBOT_AIM_MANUAL_PITCH_MAX_CDEG;
                }
                if (pitch_cdeg < -ROBOT_AIM_MANUAL_PITCH_MAX_CDEG) {
                    pitch_cdeg = -ROBOT_AIM_MANUAL_PITCH_MAX_CDEG;
                }
                AimControl_NudgePitchCdeg(pitch_cdeg);
                status = COMM_STATUS_OK;
                app_debug("PJ %+d cdeg\r\n", (int)pitch_cdeg);
            }
        }
        break;
    }

    case COMM_CMD_FEED_RATE:
        /* 刚性管道机构的两路占空比固定在 ROBOT_FEED_RUN_*（再乘送球档位），
         * 继续回 OK 会让操作员以为改了参数，实际没有任何效果。 */
        status = Safety_IsEstop() ? COMM_STATUS_ESTOP : COMM_STATUS_REJECT;
        break;

    case COMM_CMD_FEED_LEVEL_NUDGE: {
        int16_t delta_pct;

        if (frame->len != 2U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (frame->src == COMM_SRC_GATEWAY) {
            status = COMM_STATUS_REJECT;
        } else {
            delta_pct = app_payload_i16(&frame->payload[0]);
            FeedRun_NudgeLevelPct(delta_pct);
            status = COMM_STATUS_OK;
            app_debug("FL %+d%% lvl=%u fd=%d pd=%d\r\n", (int)delta_pct,
                      (unsigned)FeedRun_GetLevelPct(),
                      (int)FeedRun_GetFeederDuty(),
                      (int)FeedRun_GetPusherDuty());
        }
        break;
    }

    case COMM_CMD_LAUNCH_DUTY_NUDGE: {
        int16_t delta_permille;

        if (frame->len != 2U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (frame->src == COMM_SRC_GATEWAY) {
            status = COMM_STATUS_REJECT;
        } else {
            delta_permille = app_payload_i16(&frame->payload[0]);
            Launcher_NudgeDutyOffset(delta_permille);
            status = COMM_STATUS_OK;
            app_debug("LO %+d off=%+d base=%d\r\n", (int)delta_permille,
                      (int)Launcher_GetDutyOffset(),
                      (int)Launcher_GetCommonDuty());
        }
        break;
    }

    case COMM_CMD_RESET_DEFAULTS:
        /* 只复位参数，不启停电机：旋球回不转球、基准回 600‰、手动偏移与
         * 送球档位归零、俯仰偏移归零。正在转的发射轮/送球保持原状态。 */
        if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else {
            (void)Launcher_SetSpin(SPIN_NONE);
            (void)Launcher_SetCommonDuty(ROBOT_LAUNCH_DUTY_PERMILLE);
            Launcher_ResetDutyOffset();
            FeedRun_ResetLevel();
            AimControl_ClearPitchOffset();
            FireAuth_Clear();
            app_feed_wait_cancel();   /* 参数复位后别再按旧参数把球送出去 */
            s_jog_active = false;
            s_jog_used = false;
            Chassis_Stop();
            status = COMM_STATUS_OK;
            app_debug("RS defaults spin=%u lvl=%u\r\n",
                      (unsigned)Launcher_GetMode(),
                      (unsigned)FeedRun_GetLevelPct());
        }
        break;

    case COMM_CMD_REPEAT:
        /* 语音「连发五球/十球」已删除。连发机构现在由「发射」常转 +
         * 「停止」接管，0x13 只回 REJECT，避免旧手持端误触发无人看守连发。 */
        status = Safety_IsEstop() ? COMM_STATUS_ESTOP : COMM_STATUS_REJECT;
        break;

    case COMM_CMD_FIRE: {
        FireAuth_Request_t req;
        req.kind = FIRE_AUTH_REQ_SHOT;
        req.count = 0U;
        req.period_ms = 0U;
        s_precheck_reason = APP_PR_NOT_RUN;

        if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY;
        } else if (!LinkGuard_FireAllowedEx(!Perception_IsVisionOnly())) {
            status = COMM_STATUS_LINK_LOSS;
        } else if (!LaunchMode_FirePermitted(now_ms)) {
            status = COMM_STATUS_REJECT;   /* table mode, not armed */
        } else if (FireAuth_CanRequest(frame->src)) {
            /* Voice: this is a request, not a shot. The precheck runs now so a
             * request that is certain to fail never opens a window. */
            status = app_fire_precheck();
            if (status == COMM_STATUS_OK) {
                FireAuth_Pend(frame->src, now_ms);
                status = COMM_STATUS_PENDING_CONFIRM;
            }
        } else if (FireAuth_MayFireNow(frame->src)) {
            status = app_execute_request(&req, now_ms);
        } else {
            status = COMM_STATUS_REJECT;   /* the gateway never fires */
        }
        /* 语音「发射要按好几次」的现场排查依据：每个 FIRE 都留一行结果。 */
        app_debug("FI src=%u st=%u r=%u\r\n",
                  (unsigned)frame->src, (unsigned)status,
                  (unsigned)s_precheck_reason);
        break;
    }

    case COMM_CMD_CONFIRM: {
        FireAuth_Request_t req;

        s_precheck_reason = APP_PR_NOT_RUN;
        if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY;
        } else if (!LinkGuard_FireAllowedEx(!Perception_IsVisionOnly())) {
            status = COMM_STATUS_LINK_LOSS;
        } else if (!LaunchMode_FirePermitted(now_ms)) {
            status = COMM_STATUS_REJECT;
        } else if (!FireAuth_TakeRequest(frame->src, now_ms, &req)) {
            /* No live request from this source: timed out, never made, or made
             * by someone else. Answer REJECT rather than staying silent —
             * silence is indistinguishable from packet loss and the remote
             * would keep retrying. */
            status = COMM_STATUS_REJECT;
        } else {
            /* The window is consumed either way; re-check the target, which may
             * have moved during those seconds. */
            status = app_execute_request(&req, now_ms);
        }
        app_debug("CF st=%u r=%u\r\n", (unsigned)status,
                  (unsigned)s_precheck_reason);
        break;
    }

    case COMM_CMD_TARGET_SELECT:
        if (frame->arg == 0U) {
            Perception_Override(0U);       /* back to first-locked-wins */
            status = COMM_STATUS_OK;
        } else if (Perception_HasTarget(frame->arg)) {
            Perception_Override(frame->arg);
            status = COMM_STATUS_OK;
        } else {
            /* Not a live target right now. The override is NOT stored: the
             * command means "lock on that one", so a silent no-op would be a
             * worse answer than telling the operator to try again. */
            status = COMM_STATUS_NOT_READY;
        }
        break;

    case COMM_CMD_DUAL_MODE: {
        bool dual = (frame->arg != 0U);

        if (FireSeq_IsActive() || Repeat_IsActive()) {
            status = COMM_STATUS_BUSY;
        } else {
            Perception_SetDualMode(dual);
            K230_SendMode(dual);
            status = COMM_STATUS_OK;
        }
        break;
    }

    case COMM_CMD_SWITCH_TARGET:
        if (FireSeq_IsActive() || Repeat_IsActive()) {
            status = COMM_STATUS_BUSY;
        } else {
            /* Both modes mean "start over": drop every candidate and let K230
             * re-acquire the biggest people in frame -- one in single mode, two
             * in dual mode. The new subjects must earn dwell and lidar
             * confirmation from scratch; nothing is inherited.
             *
             * 双人模式下两个目标的瞄准对调由 Perception_Task 按
             * ROBOT_PERC_DUAL_ROTATE_MS 自行完成，不经过这里，也不通知
             * K230 —— 每次 ICAN,SW 都会让 K230 丢弃轨迹重新捕获。 */
            Perception_ClearTargets();
            K230_SendSwitch();
            status = COMM_STATUS_OK;
        }
        break;

    case COMM_CMD_FEED_RUN:
        /* 送球两路同步启停。停止用 arg=0 或 0x30 STOP；启动只允许来自
         * 手机/语音/台架。网关本身只做桥，不能直接驱动机构。 */
        if (Safety_IsEstop()) {
            status = COMM_STATUS_ESTOP;
        } else if (frame->src == COMM_SRC_GATEWAY) {
            status = COMM_STATUS_REJECT;
        } else if (frame->arg > 1U) {
            status = COMM_STATUS_BAD_ARG;
        } else if (frame->arg == 1U) {
            if (FeedRun_Start()) {
                app_debug("FR on fd=%d pd=%d\r\n",
                          (int)FeedRun_GetFeederDuty(),
                          (int)FeedRun_GetPusherDuty());
                status = COMM_STATUS_OK;
            } else {
                status = COMM_STATUS_ESTOP;
            }
        } else {
            if (FeedRun_Stop()) {
                app_debug("FR off stop\r\n");
            }
            status = COMM_STATUS_OK;
        }
        break;

    case COMM_CMD_MODE_SET:
        if (FireSeq_IsActive()) {
            status = COMM_STATUS_BUSY;
        } else {
            status = LaunchMode_Set((LaunchMode_t)frame->arg, now_ms);
        }
        break;

    case COMM_CMD_TABLE_ARM:
        if (frame->arg == 0U) {
            LaunchMode_Disarm();
            status = COMM_STATUS_OK;
        } else {
            status = LaunchMode_Arm(now_ms) ? COMM_STATUS_OK
                                            : COMM_STATUS_REJECT;
        }
        break;

    case COMM_CMD_STOP:
        Repeat_Stop();
        app_feed_wait_cancel();   /* 还没到速的发射一并作废 */
        Launcher_Stop();     /* 停发射轮，但保留旋球/基准/偏移参数 */
        FireSeq_Stop();
        if (FeedRun_Stop()) {
            app_debug("FR off stop\r\n");
        }
#if ROBOT_FEED_PUSH_TEST
        app_feed_push_test_abort("stop");
#endif
        Chassis_Stop();      /* "stop" has to mean the whole machine */
        s_jog_active = false;
        s_jog_used = false;  /* 「停止」后允许立刻再来一次点动 */
        FireAuth_Clear();    /* 待确认的发射请求一并作废 */
        status = COMM_STATUS_OK;
        break;

    case COMM_CMD_RESET_ESTOP:
        if (Safety_Reset()) {
            /* 回零失败/掉线后的故障也在这里给一次重新回零的机会。
             * FIRE 仍然要等 h=1，故障清除不等于允许发射。 */
            Yaw_ClearFault();
            status = COMM_STATUS_OK;
        } else {
            status = COMM_STATUS_ESTOP;
        }
        break;

    case COMM_CMD_HEARTBEAT:
        status = COMM_STATUS_OK;
        break;

    case COMM_CMD_QUERY:
        app_send_telemetry(COMM_CMD_QUERY_RESP, frame->src, frame->seq, now_ms);
        send_ack = false;
        break;

    default:
        break;
    }

    if (send_ack) {
        *ack_out = true;
    }
    return status;
}

/* ------------------------------------------------------- duplicate ACKs -- */

/* 重传帧不能一律回 OK。首次 FIRE 若因急停/失联被拒，重发收到 OK 会让
 * 操作员以为球已经发出去。这里按 (src, seq) 记住上一次真正执行的状态码，
 * 重发命中就原样回放。缓存只有 8 条：被顶掉时按实时状态回答，仍然不撒谎。 */
#define APP_ACK_CACHE_N 8U

typedef struct {
    bool    valid;
    uint8_t src;
    uint8_t seq;
    uint8_t status;
} AppAckCacheEntry_t;

static AppAckCacheEntry_t s_ack_cache[APP_ACK_CACHE_N];
static uint8_t s_ack_cache_next;

static void app_ack_cache_put(uint8_t src, uint8_t seq, uint8_t status)
{
    uint8_t i;

    for (i = 0U; i < APP_ACK_CACHE_N; i++) {
        if (s_ack_cache[i].valid && s_ack_cache[i].src == src &&
            s_ack_cache[i].seq == seq) {
            s_ack_cache[i].status = status;
            return;
        }
    }

    s_ack_cache[s_ack_cache_next].valid = true;
    s_ack_cache[s_ack_cache_next].src = src;
    s_ack_cache[s_ack_cache_next].seq = seq;
    s_ack_cache[s_ack_cache_next].status = status;
    s_ack_cache_next = (uint8_t)((s_ack_cache_next + 1U) % APP_ACK_CACHE_N);
}

static bool app_ack_cache_get(uint8_t src, uint8_t seq, uint8_t *status)
{
    uint8_t i;

    for (i = 0U; i < APP_ACK_CACHE_N; i++) {
        if (s_ack_cache[i].valid && s_ack_cache[i].src == src &&
            s_ack_cache[i].seq == seq) {
            *status = s_ack_cache[i].status;
            return true;
        }
    }
    return false;
}

static uint8_t app_dup_status(const CommFrame_t *frame, uint32_t now_ms)
{
    /* 缓存未命中（上电初期的重发、或条目已被顶掉）：按当前状态给结论。 */
    if (Safety_IsEstop()) {
        return COMM_STATUS_ESTOP;
    }
    if (frame->cmd == COMM_CMD_FIRE &&
        FireAuth_ConfirmMatches(frame->src, now_ms)) {
        return COMM_STATUS_PENDING_CONFIRM;
    }
    if (LinkGuard_CommandLinkLost()) {
        return COMM_STATUS_LINK_LOSS;
    }
    if (frame->cmd == COMM_CMD_FIRE && !Launcher_IsEnabled() &&
        !s_feed_pending) {
        return COMM_STATUS_REJECT;   /* 那次发射并没有真正启动 */
    }
    return COMM_STATUS_OK;
}

/* --------------------------------------------------------- link watchdog -- */

static void app_link_guard_apply(void)
{
    if (Safety_IsEstop() || LinkGuard_CommandLinkLost()) {
        FireAuth_Clear();   /* a pending voice request must not survive these */
        app_feed_wait_cancel();  /* nor may a shot still waiting for wheel speed */
        Repeat_Stop();      /* and neither must an unattended burst */
        if (s_jog_active) {
            s_jog_active = false;
            Chassis_Stop();
            app_debug("CJ abort\r\n");
        }
    }

    if (LinkGuard_CommandLinkLost()) {
        if (!s_link_lost) {
            s_link_lost = true;
            FireSeq_Stop();
            /* 失联时必须把常转的发射轮停掉；送球由 FeedRun_Task 停。
             * 参数保留，链路恢复后不会自己重转，要再说一次「发射」。 */
            Launcher_Stop();
            Chassis_Stop();
        }
        return;
    }

    s_link_lost = false;

    if (!LinkGuard_MotionAllowed() && !s_jog_active) {
        /* 语音点动自带 ≤1 s 硬上限，不需要 200 ms 速度死区兜底；
         * 其余来源（未来的持续速度流）仍按死区停车。 */
        Chassis_Stop();
    }
}

/* A shot that never gets its wheels leaves no trace on the wire; say so. */
static void app_report_shot_abort(void)
{
    if (!FireSeq_LastAborted()) {
        s_shot_aborted_reported = false;
        return;
    }
    if (!s_shot_aborted_reported) {
        s_shot_aborted_reported = true;
        app_debug("shot aborted: wheels not ready\r\n");
    }
}

/* ----------------------------------------------------------------- debug -- */

/* ★ 一次性诊断：把驱动器方向最近 48 个收/发字节原样打出来。
 *   拼帧逻辑靠功能码猜帧长，猜错时我们看到的"帧"可能是拼出来的假象。
 *   这两条绕开拼帧，直接给出线上真实字节；收发一起看还能分辨 RX 上到底是
 *   驱动器应答，还是我们自己的轮询回显。 */
static void app_debug_hex(const char *tag, const uint8_t *p, uint8_t n)
{
    char line[YAW_CAP_LEN * 3U + 32U];
    uint16_t pos;
    uint8_t i;

    pos = (uint16_t)snprintf(line, sizeof(line), "%s n=%u:", tag, (unsigned)n);
    for (i = 0U; i < n && (uint32_t)pos + 4U < (uint32_t)sizeof(line); i++) {
        pos += (uint16_t)snprintf(&line[pos], sizeof(line) - pos, " %02X",
                                  (unsigned)p[i]);
    }
    app_debug("%s\r\n", line);
}

static void app_debug_yaw_capture(uint32_t now_ms)
{
    const uint8_t *rx = NULL;
    const uint8_t *tx = NULL;
    uint8_t nr = Yaw_GetCapture(&rx);
    uint8_t nt = Yaw_GetTxCapture(&tx);

    app_debug("YRAW t=%lu rx_total=%lu\r\n", (unsigned long)now_ms,
              (unsigned long)Yaw_GetRxTotal());
    if (rx != NULL) {
        app_debug_hex("YR", rx, nr);
    }
    if (tx != NULL) {
        app_debug_hex("YT", tx, nt);
    }
}

#if ROBOT_SERVO_SWEEP_TEST
/**
 * @brief  台架自检：让发射云台俯仰在行程内慢速往返扫。
 *
 * 只在 ROBOT_SERVO_SWEEP_TEST=1 时参与编译。它**绕过**目标判断和弹道表，
 * 直接改舵机目标角，所以空弹道表、没有 K230 也能动起来。
 *
 * 判读方法（配合调试行的 `S目标/当前/脉宽`）：
 *   - 三组数都在变、舵机也在动  → 固件和硬件都正常，问题在弹道表/感知
 *   - 数在变、舵机不动          → 信号线/6V 供电/机械干涉，查硬件
 *   - 数不动                    → 这个编译开关没生效（固件没烧进去）
 */
static void app_servo_sweep(uint32_t now_ms)
{
    uint32_t span = ROBOT_SERVO_SWEEP_PERIOD_MS;
    uint32_t phase = (now_ms % span) * 2U;   /* 0..2span 的三角波 */
    float t;
    float deg;

    if (phase > span) {
        phase = (span * 2U) - phase;         /* 回程 */
    }
    t = (float)phase / (float)span;
    deg = ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG +
          t * (ROBOT_SERVO_GIMBAL_PITCH_MAX_DEG - ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG);
    (void)Servo_SetAngle(SERVO_GIMBAL_PITCH, deg);
}
#endif /* ROBOT_SERVO_SWEEP_TEST */

#if ROBOT_SERVO_STEP_TEST
/**
 * @brief 台架台阶测试：每个目标角保持 STEP_PERIOD_MS，方便量物理角度。
 * 顺序：+15 / +13 / +10 / +5 / 0 / -5。
 */
static void app_servo_step(uint32_t now_ms)
{
    static const float k_deg[] = { 20.0f, 15.0f, 10.0f, 5.0f, 2.0f, 0.0f };
    uint32_t idx = (now_ms / ROBOT_SERVO_STEP_PERIOD_MS) %
                   (uint32_t)(sizeof(k_deg) / sizeof(k_deg[0]));

    (void)Servo_SetAngle(SERVO_GIMBAL_PITCH, k_deg[idx]);
}
#endif /* ROBOT_SERVO_STEP_TEST */

#if ROBOT_LIDAR_TILT_SWEEP_TEST
/**
 * @brief  台架自检：让**雷达俯仰舵机**在行程内慢速往返扫。
 *
 * 目的：人站在车前，找到"扫描面正好切到腰部"的仰角。
 * 判读 B11 的 `snz/sin/smin`：
 *   扫到人身上时 sin 会明显变大、smin 落到人所在的距离；
 *   扫到地面时 smin 很小（<1 m，被 min_dist 滤掉）；
 *   扫到墙上时 smin 是墙面距离但簇大且远。
 *
 * ★ 本函数只在 ROBOT_LIDAR_TILT_SWEEP_TEST=1 时参与编译，而且此时
 *   App_Loop **不再调用 AimControl_Task**（它会按 ROBOT_LIDAR_TILT_MODE
 *   每拍写到扫描角/中位），由本函数独占雷达仰角目标，扫掠结束后统一调一次
 *   Servo_Task。所以 ROBOT_LIDAR_TILT_CALIB 是 1 还是 0 都不影响扫掠。
 */
static void app_lidar_tilt_sweep(uint32_t now_ms)
{
    uint32_t span = ROBOT_LIDAR_TILT_SWEEP_PERIOD_MS;
    uint32_t phase = (now_ms % span) * 2U;   /* 0..2span 的三角波 */
    float t;
    float deg;

    if (span == 0U) {
        return;
    }
    if (phase > span) {
        phase = (span * 2U) - phase;         /* 回程 */
    }
    t = (float)phase / (float)span;
    deg = ROBOT_SERVO_LIDAR_TILT_MIN_DEG +
          t * (ROBOT_SERVO_LIDAR_TILT_MAX_DEG - ROBOT_SERVO_LIDAR_TILT_MIN_DEG);
    (void)Servo_SetAngle(SERVO_LIDAR_TILT, deg);
}
#endif /* ROBOT_LIDAR_TILT_SWEEP_TEST */

#if ROBOT_FEED_PUSH_TEST
/* ---- 送球机构台架首次上电自检 ------------------------------------------
 * 顺序：停 1 s → 供弹正转 → 停 →（可选）供弹反转 → 推球点动 → 停
 *      →（可选）推球反转 → 完成。每进入一个阶段打印一行 FT。
 * 只在 ROBOT_FEED_PUSH_TEST=1 时参与编译。急停和 0x30 STOP 都会中止，
 * 中止后不会自动恢复。命令链路失联**不**中止：台架上可以只接 F407 和
 * 调试口，不接网关。 */
enum {
    FT_IDLE = 0,
    FT_FEED_FWD,
    FT_FEED_PAUSE,
    FT_FEED_REV,
    FT_FEED_REV_PAUSE,
    FT_PUSH_FWD,
    FT_PUSH_PAUSE,
    FT_PUSH_REV,
    FT_PUSH_REV_PAUSE,
    FT_DONE,
    FT_ABORT
};

static uint8_t  s_ft_phase;
static uint32_t s_ft_t0;
static bool     s_ft_abort;

static void app_feed_push_outputs(int16_t feeder, int16_t pusher)
{
    if (feeder == 0) {
        Feeder_Stop();
    } else {
        Feeder_SetDuty(feeder);
    }
    if (pusher == 0) {
        Pusher_Stop();
    } else {
        Pusher_SetDuty(pusher);
    }
}

static void app_feed_push_enter(uint8_t phase, uint32_t now_ms,
                                int16_t feeder, int16_t pusher)
{
    s_ft_phase = phase;
    s_ft_t0 = now_ms;
    app_feed_push_outputs(feeder, pusher);
    app_debug("FT ph=%u fd=%d pd=%d\r\n",
              (unsigned)phase, (int)feeder, (int)pusher);
    if (phase == FT_DONE) {
        app_debug("FT done\r\n");
    }
}

static void app_feed_push_test_abort(const char *why)
{
    if (s_ft_abort) {
        return;
    }
    s_ft_abort = true;
    s_ft_phase = FT_ABORT;
    Feeder_Stop();
    Pusher_Stop();
    app_debug("FT abort %s\r\n", why);
}

static void app_feed_push_test_init(uint32_t now_ms)
{
    s_ft_abort = false;
    s_ft_phase = FT_IDLE;
    s_ft_t0 = now_ms;
    Feeder_Stop();
    Pusher_Stop();
    app_debug("FT ph=0 fd=0 pd=0\r\n");
}

static void app_feed_push_test(uint32_t now_ms)
{
    uint32_t el;

    if (s_ft_abort) {
        return;
    }
    if (Safety_IsEstop()) {
        app_feed_push_test_abort("estop");
        return;
    }

    el = now_ms - s_ft_t0;
    switch (s_ft_phase) {
    case FT_IDLE:
        if (el >= 1000U) {
            app_feed_push_enter(FT_FEED_FWD, now_ms,
                                ROBOT_FEED_TEST_DUTY, 0);
        }
        break;

    case FT_FEED_FWD:
        if (el >= ROBOT_FEED_TEST_MS) {
            app_feed_push_enter(FT_FEED_PAUSE, now_ms, 0, 0);
        }
        break;

    case FT_FEED_PAUSE:
        if (el >= ROBOT_FEED_PUSH_PAUSE_MS) {
#if ROBOT_FEED_TEST_REV_MS > 0
            app_feed_push_enter(FT_FEED_REV, now_ms,
                                -ROBOT_FEED_TEST_DUTY, 0);
#else
            app_feed_push_enter(FT_PUSH_FWD, now_ms,
                                0, ROBOT_PUSH_TEST_DUTY);
#endif
        }
        break;

    #if ROBOT_FEED_TEST_REV_MS > 0
    case FT_FEED_REV:
        if (el >= ROBOT_FEED_TEST_REV_MS) {
            app_feed_push_enter(FT_FEED_REV_PAUSE, now_ms, 0, 0);
        }
        break;

    case FT_FEED_REV_PAUSE:
        if (el >= ROBOT_FEED_PUSH_PAUSE_MS) {
            app_feed_push_enter(FT_PUSH_FWD, now_ms,
                                0, ROBOT_PUSH_TEST_DUTY);
        }
        break;
#endif

    case FT_PUSH_FWD:
        if (el >= ROBOT_PUSH_TEST_MS) {
            app_feed_push_enter(FT_PUSH_PAUSE, now_ms, 0, 0);
        }
        break;

    case FT_PUSH_PAUSE:
        if (el >= ROBOT_FEED_PUSH_PAUSE_MS) {
#if ROBOT_PUSH_TEST_REV_MS > 0
            app_feed_push_enter(FT_PUSH_REV, now_ms,
                                0, -ROBOT_PUSH_TEST_DUTY);
#else
            app_feed_push_enter(FT_DONE, now_ms, 0, 0);
#endif
        }
        break;

    #if ROBOT_PUSH_TEST_REV_MS > 0
    case FT_PUSH_REV:
        if (el >= ROBOT_PUSH_TEST_REV_MS) {
            app_feed_push_enter(FT_PUSH_REV_PAUSE, now_ms, 0, 0);
        }
        break;

    case FT_PUSH_REV_PAUSE:
        if (el >= ROBOT_FEED_PUSH_PAUSE_MS) {
            app_feed_push_enter(FT_DONE, now_ms, 0, 0);
        }
        break;
#endif

    case FT_DONE:
#if ROBOT_FEED_PUSH_REPEAT
        if (el >= 2000U) {
            app_feed_push_enter(FT_IDLE, now_ms, 0, 0);
        }
#endif
        break;

    default:
        break;
    }
}
#endif /* ROBOT_FEED_PUSH_TEST */

static void app_debug_print(uint32_t now_ms, uint8_t part)
{
    float dist_m = 0.0f;
    float angle_deg = 0.0f;
    uint16_t bins = 0U;
    uint8_t region = 0xFFU;
    uint32_t age = 0U;
    bool lidar_ok = LidarApp_GetTarget(&dist_m, &angle_deg, &bins);
    bool k230_ok = K230_GetRegion(&region, &age);
    PerceptionTarget_t pt;
    bool have_pt = Perception_GetPrimary(&pt);
    /* 雷达链路诊断计数：这三个数的**相对变化**能直接定位故障类型
     *   bytes 涨、ok 不涨  → 收到字节但全是坏包（接线/共地/波特率）
     *   bytes 完全不动      → 一个字节都没收到（DMA 停了 / TX-RX 反了）
     *   ok 涨但 L0          → 包是好的，聚类把目标丢了（波束角度 / BIN 阈值） */
    uint32_t lid_ok = 0U;
    uint32_t lid_bad = 0U;
    uint32_t lid_bytes = 0U;
    LidarApp_GetStats(&lid_ok, &lid_bad, &lid_bytes);
    /* K230 行协议计数：ok 涨 = 新协议的行在进来（心跳或轨迹）；
     * bad 涨 = 校验/格式错；两者都不动 = 线上一个字节都没有。
     * tk 是最近一条轨迹行里的目标数（0 = 只有心跳，或目标丢了）。
     * ★ 旧单字符协议不产生轨迹，所以 `K1` 不等于 `tk>0`。 */
    uint8_t ktracks = 0U;
    uint32_t ktrack_age = 0U;
    (void)K230_GetTracks(NULL, &ktracks, &ktrack_age);


    /* ★ 行首的 "B10" 是版本标记，用来确认板子上跑的到底是不是这一版固件。
     *   看到行首不是 B10 → 烧的还是老固件。
     *   确认无误后可以删掉，删掉时记得把 buf 长度算回去。 */
    if (part == 0U) {
        app_debug("B10 L%d d=%dmm a=%dd b=%u | K%d r=%u age=%lu | k%lu/%lu T%u ta=%lu | sp=%u fire=%u es=%u md=%u ar=%u cf=%u rp=%u fr=%u fd=%u pd=%u lv=%u | c%lu v%lu p%lu | e=%d/%d | P%d i%u b%d r%d v%d | dm=%u t%u | SY%d/%d | S%u/%u | R%lu/%lu/%lu | rx=%lu tf=%lu\r\n",
                  lidar_ok ? 1 : 0,
                  (int)(dist_m * 1000.0f),
                  (int)(angle_deg * 10.0f),
                  bins,
                  k230_ok ? 1 : 0, region, (unsigned long)age,
                  (unsigned long)K230_GetLinesOk(),
                  (unsigned long)K230_GetLinesBad(), (unsigned)ktracks,
                  (unsigned long)ktrack_age,
                  (unsigned)Launcher_GetMode(), Launcher_IsEnabled() ? 1U : 0U,
                  Safety_IsEstop() ? 1U : 0U,
                  (unsigned)LaunchMode_Get(), LaunchMode_IsArmed(now_ms) ? 1U : 0U,
                  FireAuth_IsPending(now_ms) ? 1U : 0U,
                  (unsigned)Repeat_Remaining(),
                  FeedRun_IsOn() ? 1U : 0U,
                  (unsigned)FeedRun_GetFeederDuty(),
                  (unsigned)FeedRun_GetPusherDuty(),
                  (unsigned)FeedRun_GetLevelPct(),
                  (unsigned long)LinkGuard_CommandSilenceMs(),
                  (unsigned long)LinkGuard_VelocitySilenceMs(),
                  (unsigned long)LinkGuard_PerceptionSilenceMs(),
                  Chassis_GetLeftSpeed(), Chassis_GetRightSpeed(),
                  have_pt ? 1 : 0,
                  have_pt ? (unsigned)pt.id : 0U,
                  have_pt ? (int)(pt.bearing_deg * 10.0f) : 0,
                  have_pt ? (int)(pt.range_m * 100.0f) : 0,
                  have_pt ? (int)(pt.vert * 100.0f) : 0,
                  Perception_GetDualMode() ? 1U : 0U,
                  (unsigned)Perception_Count(),
                  (int)(Yaw_GetTargetDeg() * 10.0f),
                  (int)(Yaw_GetMeasuredDeg() * 10.0f),
                  (unsigned)Servo_GetTargetPulseUs(SERVO_GIMBAL_PITCH),
                  (unsigned)Servo_GetPulseUs(SERVO_GIMBAL_PITCH),
                  (unsigned long)lid_ok, (unsigned long)lid_bad,
                  (unsigned long)lid_bytes,
                  (unsigned long)Comm_RxBytes(),
                  (unsigned long)Comm_TextFrames());
    }

    /* B11：雷达原始栅格统计。B10 的 L 只报"最终目标"，为 0 时看不出
     * 是哪一层丢的；这一行把它拆开：
     *   sc 不涨        → 一圈都没结算（圈首包没来 / tick 超时清圈）
     *   nz=0           → 整圈没有任何回波（雷达没转 / 数据没进 bins）
     *   nz>0 但 in=0   → 回波全被 min/max 距离或 flag 2/3 滤掉
     *   in>0 但 rc=0   → 有有效点，但聚类时没凑够 min_cluster_bins */
    if (part == 2U) {
        LidarRingStats_t st;

        LidarApp_GetRingStats(&st);
        app_debug("B11 sc=%lu rc=%u nz=%u in=%u f=%u dmin=%u dmax=%u "
                  "n0=%u n9=%u | snz=%u sin=%u smin=%u t=%u "
                  "| T%d/%d/%u | SV%lu dt=%lu\r\n",
                  (unsigned long)st.scans, (unsigned)st.clusters,
                  (unsigned)st.nonzero, (unsigned)st.inrange,
                  (unsigned)st.flag23, (unsigned)st.min_mm,
                  (unsigned)st.max_mm, (unsigned)st.near, (unsigned)st.far,
                  (unsigned)st.sector_nz, (unsigned)st.sector_in,
                  (unsigned)st.sector_min_mm, (unsigned)bins,
                  (int)(Servo_GetTargetDeg(SERVO_LIDAR_TILT) * 10.0f),
                  (int)(Servo_GetAngleDeg(SERVO_LIDAR_TILT) * 10.0f),
                  (unsigned)Servo_GetPulseUs(SERVO_LIDAR_TILT),
                  (unsigned long)Servo_GetTaskCalls(),
                  (unsigned long)Servo_GetLastDtMs());
    }

    /* B12：候选内部状态。B10 的 P 只报"已确认"，看不出卡在哪一关：
     *   st 不涨      → 方位稳定（只供诊断，不再挡住瞄准）
     *   ok 不涨      → 雷达没锁住：bins 上报为 0，发球会被拒；跟随照常
     *     qb=0..3 且 qa 与 B10 的 a 差 >8° → 窗口开错角度（坐标/符号）
     *     qb≥4 但 ok=0                      → 探针节拍与 bins_last 不同步 */
    if (part == 1U) {
        PerceptionCandidateDbg_t d0;
        PerceptionCandidateDbg_t d1;

        (void)Perception_GetCandidateDbg(0U, &d0);
        (void)Perception_GetCandidateDbg(1U, &d1);
        app_debug("B12 C0 n%d i%u h%u a%lu b%d st%u ok%u r%d qa%d qb%u | "
                  "C1 n%d i%u h%u a%lu b%d st%u ok%u r%d qa%d qb%u\r\n",
                  d0.used ? 1 : 0,
                  d0.used ? (unsigned)d0.id : 0U,
                  d0.used ? (unsigned)d0.hits : 0U,
                  d0.used ? (unsigned long)(now_ms - d0.last_ms) : 0UL,
                  d0.used ? (int)(d0.bearing_deg * 10.0f) : 0,
                  d0.used ? (unsigned)d0.stable : 0U,
                  d0.used ? (unsigned)d0.radar_ok : 0U,
                  d0.used ? (int)(d0.range_m * 100.0f) : 0,
                  d0.used ? (int)(d0.probe_deg * 10.0f) : 0,
                  d0.used ? (unsigned)d0.probe_bins : 0U,
                  d1.used ? 1 : 0,
                  d1.used ? (unsigned)d1.id : 0U,
                  d1.used ? (unsigned)d1.hits : 0U,
                  d1.used ? (unsigned long)(now_ms - d1.last_ms) : 0UL,
                  d1.used ? (int)(d1.bearing_deg * 10.0f) : 0,
                  d1.used ? (unsigned)d1.stable : 0U,
                  d1.used ? (unsigned)d1.radar_ok : 0U,
                  d1.used ? (int)(d1.range_m * 100.0f) : 0,
                  d1.used ? (int)(d1.probe_deg * 10.0f) : 0,
                  d1.used ? (unsigned)d1.probe_bins : 0U);
    }

    /* B13：雷达一圈在哪些方位真的看到了东西（角度直方图）。
     * 与 B10 的 L1 a、B12 的 qa 同一坐标帧（相对车头正前，已加
     * ROBOT_LIDAR_FORWARD_OFFSET_DEG）。每个 10° 楔形就是一次
     * LidarApp_GetWindow，语义与感知关联窗一致（最近一团 + 600 mm），
     * 打印 "角度:回波数/距离mm"。
     *   n=0        → 这个 10° 楔形里没有 1–4 m 的有效回波
     *   明显偏移   → 雷达机械零点（ROBOT_LIDAR_FORWARD_OFFSET_DEG）要补
     *   qa 与最强楔形差 >8° → 关联窗没开在人身上（坐标帧/符号）
     * ★ 覆盖 −40..+40，含固件扇区外的 ±30–40，用来判断零点是否偏出扇区。 */
    if (part == 2U) {
        char line[192];
        int n = 0;
        int i;

        n = snprintf(line, sizeof(line), "B13 W");
        for (i = -4; i <= 4; ++i) {
            float c = (float)i * 10.0f;
            float r = 0.0f;
            uint16_t b = 0U;

            (void)LidarApp_GetWindow(c, 5.0f, &r, &b, NULL);
            n += snprintf(line + n, sizeof(line) - (size_t)n,
                          " %+d:%u/%u", (int)c, (unsigned)b,
                          (unsigned)(r * 1000.0f));
        }
        app_debug("%s\r\n", line);
    }

    /* B14：底盘标定行。E 是上电以来的累计计数（手转输出轴看差值算
     * counts/rev），tgt 是当前闭环目标（每 10 ms 计数）。
     * 跟随情况看 B10 的 e=（每周期实测增量），不要扩 B10。 */
    if (part == 3U) {
        app_debug("B14 E=%ld/%ld tgt=%d/%d\r\n",
                  (long)Chassis_GetTotalLeft(), (long)Chassis_GetTotalRight(),
                  (int)Chassis_GetTargetLeft(), (int)Chassis_GetTargetRight());
    }
}

/* The stepper driver owns its framing; it only needs a way to put bytes on the
 * wire. Keeping the transport in bsp_uart means the module stays testable. */
static void app_yaw_send(const uint8_t *data, uint16_t len)
{
    BSP_UART_Send(BSP_UART_STEPPER, data, len);
}

void App_Init(uint32_t now_ms)
{
    BSP_PWM_Init();
    BSP_GPIO_Init();
    BSP_Encoder_Init();
    BSP_UART_Init();

    Launcher_Init();
    Chassis_Init();
    Pusher_Init();
    Safety_Init();
    Safety_Task(now_ms);   /* 上电时已经按住的急停要在任何动作前锁存 */

    K230_Init();
    Comm_Init();
    LinkGuard_Init(now_ms);
    FeedRun_Init(now_ms);
    LaunchMode_Init(now_ms);
    FireSeq_Init();
    FireAuth_Init(now_ms);
    Repeat_Init();
    Perception_Init(app_range_query, NULL, now_ms);

    /* 偏航当前是普通舵机（yaw_servo.c，TIM9_CH2/PE6）：没有位置回读，
     * 上电就视为已在中位，不需要回零。app_yaw_send 只服务于仍留在磁盘上、
     * 但未参与构建的步进实现；舵机后端会忽略这个函数。 */
    Yaw_Init(app_yaw_send, now_ms);

    AimControl_Init(now_ms);

    s_link_lost = true;      /* nothing has been heard yet: stay latched */
    s_shot_aborted_reported = false;
    s_telem_seq = 0U;

    LidarApp_Init(now_ms);

    app_debug("\r\nF407 ICAN launcher boot\r\n");
    /* 复位原因：排查"跑着跑着自己重启"。IWDG 优先判——IWDG 复位时
     * PINRST 也会置位，先查它才不会把看门狗误判成 NRST 被拉低。 */
    {
        const char *rst = "?";

        if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
            rst = "IWDG";
        } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) {
            rst = "WWDG";
        } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) {
            rst = "LPWR";
        } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
            rst = "SFT";
        } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) {
            rst = "POR";
        } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
            rst = "PIN";
        }
        app_debug("reset: %s\r\n", rst);
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }
    app_debug("pinmap: TIM3 tracks, TIM8 launcher, TIM10 feed, TIM11 pusher\r\n");
#if ROBOT_DEBUG_ENABLE
    app_debug_pending_cfg();
#endif
#if ROBOT_FEED_PUSH_TEST
    app_feed_push_test_init(now_ms);
    app_debug("FT mode: feed/push bench, wheels OFF\r\n");
#endif
}

void App_Loop(uint32_t now_ms)
{
    static uint32_t t1;
    static uint32_t t10;
    static uint32_t t200;
    static uint32_t tapptext;
    static bool     app_text_dirty;
    static uint32_t tdebug_b10;
    static uint32_t tdebug_b12;
    static uint32_t tdebug_ring;
    static uint32_t tdebug_b14;
    static bool     dbg_started;
    static uint32_t tcap;
    static uint8_t cap_done;

    if ((uint32_t)(now_ms - t1) >= 1U) {
        t1 = now_ms;
        Safety_Task(now_ms);
    }

    if ((uint32_t)(now_ms - t10) >= 10U) {
        t10 = now_ms;

        LinkGuard_Task(now_ms);

        LidarApp_Poll(now_ms);
        if (K230_Poll(now_ms)) {
            LinkGuard_NotePerception(now_ms);
            Perception_OnK230(now_ms);
        }
        Perception_Task(now_ms);

        {
            /* 舵机后端会丢弃这些字节；读出来是为了不让串口缓冲一直积压。
             * 如果换回步进实现，Yaw_FeedByte 就会真正解析应答帧。 */
            uint8_t b;
            while (BSP_UART_ReadByte(BSP_UART_STEPPER, &b)) {
                Yaw_FeedByte(b, now_ms);
            }
        }
        Yaw_Task(now_ms);

#if (ROBOT_SERVO_SWEEP_TEST || ROBOT_SERVO_STEP_TEST || ROBOT_LIDAR_TILT_SWEEP_TEST)
        /* ★ 台架自检时**不能再调 AimControl_Task**：它每拍都会把俯仰目标
         *   改回默认角、把雷达仰角改回 HOLD_DEG，而 Servo_Task 就在它内部
         *   执行。扫掠函数排在它后面时，目标只写进去、下一拍立刻被覆盖，
         *   Servo_Task 永远只看到 AimControl 的固定值 —— 实测表现就是
         *   "T 目标在扫、实际角度恒为 0"。所以自检模式下由扫掠独占目标，
         *   并在最后自己调一次 Servo_Task。
         *   急停时仍走正常路径，保证偏航能停住。 */
        if (Safety_IsEstop()) {
            AimControl_Task(now_ms);
        } else {
#if ROBOT_SERVO_SWEEP_TEST
            app_servo_sweep(now_ms);
#endif
#if ROBOT_SERVO_STEP_TEST
            app_servo_step(now_ms);
#endif
#if ROBOT_LIDAR_TILT_SWEEP_TEST
            app_lidar_tilt_sweep(now_ms);
#endif
            Servo_Task(now_ms);
        }
#else
        AimControl_Task(now_ms);
#endif

        {
            CommFrame_t frame;
            bool dup = false;
            uint8_t guard = 0U;
            while (guard++ < APP_COMM_FRAME_BURST &&
                   Comm_Poll(&frame, now_ms, &dup)) {
                LinkGuard_NoteCommand(frame.cmd, now_ms);
                if (dup) {
                    /* Already executed inside the dedup window: answer with
                     * the outcome the first attempt actually produced. A blind
                     * OK would fake a rejected FIRE, and a voice FIRE still
                     * waiting for confirmation must keep saying so. */
                    uint8_t st;

                    if (!app_ack_cache_get(frame.src, frame.seq, &st)) {
                        st = app_dup_status(&frame, now_ms);
                    }
                    /* 留一行证据：重发被吃掉说明链路在丢 ACK，命令本身没执行。 */
                    app_debug("DUP cmd=0x%02X seq=%u st=%u\r\n",
                              (unsigned)frame.cmd, (unsigned)frame.seq,
                              (unsigned)st);
                    Comm_SendAck(frame.src, frame.seq, st);
                } else {
                    bool ack = false;
                    uint8_t st = app_handle_command(&frame, now_ms, &ack);

                    if (ack) {
                        app_ack_cache_put(frame.src, frame.seq, st);
                        Comm_SendAck(frame.src, frame.seq, st);
                    }
                    /* App 文本行改成"收到命令才回"：网关心跳（SRC=2）和语音端心跳
                     * （0x7F，5 Hz）都会刷屏，静止时接收区必须是安静的。 */
                    if (frame.src != COMM_SRC_GATEWAY &&
                        frame.cmd != COMM_CMD_HEARTBEAT) {
                        app_text_dirty = true;
                    }
                }
            }
        }

        app_link_guard_apply();

        if (s_jog_active && (int32_t)(now_ms - s_jog_end_ms) >= 0) {
            s_jog_active = false;
            Chassis_Stop();     /* 到点刹车，不滑行 */
            app_debug("CJ off\r\n");
        }

        Chassis_Task(now_ms);
        Launcher_Task(now_ms);
        /* 发射轮斜坡走完并稳定后，才允许送球。 */
        app_feed_wait_task(now_ms);
#if ROBOT_FEED_PUSH_TEST
        app_feed_push_test(now_ms);
#endif
        /* 送球两路的唯一启停点。必须在 FireSeq 之前：急停/失联要在
         * 这一拍就把电机停住，不等发射状态机。 */
        switch (FeedRun_Task(now_ms)) {
        case FEED_RUN_EVT_ESTOP:     app_debug("FR off estop\r\n"); break;
        case FEED_RUN_EVT_LINK_LOSS: app_debug("FR off link\r\n");  break;
        default: break;
        }
        FireSeq_Task(now_ms);
        app_report_shot_abort();
    }

    if ((uint32_t)(now_ms - t200) >= APP_TELEM_PERIOD_MS) {
        t200 = now_ms;
        app_send_telemetry(COMM_CMD_TELEMETRY, COMM_SRC_APP, s_telem_seq++,
                           now_ms);
    }

    if (app_text_dirty &&
        (uint32_t)(now_ms - tapptext) >= ROBOT_APP_TEXT_PERIOD_MS) {
        tapptext = now_ms;
        app_text_dirty = false;
        app_send_app_text();
    }

    /* ★ 调试打印分时：B10+B11+B12+B13 原来在同一个 1 Hz 节拍里连发
     *   600–750 B，115200 下是 52–65 ms 的忙等，整条 10 ms 控制链每秒
     *   冻结一次——这本身就是"追踪慢半拍"的一部分。
     *   B10 1 Hz；B14 1 Hz（错开 750 ms）；B12 1 Hz（错开 500 ms）；
     *   B11+B13 4 s 一次（错开 250 ms）。
     *   单次阻塞降到 ≤~28 ms，且永远不同时发生。 */
    if (!dbg_started) {
        dbg_started = true;
        tdebug_b12 = now_ms - (ROBOT_DEBUG_PERIOD_MS - 500U);
        tdebug_ring = now_ms - (4U * ROBOT_DEBUG_PERIOD_MS - 250U);
        tdebug_b14 = now_ms - (ROBOT_DEBUG_PERIOD_MS - 750U);
    }
    if ((uint32_t)(now_ms - tdebug_b10) >= ROBOT_DEBUG_PERIOD_MS) {
        tdebug_b10 = now_ms;
        app_debug_print(now_ms, 0U);
    }
    if ((uint32_t)(now_ms - tdebug_b12) >= ROBOT_DEBUG_PERIOD_MS) {
        tdebug_b12 = now_ms;
        app_debug_print(now_ms, 1U);
    }
    if ((uint32_t)(now_ms - tdebug_ring) >= 4U * ROBOT_DEBUG_PERIOD_MS) {
        tdebug_ring = now_ms;
        app_debug_print(now_ms, 2U);
    }
    if ((uint32_t)(now_ms - tdebug_b14) >= ROBOT_DEBUG_PERIOD_MS) {
        tdebug_b14 = now_ms;
        app_debug_print(now_ms, 3U);
    }

    /* 开机 3 s / 6 s 各打一次原始捕获：3 s 那次能看使能+回零的往返，
     * 6 s 那次能看状态是否稳定（比如是不是一直在重复同一组错误帧） */
    if (cap_done < 2U && (uint32_t)(now_ms - tcap) >= 3000U) {
        tcap = now_ms;
        cap_done++;
        app_debug_yaw_capture(now_ms);
    }
}
