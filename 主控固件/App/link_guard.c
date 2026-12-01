/**
 * @file    link_guard.c
 * @brief   link_guard.h 的实现：三个时间戳 + 两个超时判定。
 *
 * ============================================================================
 * 一、只有三个时间戳
 * ============================================================================
 *   last_cmd_ms         最后一次收到命令帧
 *   last_vel_ms         最后一次收到 CHASSIS_VEL（速度流）
 *   last_perception_ms  最后一次收到 K230 的行/心跳
 *
 * 每个都配一个 have_* 标志，用来区分"时间戳是 0"和"从来没收到过"。
 *
 * ============================================================================
 * 二、★ 为什么"从没收到过"算超时
 * ============================================================================
 * 上电瞬间三个时间戳都是 0，如果按 now_ms - 0 算，会得到"静默了很久"，
 * 看起来是对的。但更明确的做法是把 !have 直接判为 expired ——
 * Never-seen counts as expired: at boot nothing may move or fire.
 *
 * 这条保证：**上电时不允许任何运动和发射**，直到真的收到过数据。
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 * 纯算术，无硬件。tests/test_link_guard.c 用假时钟覆盖了全部时序。
 */

#include "link_guard.h"
#include "comm_protocol.h"
#include "robot_config.h"

#include <stddef.h>

typedef struct {
    uint32_t now_ms;              /* Task 里锁存的当前时刻 */

    uint32_t last_cmd_ms;         /* 最后一次收到命令帧 */
    uint32_t last_vel_ms;         /* 最后一次收到速度指令 */
    uint32_t last_perception_ms;  /* 最后一次收到感知数据 */

    bool have_cmd;                /* 是否曾经收到过 */
    bool have_vel;
    bool have_perception;
} LinkGuard_t;

static LinkGuard_t s_guard;

/** @brief 初始化：全部置为"从没收到过"，因此上电即禁止运动与发射。 */
void LinkGuard_Init(uint32_t now_ms)
{
    s_guard.now_ms = now_ms;
    s_guard.last_cmd_ms = 0U;
    s_guard.last_vel_ms = 0U;
    s_guard.last_perception_ms = 0U;
    s_guard.have_cmd = false;
    s_guard.have_vel = false;
    s_guard.have_perception = false;
}

/**
 * @brief  记录一次命令帧。
 *
 * ★ 只有 CHASSIS_VEL 会同时刷新死区计时。别的命令（切旋球、查询…）
 *   刷新的是"链路活着"，但**不代表**操作员还在持续给速度指令。
 *   这就是两级检测得以分开的关键。
 */
void LinkGuard_NoteCommand(uint8_t cmd, uint32_t now_ms)
{
    s_guard.last_cmd_ms = now_ms;
    s_guard.have_cmd = true;

    if (cmd == COMM_CMD_CHASSIS_VEL) {
        s_guard.last_vel_ms = now_ms;
        s_guard.have_vel = true;
    }
}

/** @brief 记录一次感知数据（K230 的行协议或心跳）。 */
void LinkGuard_NotePerception(uint32_t now_ms)
{
    s_guard.last_perception_ms = now_ms;
    s_guard.have_perception = true;
}

/**
 * @brief  每 10 ms 锁存当前时刻。
 *
 * ★ 只存不用：下面所有查询都以这里记下的 now_ms 为准，
 *   保证一次循环里多处查询用的是同一个时间基准，不会出现
 *   "先查的说没超时、后查的说超时了"这种自相矛盾。
 */
void LinkGuard_Task(uint32_t now_ms)
{
    s_guard.now_ms = now_ms;
}

/**
 * @brief  判断某个时间戳是否已超时。
 *
 * @param  have    是否曾经收到过
 * @param  last_ms 最后一次的时刻
 * @param  limit   超时门限
 * @return true = 已超时（或从来没收到过）
 *
 * ★ 无符号减法 now_ms - last_ms 在有符号视角下可能是"负数"，
 *   但 uint32_t 的回绕语义正好让"跨过 2^32 边界"也能算对，
 *   前提是间隔远小于 2^32 ms（约 49 天）。
 */
/* Never-seen counts as expired: at boot nothing may move or fire. */
static bool expired(bool have, uint32_t last_ms, uint32_t now_ms, uint32_t limit)
{
    if (!have) {
        return true;
    }
    return (uint32_t)(now_ms - last_ms) >= limit;
}

/**
 * @brief  算静默了多少毫秒。
 * @note   从没收到过时返回 now_ms —— 一个"很大"的数，
 *         调试行上看起来就是"一直没通"，不会误导成"刚刚通过"。
 */
static uint32_t silence(bool have, uint32_t last_ms, uint32_t now_ms)
{
    return have ? (uint32_t)(now_ms - last_ms) : now_ms;
}

/**
 * @brief  死区：速度流是否还在刷新。
 * @return false = 已停 200 ms 以上，不应再执行底盘运动
 */
bool LinkGuard_MotionAllowed(void)
{
    return !expired(s_guard.have_vel, s_guard.last_vel_ms, s_guard.now_ms,
                    ROBOT_VEL_DEADMAN_MS);
}

/**
 * @brief  发射是否允许：命令链路和感知链路都还活着。
 *
 * ★ 两条链路是独立的：
 *   手机死了但 K230 还在 → 命令链路失联 → 拒绝发射。
 *   K230 死了但手机还在 → 感知链路失联 → 也拒绝发射。
 *   只有两条都通才放行。
 */
bool LinkGuard_FireAllowed(void)
{
    return LinkGuard_FireAllowedEx(true);
}

bool LinkGuard_FireAllowedEx(bool require_perception)
{
    if (LinkGuard_CommandLinkLost()) {
        return false;
    }
    return !require_perception || !LinkGuard_PerceptionLinkLost();
}

/** @brief 命令链路是否失联（静默 ≥ 500 ms 或从没通过）。 */
bool LinkGuard_CommandLinkLost(void)
{
    return expired(s_guard.have_cmd, s_guard.last_cmd_ms, s_guard.now_ms,
                   ROBOT_LINK_LOSS_MS);
}

/** @brief 上电后是否至少收到过一帧合法命令。 */
bool LinkGuard_CommandEverSeen(void)
{
    return s_guard.have_cmd;
}

/**
 * @brief 感知链路是否失联（静默 ≥ 300 ms 或从没通过）。
 * @note  窗口比命令链路短：感知是安全相关的，宁可早一点拒绝发射。
 */
bool LinkGuard_PerceptionLinkLost(void)
{
    return expired(s_guard.have_perception, s_guard.last_perception_ms,
                   s_guard.now_ms, ROBOT_K230_LINK_LOSS_MS);
}

/** @brief 命令链路静默毫秒数（调试行 `c=` 用它）。 */
uint32_t LinkGuard_CommandSilenceMs(void)
{
    return silence(s_guard.have_cmd, s_guard.last_cmd_ms, s_guard.now_ms);
}

/** @brief 速度流静默毫秒数（调试行 `v=`）。 */
uint32_t LinkGuard_VelocitySilenceMs(void)
{
    return silence(s_guard.have_vel, s_guard.last_vel_ms, s_guard.now_ms);
}

/** @brief 感知链路静默毫秒数（调试行 `p=`）。 */
uint32_t LinkGuard_PerceptionSilenceMs(void)
{
    return silence(s_guard.have_perception, s_guard.last_perception_ms,
                   s_guard.now_ms);
}
