/**
 * @file    launch_mode.c
 * @brief   launch_mode.h 的实现：模式状态 + ARM 超时。
 *
 * ============================================================================
 * 一、只有三个状态变量
 * ============================================================================
 *   s_mode     当前模式
 *   s_armed    对台模式是否已授权
 *   s_arm_ms   授权的时刻（用来算超时）
 *
 * 没有硬件、没有任务函数、没有定时器。超时是**懒判定**：
 * 只在有人问"还在授权中吗"的时候才算一下。
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 切模式一定先 Disarm 再返回，不给"切过去还留着旧授权"的机会。
 * 2. 懒判定的副作用：如果没人调用 IsArmed/FirePermitted，
 *    超时不会主动发生。但所有发射路径最终都要过 FirePermitted，
 *    所以实际上不会漏。
 * 3. 本文件是纯状态机，主机测试可以完全覆盖（tests/test_launch_mode.c）。
 */

#include "launch_mode.h"
#include "comm_protocol.h"
#include "robot_config.h"

static LaunchMode_t s_mode;    /* 当前模式 */
static bool  s_armed;          /* 对台模式是否已授权 */
static uint32_t s_arm_ms;      /* 授权时刻，用于算超时 */

/** @brief 初始化：固定 PERSON 模式、未授权。 */
void LaunchMode_Init(uint32_t now_ms)
{
    (void)now_ms;
    s_mode = LAUNCH_MODE_PERSON;
    s_armed = false;
    s_arm_ms = 0U;
}

/** @brief 读当前模式。 */
LaunchMode_t LaunchMode_Get(void)
{
    return s_mode;
}

/**
 * @brief  切换模式。
 *
 * 三种情况：
 *   1. 模式号非法        → BAD_ARG，什么都不改
 *   2. 已经是这个模式    → OK，什么都不改（也**不会**清掉已有的 ARM）
 *   3. 真的换了模式      → OK，并且无条件 Disarm
 *
 * ★ 情况 2 和 3 的区别很重要：重复发同样的 MODE_SET 不会打断
 *   正在进行的授权，避免上层重发命令把连发掐断。
 */
uint8_t LaunchMode_Set(LaunchMode_t mode, uint32_t now_ms)
{
    (void)now_ms;

    if (mode >= LAUNCH_MODE_COUNT) {
        return COMM_STATUS_BAD_ARG;
    }
    if (mode == s_mode) {
        return COMM_STATUS_OK;
    }

    s_mode = mode;
    LaunchMode_Disarm();   /* a mode change always drops the permission */
    return COMM_STATUS_OK;
}

/**
 * @brief  对台模式的第二步授权。
 * @return false = 现在不是 TABLE 模式
 *
 * ★ 对人模式不需要 ARM：它本身就是默认演示模式，
 *   而且它的安全靠感知层（必须锁定真实目标）而不是靠人工授权。
 */
bool LaunchMode_Arm(uint32_t now_ms)
{
    if (s_mode != LAUNCH_MODE_TABLE) {
        return false;
    }
    s_armed = true;
    s_arm_ms = now_ms;
    return true;
}

/** @brief 取消授权。切模式、急停、STOP 都会调到这里。 */
void LaunchMode_Disarm(void)
{
    s_armed = false;
}

/**
 * @brief  是否处于有效授权中（懒判定超时）。
 *
 * 逻辑：
 *   没授权        → false
 *   超时了        → 顺手把 s_armed 清掉，返回 false
 *   否则          → true
 */
bool LaunchMode_IsArmed(uint32_t now_ms)
{
    if (!s_armed) {
        return false;
    }
    if ((uint32_t)(now_ms - s_arm_ms) >= ROBOT_TABLE_ARM_TIMEOUT_MS) {
        s_armed = false;   /* 超时：在这里就地失效 */
        return false;
    }
    return true;
}

/**
 * @brief  发完一球后把授权时间往后推。
 * @note   只在已授权时有效。如果授权已经超时失效，这里不会把它重新激活——
 *         这是对的：超时之后必须人工重新 ARM。
 */
void LaunchMode_RefreshArm(uint32_t now_ms)
{
    if (s_armed) {
        s_arm_ms = now_ms;
    }
}

/**
 * @brief  模式层面是否允许请求发球。
 *
 *   PERSON → 永远允许（其余条件在 app_main 的完整前置校验里）
 *   TABLE  → 必须已 ARM 且未超时
 *
 * ★ 这就是"评委随便拨开关也不会出球"的实现点：
 *   拨到 TABLE 只是让 FirePermitted 从 true 变成 false，
 *   真正出球还得有人按 ARM。
 */
bool LaunchMode_FirePermitted(uint32_t now_ms)
{
    if (s_mode != LAUNCH_MODE_TABLE) {
        return true;
    }
    return LaunchMode_IsArmed(now_ms);
}
