/**
 * @file    safety.c
 * @brief   safety.h 的实现：急停边沿检测、锁存、以及发射联锁判据。
 *
 * ============================================================================
 * 一、★ 再次强调：这只是软件备份
 * ============================================================================
 * 硬件上，急停的主触点串在「电池+ → VM_BUS」之间，按下就切断所有电机
 * 动力。这一层不依赖代码，也不依赖本文件是否正常运行。
 *
 * 本文件做的是"让软件知道发生了什么，并且别自动恢复"。
 *
 * ============================================================================
 * 二、按下急停时发生的四件事
 * ============================================================================
 *   1. Launcher_EmergencyStop()  发射轮立刻停（不走斜坡）
 *   2. Pusher_Stop/Feeder_Stop   推球、供弹停
 *   3. Chassis_Coast()           履带断电滑行（不是刹车）
 *   4. BSP_GPIO_SetStby(false)   保留编号；本机 STBY 不由 MCU 驱动，无电气作用
 *
 * 顺序不是随意的：先停大惯量的，再停小的，最后才动 STBY。
 */

#include "safety.h"
#include "bsp_gpio.h"
#include "chassis_at8236.h"
#include "launcher_tb6612.h"
#include "pusher_tb6612.h"
#include "robot_config.h"

#include <stddef.h>

static bool s_estop;   /* 急停锁存：一旦为真就保持，直到显式复位 */

/** @brief 初始化：清锁存。上电时默认"没按急停"。 */
void Safety_Init(void)
{
    s_estop = false;
}

/**
 * @brief  每 1 ms 采样一次急停引脚，检测到"从未按下变成按下"时停机。
 *
 * ★ 只在边沿动作（if (!s_estop) 那个判断），不是每次都重发。
 *   原因：这些停机函数会直接写 PWM 寄存器，每毫秒写一遍没有意义，
 *   而且会扰乱其他模块正在做的收尾动作。
 *
 * ★ 边沿之后如果还有模块在动，靠的是各命令派发处检查 Safety_IsEstop()，
 *   而不是靠这里反复去压。这是分工，不是遗漏。
 */
void Safety_Task(uint32_t now_ms)
{
    (void)now_ms;

    if (BSP_GPIO_ReadEstop()) {
        if (!s_estop) {
            s_estop = true;
            /* 1. 发射轮：立即停，不走斜坡 */
            Launcher_EmergencyStop();
            /* 2. 推球、供弹：滑行停止 */
            Pusher_Stop();
            Feeder_Stop();
            /* Tracks used to be left running. Coasting (not braking) is the
             * safe choice here: it removes drive current instead of shorting
             * the motor through the bridge. The STBY write below is a no-op
             * on this build: both driver boards tie STBY high themselves. */
            /* 3. 履带：断电滑行。不选刹车是因为刹车会让电机两端短接，
             *    急停瞬间那一下制动电流对驱动和电机都是额外的应力。 */
            Chassis_Coast();
            /* 4. 保留的 STBY 操作：本机两块驱动片都不由 MCU 置待机，实际是空操作 */
            BSP_GPIO_SetStby(false);
        }
    }
}

/** @brief 急停是否锁存。命令派发处用它拒绝一切运动指令。 */
bool Safety_IsEstop(void)
{
    return s_estop;
}

/**
 * @brief  清除急停锁存。
 *
 * 双重条件：
 *   1. 物理急停必须已经松开（PE7 回到高电平）
 *   2. 由上层显式调用（通常来自 0x31 RESET_ESTOP 命令）
 *
 * ★ 顺序上先检查物理状态再清锁存：如果人还按着，
 *   直接返回 false，锁存保持——避免"按着复位键就把急停关了"。
 */
bool Safety_Reset(void)
{
    if (BSP_GPIO_ReadEstop()) {
        return false;   /* 物理急停还按着，不许复位 */
    }
    s_estop = false;
    BSP_GPIO_SetStby(true);       /* re-arm the pusher/feeder driver */
    return true;
}

/**
 * @brief  软件层面的发射闸门。
 *
 * 四条判据，任何一条不满足都拒绝：
 *   1. 急停未锁存
 *   2. 目标信息非空且有效
 *   3. 距离在比赛有效区间内（太近危险、太远打不到）
 *   4. 雷达置信点数达标（点数太少说明只是噪声或擦边）
 *
 * ★ 这只是"必要条件"。云台到位、链路存活、弹道有解都在别处检查。
 */
bool Safety_CanFire(const SafetyTarget_t *target)
{
    if (s_estop || target == NULL || !target->target_valid) {
        return false;
    }
    if (target->distance_m < ROBOT_FIRE_MIN_DIST_M ||
        target->distance_m > ROBOT_FIRE_MAX_DIST_M) {
        return false;
    }
    if (target->bins < ROBOT_FIRE_MIN_BINS) {
        return false;
    }
    return true;
}
