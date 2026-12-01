/**
 * @file    pusher_tb6612.c
 * @brief   pusher_tb6612.h 的实现：推球与供弹的"有符号占空比 → 方向脚 + PWM"。
 *
 * ============================================================================
 * 一、为什么两个电机共用一份实现
 * ============================================================================
 * 推球和供弹的驱动方式完全一样（一路 PWM + 两路方向），
 * 只有"用哪个通道、用哪组方向脚"不同。
 *
 * 所以 apply() 把"设方向"这件事做成函数指针传进来：
 *   推球传 pusher_dir()，供弹传 feeder_dir()。
 * 这样只写一份换向逻辑，两个电机都不会出现"一个改了另一个忘了改"的问题。
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 方向脚组合：IN1/IN2 = 1/0 正转、0/1 反转、0/0 滑行、1/1 刹车。
 *    本文件里"占空比 0"一律走 0/0（滑行），刹车要显式调 *_Brake()。
 * 2. 这两个电机没有斜坡，占空比写多少立刻生效。突变对小球机构的冲击
 *    可以接受，但如果实测发现推球抖动，就要在这里加斜坡。
 */

#include "pusher_tb6612.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"

/** @brief 把占空比钳到 ±1000（±100%）。负号表示反转。 */
static int16_t clamp_duty(int16_t duty)
{
    if (duty > 1000) return 1000;
    if (duty < -1000) return -1000;
    return duty;
}

/**
 * @brief  通用的"有符号占空比 → 方向脚 + PWM"。
 *
 * @param  duty     -1000~1000，正 = 正转、负 = 反转、0 = 滑行
 * @param  pwm      该电机对应的 PWM 通道
 * @param  set_dir  该电机对应的"设方向"函数（推球或供弹）
 *
 * 方向脚与 PWM 的配合：
 *   duty > 0 → IN1=1 IN2=0，PWM 写 duty
 *   duty < 0 → IN1=0 IN2=1，PWM 写 -duty（PWM 只能是正数）
 *   duty = 0 → IN1=0 IN2=0，PWM 写 0（滑行，不是刹车）
 */
static void apply(int16_t duty, BSP_PwmChannel_t pwm,
                  bool (*set_dir)(bool, bool))
{
    duty = clamp_duty(duty);
    if (duty > 0) {
        (void)set_dir(true, false);
        BSP_PWM_SetDuty(pwm, (uint16_t)duty);
    } else if (duty < 0) {
        (void)set_dir(false, true);
        BSP_PWM_SetDuty(pwm, (uint16_t)(-duty));
    } else {
        (void)set_dir(false, false);
        BSP_PWM_SetDuty(pwm, 0U);
    }
}

/** @brief 推球电机的"设方向"适配函数（满足 apply 要求的签名）。 */
static bool pusher_dir(bool in1, bool in2)
{
    BSP_GPIO_SetPusherDir(in1, in2);
    return true;
}

/** @brief 供弹电机的"设方向"适配函数。 */
static bool feeder_dir(bool in1, bool in2)
{
    BSP_GPIO_SetFeederDir(in1, in2);
    return true;
}

/**
 * @brief  初始化。
 *
 * STBY 拉高的作用是让 TB6612 退出待机。本机板没有引出这根线，
 * 所以这一句实际写到空脚上，没有电气后果，保留只为兼容换板。
 */
void Pusher_Init(void)
{
    BSP_GPIO_SetStby(true);
    Pusher_Stop();
    Feeder_Stop();
}

/** @brief 推球占空比。见 apply() 的说明。 */
void Pusher_SetDuty(int16_t duty)
{
    apply(duty, BSP_PWM_PUSHER, pusher_dir);
}

/** @brief 供弹占空比。见 apply() 的说明。 */
void Feeder_SetDuty(int16_t duty)
{
    apply(duty, BSP_PWM_FEEDER, feeder_dir);
}

/** @brief 推球滑行停止：方向 0/0 + PWM 0。 */
void Pusher_Stop(void)
{
    BSP_GPIO_SetPusherDir(false, false);
    BSP_PWM_SetDuty(BSP_PWM_PUSHER, 0U);
}

/** @brief 供弹滑行停止。 */
void Feeder_Stop(void)
{
    BSP_GPIO_SetFeederDir(false, false);
    BSP_PWM_SetDuty(BSP_PWM_FEEDER, 0U);
}
