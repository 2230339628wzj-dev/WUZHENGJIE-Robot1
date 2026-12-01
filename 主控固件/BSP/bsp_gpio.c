/**
 * @file    bsp_gpio.c
 * @brief   bsp_gpio.h 的实现：把"通道编号 + 电平"翻译成 HAL_GPIO_WritePin。
 *
 * ============================================================================
 * 本文件很简单，但有三个容易踩的点
 * ============================================================================
 * 1. 上电顺序：本文件只写电平，不配置引脚模式。
 *    引脚是推挽输出还是输入，由 CubeMX 生成的 Core/Src/gpio.c 决定。
 *    所以 BSP_GPIO_Init() 必须在 MX_GPIO_Init() 之后调用。
 *
 * 2. 上电默认值是"方向脚全 0"，也就是 TB6612 的滑行态（电机不转也不刹）。
 *    这对发射轮是对的；对履带则意味着上电后车可能会被推动而滑动，
 *    真正需要"停住"时应由底盘模块显式发刹车（两路都写 1）。
 *
 * 3. 急停 PE7 是输入脚，配置在 gpio.c 里（内部上拉）。本文件只读不写。
 *    ★ 千万别在这个文件里对 PE7 调 BSP_GPIO_Write——PE7 不在通道表里，
 *      就算写了也只会被 default 分支静默忽略，但意图上就不对。
 */

#include "bsp_gpio.h"
#include "main.h"

/**
 * @brief  初始化方向脚到"滑行"状态。
 *
 * 为什么是 0/0（滑行）而不是 1/1（刹车）：
 *   上电瞬间电机还没转起来，滑行是最不容易产生冲击的状态；
 *   而"刹车"会让电机两端短接，如果此时有人手动转机构会产生阻力。
 */
void BSP_GPIO_Init(void)
{
    /* --- 四个摩擦轮方向脚：全 0 = 滑行 --- */
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_1_IN1, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_1_IN2, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_2_IN1, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_2_IN2, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_3_IN1, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_3_IN2, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_4_IN1, false);
    BSP_GPIO_Write(BSP_GPIO_LAUNCH_4_IN2, false);

    /* --- 推球 / 送料方向脚：同样全 0 --- */
    BSP_GPIO_Write(BSP_GPIO_PUSHER_IN1, false);
    BSP_GPIO_Write(BSP_GPIO_PUSHER_IN2, false);
    BSP_GPIO_Write(BSP_GPIO_FEEDER_IN1, false);
    BSP_GPIO_Write(BSP_GPIO_FEEDER_IN2, false);

    /* PE4 不再配置：本机 TB6612 没有 STBY，PE4 保持空闲。 */
}

/**
 * @brief  按通道号把电平写到对应的 GPIO。
 *
 * 引脚对照见 bsp_gpio.h 表头。所有方向脚集中在 GPIOE，所以这里全是 GPIOE。
 */
void BSP_GPIO_Write(BSP_Gpio_t pin, bool high)
{
    GPIO_PinState state = high ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (pin) {
    /* ---- 四个摩擦轮：PE8~PE15 ---- */
    case BSP_GPIO_LAUNCH_1_IN1: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, state); break;
    case BSP_GPIO_LAUNCH_1_IN2: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, state); break;
    case BSP_GPIO_LAUNCH_2_IN1: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, state); break;
    case BSP_GPIO_LAUNCH_2_IN2: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_11, state); break;
    case BSP_GPIO_LAUNCH_3_IN1: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, state); break;
    case BSP_GPIO_LAUNCH_3_IN2: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, state); break;
    case BSP_GPIO_LAUNCH_4_IN1: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14, state); break;
    case BSP_GPIO_LAUNCH_4_IN2: HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, state); break;
    /* ---- 推球 PE0/PE1，供弹 PE2/PE3 ---- */
    case BSP_GPIO_PUSHER_IN1:   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, state); break;
    case BSP_GPIO_PUSHER_IN2:   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, state); break;
    case BSP_GPIO_FEEDER_IN1:   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, state); break;
    case BSP_GPIO_FEEDER_IN2:   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, state); break;
    /* PE4 is not configured: no STBY pin on the fitted TB6612 boards. */
    default: break;
    }
}

/**
 * @brief  按"第几号轮"设置方向，上层不用记 PE8/PE9 这种细节。
 *
 * @param  motor 1~4；传 0 或 5 以上会被静默忽略（不报错）
 * @param  in1   一路方向
 * @param  in2   另一路方向
 *
 * ★ 组合含义：in1=1,in2=0 正转；in1=0,in2=1 反转；
 *            两个 0 = 滑行；两个 1 = 刹车。
 */
void BSP_GPIO_SetLauncherDir(uint8_t motor, bool in1, bool in2)
{
    switch (motor) {
    case 1:
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_1_IN1, in1);
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_1_IN2, in2);
        break;
    case 2:
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_2_IN1, in1);
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_2_IN2, in2);
        break;
    case 3:
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_3_IN1, in1);
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_3_IN2, in2);
        break;
    case 4:
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_4_IN1, in1);
        BSP_GPIO_Write(BSP_GPIO_LAUNCH_4_IN2, in2);
        break;
    default:
        break;   /* 只有 1~4 是合法轮号 */
    }
}

/** @brief 推球电机方向，组合语义同 BSP_GPIO_SetLauncherDir。 */
void BSP_GPIO_SetPusherDir(bool in1, bool in2)
{
    BSP_GPIO_Write(BSP_GPIO_PUSHER_IN1, in1);
    BSP_GPIO_Write(BSP_GPIO_PUSHER_IN2, in2);
}

/** @brief 供弹电机方向，组合语义同 BSP_GPIO_SetLauncherDir。 */
void BSP_GPIO_SetFeederDir(bool in1, bool in2)
{
    BSP_GPIO_Write(BSP_GPIO_FEEDER_IN1, in1);
    BSP_GPIO_Write(BSP_GPIO_FEEDER_IN2, in2);
}

/** @brief 见头文件说明：本机无 STBY 脚，这个调用没有电气作用。 */
void BSP_GPIO_SetStby(bool high)
{
    /* No STBY pin on this machine; kept as an API no-op for the safety layer. */
    (void)high;
}

/**
 * @brief  读急停状态。
 *
 * 电路：PE7 ──[急停辅助触点]── GND，PE7 在 gpio.c 里配成内部上拉。
 *   松开 → 触点断开 → 上拉把 PE7 拉到 3.3 V → 读到 SET(高) → 返回 false
 *   按下 → 触点闭合 → PE7 被短到 GND → 读到 RESET(低) → 返回 true
 *
 * ★ 注意这里比较的是 GPIO_PIN_RESET：低电平才算"按下"。
 *   如果换成常闭开关，逻辑会整个反过来，必须先改接线或改这里。
 */
bool BSP_GPIO_ReadEstop(void)
{
    return HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_7) == GPIO_PIN_RESET;
}
