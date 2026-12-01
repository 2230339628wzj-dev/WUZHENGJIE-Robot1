/**
 * @file    bsp_gpio.h
 * @brief   方向 / 使能 / 急停 这类"只分高低电平"的引脚抽象层。
 *
 * ============================================================================
 * 一、这个文件负责什么
 * ============================================================================
 * PWM 管"转多快"，GPIO 管"往哪转"和"读开关"。TB6612 / AT8236 这类驱动
 * 都要"一路 PWM + 两路方向"：方向脚是谁高谁低决定正反转。
 *
 * ============================================================================
 * 二、引脚对照（必须和 文档/接线总说明.md 一致）
 * ============================================================================
 *   功能              引脚          接到
 *   ----------------  -----------   ------------------------------------
 *   发射轮 1 方向     PE8 / PE9     发射 TB6612 1IN1 / 1IN2
 *   发射轮 2 方向     PE10 / PE11   发射 TB6612 2IN1 / 2IN2
 *   发射轮 3 方向     PE12 / PE13   发射 TB6612 3IN1 / 3IN2
 *   发射轮 4 方向     PE14 / PE15   发射 TB6612 4IN1 / 4IN2
 *   推球方向          PE0 / PE1     推球 TB6612（第二片）AIN1 / AIN2
 *   送料方向          PE2 / PE3     送料 TB6612（第三片）AIN1 / AIN2
 *   TB6612 STBY       PE4           ⚠ 两块驱动板的 STBY 都不由 MCU 驱动（第三片跳线到高）
 *   急停输入          PE7           急停辅助触点 → GND，低电平有效
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 * 1. TB6612 方向真值表（IN1 / IN2）：
 *        1 / 0  正转
 *        0 / 1  反转
 *        0 / 0  滑行（Coast，电机自由）
 *        1 / 1  刹车（Brake，电机两端短接）
 *    上电默认全写 0/0，即"不转、不刹车"。
 *
 * 2. PE4 的 STBY（待机）脚：本项目用的 TB6612 板上没有引出这根线。
 *    当前版本不配置 PE4、不驱动 PE4；BSP_GPIO_SetStby() 是空操作。
 *
 * 3. 急停 PE7 的极性问题：
 *    代码假设"按下 = 触点接通 = 读到低电平"，即内部上拉 + 常开触点。
 *    如果实际接的是常闭开关，极性会反，表现是"永远处于急停"或者更危险的
 *    "永远停不下来"。上电第一件事就是用万用表量 PE7 对 GND。
 *
 * 4. 急停的主触点接在电池 → VM_BUS 之间，是硬件断电，不经过本文件。
 *    这里读到的只是辅助触点，用来让软件知道"人按了急停"。
 */

#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * GPIO 通道编号。
 * 顺序可以改，但 bsp_gpio.c 的 switch 必须跟着改。
 */
typedef enum {
    BSP_GPIO_LAUNCH_1_IN1 = 0,  /* PE8  → 发射 TB6612 1IN1 */
    BSP_GPIO_LAUNCH_1_IN2,      /* PE9  → 发射 TB6612 1IN2 */
    BSP_GPIO_LAUNCH_2_IN1,      /* PE10 → 发射 TB6612 2IN1 */
    BSP_GPIO_LAUNCH_2_IN2,      /* PE11 → 发射 TB6612 2IN2 */
    BSP_GPIO_LAUNCH_3_IN1,      /* PE12 → 发射 TB6612 3IN1 */
    BSP_GPIO_LAUNCH_3_IN2,      /* PE13 → 发射 TB6612 3IN2 */
    BSP_GPIO_LAUNCH_4_IN1,      /* PE14 → 发射 TB6612 4IN1 */
    BSP_GPIO_LAUNCH_4_IN2,      /* PE15 → 发射 TB6612 4IN2 */
    BSP_GPIO_PUSHER_IN1,        /* PE0  → 推球 TB6612 IN1 */
    BSP_GPIO_PUSHER_IN2,        /* PE1  → 推球 TB6612 IN2 */
    BSP_GPIO_FEEDER_IN1,        /* PE2  → 送料 TB6612（第三片）AIN1 */
    BSP_GPIO_FEEDER_IN2,        /* PE3  → 送料 TB6612（第三片）AIN2 */
    BSP_GPIO_TB6612_STBY,       /* PE4  → 保留编号；两块板 STBY 均不由 MCU 驱动 */
    BSP_GPIO_COUNT              /* 通道总数，仅用于计数 */
} BSP_Gpio_t;

/**
 * @brief  把所有方向脚写成"不转"；本机无 STBY，PE4 不配置。
 *
 * 必须在 CubeMX 的 MX_GPIO_Init() 之后调用，否则会被覆盖回默认值。
 */
void BSP_GPIO_Init(void);

/**
 * @brief  写一路 GPIO 电平。
 * @param  pin  通道号
 * @param  high true = 高电平，false = 低电平
 */
void BSP_GPIO_Write(BSP_Gpio_t pin, bool high);

/**
 * @brief  设置某一个摩擦轮的方向。
 * @param  motor 1~4，超出范围静默忽略
 * @param  in1   第一路方向电平
 * @param  in2   第二路方向电平
 * @note   in1/in2 同时为 true 是"刹车"，同时为 false 是"滑行"。
 */
void BSP_GPIO_SetLauncherDir(uint8_t motor, bool in1, bool in2);

/** @brief 设置推球电机方向（in1/in2 同时为 false = 滑行，同时为 true = 刹车）。 */
void BSP_GPIO_SetPusherDir(bool in1, bool in2);

/** @brief 设置供弹电机方向（语义同上）。 */
void BSP_GPIO_SetFeederDir(bool in1, bool in2);

/**
 * @brief  控制 TB6612 的 STBY（待机）脚。
 * @param  high true = 正常工作，false = 待机（输出关闭）
 * @note   本机驱动板没有 STBY 脚，这个调用是空操作，保留只为兼容换板。
 */
void BSP_GPIO_SetStby(bool high);

/**
 * @brief  读急停状态。
 * @return true = 急停被按下（PE7 读到低电平）
 *
 * PE7 用内部上拉，正常松开时读到高；按下时辅助触点把 PE7 短到 GND，读到低。
 * ★ 这是"低有效"的假设，若实物是常闭开关则极性相反，上电前必须实测。
 */
bool BSP_GPIO_ReadEstop(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_GPIO_H */
