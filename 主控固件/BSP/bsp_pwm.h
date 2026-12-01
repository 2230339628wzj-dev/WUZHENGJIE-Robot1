/**
 * @file    bsp_pwm.h
 * @brief   PWM 硬件抽象层 —— 全机所有"调速/控角"信号的唯一出口。
 *
 * ============================================================================
 * 一、这个文件负责什么
 * ============================================================================
 * 上层（发射轮、履带、推球、供弹、舵机）只认识一个"通道编号"和"占空比/脉宽"，
 * 不需要知道它背后是哪个定时器、哪个引脚。所有 TIM/GPIO 的细节都封在
 * bsp_pwm.c 里。
 *
 * 好处：以后换板子、换引脚，只改这一个 .c；上层代码一行不用动。
 *
 * ============================================================================
 * 二、通道 → 定时器 → 引脚 对照表（务必和 文档/接线总说明.md 一致）
 * ============================================================================
 *   通道                    定时器/通道   引脚            接到哪里
 *   ----------------------  ------------  --------------  ----------------------
 *   LAUNCH_1 ~ 4            TIM8_CH1~4    PC6 / PC7 / PC8 / PC9   发射 TB6612 的 1P~4P
 *   TRACK_L_IN1/IN2         TIM3_CH1/2    PA6 / PA7       AT8236 AIN1 / AIN2（左履带）
 *   TRACK_R_IN1/IN2         TIM3_CH3/4    PB0 / PB1       AT8236 BIN1 / BIN2（右履带）
 *   PUSHER                  TIM11_CH1     PB9             推球 TB6612（第二片）的 PWMA
 *   FEEDER                  TIM10_CH1     PB8             送料 TB6612（第三片）的 PWMA
 *   SERVO_PITCH             TIM9_CH1      PE5             发射云台【俯仰】舵机（橙线）
 *   SERVO_YAW               TIM9_CH2      PE6             【已退役】偏航改用 42 步进
 *   SERVO_LIDAR             TIM12_CH1     PB14            雷达塔【俯仰】舵机（橙线）
 *
 * ============================================================================
 * 三、时基是怎么定的（新手最容易在这里算错）
 * ============================================================================
 * STM32F407 时钟：HCLK = 168 MHz
 *   - APB2 上的定时器（TIM1/8/9/10/11）：168 MHz
 *   - APB1 上的定时器（TIM2~7/12/13/14）：84 MHz（APB1 分频不为 1 时定时器时钟翻倍）
 *
 * 电机 PWM（发射轮 / 履带 / 推球 / 供弹）：
 *   分频 PSC = 0，ARR = 8399
 *   发射轮 TIM8:  168 MHz / 8400 = 20 kHz   ← 20 kHz 在人耳听阈之上，电机不啸叫
 *   履带   TIM3:   84 MHz / 8400 = 10 kHz
 *
 * 舵机 PWM（必须是 50 Hz）：
 *   TIM9（APB2 168 MHz）：PSC = 167 → 168 MHz / 168 = 1 MHz
 *                          ARR = 19999 → 1 MHz / 20000 = 50 Hz
 *                         ★ 关键：1 MHz 意味着"一个 CCR 计数正好是 1 微秒"，
 *                           所以 BSP_PWM_SetServoUs() 可以把微秒数直接写进 CCR，
 *                           不用再做任何换算。
 *
 *   TIM12（APB1 84 MHz）：PSC = 83  → 84 MHz / 84 = 1 MHz，ARR 同样 19999
 *                         ★ 陷阱：照抄 TIM9 的 167 会得到 500 kHz，
 *                           结果脉宽减半、频率变 100 Hz，舵机会发热乱抖。
 *                           APB1 的定时器必须用 83。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. 舵机脉宽合法范围是 500~2500 µs（每 20 ms 一个脉冲）。超范围会顶到机械
 *    限位、堵转发热，所以 bsp_pwm.c 里做了钳位。
 * 2. TIM12 不在 CubeMX 工程里（避免赛前重新生成 tim.c 带来的连带风险），
 *    它的时钟、引脚和通道都在 bsp_pwm.c 里手写初始化。
 * 3. 没有实物的舵机通道一律不启动、不输出：见 ROBOT_SERVO_YAW_PRESENT 和
 *    ROBOT_LIDAR_TILT_SERVO_PRESENT 两个开关。
 * 4. 本文件只管"把一个数写进寄存器"，不管角度换算、限位、斜坡。
 *    那些策略在 App/servo.c 里。
 */

#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * PWM 通道编号。
 * 顺序可以改，但 bsp_pwm.c 的 switch 必须跟着改。
 */
typedef enum {
    BSP_PWM_LAUNCH_1 = 0,   /* TIM8_CH1 / PC6  → 发射 TB6612 1P（1 号摩擦轮） */
    BSP_PWM_LAUNCH_2,       /* TIM8_CH2 / PC7  → 发射 TB6612 2P（2 号摩擦轮） */
    BSP_PWM_LAUNCH_3,       /* TIM8_CH3 / PC8  → 发射 TB6612 3P（3 号摩擦轮） */
    BSP_PWM_LAUNCH_4,       /* TIM8_CH4 / PC9  → 发射 TB6612 4P（4 号摩擦轮） */
    BSP_PWM_TRACK_L_IN1,    /* TIM3_CH1 / PA6  → AT8236 AIN1，左履带 */
    BSP_PWM_TRACK_L_IN2,    /* TIM3_CH2 / PA7  → AT8236 AIN2，左履带 */
    BSP_PWM_TRACK_R_IN1,    /* TIM3_CH3 / PB0  → AT8236 BIN1，右履带 */
    BSP_PWM_TRACK_R_IN2,    /* TIM3_CH4 / PB1  → AT8236 BIN2，右履带 */
    BSP_PWM_PUSHER,         /* TIM11_CH1 / PB9 → 推球 TB6612 PWMA */
    BSP_PWM_FEEDER,         /* TIM10_CH1 / PB8 → 送料 TB6612（第三片）PWMA */
    BSP_PWM_SERVO_PITCH,    /* TIM9_CH1 / PE5  → 发射云台俯仰舵机（橙线）  */
    BSP_PWM_SERVO_YAW,      /* TIM9_CH2 / PE6  → 已退役，偏航改为步进电机 */
    BSP_PWM_SERVO_LIDAR,    /* TIM12_CH1 / PB14→ 雷达塔俯仰舵机（橙线）    */
    BSP_PWM_COUNT           /* 通道总数，仅用于计数，不要当通道用 */
} BSP_PwmChannel_t;

/**
 * @brief  初始化所有 PWM 通道，并设置一个安全的上电初值。
 *
 * 做的事：
 *   1. 启动发射轮 4 路、履带 4 路、推球、供弹、俯仰舵机的 PWM 输出
 *   2. 有实物的舵机通道才启动（由 present 开关决定）
 *   3. 电机占空比全部写 0（上电不转）
 *   4. 俯仰舵机写 1500 µs（中位），避免上电瞬间甩头
 *
 * @note  必须在所有 MX_xxx_Init() 之后调用。
 */
void BSP_PWM_Init(void);

/**
 * @brief  设置电机类通道的占空比。
 *
 * @param  ch           通道号，只对 LAUNCH_1~4 / PUSHER / FEEDER 有效
 * @param  duty_permille 千分比占空比，0~1000（1000 = 100%）
 *                       ★ 用千分比而不是百分比，是为了和上层"
 *                         旋球表用 600 表示 60%"的约定保持一致，
 *                         同时保留 0.1% 的分辨率。
 *
 * @note   传超过 1000 会被钳到 1000，不会报错。
 * @note   履带通道(TIM3)不走这个函数，要走 BSP_PWM_SetTrackRaw()。
 */
void BSP_PWM_SetDuty(BSP_PwmChannel_t ch, uint16_t duty_permille);

/**
 * @brief  直接写履带通道的 CCR 原始值。
 *
 * @param  ch  只能是 TRACK_L_IN1 / TRACK_L_IN2 / TRACK_R_IN1 / TRACK_R_IN2
 * @param  ccr 比较值，0~8400（ARR = 8399，所以 8400 就是 100% 占空）
 *
 * @note   为什么履带单独一个函数：AT8236 需要两路 PWM 配合表示方向和占空，
 *         底盘 PI 算出来的也是原始 CCR，中间少一层换算能少一处误差。
 */
void BSP_PWM_SetTrackRaw(BSP_PwmChannel_t ch, uint16_t ccr);

/**
 * @brief  设置舵机脉宽（微秒）。
 *
 * @param  ch       只能是 SERVO_PITCH / SERVO_YAW / SERVO_LIDAR
 * @param  pulse_us 高电平宽度，单位微秒，代码内部钳位到 500~2500
 *
 * ★ 新手必读：舵机是怎么被"角度"控制的
 *   舵机每 20 ms（50 Hz）收到一个脉冲，它看的是这个脉冲的"高电平宽度"：
 *
 *         |<-- 20 ms -->|
 *         ┌──┐__________┌──┐__________
 *         │  │          │  │
 *         └──┘          └──┘
 *         |pulse|          ← 这个宽度决定角度
 *
 *   典型 180° 舵机的对应关系（具体值以实物标定为准）：
 *       500 µs  →   0°（一端极限）
 *      1500 µs  →  90°（中位）
 *      2500 µs  → 180°（另一端极限）
 *
 *   换算：2000 µs 对应 180°，所以 1° ≈ 11.11 µs
 *        pulse_us = mid_us + (角度 - 中位角) × 11.11
 *
 *   但实物都有偏差，所以真正的映射表在 App/servo.c 的 ServoCfg_t 里：
 *   {mid_us, min_deg, max_deg, invert, slew_deg_s, deadband_us}，
 *   每个通道单独标定。本函数只负责把算好的微秒数安全地写进寄存器。
 *
 * @note   本函数不做斜坡、不做死区、不做角度换算，直接改 CCR。
 *         要做平滑必须走 App/servo.c,否则舵机会"啪"地一下打到底。
 */
void BSP_PWM_SetServoUs(BSP_PwmChannel_t ch, uint16_t pulse_us);

#ifdef __cplusplus
}
#endif

#endif /* BSP_PWM_H */
