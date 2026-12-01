/**
 * @file    servo.h
 * @brief   舵机通道层：角度 → 脉宽 → 限位 → 斜坡 → 死区。
 *
 * ============================================================================
 * 一、三个舵机通道分别是什么
 * ============================================================================
 *   SERVO_GIMBAL_YAW      发射云台偏航   TIM9_CH2 / PE6    ← 在用
 *   SERVO_GIMBAL_PITCH    发射云台俯仰   TIM9_CH1 / PE5    ← 在用
 *   SERVO_LIDAR_TILT      雷达塔俯仰     TIM12_CH1 / PB14  ← 由 PRESENT 宏控制
 *
 * ★ 偏航的当前实现是普通舵机（yaw_servo.c），没有位置回读，
 *   "到位"是脉宽写完后驻留 ROBOT_YAW_SETTLE_MS 的软件判定。
 *   yaw_stepper.c 里的 42 闭环步进版本保留在磁盘上但不参与当前构建；
 *   换回步进时把 ROBOT_SERVO_YAW_PRESENT 改成 0，并把步进源文件加回工程。
 *
 * ★ 雷达塔俯仰为什么单独一根轴：
 *   发射云台的俯仰是给弹道用的（打远打近要抬不同角度），
 *   雷达的俯仰是给"瞄准人的腰部高度"用的。两者目的不同，必须分轴。
 *   合成一根轴的话，打远球时雷达会跟着抬到天上，测不到人。
 *
 * ============================================================================
 * 二、★ 角度是怎么定义的（新手最容易搞混的地方）
 * ============================================================================
 *   0°  = 机械中位，对应 mid_us（当前配置 1500 µs）
 *   正角 = 偏航向右 / 俯仰向上
 *   负角 = 偏航向左 / 俯仰向下
 *
 *   换算公式（在 servo.c 的 pulse_for 里）：
 *
 *       脉宽(µs) = mid_us + 角度(°) × ROBOT_SERVO_US_PER_DEG
 *
 *   ROBOT_SERVO_US_PER_DEG = 11.11，来源是：
 *       标准 180° 舵机：500 µs ↔ 0°，2500 µs ↔ 180°
 *       跨度 2000 µs 对应 180°，所以 1° = 2000 / 180 = 11.11 µs
 *
 *   例：mid_us = 1500，命令 +20°
 *       脉宽 = 1500 + 20 × 11.11 = 1722 µs
 *
 *   ★ 这个 11.11 是"典型值"，实物舵机之间有差异，所以每个通道都有
 *     独立的 mid_us 标定项。如果发现中位偏了，改 mid_us，不要改 11.11。
 *
 * ============================================================================
 * 三、为什么需要"斜坡"和"死区"
 * ============================================================================
 * 斜坡（slew）：
 *   舵机收到突变目标会全速冲过去，机械冲击大、电流尖峰高、云台会晃。
 *   ROBOT_SERVO_SLEW_DEG_S = 300°/s 表示：
 *       每 10 ms 最多走 3°（300 × 0.010）
 *   所以"转 30°"实际要花约 100 ms。上层做时序预算时必须算进去。
 *
 * 死区（deadband）：
 *   ROBOT_SERVO_DEADBAND_US = 2 µs。脉宽变化小于等于 2 µs 就不重写寄存器。
 *   目的：目标稳定时不要每 10 ms 都往引脚写一遍，否则舵机会发出持续的
 *   "嗡嗡"声（内部一直在微调）。2 µs 大约相当于 0.18°。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. Servo_Task() 必须**每 10 ms 调一次**。斜坡是按 dt 累加的，
 *    调用周期变了，实际转速就会变——按 20 ms 调的话斜坡速度会翻倍。
 *
 * 2. Servo_SetAngle() 只在限位内返回 true。超限时**目标仍会被钳到边界并生效**，
 *    返回值只是告诉调用方"你要的角度我做不到"。不要因为返回 false
 *    就以为命令没执行。
 *
 * 3. present = false 的通道：状态照算、Servo_GetAngleDeg 照常返回，
 *    但一个字节都不会写到引脚上。这样测试和仿真都能跑，硬件也不会被误驱动。
 */

#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 舵机通道编号。顺序可以改，但 servo.c 的 k_cfg 表要跟着改。
 */
typedef enum {
    SERVO_GIMBAL_YAW = 0,   /* TIM9_CH2 / PE6  — 偏航舵机，在用 */
    SERVO_GIMBAL_PITCH,     /* TIM9_CH1 / PE5  — 发射云台俯仰，在用 */
    SERVO_LIDAR_TILT,       /* TIM12_CH1/PB14 — 雷达塔俯仰，present 宏控制 */
    SERVO_COUNT             /* 通道总数，仅用于计数 */
} ServoChannel_t;

/**
 * @brief  初始化：把所有通道**立刻**摆到机械中位（0°），不走斜坡。
 *
 * @param  now_ms 当前毫秒时钟（HAL_GetTick()），用于初始化斜坡计时起点。
 *
 * @note   上电第一次必须"直接到中位、不做斜坡"，否则舵机会从中位附近
 *         慢慢挪，上电姿态不确定。之后的所有移动才受斜坡限制。
 */
void Servo_Init(uint32_t now_ms);

/**
 * @brief  命令某个通道转到指定角度。
 *
 * @param  ch  通道号
 * @param  deg 目标角度（度）。0 = 机械中位，正 = 右/上，负 = 左/下
 * @return     true = 在限位内；false = 被钳到限位边界（**命令仍然生效**）
 *
 * @note   ★ 本函数只改"目标值"，不立刻动。真正的移动发生在下一次
 *         Servo_Task() 里，而且受斜坡速度限制。
 * @note   返回值不是"失败"，而是"你的请求超范围了"。
 */
bool Servo_SetAngle(ServoChannel_t ch, float deg);

/**
 * @brief  直接按微秒脉宽设目标，绕过“角度 × 11.11”的线性换算。
 *
 * 用于 F103 已验证过的舵机标定表（20 µs/档、中心 1120/1160 µs）。
 * 目标会按舵机斜坡推进；不会立刻跳变。
 */
bool Servo_SetPulseUs(ServoChannel_t ch, uint16_t pulse_us);

/** @brief 立即写入微秒脉宽并作为当前值（上电姿态用）。 */
bool Servo_SetPulseUsNow(ServoChannel_t ch, uint16_t pulse_us);

/** @brief 读原始目标脉宽；非 raw 通道返回线性换算值。 */
uint16_t Servo_GetTargetPulseUs(ServoChannel_t ch);

/**
 * @brief  每 10 ms 调用一次：按斜坡速度把当前角度推向目标，并按需写 PWM。
 *
 * @param  now_ms 当前毫秒时钟
 *
 * @note   ★ 调用周期直接决定实际转速。10 ms 一次 → 180°/s；
 *         20 ms 一次 → 360°/s（等于斜坡失效、更容易过冲）。
 * @note   目标不变、且脉宽变化小于死区时，不会重写寄存器（防止舵机嗡鸣）。
 */
void Servo_Task(uint32_t now_ms);

/** @brief 读目标角度（度）。上层做"到位判定"时用的是这个。 */
float Servo_GetTargetDeg(ServoChannel_t ch);

/** @brief 读当前角度（度）。这是斜坡走到的位置，会滞后于目标。 */
float Servo_GetAngleDeg(ServoChannel_t ch);

/** @brief 读最后一次实际写到引脚的脉宽（µs）。没写过则返回 0。 */
uint16_t Servo_GetPulseUs(ServoChannel_t ch);

/** @brief 诊断：Servo_Task 被调用总次数（每 10 ms 应 +1）。 */
uint32_t Servo_GetTaskCalls(void);

/** @brief 诊断：上一次真正执行的 dt（ms）。0 = 从未推进。 */
uint32_t Servo_GetLastDtMs(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
