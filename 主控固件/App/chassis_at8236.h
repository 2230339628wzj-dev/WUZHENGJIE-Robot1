/**
 * @file    chassis_at8236.h
 * @brief   履带底盘：AT8236（D157B）双电机 + 编码器闭环 PI。
 *
 * ============================================================================
 * 一、硬件
 * ============================================================================
 *   左电机：TIM3_CH1/CH2 / PA6 / PA7   → AT8236 AIN1 / AIN2
 *   右电机：TIM3_CH3/CH4 / PB0 / PB1   → AT8236 BIN1 / BIN2
 *   左编码器：TIM2_CH1/CH2 / PA0 / PA1
 *   右编码器：TIM4_CH1/CH2 / PB6 / PB7
 *
 *   TIM3 时基：PSC=0，ARR=8399，84 MHz / 8400 = 10 kHz
 *
 * ============================================================================
 * 二、★★ 为什么用"四路 PWM"而不是"一路 PWM + 一个方向脚"
 * ============================================================================
 * AT8236 的两路输入可以当 PWM 用，于是速度就由**两路的差值**表达：
 *
 *   正转：IN1 = 100%，  IN2 = 100% − 命令值
 *   反转：IN1 = 100% + 命令值，IN2 = 100%
 *   停止：两路都 0（滑行）
 *   刹车：两路都 100%（电机两端短接）
 *
 * 这是 WHEELTEC 那套示范代码的做法（sign-magnitude / locked-antiphase）。
 * 好处是换向平滑、低速扭矩好；代价是两路都要一直开关，开关损耗略高。
 *
 * ★ 关键理解：IN1 和 IN2 **不是**"方向 + 使能"，而是两个互补的占空比。
 *   所以代码里 s_target 用有符号数表示速度，再由 set_pwm_raw 拆成两路。
 *
 * ============================================================================
 * 三、★ 当前状态：CHASSIS_VEL 走开环，闭环入口暂时闲置
 * ============================================================================
 *   - CHASSIS_VEL（App 文本摇杆合成 / 二进制帧）→ Chassis_SetOpenLoop()
 *   - Chassis_SetSpeed() 闭环仍保留，但 ROBOT_ENC_COUNTS_PER_M、
 *     ROBOT_CHASSIS_PI_KP/KI 还是占位值，暂不接入任何命令。
 *
 *   按现有占位值换算，PWM 输出约 2/8400，车根本不会动。要用闭环必须先：
 *     ① 手转输出轴 10 圈，用 B14 的累计计数算 counts/rev，再折算
 *        ROBOT_ENC_COUNTS_PER_M
 *     ② 按标定后的 counts 量级重设 kp/ki
 *     ③ 把 CHASSIS_VEL 的处理从 SetOpenLoop 换回 SetSpeed
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. Chassis_Task() 内部自己限速到 10 ms，所以主循环调得再勤也不会加快 PI。
 * 2. Chassis_Stop() 是**刹车**（两路都 100%），Chassis_Coast() 是**滑行**
 *    （两路都 0）。急停走 Coast，因为没有制动电流冲击。
 * 3. 某个履带"正命令却倒转"，把对应的 s_left_sign / s_right_sign 改成 -1，
 *    不用改接线。
 */

#ifndef CHASSIS_AT8236_H
#define CHASSIS_AT8236_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化：清状态、目标清零、输出滑行。 */
void Chassis_Init(void);

/**
 * @brief  开环直接给占空比（台架标定用）。
 * @param  left_permille  左履带 -1000~1000，正 = 前进
 * @param  right_permille 右履带 -1000~1000
 * @note   本函数会关闭闭环并立即写 PWM（不经过 Chassis_Task）。
 */
void Chassis_SetOpenLoop(int16_t left_permille, int16_t right_permille);

/**
 * @brief  闭环目标速度，单位是"每 10 ms 的编码器计数"。
 * @param  left_counts  期望的每周期计数
 * @param  right_counts 同上
 *
 * @note   ★ 从开环进入、或目标反号时清空积分；同号连续调用保留积分，
 *         否则 10 Hz 摇杆会把 PI 退化成 P。
 * @note   ★ 这个单位很反直觉：它不是 mm/s。用 Chassis_MmpsToCounts()
 *         换算，而它依赖 ROBOT_ENC_COUNTS_PER_M（需先标定）。
 */
void Chassis_SetSpeed(int16_t left_counts, int16_t right_counts);

/**
 * @brief  物理速度 mm/s → 每 10 ms 编码器计数（四舍五入，钳 int16）。
 * @note   返回"正 = 前进"，不乘方向符号。
 */
int16_t Chassis_MmpsToCounts(int16_t mmps);

/** @brief 手动切换开环/闭环（会清积分）。 */
void Chassis_SetClosedLoop(bool enable);

/** @brief 修改 PI 增益。★ 现有默认值是占位值，换单位后必须重标。 */
void Chassis_SetPi(float kp, float ki);

/**
 * @brief  刹车：两路都写满，电机两端短接。
 * @note   停得快，但制动电流大。正常停车用这个，急停用 Coast。
 */
void Chassis_Stop(void);

/**
 * @brief  滑行：两路都写 0，撤掉驱动电流。
 * @note   急停和失联时用这个——没有制动冲击，车会自然滑停。
 */
void Chassis_Coast(void);

/**
 * @brief  每 10 ms 的任务：读编码器；闭环模式下跑 PI 并输出。
 * @note   内部会自己判重（不足 ROBOT_CHASSIS_TASK_MS 直接返回），
 *         所以主循环调多勤都不会加速。
 */
void Chassis_Task(uint32_t now_ms);

/** @brief 读左履带上一个周期的编码器增量（已乘方向符号）。 */
int16_t Chassis_GetLeftSpeed(void);

/** @brief 读右履带上一个周期的编码器增量。 */
int16_t Chassis_GetRightSpeed(void);

/** @brief 读左履带上电以来的累计计数（已乘方向符号，标定 counts/rev 用）。 */
int32_t Chassis_GetTotalLeft(void);

/** @brief 读右履带上电以来的累计计数。 */
int32_t Chassis_GetTotalRight(void);

/** @brief 读左路闭环目标（每 10 ms 计数），调试行用。 */
int16_t Chassis_GetTargetLeft(void);

/** @brief 读右路闭环目标（每 10 ms 计数），调试行用。 */
int16_t Chassis_GetTargetRight(void);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_AT8236_H */
