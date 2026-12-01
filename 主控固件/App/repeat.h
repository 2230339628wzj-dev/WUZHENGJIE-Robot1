/**
 * @file    repeat.h
 * @brief   连发调度：固定间隔打 N 球，不做花样。
 *
 * ============================================================================
 * 一、★ 这个模块只"排期"，自己从不发球
 * ============================================================================
 *   Repeat_Task() 判断"该发下一球了"→ 置 Repeat_WantsShot() = true
 *        ↓
 *   app_main 看到 WantsShot，跑一遍**完整的前置校验**
 *        ↓
 *   校验通过才调 FireSeq_Start()，并调 Repeat_NoteShotStarted()
 *
 * 为什么不让本模块直接调 FireSeq_Start：
 *   那样就绕过了发射联锁。任何模块都不能自己启动发球，
 *   这是"模式是真的、联锁是真的"的前提。
 *
 * ============================================================================
 * 二、★ 两条硬规则，都和网关心跳有关
 * ============================================================================
 * 手持端掉电时，网关的 5 Hz 心跳会让 F407 以为链路还活着，
 * 所以**不能靠"失联"来兜底停连发**。于是：
 *
 *   1. 球数上限 ROBOT_REPEAT_MAX（12 球），不会无限打
 *   2. 任何一球启动失败、或中途中止，立刻结束整个连发
 *      （不重试——一直重试一个失败的发球，比停下来更糟）
 *
 * ============================================================================
 * 三、★ 间隔从"上一球结束"算起，不是绝对时刻表
 * ============================================================================
 *   单球耗时 600–1100 ms 不等（取决于轮子多久到速）。
 *   如果用绝对时刻表，误差会一球一球累积，越打越偏。
 *
 *   所以：上一球结束的时刻 + period_ms = 下一球可以开始。
 *   这保证"球与球之间的间隔"是准的，而"第 N 球在第几秒"是会漂的。
 *   对多球陪练来说，前者才是有意义的。
 *
 * ============================================================================
 * 四、状态机
 * ============================================================================
 *   IDLE       空闲
 *     ↓ Start
 *   WANT_SHOT  想发一球（等 app_main 来拿走）
 *     ↓ NoteShotStarted（app_main 校验通过后）
 *   FIRING     这一球正在进行
 *     ↓ 球结束（shot_active 变 false）
 *        ├ 剩余为 0        → IDLE
 *        ├ 上一球中止了     → IDLE（整批停）
 *        └ 还有剩余        → INTERVAL
 *   INTERVAL   等间隔
 *     ↓ 时间到
 *   WANT_SHOT  回到开头
 */

#ifndef REPEAT_H
#define REPEAT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化到空闲状态。 */
void Repeat_Init(void);

/**
 * @brief  启动一批连发。
 *
 * @param  count     球数，1 ~ ROBOT_REPEAT_MAX（12）
 * @param  period_ms 球与球的间隔，ROBOT_REPEAT_PERIOD_MIN_MS ~ MAX_MS（800~5000）
 * @param  now_ms    当前时刻
 * @return false = 参数越界，或已经有连发在跑
 */
bool Repeat_Start(uint8_t count, uint16_t period_ms, uint32_t now_ms);

/** @brief 停止连发。任何时候调用都安全（幂等）。 */
void Repeat_Stop(void);

/**
 * @brief  是否该发下一球了。
 * @return true = 排期到了，app_main 应当去跑前置校验并发球
 *
 * @note   这个标志不会自己清，必须调用 Repeat_NoteShotStarted()
 *         或 Repeat_Stop() 才会离开 WANT_SHOT 状态。
 *         换句话说：如果 app_main 校验不通过、发起失败，
 *         它必须自己调 Repeat_Stop()，否则会一直卡在这里。
 */
bool Repeat_WantsShot(void);

/**
 * @brief  告诉调度器"这一球真的开始发了"。
 * @note   只有 app_main 在 FireSeq_Start() 成功之后调用才算数。
 */
void Repeat_NoteShotStarted(uint32_t now_ms);

/**
 * @brief  每 10 ms 调用一次。
 *
 * @param  now_ms        当前时刻
 * @param  shot_active   当前是否有发球在进行（FireSeq_IsActive）
 * @param  shot_aborted  上一球是否中途放弃（FireSeq_LastAborted）
 *
 * @note   ★ shot_aborted 为 true 时整个连发立即结束，不重试。
 */
void Repeat_Task(uint32_t now_ms, bool shot_active, bool shot_aborted);

/** @brief 连发是否在跑（含等待间隔阶段）。 */
bool Repeat_IsActive(void);

/** @brief 还剩几球要发。调试行里的 `rp=` 用的就是它。 */
uint8_t Repeat_Remaining(void);

/** @brief 当前连发间隔（毫秒）。 */
uint16_t Repeat_PeriodMs(void);

#ifdef __cplusplus
}
#endif

#endif /* REPEAT_H */
