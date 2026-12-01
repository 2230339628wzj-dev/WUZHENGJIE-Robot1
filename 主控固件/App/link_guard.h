/**
 * @file    link_guard.h
 * @brief   两级活性检测：命令链路"死区"和"失联"，以及感知链路的独立超时。
 *
 * ============================================================================
 * 一、★★ 为什么是"两级"而不是"一个超时"
 * ============================================================================
 *   死区（dead-man，200 ms）
 *     命令流不再刷新速度设定值了。对端大概率还活着，
 *     只是操作员松手了。→ 停掉运动，但不必断旋球。
 *
 *   失联（link-loss，500 ms）
 *     对端真的没了。→ 进安全态，等它回来。
 *
 * 把两者合成一个超时会**丢信息**：
 *   手机死了、但 ESP32 网关还在发 5 Hz 心跳时，链路是活的、运动是死的。
 *   这时候如果一刀切按"失联"处理，会把旋球也硬停掉——那是错的。
 *
 * ============================================================================
 * 二、★ 语音为什么不写特例
 * ============================================================================
 * 语音（SRC=1）从不发 CHASSIS_VEL，所以它天然刷新不了死区计时。
 * 也就是说"语音豁免死区"这件事是因为**数据本身的形状**成立的，
 * 不需要在代码里写 if (src == VOICE) 这种特例。
 *
 * 语音发的是自带时长的 CHASSIS_JOG，因此仍不刷新 CHASSIS_VEL 死区；
 * 点动的看门狗（≤1 s 硬上限、冷却）在 app_main.c 里，不靠本模块兜底。
 *
 * ============================================================================
 * 三、★ 三个窗口的取值
 * ============================================================================
 *   ROBOT_VEL_DEADMAN_MS      200 ms   速度流最多停这么久
 *   ROBOT_LINK_LOSS_MS        500 ms   命令链路最多静默这么久
 *   ROBOT_K230_LINK_LOSS_MS   300 ms   K230 最多静默这么久（比命令链路更短）
 *
 * K230 的窗口更短，是因为它是安全相关的感知：
 * 300 ms 内没有心跳就必须拒绝发射。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. **必须在 10 ms 档调用**。100 ms 档满足不了 200 ms 的死线。
 * 2. **"从没收到过"一律算超时**。上电时什么都没收到，
 *    此时不允许任何运动和发射——这是失效安全默认。
 * 3. 本模块是纯算术，无硬件依赖，主机测试可完全覆盖。
 */

#ifndef LINK_GUARD_H
#define LINK_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化：全部计为"从没收到过"（即上电时禁止运动与发射）。 */
void LinkGuard_Init(uint32_t now_ms);

/**
 * @brief  命令链路（USART1，经 ESP32 网关）收到一帧合法数据。
 * @param  cmd 命令码；如果是 CHASSIS_VEL 还会顺带刷新死区计时
 */
void LinkGuard_NoteCommand(uint8_t cmd, uint32_t now_ms);

/** @brief 感知链路（USART3）收到一条合法行或心跳。 */
void LinkGuard_NotePerception(uint32_t now_ms);

/**
 * @brief  每 10 ms 调用一次，锁存当前时刻。
 * @note   下面所有查询都用这里记下的时刻判断，不各自取时钟，
 *         保证同一次循环里各处的判断基准一致。
 */
void LinkGuard_Task(uint32_t now_ms);

/**
 * @brief  现在还能执行速度指令吗（死区未超时）。
 * @return false = 速度流已停 200 ms 以上，应当停下运动
 */
bool LinkGuard_MotionAllowed(void);

/**
 * @brief  现在还能发射吗。
 * @return true = 命令链路未失联 **且** 感知链路未失联
 */
bool LinkGuard_FireAllowed(void);

/**
 * @brief  发射闸门，可选择是否把感知链路算进去。
 *
 * ★ 省赛旧协议（K230 只在变化时发字符）没有心跳，"人站定"等于"线路静默"，
 *   感知失联判据在这种输入上**没有意义**。vision-only 模式传 false，
 *   只保留命令链路这一道闸；带心跳的新协议必须传 true。
 */
bool LinkGuard_FireAllowedEx(bool require_perception);

/** @brief 命令链路是否已失联（静默超过 500 ms）。 */
bool LinkGuard_CommandLinkLost(void);

/** @brief 上电后是否至少收到过一帧合法命令。
 *  @note  用于区分“还没上线”和“上线后又掉了”：前者可以给启动宽限，
 *         后者必须按 500 ms 失联立即处理。 */
bool LinkGuard_CommandEverSeen(void);

/** @brief 感知链路是否已失联（静默超过 300 ms）。 */
bool LinkGuard_PerceptionLinkLost(void);

/** @brief 命令链路已静默多少毫秒（从没收到过时返回 now_ms）。 */
uint32_t LinkGuard_CommandSilenceMs(void);

/** @brief 速度指令已静默多少毫秒。 */
uint32_t LinkGuard_VelocitySilenceMs(void);

/** @brief 感知链路已静默多少毫秒。 */
uint32_t LinkGuard_PerceptionSilenceMs(void);

#ifdef __cplusplus
}
#endif

#endif /* LINK_GUARD_H */
