/**
 * @file    feed_run.h
 * @brief   刚性管道送球：供弹与推球两路同步常转的唯一所有者。
 *
 * ============================================================================
 * 一、为什么必须一起启停
 * ============================================================================
 *   两个电机之间的球道是刚性连接的，只转一路会把球或机构顶死。
 *   所以对外只有 Start()/Stop() 一对入口，内部总是同时写两路；
 *   没有任何“只开供弹”或“只开推球”的接口。
 *
 * ============================================================================
 * 二、启停与档位
 * ============================================================================
 *   上电不转。语音「发射」经预检 + 确认键后 Start()，和发射轮同时开；
 *   语音「停止」、急停、命令链路失联会 Stop()。
 *   停止是锁存的：链路恢复、急停复位都不会自动重启，必须再说一次「发射」。
 *
 *   「快一点 / 慢一点」调整送球两路的同一档位百分比，每次 ±10%，钳在 40–150%：
 *       实际占空比 = 基准 × 档位% / 100
 *   两路始终按同一百分比，保证刚性管道两侧同步。
 *
 *   刚上电时命令链路一定“从没收到过”，所以 FeedRun 自己给一条 3 s 宽限：
 *   3 s 内仍没有网关帧才按失联停；收到过帧之后就完全交给 LinkGuard 的
 *   500 ms 判据。
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 *   1. 本模块不打印。app_main 根据 Task() 的返回事件和 Start/Stop 的返回值
 *      打印 FR 行；这样模块可以在主机测试里独立运行。
 *   2. 没有斜坡、编码器和电流反馈，占空比写下去立即生效。
 *   3. 急停的硬件停机由 Safety_Task 负责；本模块只负责清“开”状态，
 *      避免松开急停后状态又对不上。
 */

#ifndef FEED_RUN_H
#define FEED_RUN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FEED_RUN_EVT_NONE = 0,
    FEED_RUN_EVT_ESTOP,
    FEED_RUN_EVT_LINK_LOSS
} FeedRunEvent_t;

/** @brief 初始化：两路停、状态置关，记录上电时刻供 3 s 宽限使用。 */
void FeedRun_Init(uint32_t now_ms);

/**
 * @brief 同时启动两路（正转，占空比取 ROBOT_FEED_RUN_*）。
 * @return false = 急停锁存中，拒绝启动；true = 已同时输出
 */
bool FeedRun_Start(void);

/**
 * @brief 同时停止两路（滑行）。
 * @return true = 本次确实从“开”变成了“关”；false = 本来就是关的
 */
bool FeedRun_Stop(void);

/** @brief 两路当前是否在转。 */
bool FeedRun_IsOn(void);

/** @brief 供弹/推球的有效占空比（已乘档位，千分比，正数）。 */
uint16_t FeedRun_GetFeederDuty(void);
uint16_t FeedRun_GetPusherDuty(void);

/** @brief 累加档位百分比（快一点正 / 慢一点负），运行中立即生效。 */
void FeedRun_NudgeLevelPct(int16_t delta_pct);

/** @brief 档位回默认（「默认模式」）。 */
void FeedRun_ResetLevel(void);

/** @brief 当前档位百分比（基准=100），用于调试打印。 */
uint8_t FeedRun_GetLevelPct(void);

/**
 * @brief 每 10 ms 调用：检查急停和命令链路。
 * @return 本次是否因急停/失联而停止（停止只会报告一次）
 * @note  依赖 LinkGuard_Task() 本拍已经锁存了 now_ms。
 */
FeedRunEvent_t FeedRun_Task(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FEED_RUN_H */
