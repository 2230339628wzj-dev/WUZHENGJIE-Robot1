/**
 * @file    repeat.c
 * @brief   repeat.h 的实现：连发状态机。
 *
 * ============================================================================
 * 一、四个状态之间的迁移
 * ============================================================================
 *   IDLE ──Start()──► WANT_SHOT ──NoteShotStarted()──► FIRING
 *                        ▲                              │
 *                        │                    球结束(shot_active=false)
 *                   时间到 │                              │
 *                        │                              ▼
 *                   INTERVAL ◄──── 还有剩余球数 ────────┘
 *
 *   球结束且剩余为 0  → IDLE
 *   球结束且被中止     → IDLE（整批放弃，不重试）
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 间隔从"上一球结束"起算，不是从开始起算。原因见头文件。
 * 2. 中止即停，不重试。这条是为了防止在摩擦轮起不来或急停的情况下
 *    把整批球都空推一遍。
 * 3. Repeat_WantsShot() 是"粘住"的标志：没人调 NoteShotStarted 或 Stop，
 *    它就一直是 true。所以 app_main 必须保证每次拿走之后要么发球、
 *    要么显式 Stop。
 */

#include "repeat.h"
#include "robot_config.h"

/** 连发状态机的四个状态。 */
typedef enum {
    REPEAT_IDLE = 0,   /* 空闲 */
    REPEAT_WANT_SHOT,  /* 排期到了，等 app_main 来发 */
    REPEAT_FIRING,     /* 这一球正在进行 */
    REPEAT_INTERVAL    /* 球与球之间的间隔 */
} Repeat_State_t;

static Repeat_State_t s_state;
static uint8_t  s_remaining;   /* 还剩几球没发 */
static uint16_t s_period_ms;   /* 间隔（毫秒） */
static uint32_t s_t_ms;        /* 状态计时起点 */

/** @brief 初始化到空闲。 */
void Repeat_Init(void)
{
    s_state = REPEAT_IDLE;
    s_remaining = 0U;
    s_period_ms = 0U;
    s_t_ms = 0U;
}

/**
 * @brief  启动连发。
 *
 * 三道检查：
 *   1. 当前必须空闲（不允许叠批）
 *   2. 球数 1~12（上限防止无限打）
 *   3. 间隔 800~5000 ms（太短送球机构跟不上，太长失去"连发"意义）
 */
bool Repeat_Start(uint8_t count, uint16_t period_ms, uint32_t now_ms)
{
    if (s_state != REPEAT_IDLE) {
        return false;
    }
    if (count == 0U || count > ROBOT_REPEAT_MAX) {
        return false;
    }
    if (period_ms < ROBOT_REPEAT_PERIOD_MIN_MS ||
        period_ms > ROBOT_REPEAT_PERIOD_MAX_MS) {
        return false;
    }

    s_remaining = count;
    s_period_ms = period_ms;
    s_t_ms = now_ms;
    s_state = REPEAT_WANT_SHOT;
    return true;
}

/**
 * @brief  停止连发并清剩余计数。
 * @note   幂等：本来就是空闲时调用也没有副作用。
 */
void Repeat_Stop(void)
{
    s_state = REPEAT_IDLE;
    s_remaining = 0U;
}

/** @brief 排期是否到了（app_main 用它决定要不要走发球流程）。 */
bool Repeat_WantsShot(void)
{
    return s_state == REPEAT_WANT_SHOT;
}

/**
 * @brief  记录"这一球真的开始发了"。
 * @note   只在 WANT_SHOT 状态下有效；其它状态调用是空操作，
 *         防止迟到的通知把状态机带错。
 */
void Repeat_NoteShotStarted(uint32_t now_ms)
{
    if (s_state != REPEAT_WANT_SHOT) {
        return;
    }
    s_state = REPEAT_FIRING;
    s_t_ms = now_ms;
}

/**
 * @brief  每 10 ms 推进状态机。
 *
 * @param  shot_active   发球是否还在进行
 * @param  shot_aborted  上一球是否中途放弃
 */
void Repeat_Task(uint32_t now_ms, bool shot_active, bool shot_aborted)
{
    switch (s_state) {
    case REPEAT_FIRING:
        /* 球还在发：什么都不做，等它结束 */
        if (shot_active) {
            return;
        }

        /* 球结束了，但它是被中止的（轮子没到速 / 急停） */
        if (shot_aborted) {
            /* The wheels never came up, or e-stop cut it short. Do not retry:
             * a burst that keeps hammering a failing shot is worse than a burst
             * that stops. */
            Repeat_Stop();
            return;
        }

        /* 正常打完一球：剩余减一 */
        if (s_remaining > 0U) {
            s_remaining--;
        }
        if (s_remaining == 0U) {
            s_state = REPEAT_IDLE;   /* 全部打完了 */
            return;
        }

        /* 还有剩余：进入间隔，计时从"这一球结束"开始 */
        s_state = REPEAT_INTERVAL;
        s_t_ms = now_ms;   /* the interval starts when the previous shot ended */
        return;

    case REPEAT_INTERVAL:
        /* 间隔到点：又该发球了 */
        if ((uint32_t)(now_ms - s_t_ms) >= s_period_ms) {
            s_state = REPEAT_WANT_SHOT;
        }
        return;

    default:
        return;
    }
}

/** @brief 连发是否在跑（含等待间隔阶段）。 */
bool Repeat_IsActive(void)
{
    return s_state != REPEAT_IDLE;
}

/** @brief 还剩几球。调试行 `rp=` 用它。 */
uint8_t Repeat_Remaining(void)
{
    return s_remaining;
}

/** @brief 当前连发间隔（毫秒）。 */
uint16_t Repeat_PeriodMs(void)
{
    return s_period_ms;
}
