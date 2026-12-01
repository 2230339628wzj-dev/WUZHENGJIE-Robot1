/**
 * @file    feed_run.c
 * @brief   feed_run.h 的实现：两路同通同断 + 上电链路宽限。
 */

#include "feed_run.h"
#include "link_guard.h"
#include "pusher_tb6612.h"
#include "robot_config.h"
#include "safety.h"

static bool     s_on;
static uint32_t s_boot_ms;
static uint8_t  s_level_pct;   /* 送球档位百分比，默认 100 */

static uint16_t scale_duty(uint16_t base)
{
    uint32_t duty = (uint32_t)base * (uint32_t)s_level_pct / 100U;

    if (duty > 1000U) {
        duty = 1000U;
    }
    return (uint16_t)duty;
}

void FeedRun_Init(uint32_t now_ms)
{
    s_on = false;
    s_boot_ms = now_ms;
    s_level_pct = (uint8_t)ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT;
    Feeder_Stop();
    Pusher_Stop();
}

bool FeedRun_Start(void)
{
    if (Safety_IsEstop()) {
        return false;
    }

    /* 顺序刻意固定：两路都先写方向和 PWM，中间不插入别的电机操作。
     * 机械上它们共用一条刚性球道，不能只动一路。 */
    Feeder_SetDuty((int16_t)scale_duty(ROBOT_FEED_RUN_FEEDER_DUTY));
    Pusher_SetDuty((int16_t)scale_duty(ROBOT_FEED_RUN_PUSHER_DUTY));
    s_on = true;
    return true;
}

bool FeedRun_Stop(void)
{
    bool was_on = s_on;

    Feeder_Stop();
    Pusher_Stop();
    s_on = false;
    return was_on;
}

bool FeedRun_IsOn(void)
{
    return s_on;
}

uint16_t FeedRun_GetFeederDuty(void)
{
    return scale_duty(ROBOT_FEED_RUN_FEEDER_DUTY);
}

uint16_t FeedRun_GetPusherDuty(void)
{
    return scale_duty(ROBOT_FEED_RUN_PUSHER_DUTY);
}

/**
 * @brief  累加档位百分比（快一点正 / 慢一点负），运行中立即生效。
 * @note   钳在 MIN..MAX%；两路按同一百分比缩放。
 */
void FeedRun_NudgeLevelPct(int16_t delta_pct)
{
    int16_t v = (int16_t)s_level_pct + delta_pct;

    if (v < ROBOT_FEED_RATE_LEVEL_MIN_PCT) {
        v = ROBOT_FEED_RATE_LEVEL_MIN_PCT;
    }
    if (v > ROBOT_FEED_RATE_LEVEL_MAX_PCT) {
        v = ROBOT_FEED_RATE_LEVEL_MAX_PCT;
    }
    s_level_pct = (uint8_t)v;

    if (s_on && !Safety_IsEstop()) {
        Feeder_SetDuty((int16_t)scale_duty(ROBOT_FEED_RUN_FEEDER_DUTY));
        Pusher_SetDuty((int16_t)scale_duty(ROBOT_FEED_RUN_PUSHER_DUTY));
    }
}

/** @brief 档位回默认（「默认模式」）。 */
void FeedRun_ResetLevel(void)
{
    s_level_pct = (uint8_t)ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT;

    if (s_on && !Safety_IsEstop()) {
        Feeder_SetDuty((int16_t)scale_duty(ROBOT_FEED_RUN_FEEDER_DUTY));
        Pusher_SetDuty((int16_t)scale_duty(ROBOT_FEED_RUN_PUSHER_DUTY));
    }
}

uint8_t FeedRun_GetLevelPct(void)
{
    return s_level_pct;
}

FeedRunEvent_t FeedRun_Task(uint32_t now_ms)
{
    if (!s_on) {
        return FEED_RUN_EVT_NONE;
    }

    if (Safety_IsEstop()) {
        (void)FeedRun_Stop();
        return FEED_RUN_EVT_ESTOP;
    }

    if (LinkGuard_CommandEverSeen()) {
        if (LinkGuard_CommandLinkLost()) {
            (void)FeedRun_Stop();
            return FEED_RUN_EVT_LINK_LOSS;
        }
        return FEED_RUN_EVT_NONE;
    }

    /* 上电后还没听到过任何网关帧：给网关/语音端留启动时间。 */
    if ((uint32_t)(now_ms - s_boot_ms) >= ROBOT_FEED_RUN_LINK_GRACE_MS) {
        (void)FeedRun_Stop();
        return FEED_RUN_EVT_LINK_LOSS;
    }

    return FEED_RUN_EVT_NONE;
}
