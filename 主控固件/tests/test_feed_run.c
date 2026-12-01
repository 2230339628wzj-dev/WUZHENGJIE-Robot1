/**
 * Host test for the rigid-tube feed run: both motors start/stop together,
 * e-stop refuses a start, and the boot grace gives the gateway 3 s.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_feed_run.c stub_bsp.c \
 *       ../App/feed_run.c ../App/link_guard.c ../App/launcher_tb6612.c \
 *       ../App/pusher_tb6612.c ../App/chassis_at8236.c ../App/safety.c \
 *       -I../App -I../BSP -o test_feed_run
 */

#include "bsp_pwm.h"
#include "comm_protocol.h"
#include "feed_run.h"
#include "link_guard.h"
#include "pusher_tb6612.h"
#include "robot_config.h"
#include "safety.h"
#include "stub_bsp.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static void setup(void)
{
    stub_bsp_reset();
    Pusher_Init();
    Safety_Init();
    LinkGuard_Init(0U);
    FeedRun_Init(0U);
}

static uint16_t scaled(uint16_t base, uint32_t pct)
{
    uint32_t duty = (uint32_t)base * pct / 100U;

    return (duty > 1000U) ? 1000U : (uint16_t)duty;
}

static void check_both_on(void)
{
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] ==
          scaled(ROBOT_FEED_RUN_FEEDER_DUTY, ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT));
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] ==
          scaled(ROBOT_FEED_RUN_PUSHER_DUTY, ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT));
    CHECK(g_feeder_dir[0] == 1U && g_feeder_dir[1] == 0U);
    CHECK(g_pusher_dir[0] == 1U && g_pusher_dir[1] == 0U);
}

static void check_both_off(void)
{
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == 0U);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == 0U);
    CHECK(g_feeder_dir[0] == 0U && g_feeder_dir[1] == 0U);
    CHECK(g_pusher_dir[0] == 0U && g_pusher_dir[1] == 0U);
}

/* Start drives both forward at the configured base duties; Stop coasts both. */
static void test_start_stop_pair(void)
{
    setup();
    CHECK(!FeedRun_IsOn());
    check_both_off();

    CHECK(FeedRun_Start());
    CHECK(FeedRun_IsOn());
    check_both_on();
    CHECK(FeedRun_GetFeederDuty() == ROBOT_FEED_RUN_FEEDER_DUTY);
    CHECK(FeedRun_GetPusherDuty() == ROBOT_FEED_RUN_PUSHER_DUTY);

    CHECK(FeedRun_Stop());          /* was on → reports the transition */
    CHECK(!FeedRun_IsOn());
    check_both_off();

    CHECK(!FeedRun_Stop());         /* already off → no transition */
    check_both_off();
}

/* A latched e-stop refuses the start and leaves both channels untouched. */
static void test_estop_refuses_start(void)
{
    setup();
    g_estop = true;
    Safety_Task(0U);

    CHECK(Safety_IsEstop());
    CHECK(!FeedRun_Start());
    CHECK(!FeedRun_IsOn());
    check_both_off();
}

/* E-stop while running: Task stops both and reports it exactly once. */
static void test_estop_stops_pair(void)
{
    setup();
    CHECK(FeedRun_Start());

    CHECK(FeedRun_Task(10U) == FEED_RUN_EVT_NONE);

    g_estop = true;
    Safety_Task(20U);
    CHECK(FeedRun_Task(20U) == FEED_RUN_EVT_ESTOP);
    CHECK(!FeedRun_IsOn());
    check_both_off();

    CHECK(FeedRun_Task(30U) == FEED_RUN_EVT_NONE);   /* only reported once */
    check_both_off();
}

/* Boot grace: no gateway frame ever seen, both motors run until 3 s. */
static void test_boot_grace(void)
{
    setup();
    CHECK(FeedRun_Start());

    LinkGuard_Task(ROBOT_FEED_RUN_LINK_GRACE_MS - 10U);
    CHECK(FeedRun_Task(ROBOT_FEED_RUN_LINK_GRACE_MS - 10U) == FEED_RUN_EVT_NONE);
    check_both_on();

    LinkGuard_Task(ROBOT_FEED_RUN_LINK_GRACE_MS);
    CHECK(FeedRun_Task(ROBOT_FEED_RUN_LINK_GRACE_MS) == FEED_RUN_EVT_LINK_LOSS);
    CHECK(!FeedRun_IsOn());
    check_both_off();
}

/* Once a frame has been heard, the normal 500 ms link-loss rule applies. */
static void test_link_loss_after_seen(void)
{
    setup();
    LinkGuard_NoteCommand(COMM_CMD_HEARTBEAT, 0U);
    LinkGuard_Task(0U);
    CHECK(LinkGuard_CommandEverSeen());

    CHECK(FeedRun_Start());

    LinkGuard_Task(ROBOT_LINK_LOSS_MS - 10U);
    CHECK(FeedRun_Task(ROBOT_LINK_LOSS_MS - 10U) == FEED_RUN_EVT_NONE);
    check_both_on();

    LinkGuard_Task(ROBOT_LINK_LOSS_MS);
    CHECK(FeedRun_Task(ROBOT_LINK_LOSS_MS) == FEED_RUN_EVT_LINK_LOSS);
    check_both_off();
}

/* Stop is latched: recovery (or time passing) never restarts the pair. */
static void test_no_auto_restart(void)
{
    uint32_t t;

    setup();
    CHECK(FeedRun_Start());
    CHECK(FeedRun_Stop());
    check_both_off();

    for (t = 10U; t <= 5000U; t += 10U) {
        LinkGuard_NoteCommand(COMM_CMD_HEARTBEAT, t);
        LinkGuard_Task(t);
        CHECK(FeedRun_Task(t) == FEED_RUN_EVT_NONE);
        check_both_off();
    }

    CHECK(FeedRun_Start());          /* an explicit start still works */
    check_both_on();
}

/* 快一点/慢一点：档位每次 ±10%，钳在 40–150%；两路按同一百分比缩放。 */
static void test_level_scaling(void)
{
    int i;

    setup();
    CHECK(FeedRun_GetLevelPct() == ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT);

    CHECK(FeedRun_Start());
    check_both_on();

    FeedRun_NudgeLevelPct(-50);
    CHECK(FeedRun_GetLevelPct() == 50U);
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == scaled(ROBOT_FEED_RUN_FEEDER_DUTY, 50U));
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == scaled(ROBOT_FEED_RUN_PUSHER_DUTY, 50U));

    /* 快一点 accumulates 10% per step up to the 150% ceiling. */
    for (i = 0; i < 10; ++i) {
        FeedRun_NudgeLevelPct(ROBOT_FEED_RATE_LEVEL_STEP_PCT);
    }
    CHECK(FeedRun_GetLevelPct() == ROBOT_FEED_RATE_LEVEL_MAX_PCT);
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] ==
          scaled(ROBOT_FEED_RUN_FEEDER_DUTY, ROBOT_FEED_RATE_LEVEL_MAX_PCT));
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] ==
          scaled(ROBOT_FEED_RUN_PUSHER_DUTY, ROBOT_FEED_RATE_LEVEL_MAX_PCT));

    /* 慢一点 accumulates -10% per step down to the 40% floor. */
    for (i = 0; i < 20; ++i) {
        FeedRun_NudgeLevelPct(-ROBOT_FEED_RATE_LEVEL_STEP_PCT);
    }
    CHECK(FeedRun_GetLevelPct() == ROBOT_FEED_RATE_LEVEL_MIN_PCT);
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] ==
          scaled(ROBOT_FEED_RUN_FEEDER_DUTY, ROBOT_FEED_RATE_LEVEL_MIN_PCT));
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] ==
          scaled(ROBOT_FEED_RUN_PUSHER_DUTY, ROBOT_FEED_RATE_LEVEL_MIN_PCT));

    /* 默认模式 resets to the default level and rewrites both outputs while running. */
    FeedRun_ResetLevel();
    CHECK(FeedRun_GetLevelPct() == ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT);
    check_both_on();

    CHECK(FeedRun_Stop());
    check_both_off();

    /* A nudge while stopped is stored but does not spin anything. */
    FeedRun_NudgeLevelPct(20);
    CHECK(FeedRun_GetLevelPct() == 120U);
    check_both_off();

    CHECK(FeedRun_Start());
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == scaled(ROBOT_FEED_RUN_FEEDER_DUTY, 120U));
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == scaled(ROBOT_FEED_RUN_PUSHER_DUTY, 120U));
}

int main(void)
{
    test_start_stop_pair();
    test_estop_refuses_start();
    test_estop_stops_pair();
    test_boot_grace();
    test_link_loss_after_seen();
    test_no_auto_restart();
    test_level_scaling();

    if (g_fail == 0) {
        printf("FEED RUN TESTS PASSED\n");
        return 0;
    }
    printf("%d FEED RUN TEST(S) FAILED\n", g_fail);
    return 1;
}