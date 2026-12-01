/**
 * Host test for the shot sequence and the friction-wheel readiness gate.
 * FireSeq no longer drives the feeder/pusher motors (feed_run.c owns them),
 * so every motor assertion here expects "untouched".
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_fire_seq.c stub_bsp.c \
 *       ../App/fire_seq.c ../App/feed_run.c ../App/link_guard.c \
 *       ../App/launcher_tb6612.c ../App/pusher_tb6612.c \
 *       ../App/safety.c -I../App -I../BSP -o test_fire_seq
 */

#include "bsp_pwm.h"
#include "feed_run.h"
#include "fire_seq.h"
#include "launcher_tb6612.h"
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
    Launcher_Init();
    Pusher_Init();
    Safety_Init();
    LinkGuard_Init(0U);
    FeedRun_Init(0U);
    FireSeq_Init();
}

/* Enable the wheels at SPIN_TOP and let the settle window elapse. */
static void prime_launcher(void)
{
    uint32_t t;

    Launcher_SetSpin(SPIN_TOP);
    Launcher_Run();
    for (t = 0U; t <= 1000U; t += 10U) {
        Launcher_Task(t);
        (void)Launcher_IsReady(t);
    }
}

static void check_feed_motors_off(void)
{
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == 0U);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == 0U);
    CHECK(g_feeder_dir[0] == 0U && g_feeder_dir[1] == 0U);
    CHECK(g_pusher_dir[0] == 0U && g_pusher_dir[1] == 0U);
}

/* Writing the duty target is not the same as the wheel being at speed. */
static void test_readiness_semantics(void)
{
    uint32_t t;

    setup();
    CHECK(!Launcher_IsActive());
    CHECK(!Launcher_IsReady(0U));

    Launcher_SetSpin(SPIN_TOP);
    CHECK(!Launcher_IsActive());     /* gate closed: parameter change only */
    CHECK(!Launcher_IsReady(0U));

    Launcher_Run();
    CHECK(Launcher_IsActive());
    CHECK(!Launcher_IsAtTarget());
    CHECK(!Launcher_IsReady(0U));

    for (t = 0U; t <= 400U; t += 10U) {
        Launcher_Task(t);
    }
    CHECK(Launcher_IsAtTarget());
    CHECK(!Launcher_IsReady(400U));  /* the settle window starts here */
    CHECK(!Launcher_IsReady(400U + ROBOT_LAUNCHER_SETTLE_MS - 1U));
    CHECK(Launcher_IsReady(400U + ROBOT_LAUNCHER_SETTLE_MS));

    /* A new profile restarts the settle window even at the same duty. */
    Launcher_SetSpin(SPIN_NONE);
    CHECK(!Launcher_IsReady(500U));
}

/* Nominal case: the shot window opens and closes without touching either
 * feed motor. */
static void test_nominal_timeline(void)
{
    uint32_t t;
    const uint32_t t0 = 1000U;

    setup();
    prime_launcher();

    CHECK(FireSeq_Start(t0));
    CHECK(FireSeq_IsActive());
    check_feed_motors_off();
    CHECK(!FireSeq_Start(t0));  /* one shot at a time */

    for (t = t0; t < t0 + ROBOT_FEEDER_PRE_MS; t += 10U) {
        Launcher_Task(t);
        FireSeq_Task(t);
        check_feed_motors_off();
    }

    FireSeq_Task(t0 + ROBOT_FEEDER_PRE_MS);
    CHECK(FireSeq_IsActive());
    check_feed_motors_off();

    FireSeq_Task(t0 + ROBOT_FEEDER_PRE_MS + ROBOT_PUSH_MS - 10U);
    CHECK(FireSeq_IsActive());
    check_feed_motors_off();

    FireSeq_Task(t0 + ROBOT_FEEDER_PRE_MS + ROBOT_PUSH_MS);
    CHECK(!FireSeq_IsActive());
    CHECK(!FireSeq_LastAborted());
    check_feed_motors_off();
}

/* Wheels never come up: the shot aborts and no motor is touched. */
static void test_wheels_never_ready(void)
{
    uint32_t t;

    setup();
    CHECK(!Launcher_IsActive());

    CHECK(FireSeq_Start(0U));
    for (t = 0U; t <= (ROBOT_FEEDER_PRE_MS + ROBOT_FIRE_ARM_TIMEOUT_MS); t += 10U) {
        FireSeq_Task(t);
    }

    check_feed_motors_off();
    CHECK(!FireSeq_IsActive());
    CHECK(FireSeq_LastAborted());
}

/* E-stop during a shot aborts it and reports an abort. */
static void test_estop_aborts_shot(void)
{
    setup();
    prime_launcher();

    CHECK(FireSeq_Start(1000U));
    FireSeq_Task(1000U);
    CHECK(FireSeq_IsActive());

    g_estop = true;
    Safety_Task(1010U);   /* the latch is sampled by the 1 ms tier */
    FireSeq_Task(1010U);

    CHECK(!FireSeq_IsActive());
    CHECK(FireSeq_LastAborted());
    check_feed_motors_off();
}

/* A stopped launcher can never be ready, so it can never push a ball. */
static void test_stopped_launcher_is_not_ready(void)
{
    setup();
    prime_launcher();
    CHECK(Launcher_IsReady(1000U));

    Launcher_Stop();
    CHECK(!Launcher_IsActive());
    CHECK(!Launcher_IsReady(1010U));
}

/* FIRE must not disturb the continuous feed run: start it first, then run a
 * whole shot, and the two motors must stay at the configured base the entire time. */
static void test_fire_leaves_feed_run_alone(void)
{
    uint32_t t;
    const uint32_t t0 = 1000U;

    setup();
    prime_launcher();

    CHECK(FeedRun_Start());
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == ROBOT_FEED_RUN_FEEDER_DUTY);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == ROBOT_FEED_RUN_PUSHER_DUTY);

    CHECK(FireSeq_Start(t0));
    for (t = t0; t <= t0 + ROBOT_FEEDER_PRE_MS + ROBOT_PUSH_MS; t += 10U) {
        Launcher_Task(t);
        FireSeq_Task(t);
        CHECK(g_pwm_duty[BSP_PWM_FEEDER] == ROBOT_FEED_RUN_FEEDER_DUTY);
        CHECK(g_pwm_duty[BSP_PWM_PUSHER] == ROBOT_FEED_RUN_PUSHER_DUTY);
    }

    FireSeq_Stop();
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == ROBOT_FEED_RUN_FEEDER_DUTY);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == ROBOT_FEED_RUN_PUSHER_DUTY);
}

int main(void)
{
    test_readiness_semantics();
    test_nominal_timeline();
    test_wheels_never_ready();
    test_estop_aborts_shot();
    test_stopped_launcher_is_not_ready();
    test_fire_leaves_feed_run_alone();

    if (g_fail == 0) {
        printf("FIRE SEQUENCE TESTS PASSED\n");
        return 0;
    }
    printf("%d FIRE SEQUENCE TEST(S) FAILED\n", g_fail);
    return 1;
}