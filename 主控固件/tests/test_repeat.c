/**
 * Host test for the fixed-interval burst scheduler.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_repeat.c ../App/repeat.c \
 *       -I../App -o test_repeat
 */

#include "repeat.h"
#include "robot_config.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static void test_start_validation(void)
{
    Repeat_Init();

    CHECK(!Repeat_Start(0U, 1000U, 0U));
    CHECK(!Repeat_Start((uint8_t)(ROBOT_REPEAT_MAX + 1U), 1000U, 0U));
    CHECK(!Repeat_Start(1U, (uint16_t)(ROBOT_REPEAT_PERIOD_MIN_MS - 1U), 0U));
    CHECK(!Repeat_Start(1U, (uint16_t)(ROBOT_REPEAT_PERIOD_MAX_MS + 1U), 0U));
    CHECK(!Repeat_IsActive());

    CHECK(Repeat_Start(1U, 1000U, 0U));
    CHECK(Repeat_IsActive());
    CHECK(!Repeat_Start(2U, 1000U, 0U));   /* one burst at a time */
}

/* Three shots: the interval is measured from the end of each shot, not from a
 * fixed schedule, because a shot takes anywhere from 600 to 1100 ms. */
static void test_three_shot_sequence(void)
{
    Repeat_Init();
    CHECK(Repeat_Start(3U, 1000U, 0U));
    CHECK(Repeat_Remaining() == 3U);
    CHECK(Repeat_WantsShot());

    Repeat_NoteShotStarted(0U);
    CHECK(!Repeat_WantsShot());

    Repeat_Task(100U, true, false);        /* still firing */
    CHECK(Repeat_IsActive());

    Repeat_Task(600U, false, false);       /* shot ended */
    CHECK(Repeat_Remaining() == 2U);
    CHECK(!Repeat_WantsShot());

    Repeat_Task(600U + ROBOT_REPEAT_PERIOD_MIN_MS, false, false);
    CHECK(!Repeat_WantsShot());

    Repeat_Task(600U + 1000U, false, false);
    CHECK(Repeat_WantsShot());

    Repeat_NoteShotStarted(1600U);
    Repeat_Task(2200U, false, false);
    CHECK(Repeat_Remaining() == 1U);
    Repeat_Task(3200U, false, false);
    CHECK(Repeat_WantsShot());

    Repeat_NoteShotStarted(3200U);
    Repeat_Task(3800U, false, false);
    CHECK(Repeat_Remaining() == 0U);
    CHECK(!Repeat_IsActive());
    CHECK(!Repeat_WantsShot());
}

/* A shot that never gets its wheels, or an e-stop, ends the whole burst. */
static void test_abort_ends_burst(void)
{
    Repeat_Init();
    CHECK(Repeat_Start(5U, 1000U, 0U));
    Repeat_NoteShotStarted(0U);

    Repeat_Task(700U, false, true);
    CHECK(!Repeat_IsActive());
    CHECK(Repeat_Remaining() == 0U);
    CHECK(!Repeat_WantsShot());
}

static void test_stop_and_restart(void)
{
    Repeat_Init();
    CHECK(Repeat_Start(5U, 1000U, 0U));
    Repeat_Stop();
    CHECK(!Repeat_IsActive());
    CHECK(!Repeat_WantsShot());

    CHECK(Repeat_Start(2U, 900U, 0U));
    CHECK(Repeat_WantsShot());
}

/* Nothing should schedule a shot while idle, however many times it is polled. */
static void test_idle_never_asks(void)
{
    Repeat_Init();
    for (int i = 0; i < 10; ++i) {
        Repeat_Task((uint32_t)(i * 10), false, false);
        CHECK(!Repeat_WantsShot());
        CHECK(!Repeat_IsActive());
    }
}

int main(void)
{
    test_start_validation();
    test_three_shot_sequence();
    test_abort_ends_burst();
    test_stop_and_restart();
    test_idle_never_asks();

    if (g_fail == 0) {
        printf("REPEAT TESTS PASSED\n");
        return 0;
    }
    printf("%d REPEAT TEST(S) FAILED\n", g_fail);
    return 1;
}
