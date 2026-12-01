/**
 * Host test for the launch-mode state machine and the table arming latch.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_launch_mode.c \
 *       ../App/launch_mode.c ../App/comm_protocol.c \
 *       -I../App -o test_launch_mode
 */

#include "comm_protocol.h"
#include "launch_mode.h"
#include "robot_config.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

/* PERSON is the boot mode: an app that knows nothing about modes still works. */
static void test_boot_is_person(void)
{
    LaunchMode_Init(0U);

    CHECK(LaunchMode_Get() == LAUNCH_MODE_PERSON);
    CHECK(!LaunchMode_IsArmed(0U));
    CHECK(LaunchMode_FirePermitted(0U));   /* person mode needs no arm */
    CHECK(!LaunchMode_Arm(0U));            /* arming means nothing here */
    CHECK(LaunchMode_FirePermitted(0U));
}

/* Table mode refuses to fire until the operator arms it. */
static void test_table_needs_arm(void)
{
    LaunchMode_Init(0U);
    CHECK(LaunchMode_Set(LAUNCH_MODE_TABLE, 0U) == COMM_STATUS_OK);
    CHECK(LaunchMode_Get() == LAUNCH_MODE_TABLE);
    CHECK(!LaunchMode_IsArmed(0U));
    CHECK(!LaunchMode_FirePermitted(0U));

    CHECK(LaunchMode_Arm(100U));
    CHECK(LaunchMode_IsArmed(100U));
    CHECK(LaunchMode_FirePermitted(100U));
}

/* An unattended armed machine goes inert on its own. */
static void test_arm_expires(void)
{
    LaunchMode_Init(0U);
    (void)LaunchMode_Set(LAUNCH_MODE_TABLE, 0U);
    CHECK(LaunchMode_Arm(0U));

    CHECK(LaunchMode_IsArmed(ROBOT_TABLE_ARM_TIMEOUT_MS - 1U));
    CHECK(!LaunchMode_IsArmed(ROBOT_TABLE_ARM_TIMEOUT_MS));
    CHECK(!LaunchMode_FirePermitted(ROBOT_TABLE_ARM_TIMEOUT_MS));

    /* Armed, then expired, then re-armed: service resumes. */
    CHECK(LaunchMode_Arm(20000U));
    CHECK(LaunchMode_FirePermitted(20000U));
}

/* A burst must not be cut off mid-round by the idle timeout. */
static void test_arm_refresh(void)
{
    LaunchMode_Init(0U);
    (void)LaunchMode_Set(LAUNCH_MODE_TABLE, 0U);
    CHECK(LaunchMode_Arm(0U));

    LaunchMode_RefreshArm(9000U);
    CHECK(LaunchMode_IsArmed(15000U));
    CHECK(LaunchMode_IsArmed(9000U + ROBOT_TABLE_ARM_TIMEOUT_MS - 1U));
    CHECK(!LaunchMode_IsArmed(9000U + ROBOT_TABLE_ARM_TIMEOUT_MS));
}

/* Refresh is not an arm: it cannot grant permission that was never given. */
static void test_refresh_does_not_arm(void)
{
    LaunchMode_Init(0U);
    (void)LaunchMode_Set(LAUNCH_MODE_TABLE, 0U);

    LaunchMode_RefreshArm(1000U);
    CHECK(!LaunchMode_IsArmed(1000U));
    CHECK(!LaunchMode_FirePermitted(1000U));
}

/* Changing mode always drops the permission. */
static void test_mode_change_drops_arm(void)
{
    LaunchMode_Init(0U);
    (void)LaunchMode_Set(LAUNCH_MODE_TABLE, 0U);
    CHECK(LaunchMode_Arm(0U));
    CHECK(LaunchMode_IsArmed(0U));

    CHECK(LaunchMode_Set(LAUNCH_MODE_PERSON, 10U) == COMM_STATUS_OK);
    CHECK(!LaunchMode_IsArmed(10U));
    CHECK(LaunchMode_FirePermitted(10U));   /* but person mode fires anyway */

    /* Setting the same mode again is a no-op, not an error. */
    CHECK(LaunchMode_Set(LAUNCH_MODE_PERSON, 20U) == COMM_STATUS_OK);
}

static void test_disarm(void)
{
    LaunchMode_Init(0U);
    (void)LaunchMode_Set(LAUNCH_MODE_TABLE, 0U);
    CHECK(LaunchMode_Arm(0U));

    LaunchMode_Disarm();
    CHECK(!LaunchMode_IsArmed(0U));
    CHECK(!LaunchMode_FirePermitted(0U));
}

static void test_bad_argument(void)
{
    LaunchMode_Init(0U);
    CHECK(LaunchMode_Set(LAUNCH_MODE_TABLE, 0U) == COMM_STATUS_OK);
    CHECK(LaunchMode_Set(LAUNCH_MODE_COUNT, 0U) == COMM_STATUS_BAD_ARG);
    CHECK(LaunchMode_Get() == LAUNCH_MODE_TABLE);
}

int main(void)
{
    test_boot_is_person();
    test_table_needs_arm();
    test_arm_expires();
    test_arm_refresh();
    test_refresh_does_not_arm();
    test_mode_change_drops_arm();
    test_disarm();
    test_bad_argument();

    if (g_fail == 0) {
        printf("LAUNCH MODE TESTS PASSED\n");
        return 0;
    }
    printf("%d LAUNCH MODE TEST(S) FAILED\n", g_fail);
    return 1;
}
