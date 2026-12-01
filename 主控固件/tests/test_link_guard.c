/**
 * Host test for the two-tier link guard.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_link_guard.c \
 *       ../App/link_guard.c ../App/comm_protocol.c \
 *       -I../App -o test_link_guard
 */

#include "comm_protocol.h"
#include "link_guard.h"
#include "robot_config.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

/* Nothing heard yet: the machine must be immobile and unable to fire. */
static void test_boot_is_safe(void)
{
    LinkGuard_Init(0U);
    LinkGuard_Task(0U);

    CHECK(!LinkGuard_MotionAllowed());
    CHECK(!LinkGuard_FireAllowed());
    CHECK(LinkGuard_CommandLinkLost());
    CHECK(LinkGuard_PerceptionLinkLost());
}

/* The setpoint goes stale one tick before the link does. */
static void test_deadman_boundary(void)
{
    LinkGuard_Init(0U);
    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, 0U);
    LinkGuard_NotePerception(0U);

    LinkGuard_Task(0U);
    CHECK(LinkGuard_MotionAllowed());

    LinkGuard_Task(ROBOT_VEL_DEADMAN_MS - 1U);
    CHECK(LinkGuard_MotionAllowed());

    LinkGuard_Task(ROBOT_VEL_DEADMAN_MS);
    CHECK(!LinkGuard_MotionAllowed());
    CHECK(!LinkGuard_CommandLinkLost());
}

/* A 20 Hz velocity stream must hold motion open indefinitely. */
static void test_sustained_stream(void)
{
    uint32_t t;

    LinkGuard_Init(0U);
    for (t = 0U; t <= 10000U; t += 50U) {
        LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, t);
        LinkGuard_NotePerception(t);
        LinkGuard_Task(t);
        CHECK(LinkGuard_MotionAllowed());
        CHECK(LinkGuard_FireAllowed());
    }
}

static void test_link_loss_boundary(void)
{
    LinkGuard_Init(0U);
    LinkGuard_NoteCommand(COMM_CMD_HEARTBEAT, 0U);

    LinkGuard_Task(ROBOT_LINK_LOSS_MS - 1U);
    CHECK(!LinkGuard_CommandLinkLost());

    LinkGuard_Task(ROBOT_LINK_LOSS_MS);
    CHECK(LinkGuard_CommandLinkLost());
}

/* Gateway heartbeating but the phone silent: the link is alive, motion is not.
 * Hard-stopping the spin here would be wrong, so the two verdicts must differ. */
static void test_gateway_only_is_not_link_loss(void)
{
    uint32_t t;

    LinkGuard_Init(0U);
    for (t = 0U; t <= 3000U; t += 200U) {
        LinkGuard_NoteCommand(COMM_CMD_HEARTBEAT, t);
        LinkGuard_Task(t);
        CHECK(!LinkGuard_CommandLinkLost());
        CHECK(!LinkGuard_MotionAllowed());
    }
}

/* Losing the camera blocks firing but must not stop the tracks. */
static void test_perception_gate(void)
{
    LinkGuard_Init(0U);

    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, 0U);
    LinkGuard_NotePerception(0U);
    LinkGuard_Task(0U);
    CHECK(LinkGuard_FireAllowed());
    CHECK(LinkGuard_MotionAllowed());

    /* Camera one tick short of its deadline, setpoint kept fresh. */
    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, ROBOT_K230_LINK_LOSS_MS - 1U);
    LinkGuard_Task(ROBOT_K230_LINK_LOSS_MS - 1U);
    CHECK(!LinkGuard_PerceptionLinkLost());
    CHECK(LinkGuard_FireAllowed());
    CHECK(LinkGuard_MotionAllowed());

    /* Camera deadline reached: no fire, but the tracks keep running. */
    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, ROBOT_K230_LINK_LOSS_MS);
    LinkGuard_Task(ROBOT_K230_LINK_LOSS_MS);
    CHECK(LinkGuard_PerceptionLinkLost());
    CHECK(!LinkGuard_FireAllowed());
    CHECK(LinkGuard_MotionAllowed());
}

/* A frame that arrives just inside the deadline must not trip anything. */
static void test_no_flap_and_recovery(void)
{
    LinkGuard_Init(0U);
    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, 0U);

    LinkGuard_Task(ROBOT_LINK_LOSS_MS - 1U);
    CHECK(!LinkGuard_CommandLinkLost());

    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, ROBOT_LINK_LOSS_MS - 1U);
    LinkGuard_Task(ROBOT_LINK_LOSS_MS * 2U - 2U);
    CHECK(!LinkGuard_CommandLinkLost());

    LinkGuard_Task(5000U);
    CHECK(LinkGuard_CommandLinkLost());
    CHECK(!LinkGuard_MotionAllowed());

    LinkGuard_NoteCommand(COMM_CMD_CHASSIS_VEL, 5000U);
    CHECK(!LinkGuard_CommandLinkLost());
    CHECK(LinkGuard_MotionAllowed());
}

/* A heartbeat keeps the link alive but must never refresh the dead-man. */
static void test_silence_reporting(void)
{
    LinkGuard_Init(0U);
    LinkGuard_Task(1234U);
    CHECK(LinkGuard_CommandSilenceMs() == 1234U);  /* nothing heard since boot */

    LinkGuard_NoteCommand(COMM_CMD_HEARTBEAT, 1000U);
    LinkGuard_Task(1234U);
    CHECK(LinkGuard_CommandSilenceMs() == 234U);
    CHECK(LinkGuard_VelocitySilenceMs() == 1234U);
    CHECK(!LinkGuard_MotionAllowed());
}

/* Never-seen vs. seen-then-lost drive the feed-run boot grace, so the flag
 * must flip on the first valid command and stay set. */
static void test_command_ever_seen(void)
{
    LinkGuard_Init(0U);
    LinkGuard_Task(0U);
    CHECK(!LinkGuard_CommandEverSeen());
    CHECK(LinkGuard_CommandLinkLost());   /* never seen counts as lost */

    LinkGuard_NoteCommand(COMM_CMD_HEARTBEAT, 100U);
    LinkGuard_Task(100U);
    CHECK(LinkGuard_CommandEverSeen());

    LinkGuard_Task(5000U);
    CHECK(LinkGuard_CommandEverSeen());   /* still true after the link dies */
    CHECK(LinkGuard_CommandLinkLost());
}

int main(void)
{
    test_boot_is_safe();
    test_deadman_boundary();
    test_sustained_stream();
    test_link_loss_boundary();
    test_gateway_only_is_not_link_loss();
    test_perception_gate();
    test_no_flap_and_recovery();
    test_silence_reporting();
    test_command_ever_seen();

    if (g_fail == 0) {
        printf("LINK GUARD TESTS PASSED\n");
        return 0;
    }
    printf("%d LINK GUARD TEST(S) FAILED\n", g_fail);
    return 1;
}
