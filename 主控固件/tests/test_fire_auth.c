/**
 * Host test for the fire-source policy and the voice confirmation window.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_fire_auth.c \
 *       ../App/fire_auth.c ../App/comm_protocol.c -I../App -o test_fire_auth
 */

#include "comm_protocol.h"
#include "fire_auth.h"
#include "robot_config.h"

#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

/* Phone and bench fire directly; the gateway never fires; voice must ask. */
static void test_source_policy(void)
{
    FireAuth_Init(0U);

    CHECK(FireAuth_MayFireNow(COMM_SRC_APP));
    CHECK(FireAuth_MayFireNow(COMM_SRC_BENCH));
    CHECK(!FireAuth_MayFireNow(COMM_SRC_VOICE));
    CHECK(!FireAuth_MayFireNow(COMM_SRC_GATEWAY));

    CHECK(FireAuth_CanRequest(COMM_SRC_VOICE));
    CHECK(!FireAuth_CanRequest(COMM_SRC_APP));
    CHECK(!FireAuth_CanRequest(COMM_SRC_BENCH));
    CHECK(!FireAuth_CanRequest(COMM_SRC_GATEWAY));
}

/* A voice request opens a window; only the same source can commit it. */
static void test_confirm_matching(void)
{
    FireAuth_Init(0U);
    CHECK(!FireAuth_IsPending(0U));

    FireAuth_Pend(COMM_SRC_VOICE, 1000U);
    CHECK(FireAuth_IsPending(1000U));
    CHECK(FireAuth_ConfirmMatches(COMM_SRC_VOICE, 1000U));
    CHECK(!FireAuth_ConfirmMatches(COMM_SRC_APP, 1000U));
    CHECK(!FireAuth_ConfirmMatches(COMM_SRC_BENCH, 1000U));
}

static void test_window_expiry(void)
{
    FireAuth_Init(0U);
    FireAuth_Pend(COMM_SRC_VOICE, 0U);

    CHECK(FireAuth_IsPending(ROBOT_VOICE_CONFIRM_MS - 1U));
    CHECK(!FireAuth_IsPending(ROBOT_VOICE_CONFIRM_MS));
    CHECK(!FireAuth_ConfirmMatches(COMM_SRC_VOICE, ROBOT_VOICE_CONFIRM_MS));
}

/* A second request refreshes the window; it never queues a second shot. */
static void test_refresh_not_queue(void)
{
    FireAuth_Init(0U);
    FireAuth_Pend(COMM_SRC_VOICE, 0U);
    FireAuth_Pend(COMM_SRC_VOICE, 2000U);

    CHECK(FireAuth_IsPending(4000U));
    CHECK(!FireAuth_IsPending(2000U + ROBOT_VOICE_CONFIRM_MS));

    FireAuth_Pend(COMM_SRC_VOICE, 6000U);
    FireAuth_Clear();
    CHECK(!FireAuth_IsPending(6000U));
}

/* The remote heartbeats every 500 ms: those must not cancel the request it is
 * waiting to confirm. Everything outside the whitelist does. */
static void test_cancel_whitelist(void)
{
    FireAuth_Init(0U);

    FireAuth_Pend(COMM_SRC_VOICE, 0U);
    FireAuth_NoteCommand(COMM_CMD_HEARTBEAT);
    CHECK(FireAuth_IsPending(0U));

    FireAuth_NoteCommand(COMM_CMD_QUERY);
    CHECK(FireAuth_IsPending(0U));

    /* a FIRE that gets refused must not cancel the request it belongs to */
    FireAuth_NoteCommand(COMM_CMD_FIRE);
    CHECK(FireAuth_IsPending(0U));

    /* the CONFIRM path owns its own clearing */
    FireAuth_NoteCommand(COMM_CMD_CONFIRM);
    CHECK(FireAuth_IsPending(0U));

    FireAuth_NoteCommand(COMM_CMD_STOP);
    CHECK(!FireAuth_IsPending(0U));

    FireAuth_Pend(COMM_SRC_VOICE, 0U);
    FireAuth_NoteCommand(COMM_CMD_SET_SPIN);
    CHECK(!FireAuth_IsPending(0U));

    FireAuth_Pend(COMM_SRC_VOICE, 0U);
    FireAuth_NoteCommand(COMM_CMD_MODE_SET);
    CHECK(!FireAuth_IsPending(0U));
}

int main(void)
{
    test_source_policy();
    test_confirm_matching();
    test_window_expiry();
    test_refresh_not_queue();
    test_cancel_whitelist();

    if (g_fail == 0) {
        printf("FIRE AUTH TESTS PASSED\n");
        return 0;
    }
    printf("%d FIRE AUTH TEST(S) FAILED\n", g_fail);
    return 1;
}
