/**
 * Host test for the yaw backend that is actually compiled into the firmware:
 * yaw_servo.c (hobby servo on TIM9_CH2, no position feedback).
 *
 * Covers what the ready-to-fire logic depends on:
 *   - the 7-zone pulse table, including the field-fitted INVERT flag
 *   - angle clamping to the pulse endpoints
 *   - settle timing: ready only after the pulse has been at target for
 *     ROBOT_YAW_SETTLE_MS
 *   - re-issuing the SAME target must not knock readiness back down
 *     (AimControl calls Yaw_SetZone/Yaw_SetAngleDeg every 10 ms)
 *   - Yaw_SetBearingDeg: continuous mapping between the zone centres, exact
 *     zone pulses at the centres, deadband and selective settle-flag clearing
 *   - Yaw_RequestHome centres without a drive dialogue
 *
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_yaw_servo.c ../App/yaw_servo.c \
 *       ../App/servo.c stub_bsp.c -I../App -I../BSP -lm -o test_yaw_servo
 */

#include "robot_config.h"
#include "servo.h"
#include "stub_bsp.h"
#include "yaw_stepper.h"

#include <math.h>
#include <stdio.h>

static int g_fail;
static uint32_t s_now;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static void setup(void)
{
    s_now = 1000U;
    stub_bsp_reset();
    Servo_Init(s_now);
    Yaw_Init(NULL, s_now);
}

static void tick(void)
{
    s_now += 10U;
    Servo_Task(s_now);
    Yaw_Task(s_now);
}

static void run_until_settled(void)
{
    int i;

    for (i = 0; i < 300 && !Yaw_IsAtTarget(); ++i) {
        tick();
    }
}

static uint16_t yaw_target_us(void)
{
    return Servo_GetTargetPulseUs(SERVO_GIMBAL_YAW);
}

static void test_zone_table(void)
{
    setup();

    CHECK(Yaw_IsHomed());
    CHECK(Yaw_IsOnline(s_now));

    CHECK(Yaw_SetZone(3U));
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_3_US);

    /* The field wiring is mirrored, so picture-left uses the last table entry. */
    CHECK(Yaw_SetZone(0U));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US);
#else
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US);
#endif

    CHECK(Yaw_SetZone(6U));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US);
#else
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US);
#endif

    CHECK(!Yaw_SetZone(7U));   /* out of table, must be refused */
}

static void test_angle_clamp(void)
{
    /* Angle API is nominal ±45° (6.67 µs/°). The 7-zone table's right end
     * (1500 µs) extends past this and is only reachable via SetZone/SetBearing,
     * so SetAngleDeg(±100) clamps at 1460/860, not at PULSE_MAX. */
    const uint16_t p_max_deg = (uint16_t)(ROBOT_SERVO_GIMBAL_YAW_MID_US +
        ROBOT_SERVO_GIMBAL_YAW_US_PER_DEG * ROBOT_SERVO_GIMBAL_YAW_MAX_DEG + 0.5f);
    const uint16_t p_min_deg = (uint16_t)(ROBOT_SERVO_GIMBAL_YAW_MID_US -
        ROBOT_SERVO_GIMBAL_YAW_US_PER_DEG * ROBOT_SERVO_GIMBAL_YAW_MAX_DEG + 0.5f);

    setup();

    CHECK(!Yaw_SetAngleDeg(100.0f));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == p_max_deg);
#else
    CHECK(yaw_target_us() == p_min_deg);
#endif

    CHECK(!Yaw_SetAngleDeg(-100.0f));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == p_min_deg);
#else
    CHECK(yaw_target_us() == p_max_deg);
#endif

    CHECK(Yaw_SetAngleDeg(0.0f));
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_MID_US);
}

static void test_settle_and_repeat_command(void)
{
    setup();
    run_until_settled();
    CHECK(Yaw_IsAtTarget());

    /* Same target again: readiness must survive. This is the every-10-ms case. */
    CHECK(Yaw_SetAngleDeg(0.0f));
    CHECK(Yaw_IsAtTarget());
    CHECK(Yaw_SetZone(3U));           /* zone 3 is the centre pulse too */
    CHECK(Yaw_IsAtTarget());

    /* A real move drops readiness until the servo has travelled and settled. */
    CHECK(Yaw_SetZone(0U));
    CHECK(!Yaw_IsAtTarget());
    run_until_settled();
    CHECK(Yaw_IsAtTarget());

    /* And a second real move keeps working. */
    CHECK(Yaw_SetZone(6U));
    CHECK(!Yaw_IsAtTarget());
    run_until_settled();
    CHECK(Yaw_IsAtTarget());
}

static void test_home_and_stop(void)
{
    setup();
    CHECK(Yaw_SetZone(6U));
    run_until_settled();
    CHECK(Yaw_IsAtTarget());

    CHECK(Yaw_RequestHome(s_now));
    CHECK(Yaw_IsHomed());
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_BOOT_US);

    tick();
    run_until_settled();
    CHECK(Yaw_IsAtTarget());
    CHECK(fabsf(Yaw_GetTargetDeg()) < 0.01f);

    Yaw_Stop();
    CHECK(Yaw_IsAtTarget());
}

/* Must match k_yaw_zone_mid in App/yaw_servo.c (centres of the 7-zone table). */
static const float k_zone_mid[7] = {
    0.09f, 0.25f, 0.38f, 0.49f, 0.60f, 0.73f, 0.89f
};

static bool is_zone_pulse(uint16_t p)
{
    return p == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US ||
           p == ROBOT_SERVO_GIMBAL_YAW_ZONE_1_US ||
           p == ROBOT_SERVO_GIMBAL_YAW_ZONE_2_US ||
           p == ROBOT_SERVO_GIMBAL_YAW_ZONE_3_US ||
           p == ROBOT_SERVO_GIMBAL_YAW_ZONE_4_US ||
           p == ROBOT_SERVO_GIMBAL_YAW_ZONE_5_US ||
           p == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US;
}

static void test_bearing_endpoints(void)
{
    setup();

    /* Half-FOV saturates on the same pulses as the zone table's ends.
     * The table's right end (ZONE_0) no longer equals PULSE_MAX, so assert
     * against the table, not the hard limit. */
    CHECK(Yaw_SetBearingDeg(-ROBOT_CAM_HFOV_DEG * 0.5f));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US);
#else
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US);
#endif

    CHECK(Yaw_SetBearingDeg(ROBOT_CAM_HFOV_DEG * 0.5f));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US);
#else
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US);
#endif

    /* Further out stays clamped. */
    CHECK(Yaw_SetBearingDeg(123.0f));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US);
#else
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US);
#endif
    CHECK(Yaw_SetBearingDeg(-123.0f));
#if ROBOT_SERVO_GIMBAL_YAW_INVERT
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US);
#else
    CHECK(yaw_target_us() == ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US);
#endif
}

/* The zone centres must still land exactly on the field-fitted zone pulses:
 * that is what makes the continuous map a drop-in replacement for the 7-step
 * table. Approach each centre from the opposite end of travel so the deadband
 * cannot suppress the update and hide a mapping error. */
static void test_bearing_matches_zone_centres(void)
{
    int i;

    setup();
    for (i = 0; i < 7; ++i) {
        float b = (k_zone_mid[i] - 0.5f) * ROBOT_CAM_HFOV_DEG;
        uint16_t want;
        uint16_t got;

        (void)Yaw_SetZone((uint8_t)i);
        want = yaw_target_us();

        (void)Yaw_SetBearingDeg(ROBOT_CAM_HFOV_DEG * 0.5f);
        CHECK(Yaw_SetBearingDeg(b));
        got = yaw_target_us();

        if (got != want) {
            printf("  zone %d: bearing %.2f -> %u us, zone -> %u us\n",
                   (int)i, (double)b, (unsigned)got, (unsigned)want);
            g_fail++;
        }
    }
}

/* Between the centres the pulse has to move continuously: a sweep must be
 * monotonic and must produce values that are NOT zone-table steps. */
static void test_bearing_continuous_sweep(void)
{
    float b;
    uint16_t prev;
    int off_grid = 0;

    setup();
    CHECK(Yaw_SetBearingDeg(-ROBOT_CAM_HFOV_DEG * 0.5f));
    prev = yaw_target_us();

    /* 3° steps: larger than the ~10 µs deadband at 60° HFOV. */
    for (b = -27.0f; b <= 30.5f; b += 3.0f) {
        uint16_t p;

        CHECK(Yaw_SetBearingDeg(b));
        p = yaw_target_us();
        CHECK(p >= prev);
        if (p != prev && !is_zone_pulse(p)) {
            off_grid++;
        }
        prev = p;
    }

    /* The whole point of the change: the 15° stair steps are gone. */
    CHECK(off_grid >= 5);
}

static void test_bearing_deadband(void)
{
    setup();

    /* u = 0.55 sits between zone-3 and zone-4 mids (1160 -> 1300):
     * 1160 + (0.06/0.11)*140 ≈ 1236. */
    CHECK(Yaw_SetBearingDeg(-ROBOT_CAM_HFOV_DEG * 0.5f));
    CHECK(Yaw_SetBearingDeg(3.0f));
    CHECK(fabsf((float)yaw_target_us() - 1236.0f) <= 1.0f);

    /* 0.4° more is ≈9 µs, still under the 10 µs deadband: no retarget.
     * (Half a degree is ≈11 µs with the stretched right zone.) */
    CHECK(Yaw_SetBearingDeg(3.4f));
    CHECK(fabsf((float)yaw_target_us() - 1236.0f) <= 1.0f);
}

static void test_bearing_settle_flags(void)
{
    setup();

    CHECK(Yaw_SetBearingDeg(-ROBOT_CAM_HFOV_DEG * 0.5f));
    CHECK(Yaw_SetBearingDeg(3.0f));       /* ≈1236 */
    run_until_settled();
    CHECK(Yaw_IsAtTarget());

    /* ≈17 µs step: past the deadband, inside the 20 µs ok-window. It retargets
     * but must not pretend the head has left the window (that would starve FIRE). */
    CHECK(Yaw_SetBearingDeg(3.8f));       /* ≈1253 */
    CHECK(fabsf((float)yaw_target_us() - 1253.0f) <= 1.0f);
    CHECK(Yaw_IsAtTarget());

    /* A real turn drops readiness until the servo has travelled and settled. */
    CHECK(Yaw_SetBearingDeg(-15.0f));
    CHECK(!Yaw_IsAtTarget());
    run_until_settled();
    CHECK(Yaw_IsAtTarget());
}

int main(void)
{
    test_zone_table();
    test_angle_clamp();
    test_settle_and_repeat_command();
    test_home_and_stop();
    test_bearing_endpoints();
    test_bearing_matches_zone_centres();
    test_bearing_continuous_sweep();
    test_bearing_deadband();
    test_bearing_settle_flags();

    if (g_fail != 0) {
        printf("YAW SERVO TESTS FAILED (%d)\n", g_fail);
        return 1;
    }
    printf("YAW SERVO TESTS PASSED\n");
    return 0;
}