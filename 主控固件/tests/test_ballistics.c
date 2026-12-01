/**
 * Host test for the ballistics solver.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_ballistics.c ../App/ballistics.c \
 *       -I../App -lm -o test_ballistics
 *
 * The built-in table ships empty, so this proves two things: the fail-safe
 * default (an uncalibrated machine refuses to aim) and the interpolation maths
 * the sweep data will be fed through.
 */

#include "ballistics.h"
#include "launcher_tb6612.h"
#include "robot_config.h"

#include <math.h>
#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

/* Empty table: nothing may be solvable. This is the state the robot ships in. */
static void test_uncalibrated_refuses(void)
{
    BallisticsSolution_t s;
    uint8_t spin;

    CHECK(!Ballistics_IsCalibrated());

    for (spin = 0U; spin < (uint8_t)SPIN_MODE_COUNT; ++spin) {
        CHECK(Ballistics_PointCount((SpinMode_t)spin) == 0U);
        CHECK(!Ballistics_Solve((SpinMode_t)spin, 2.5f, &s));
    }
    CHECK(Ballistics_Curve((SpinMode_t)SPIN_MODE_COUNT) == NULL);
}

/* Two knots: exact at the ends, linear in between, refused outside. */
static void test_two_point_curve(void)
{
    static const BallisticsPoint_t pts[2] = {
        { 2.00f, 1000, 600U },
        { 3.50f, 2000, 750U },
    };
    static const BallisticsCurve_t curve = { pts, 2U };
    BallisticsSolution_t s;

    CHECK(Ballistics_SolveCurve(&curve, 2.00f, &s));
    CHECK(s.pitch_cdeg == 1000);
    CHECK(s.duty_permille == 600U);
    CHECK(s.at_knot);

    CHECK(Ballistics_SolveCurve(&curve, 3.50f, &s));
    CHECK(s.pitch_cdeg == 2000);
    CHECK(s.duty_permille == 750U);
    CHECK(s.at_knot);

    /* Midpoint: half way in pitch and duty, and not a knot. */
    CHECK(Ballistics_SolveCurve(&curve, 2.75f, &s));
    CHECK(s.pitch_cdeg == 1500);
    CHECK(s.duty_permille == 675U);
    CHECK(!s.at_knot);

    /* Quarter point */
    CHECK(Ballistics_SolveCurve(&curve, 2.375f, &s));
    CHECK(s.pitch_cdeg == 1250);

    /* Outside the measured band: refused, never extrapolated. */
    CHECK(!Ballistics_SolveCurve(&curve, 1.90f, &s));
    CHECK(!Ballistics_SolveCurve(&curve, 3.60f, &s));
}

/* Three knots: the second segment must be used when the first does not bracket. */
static void test_three_point_curve(void)
{
    static const BallisticsPoint_t pts[3] = {
        { 2.0f,  800, 550U },
        { 2.5f, 1200, 650U },
        { 3.4f, 2100, 800U },
    };
    static const BallisticsCurve_t curve = { pts, 3U };
    BallisticsSolution_t s;

    CHECK(Ballistics_SolveCurve(&curve, 2.5f, &s));
    CHECK(s.pitch_cdeg == 1200);

    /* 2.95 is halfway through 2.5..3.4 -> pitch halfway 1200..2100 */
    CHECK(Ballistics_SolveCurve(&curve, 2.95f, &s));
    CHECK(s.pitch_cdeg == 1650);
    CHECK(s.duty_permille == 725U);

    CHECK(Ballistics_SolveCurve(&curve, 3.4f, &s));
    CHECK(s.pitch_cdeg == 2100);
    CHECK(!Ballistics_SolveCurve(&curve, 3.41f, &s));
}

/* A single measured point describes no interval. */
static void test_single_point_refused(void)
{
    static const BallisticsPoint_t pts[1] = { { 2.5f, 1200, 600U } };
    static const BallisticsCurve_t curve = { pts, 1U };
    BallisticsSolution_t s;

    CHECK(!Ballistics_SolveCurve(&curve, 2.5f, &s));
}

static void test_empty_and_null(void)
{
    static const BallisticsCurve_t empty = { NULL, 0U };
    BallisticsSolution_t s;

    CHECK(!Ballistics_SolveCurve(&empty, 2.5f, &s));
    CHECK(!Ballistics_SolveCurve(NULL, 2.5f, &s));
}

/* Non-monotonic data means a bad sweep: the pair must be ignored, not used. */
static void test_non_monotonic_ignored(void)
{
    static const BallisticsPoint_t pts[2] = {
        { 3.0f, 2000, 700U },
        { 2.0f, 1000, 600U },
    };
    static const BallisticsCurve_t curve = { pts, 2U };
    BallisticsSolution_t s;

    CHECK(!Ballistics_SolveCurve(&curve, 2.5f, &s));
}

/* A solution demanding a duty the wheels cannot hold is refused. */
static void test_duty_out_of_band(void)
{
    static const BallisticsPoint_t pts[2] = {
        { 2.0f, 1000, 600U },
        { 3.0f, 2000, (uint16_t)(ROBOT_LAUNCH_DUTY_MAX_PERMILLE + 60) },
    };
    static const BallisticsCurve_t curve = { pts, 2U };
    BallisticsSolution_t s;

    /* Near the first knot the duty is still inside the band. */
    CHECK(Ballistics_SolveCurve(&curve, 2.0f, &s));
    CHECK(s.duty_permille == 600U);

    /* Past the midpoint it exceeds the ceiling and must be refused. */
    CHECK(!Ballistics_SolveCurve(&curve, 2.9f, &s));
}

/* out may be NULL: callers sometimes only want the boolean. */
static void test_null_output_allowed(void)
{
    static const BallisticsPoint_t pts[2] = {
        { 2.0f, 1000, 600U },
        { 3.0f, 2000, 700U },
    };
    static const BallisticsCurve_t curve = { pts, 2U };

    CHECK(Ballistics_SolveCurve(&curve, 2.5f, NULL));
    CHECK(!Ballistics_SolveCurve(&curve, 9.0f, NULL));
}

int main(void)
{
    test_uncalibrated_refuses();
    test_two_point_curve();
    test_three_point_curve();
    test_single_point_refused();
    test_empty_and_null();
    test_non_monotonic_ignored();
    test_duty_out_of_band();
    test_null_output_allowed();

    if (g_fail == 0) {
        printf("BALLISTICS TESTS PASSED\n");
        return 0;
    }
    printf("%d BALLISTICS TEST(S) FAILED\n", g_fail);
    return 1;
}
