/**
 * Host test for the servo mapping, clamping, slew limit and dead-band.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_servo.c ../App/servo.c stub_bsp.c \
 *       -I../App -I../BSP -lm -o test_servo
 */

#include "bsp_pwm.h"
#include "robot_config.h"
#include "servo.h"
#include "stub_bsp.h"

#include <math.h>
#include <stdio.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static void setup(uint32_t t0)
{
    stub_bsp_reset();
    Servo_Init(t0);
}

/* Boot must snap directly to the configured boot pose, not slew up from zero. */
static void test_init_centres(void)
{
    setup(0U);

    /* 哪个通道有实物由 robot_config.h 的 present 宏决定，断言跟着配置走：
     *   俯仰  —— 始终有实物
     *   偏航  —— 取决于 ROBOT_SERVO_YAW_PRESENT（当前是舵机，=1）
     *   雷达  —— 取决于 ROBOT_LIDAR_TILT_SERVO_PRESENT
     * ★ 不要把这些写死成 0，否则装上/拆下舵机改宏之后测试会假失败。 */
    CHECK(g_servo_us[BSP_PWM_SERVO_PITCH] == ROBOT_SERVO_PITCH_BOOT_US);

#if ROBOT_SERVO_YAW_PRESENT
    CHECK(g_servo_us[BSP_PWM_SERVO_YAW] == ROBOT_SERVO_GIMBAL_YAW_MID_US);
#else
    CHECK(g_servo_us[BSP_PWM_SERVO_YAW] == 0U);
#endif

#if ROBOT_LIDAR_TILT_SERVO_PRESENT
    CHECK(g_servo_us[BSP_PWM_SERVO_LIDAR] == ROBOT_SERVO_LIDAR_BOOT_US);
#else
    CHECK(g_servo_us[BSP_PWM_SERVO_LIDAR] == 0U);
#endif

    /* 每个"有实物"的通道在 Init 里各写一次，没实物的不写 */
    CHECK(g_servo_writes == (1U
#if ROBOT_SERVO_YAW_PRESENT
        + 1U
#endif
#if ROBOT_LIDAR_TILT_SERVO_PRESENT
        + 1U
#endif
        ));
    CHECK(fabsf(Servo_GetTargetDeg(SERVO_GIMBAL_YAW)) < 0.001f);
}

/* Angle -> pulse at the mid point and at a known offset. */
static void test_mapping(void)
{
    setup(0U);

    Servo_SetAngle(SERVO_GIMBAL_PITCH, 0.0f);
    for (uint32_t t = 10U; t <= 100U; t += 10U) {
        Servo_Task(t);
    }
    CHECK(Servo_GetPulseUs(SERVO_GIMBAL_PITCH) == ROBOT_SERVO_GIMBAL_PITCH_MID_US);

    /* Run the slew out to +15 deg (inside the pitch travel). */
    Servo_SetAngle(SERVO_GIMBAL_PITCH, 15.0f);
    for (uint32_t t = 20U; t <= 400U; t += 10U) {
        Servo_Task(t);
    }
    CHECK(fabsf(Servo_GetAngleDeg(SERVO_GIMBAL_PITCH) - 15.0f) < 0.01f);

    {
#if ROBOT_SERVO_GIMBAL_PITCH_INVERT
        float want = (float)ROBOT_SERVO_GIMBAL_PITCH_MID_US -
                     15.0f * ROBOT_SERVO_US_PER_DEG;
#else
        float want = (float)ROBOT_SERVO_GIMBAL_PITCH_MID_US +
                     15.0f * ROBOT_SERVO_US_PER_DEG;
#endif
        int diff = (int)g_servo_us[BSP_PWM_SERVO_PITCH] - (int)(want + 0.5f);

        CHECK(diff >= -1 && diff <= 1);
    }
}

/* Requests outside the limits are clamped and reported as such. */
static void test_clamp(void)
{
    setup(0U);

    CHECK(!Servo_SetAngle(SERVO_GIMBAL_YAW, 80.0f));
    CHECK(fabsf(Servo_GetTargetDeg(SERVO_GIMBAL_YAW) -
                ROBOT_SERVO_GIMBAL_YAW_MAX_DEG) < 0.001f);

    CHECK(!Servo_SetAngle(SERVO_GIMBAL_YAW, -80.0f));
    CHECK(fabsf(Servo_GetTargetDeg(SERVO_GIMBAL_YAW) -
                ROBOT_SERVO_GIMBAL_YAW_MIN_DEG) < 0.001f);

    /* Inside the limits the request is accepted unchanged. */
    CHECK(Servo_SetAngle(SERVO_GIMBAL_YAW, 10.0f));
    CHECK(fabsf(Servo_GetTargetDeg(SERVO_GIMBAL_YAW) - 10.0f) < 0.001f);
}

/* A big step must not slam: it ramps at ROBOT_SERVO_SLEW_DEG_S. */
static void test_slew_limit(void)
{
    setup(0U);

    CHECK(Servo_SetAngle(SERVO_GIMBAL_YAW, 8.0f));

    float step = ROBOT_SERVO_SLEW_DEG_S * 0.01f;

    Servo_Task(10U);          /* dt = 10 ms -> ROBOT_SERVO_SLEW_DEG_S * 0.01 s */
    CHECK(fabsf(Servo_GetAngleDeg(SERVO_GIMBAL_YAW) - step) < 0.01f);

    Servo_Task(20U);
    CHECK(fabsf(Servo_GetAngleDeg(SERVO_GIMBAL_YAW) - 2.0f * step) < 0.01f);

    /* 8 / step ticks; the 10 ms loop below covers every configured slew. */
    for (uint32_t t = 30U; t <= 120U; t += 10U) {
        Servo_Task(t);
    }
    CHECK(fabsf(Servo_GetAngleDeg(SERVO_GIMBAL_YAW) - 8.0f) < 0.01f);
}

/* A sub-dead-band change must not produce a write: that is what stops the
 * gimbal buzzing on quantisation noise. */
static void test_deadband(void)
{
    uint32_t writes;

    setup(0U);
    Servo_SetAngle(SERVO_GIMBAL_PITCH, 14.0f);
    for (uint32_t t = 10U; t <= 300U; t += 10U) {
        Servo_Task(t);
    }

    writes = g_servo_writes;
    CHECK(Servo_SetAngle(SERVO_GIMBAL_PITCH, 14.05f));
    Servo_Task(310U);
    CHECK(g_servo_writes == writes);   /* ~0.6 us change: inside 2 us dead-band */

    /* A change that clearly moves the pulse still goes out. */
    CHECK(Servo_SetAngle(SERVO_GIMBAL_PITCH, 14.5f));
    for (uint32_t t = 320U; t <= 400U; t += 10U) {
        Servo_Task(t);
    }
    CHECK(g_servo_writes > writes);
}

/* The two channels are independent. */
static void test_channels_independent(void)
{
    setup(0U);

    Servo_SetAngle(SERVO_GIMBAL_YAW, 8.0f);
    Servo_SetAngle(SERVO_GIMBAL_PITCH, 10.0f);
    for (uint32_t t = 10U; t <= 400U; t += 10U) {
        Servo_Task(t);
    }

    CHECK(fabsf(Servo_GetAngleDeg(SERVO_GIMBAL_YAW) - 8.0f) < 0.01f);
    CHECK(fabsf(Servo_GetAngleDeg(SERVO_GIMBAL_PITCH) - 10.0f) < 0.01f);
}

int main(void)
{
    test_init_centres();
    test_mapping();
    test_clamp();
    test_slew_limit();
    test_deadband();
    test_channels_independent();

    if (g_fail == 0) {
        printf("SERVO TESTS PASSED\n");
        return 0;
    }
    printf("%d SERVO TEST(S) FAILED\n", g_fail);
    return 1;
}
