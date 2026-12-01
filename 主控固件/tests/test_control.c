/**
 * Host test for launcher/chassis/pusher/safety logic.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_control.c stub_bsp.c \
 *       ../App/launcher_tb6612.c ../App/chassis_at8236.c \
 *       ../App/pusher_tb6612.c ../App/safety.c -I../App -I../BSP -o test_control
 */

#include "chassis_at8236.h"
#include "launcher_tb6612.h"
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

static void test_launcher(void)
{
    int i;

    stub_bsp_reset();
    Launcher_Init();
    CHECK(!Launcher_IsEnabled());

    /* SetDuty4 is the bench back door: it still ramps the wheels directly. */
    Launcher_SetDuty4(1000, 1000, 1000, 1000);
    for (i = 0; i < 40; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }

    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 1000U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 1000U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 1000U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 1000U);
    CHECK(g_launcher_dir[1][0] == 1U && g_launcher_dir[1][1] == 0U);

    Launcher_EmergencyStop();
    CHECK(!Launcher_IsEnabled());
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 0U);
    CHECK(g_launcher_dir[1][0] == 0U && g_launcher_dir[1][1] == 0U);
}

static void test_launch_common_duty(void)
{
    int i;

    stub_bsp_reset();
    Launcher_Init();
    CHECK(Launcher_GetCommonDuty() == ROBOT_LAUNCH_DUTY_PERMILLE);

    /* Gate closed: setting parameters must not spin anything. */
    Launcher_SetSpin(SPIN_TOP);
    CHECK(Launcher_SetCommonDuty(ROBOT_LAUNCH_DUTY_PERMILLE));
    for (i = 0; i < 40; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 0U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 0U);
    CHECK(!Launcher_IsActive());

    /* 发射 opens the gate and loads the stored parameters. At the default
     * common duty the four targets must match the spin table with the
     * confirmed wheel layout (1P=UR, 2P=LR, 3P=LL, 4P=UL): topspin
     * speeds up the top row 1/4. */
    Launcher_Run();
    CHECK(Launcher_IsEnabled());
    for (i = 40; i < 80; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 750U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 450U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 450U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 750U);

    Launcher_SetSpin(SPIN_RIGHT);
    for (i = 80; i < 120; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 750U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 750U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 450U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 450U);

    Launcher_SetSpin(SPIN_LEFT);
    for (i = 120; i < 160; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 450U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 450U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 750U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 750U);

    Launcher_SetSpin(SPIN_BACK);
    for (i = 160; i < 200; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 450U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 750U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 750U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 450U);

    Launcher_SetSpin(SPIN_RIGHT);
    for (i = 200; i < 240; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }

    /* Raising the common duty lifts all four by the same amount. */
    CHECK(Launcher_SetCommonDuty(700));
    CHECK(Launcher_GetCommonDuty() == 700);
    for (i = 120; i < 160; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 850U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 850U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 550U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 550U);

    /* No-spin stays flat at whatever the common duty is. */
    Launcher_SetSpin(SPIN_NONE);
    for (i = 160; i < 200; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 700U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 700U);

    /* Out of band is refused, and the targets must not move. */
    CHECK(!Launcher_SetCommonDuty((int16_t)(ROBOT_LAUNCH_DUTY_MIN_PERMILLE - 1)));
    CHECK(!Launcher_SetCommonDuty((int16_t)(ROBOT_LAUNCH_DUTY_MAX_PERMILLE + 1)));
    CHECK(Launcher_GetCommonDuty() == 700);
    for (i = 200; i < 240; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 700U);

    /* Changing the duty invalidates readiness until the wheels hold again. */
    CHECK(!Launcher_IsReady(2000U));
    CHECK(Launcher_IsReady(2000U + ROBOT_LAUNCHER_SETTLE_MS));
    CHECK(Launcher_SetCommonDuty(650));
    CHECK(!Launcher_IsReady(2000U + ROBOT_LAUNCHER_SETTLE_MS + 10U));
}

/* 上压力 / 鸭梨山大 accumulate on top of the base duty; Stop preserves the
 * parameters but closes the gate, and 默认模式 only clears the offset. */
static void test_launcher_offset_and_gate(void)
{
    int i;

    stub_bsp_reset();
    Launcher_Init();
    Launcher_SetSpin(SPIN_NONE);
    Launcher_Run();
    for (i = 0; i < 40; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == ROBOT_LAUNCH_DUTY_PERMILLE);

    /* 上压力 ×10: the offset clamps at +250 → effective duty 850. */
    for (i = 0; i < 10; ++i) {
        Launcher_NudgeDutyOffset(ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE);
    }
    CHECK(Launcher_GetDutyOffset() == ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE);
    for (i = 40; i < 80; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == ROBOT_LAUNCH_DUTY_MAX_PERMILLE);

    /* Base + offset is clamped at DUTY_MAX (700 + 250 = 950 → 850). */
    CHECK(Launcher_SetCommonDuty(700));
    for (i = 80; i < 120; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == ROBOT_LAUNCH_DUTY_MAX_PERMILLE);

    /* 鸭梨山大 walks the offset down to −250 → 700 − 250 = 450. */
    for (i = 0; i < 12; ++i) {
        Launcher_NudgeDutyOffset(-ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE);
    }
    CHECK(Launcher_GetDutyOffset() == -ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE);
    for (i = 120; i < 160; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 450U);

    /* At the band floor the offset cannot drag the wheels below DUTY_MIN. */
    CHECK(Launcher_SetCommonDuty(ROBOT_LAUNCH_DUTY_MIN_PERMILLE));
    for (i = 160; i < 200; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == ROBOT_LAUNCH_DUTY_MIN_PERMILLE);

    /* 默认模式 clears the offset but leaves the gate open. */
    Launcher_ResetDutyOffset();
    CHECK(Launcher_GetDutyOffset() == 0);
    CHECK(Launcher_IsEnabled());
    for (i = 200; i < 240; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == ROBOT_LAUNCH_DUTY_MIN_PERMILLE);

    /* 停止 closes the gate and preserves spin/base/offset parameters. */
    Launcher_Stop();
    CHECK(!Launcher_IsEnabled());
    for (i = 240; i < 280; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 0U);

    Launcher_SetSpin(SPIN_TOP);
    CHECK(Launcher_SetCommonDuty(ROBOT_LAUNCH_DUTY_PERMILLE));
    Launcher_NudgeDutyOffset(ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE);
    for (i = 280; i < 320; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 0U);
    CHECK(!Launcher_IsActive());

    /* The next 发射 reloads the accumulated parameters: 650 ± 150. */
    Launcher_Run();
    CHECK(Launcher_GetMode() == SPIN_TOP);
    CHECK(Launcher_GetCommonDuty() == ROBOT_LAUNCH_DUTY_PERMILLE);
    CHECK(Launcher_GetDutyOffset() == ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE);
    for (i = 320; i < 360; ++i) {
        Launcher_Task((uint32_t)(i * 10));
    }
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 800U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_2] == 500U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_3] == 500U);
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_4] == 800U);
}

static void test_chassis(void)
{
    stub_bsp_reset();
    Chassis_Init();

    /* 0 command = brake: both inputs 100%. */
    CHECK(g_pwm_raw[0] == 8400U && g_pwm_raw[1] == 8400U);
    CHECK(g_pwm_raw[2] == 8400U && g_pwm_raw[3] == 8400U);

    Chassis_SetOpenLoop(500, 500);
    CHECK(g_pwm_raw[0] == 8400U && g_pwm_raw[1] == 4200U);
#if ROBOT_CHASSIS_RIGHT_SIGN > 0
    CHECK(g_pwm_raw[2] == 8400U && g_pwm_raw[3] == 4200U);
#else
    /* 右履带安装方向取反：硬件看到的命令是 -500‰。 */
    CHECK(g_pwm_raw[2] == 4200U && g_pwm_raw[3] == 8400U);
#endif

    Chassis_SetOpenLoop(-500, 500);
    CHECK(g_pwm_raw[0] == 4200U && g_pwm_raw[1] == 8400U);
#if ROBOT_CHASSIS_RIGHT_SIGN > 0
    CHECK(g_pwm_raw[2] == 8400U && g_pwm_raw[3] == 4200U);
#else
    CHECK(g_pwm_raw[2] == 4200U && g_pwm_raw[3] == 8400U);
#endif

    Chassis_Stop();
    CHECK(g_pwm_raw[0] == 8400U && g_pwm_raw[3] == 8400U);
}

/* mm/s → 每 10 ms 计数：零、符号、单调。不断言具体数值，
 * 因为 ROBOT_ENC_COUNTS_PER_M 标定后本来就会变。 */
static void test_chassis_mmps_to_counts(void)
{
    CHECK(Chassis_MmpsToCounts(0) == 0);
    CHECK(Chassis_MmpsToCounts(100) > 0);
    CHECK(Chassis_MmpsToCounts(1000) > Chassis_MmpsToCounts(100));
    CHECK(Chassis_MmpsToCounts(-300) == -Chassis_MmpsToCounts(300));
    CHECK(Chassis_MmpsToCounts(400) >= 0);
    CHECK(Chassis_MmpsToCounts(-400) <= 0);
}

/* 10 Hz 重复 SetSpeed 不得清积分（否则 PI 退化成 P）；
 * 反号时必须清，避免旧方向积分把车往回拽。 */
static void test_chassis_closed_loop(void)
{
    int i;
    uint32_t t = 1000U;

    stub_bsp_reset();
    Chassis_Init();
    g_enc_left = 0;
    g_enc_right = 0;

    Chassis_SetSpeed(100, 100);
    for (i = 0; i < 30; ++i) {
        Chassis_SetSpeed(100, 100);   /* 摇杆每帧都重设目标 */
        Chassis_Task(t);
        t += 10U;
    }
    /* 纯 P 输出只有 0.8*100=80 → 该侧 IN2（或取反后的 IN1）是 8320；积分若保留会明显更低。 */
    CHECK(g_pwm_raw[1] < 8200U);
#if ROBOT_CHASSIS_RIGHT_SIGN > 0
    CHECK(g_pwm_raw[3] < 8200U);
#else
    CHECK(g_pwm_raw[2] < 8200U);   /* 右履带取反：正命令走 IN1 */
#endif
    CHECK(Chassis_GetTargetLeft() == 100);
    CHECK(Chassis_GetTargetRight() == 100);

    /* 反号：积分清零，第一步输出大约是 -100，不会带着正向积分冲。 */
    Chassis_SetSpeed(-100, -100);
    t += 10U;
    Chassis_Task(t);
    CHECK(g_pwm_raw[0] < 8400U);
    CHECK(g_pwm_raw[1] == 8400U);
#if ROBOT_CHASSIS_RIGHT_SIGN > 0
    CHECK(g_pwm_raw[2] < 8400U);
    CHECK(g_pwm_raw[3] == 8400U);
#else
    CHECK(g_pwm_raw[2] == 8400U);
    CHECK(g_pwm_raw[3] < 8400U);
#endif

    /* 累计计数：Stop/Coast 不清，只在上电初始化时归零。 */
    g_enc_left = 5;
    g_enc_right = -3;
    t += 10U;
    Chassis_Task(t);
    CHECK(Chassis_GetTotalLeft() == 5);
    CHECK(Chassis_GetTotalRight() == -3 * ROBOT_CHASSIS_RIGHT_SIGN);

    Chassis_Stop();
    CHECK(Chassis_GetTotalLeft() == 5);
    CHECK(Chassis_GetTotalRight() == -3 * ROBOT_CHASSIS_RIGHT_SIGN);

    g_enc_left = 0;
    g_enc_right = 0;
    t += 10U;
    Chassis_Task(t);
    CHECK(Chassis_GetTotalLeft() == 5);
    CHECK(Chassis_GetTotalRight() == -3 * ROBOT_CHASSIS_RIGHT_SIGN);
}

static void test_pusher(void)
{
    stub_bsp_reset();
    Pusher_Init();

    Pusher_SetDuty(500);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == 500U);
    CHECK(g_pusher_dir[0] == 1U && g_pusher_dir[1] == 0U);

    Pusher_SetDuty(-500);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == 500U);
    CHECK(g_pusher_dir[0] == 0U && g_pusher_dir[1] == 1U);

    Feeder_SetDuty(300);
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == 300U);
    CHECK(g_feeder_dir[0] == 1U && g_feeder_dir[1] == 0U);
}

static void test_safety(void)
{
    SafetyTarget_t target;

    stub_bsp_reset();
    Safety_Init();
    Launcher_Init();
    Pusher_Init();

    target.target_valid = true;
    target.distance_m = 2.5f;
    target.bins = 10U;
    CHECK(Safety_CanFire(&target));

    target.distance_m = 5.0f;
    CHECK(!Safety_CanFire(&target));
    target.distance_m = 2.5f;
    target.bins = 3U;
    CHECK(!Safety_CanFire(&target));

    g_estop = true;
    Safety_Task(0);
    CHECK(Safety_IsEstop());
    CHECK(g_pwm_duty[BSP_PWM_LAUNCH_1] == 0U);
    CHECK(g_pwm_duty[BSP_PWM_PUSHER] == 0U);
    CHECK(g_pwm_duty[BSP_PWM_FEEDER] == 0U);

    g_estop = false;
    CHECK(Safety_Reset());
    CHECK(!Safety_IsEstop());
}

int main(void)
{
    test_launcher();
    test_launch_common_duty();
    test_launcher_offset_and_gate();
    test_chassis();
    test_chassis_mmps_to_counts();
    test_chassis_closed_loop();
    test_pusher();
    test_safety();

    if (g_fail == 0) {
        printf("CONTROL TESTS PASSED\n");
        return 0;
    }
    printf("%d CONTROL TEST(S) FAILED\n", g_fail);
    return 1;
}
