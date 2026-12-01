/**
 * @file    yaw_servo.c
 * @brief   PWM servo yaw backend, exposing the old Yaw_* interface.
 *
 * Calibration comes from the working F103 ICAN(2.1) build:
 *   TIM4 50 Hz, 1 CCR = 20 us
 *   horizontal servo: 49..65 -> 980..1300 us, centre 58 -> 1160 us
 *   pitch servo (历史参考；当前俯仰由 aim_control 的 7 区脉宽表驱动):
 *                     51..62 -> 1020..1240 us, centre 56 -> 1120 us
 *
 * The 42 stepper source is kept on disk but no longer compiled. A hobby servo
 * has no angle feedback, so Yaw_IsAtTarget() is a software pulse/settle check,
 * not an encoder measurement.
 */

#include "yaw_stepper.h"
#include "servo.h"
#include "robot_config.h"

#include <math.h>
#include <stddef.h>

static float    s_target_deg;
static float    s_measured_deg;
static uint16_t s_target_us;
static bool     s_homed;
static bool     s_online;
static bool     s_fault;
static bool     s_settling;
static bool     s_at_target;
static uint32_t s_settle_ms;

static uint16_t yaw_pulse_from_deg(float deg)
{
    float pulse = (float)ROBOT_SERVO_GIMBAL_YAW_MID_US;

    if (ROBOT_SERVO_GIMBAL_YAW_INVERT) {
        pulse += deg * ROBOT_SERVO_GIMBAL_YAW_US_PER_DEG;
    } else {
        pulse -= deg * ROBOT_SERVO_GIMBAL_YAW_US_PER_DEG;
    }

    if (pulse < (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MIN) {
        pulse = (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MIN;
    } else if (pulse > (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MAX) {
        pulse = (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MAX;
    }
    return (uint16_t)(pulse + 0.5f);
}

static float yaw_deg_from_pulse(uint16_t pulse)
{
    int32_t d = (int32_t)ROBOT_SERVO_GIMBAL_YAW_MID_US - (int32_t)pulse;
    float deg = (float)d / ROBOT_SERVO_GIMBAL_YAW_US_PER_DEG;

    if (ROBOT_SERVO_GIMBAL_YAW_INVERT) {
        deg = -deg;
    }
    /* 7 区表在右侧拉到 1500 µs，按 6.67 µs/° 外推会到 +51°。
     * 角度只是标称/显示量，钳回软限位；控制与到位判断用脉宽，不受影响。 */
    if (deg < ROBOT_SERVO_GIMBAL_YAW_MIN_DEG) {
        deg = ROBOT_SERVO_GIMBAL_YAW_MIN_DEG;
    } else if (deg > ROBOT_SERVO_GIMBAL_YAW_MAX_DEG) {
        deg = ROBOT_SERVO_GIMBAL_YAW_MAX_DEG;
    }
    return deg;
}

/* F103 7 区脉宽表，按画面从左到右排列。 */
static const uint16_t k_yaw_zone_us[7] = {
    ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US, ROBOT_SERVO_GIMBAL_YAW_ZONE_1_US,
    ROBOT_SERVO_GIMBAL_YAW_ZONE_2_US, ROBOT_SERVO_GIMBAL_YAW_ZONE_3_US,
    ROBOT_SERVO_GIMBAL_YAW_ZONE_4_US, ROBOT_SERVO_GIMBAL_YAW_ZONE_5_US,
    ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US
};

/* 各区中心的归一化横坐标，与 aim_control.c 的 k_yaw_zone_edge 一一对应
 * （edge[i] 与 edge[i+1] 的中点）。Yaw_SetBearingDeg() 用它把 7 档表
 * 变成连续映射；改分区边界时两张表要一起改。 */
static const float k_yaw_zone_mid[7] = {
    0.09f, 0.25f, 0.38f, 0.49f, 0.60f, 0.73f, 0.89f
};

/* 稳态时 K230 方位每帧抖 0.5–1°，换算成脉宽只有几微秒。不设死区会让
 * 舵机一直追噪声抽动，并且每 10 ms 打断一次 Yaw_IsAtTarget() 的稳定窗口。 */
#define YAW_TRACK_DEADBAND_US 10

static uint16_t yaw_zone_pulse(uint8_t zone)
{
    /* 当前机械安装方向是反的：画面最右区使用表的 0 号（1300 µs）。 */
    uint8_t idx = ROBOT_SERVO_GIMBAL_YAW_INVERT ? (uint8_t)(6U - zone) : zone;

    return k_yaw_zone_us[idx];
}

/* 写目标脉宽。小变化（死区内）直接忽略；只有超过到位窗口的转身才
 * 清稳定标志——连续跟踪时每个 tick 都清会把 FIRE 的就绪条件饿死。 */
static bool yaw_commit_pulse(uint16_t pulse)
{
    int32_t delta = (int32_t)pulse - (int32_t)s_target_us;

    if (delta < 0) {
        delta = -delta;
    }
    if (delta <= (int32_t)YAW_TRACK_DEADBAND_US) {
        return true;
    }
    if (delta > (int32_t)ROBOT_YAW_OK_WINDOW_US) {
        s_settling = false;
        s_at_target = false;
    }
    s_target_us = pulse;
    s_target_deg = yaw_deg_from_pulse(pulse);
    (void)Servo_SetPulseUs(SERVO_GIMBAL_YAW, pulse);
    return true;
}

bool Yaw_SetZone(uint8_t zone)
{
    if (zone > 6U) {
        return false;
    }
    return yaw_commit_pulse(yaw_zone_pulse(zone));
}

/**
 * @brief 连续方位 → 偏航脉宽（替代 7 档台阶）。
 *
 * 方位角先换算回画面横坐标 u（与 aim_control.c 的分区公式相同），再在
 * 7 个区中心之间分段线性插值。端点和旧分区表完全一致，只是中间不再
 * 卡在 100 µs（≈15°）的台阶上。
 */
bool Yaw_SetBearingDeg(float bearing_deg)
{
    float u = 0.5f + bearing_deg / ROBOT_CAM_HFOV_DEG;
    float pulse;
    uint8_t i;

    if (u < 0.0f) {
        u = 0.0f;
    } else if (u > 1.0f) {
        u = 1.0f;
    }

    pulse = (float)yaw_zone_pulse(6U);
    for (i = 0U; i < 6U; ++i) {
        float lo = k_yaw_zone_mid[i];
        float hi = k_yaw_zone_mid[i + 1U];

        if (u <= hi) {
            float t;
            float p0;
            float p1;

            if (u <= lo) {
                pulse = (float)yaw_zone_pulse(i);
                break;
            }
            t = (u - lo) / (hi - lo);
            p0 = (float)yaw_zone_pulse(i);
            p1 = (float)yaw_zone_pulse((uint8_t)(i + 1U));
            pulse = p0 + t * (p1 - p0);
            break;
        }
    }

    if (pulse < (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MIN) {
        pulse = (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MIN;
    } else if (pulse > (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MAX) {
        pulse = (float)ROBOT_SERVO_GIMBAL_YAW_PULSE_MAX;
    }
    return yaw_commit_pulse((uint16_t)(pulse + 0.5f));
}

void Yaw_Init(YawSendFn send, uint32_t now_ms)
{
    (void)send;
    s_target_deg = 0.0f;
    s_measured_deg = 0.0f;
    s_target_us = ROBOT_SERVO_GIMBAL_YAW_BOOT_US;
    s_homed = true;          /* centred by Servo_Init()/mechanical fixture */
    s_online = true;
    s_fault = false;
    s_settling = false;
    s_at_target = false;
    s_settle_ms = now_ms;
}

bool Yaw_RequestHome(uint32_t now_ms)
{
    (void)now_ms;
    s_target_deg = 0.0f;
    s_target_us = ROBOT_SERVO_GIMBAL_YAW_BOOT_US;
    (void)Servo_SetPulseUs(SERVO_GIMBAL_YAW, s_target_us);
    s_settling = false;
    s_at_target = false;
    s_homed = true;
    s_online = true;
    return true;
}

bool Yaw_SetHomeZero(uint32_t now_ms)
{
    (void)now_ms;
    return true;   /* no stored zero in a hobby servo */
}

bool Yaw_SetAngleDeg(float deg)
{
    bool in_limits = true;
    float old_target = s_target_deg;
    float clamped = deg;
    uint16_t pulse;

    if (clamped < ROBOT_SERVO_GIMBAL_YAW_MIN_DEG) {
        clamped = ROBOT_SERVO_GIMBAL_YAW_MIN_DEG;
        in_limits = false;
    } else if (clamped > ROBOT_SERVO_GIMBAL_YAW_MAX_DEG) {
        clamped = ROBOT_SERVO_GIMBAL_YAW_MAX_DEG;
        in_limits = false;
    }

    pulse = yaw_pulse_from_deg(clamped);
    s_target_deg = clamped;
    s_target_us = pulse;
    (void)Servo_SetPulseUs(SERVO_GIMBAL_YAW, pulse);

    if (fabsf(clamped - old_target) > 0.01f) {
        s_settling = false;
        s_at_target = false;
    }
    return in_limits;
}

void Yaw_Stop(void)
{
    uint16_t cur = Servo_GetPulseUs(SERVO_GIMBAL_YAW);

    if (cur == 0U) {
        cur = ROBOT_SERVO_GIMBAL_YAW_BOOT_US;
    }
    s_target_us = cur;
    s_target_deg = yaw_deg_from_pulse(cur);
    s_measured_deg = s_target_deg;
    (void)Servo_SetPulseUs(SERVO_GIMBAL_YAW, cur);
    s_settling = false;
    s_at_target = true;
}

void Yaw_Task(uint32_t now_ms)
{
    uint16_t cur = Servo_GetPulseUs(SERVO_GIMBAL_YAW);
    int32_t err;

    if (cur == 0U) {
        cur = ROBOT_SERVO_GIMBAL_YAW_BOOT_US;
    }
    s_measured_deg = yaw_deg_from_pulse(cur);
    err = (int32_t)cur - (int32_t)s_target_us;
    if (err < 0) {
        err = -err;
    }

    if (err <= (int32_t)ROBOT_YAW_OK_WINDOW_US) {
        if (!s_settling) {
            s_settling = true;
            s_settle_ms = now_ms;
        }
        s_at_target = (uint32_t)(now_ms - s_settle_ms) >= ROBOT_YAW_SETTLE_MS;
    } else {
        s_settling = false;
        s_at_target = false;
    }
}

float Yaw_GetTargetDeg(void)
{
    return s_target_deg;
}

float Yaw_GetMeasuredDeg(void)
{
    return s_measured_deg;
}

bool Yaw_IsAtTarget(void)
{
    return s_homed && s_online && !s_fault && s_at_target;
}

bool Yaw_IsHomed(void)
{
    return s_homed;
}

bool Yaw_IsOnline(uint32_t now_ms)
{
    (void)now_ms;
    return s_online;
}

bool Yaw_HasFault(void)
{
    return s_fault;
}

void Yaw_ClearFault(void)
{
    s_fault = false;
    s_online = true;
}

uint8_t Yaw_GetLastStatus(void)
{
    return 0U;
}

uint8_t Yaw_GetLastFunc(void)
{
    return 0U;
}

uint8_t Yaw_GetFlags(void)
{
    return 0U;
}

uint8_t Yaw_GetHomeTries(void)
{
    return 0U;
}

uint8_t Yaw_GetCapture(const uint8_t **buf)
{
    if (buf != NULL) {
        *buf = NULL;
    }
    return 0U;
}

uint32_t Yaw_GetRxTotal(void)
{
    return 0U;
}

uint8_t Yaw_GetTxCapture(const uint8_t **buf)
{
    if (buf != NULL) {
        *buf = NULL;
    }
    return 0U;
}

void Yaw_FeedByte(uint8_t byte, uint32_t now_ms)
{
    (void)byte;
    (void)now_ms;
}
