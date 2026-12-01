/**
 * @file    aim_control.c
 * @brief   aim_control.h 的实现：跟随目标、算俯仰、判定是否真的瞄准。
 *
 * ============================================================================
 * 一、每 10 ms 的执行顺序
 * ============================================================================
 *   1. 急停？ → 停偏航（只停一次）、舵机照常跑斜坡、返回
 *   2. 没有可用目标 / 目标有歧义？ → 偏航保持，俯仰先保持最后脉宽
 *      ROBOT_AIM_PITCH_HOLD_MS，超时才回中位，然后返回
 *   3. 偏航：Yaw_SetAngleDeg(目标方位)
 *   4. 俯仰：查弹道表 → 有解就用表里的俯仰角和占空比；
 *      没解就用 K230 的躯干质心 B 纵向坐标做视觉映射（肩线中点按肩宽下推）；
 *      >3 m 时固定到 1240 µs（带 2.8 m 回差与断流保持）
 *   5. 雷达塔俯仰：MODE=2 时在 -10°~+5° 之间 2 s 往返扫描；
 *      旧的"按距离算 atan"闭环只在 MODE=0 时参与编译
 *   6. Servo_Task()：把舵机按斜坡推进一步
 *   7. 把雷达塔**实际**仰角反馈给感知层（用于距离的水平分量修正）
 *   8. 判定是否瞄准到位
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 本函数内部调用 Servo_Task()，外面不要再调第二次。
 * 2. 急停时偏航只发一次停止命令（s_yaw_stopped 标记），
 *    否则每 10 ms 发一帧会把串口灌满。
 * 3. "雷达测距控制出球速度"这一步只在弹道表**无解**时生效
 *    （ROBOT_LAUNCH_DUTY_AUTO），表里有解时以实测表为准。
 * 4. 省赛旧协议直连模式（ROBOT_PERC_VISION_ONLY）下：距离是占位值，
 *    弹道表与雷达塔/雷达舵机完全不参与；偏航跟分区方位、俯仰只走
 *    视觉闭环。发射轮改由 FIRE 前置校验时的 ArmLaunchDuty 统一装填。
 */

#include "aim_control.h"
#include "ballistics.h"
#include "perception.h"
#include "robot_config.h"
#include "safety.h"
#include "servo.h"
#include "launcher_tb6612.h"
#include "yaw_stepper.h"

#include <math.h>

static bool     s_aimed;         /* 已经瞄准并稳定 */
static bool     s_in_limits;     /* 目标在云台行程内 */
static bool     s_ballistics_ok; /* 本次俯仰来自实测弹道表 */
static bool     s_settling;      /* 正在"瞄准窗口内"计时 */
static bool     s_yaw_stopped;   /* 急停时已经发过停止命令 */
static uint32_t s_settle_ms;     /* 进入瞄准窗口的时刻 */
/* 俯仰防抖：>3 m 的 1240 µs 是锁存的，无目标时先保持最后脉宽再回中位。
 * 否则 K230 漏检一帧、雷达断流一拍，炮口就会"抬升—回中—再抬升"地循环。 */
static bool     s_far_pitch;     /* 当前按远距俯仰处理 */
static uint8_t  s_far_id;        /* 锁存对应的目标 ID（换人立即复位） */
static uint32_t s_far_ms;        /* 最近一次看到 >3 m 的时刻 */
static bool     s_pitch_hold_valid;
static uint16_t s_pitch_hold_us; /* 上一次给俯仰的目标脉宽（不含手动偏移） */
static uint32_t s_pitch_hold_ms;
/* 「抬头/低头」的偏移，叠加在自动瞄准算出的基准脉宽上。
 * 多次累加，只有「默认模式」清零。 */
static int16_t  s_manual_pitch_us;
static int32_t  s_pitch_base_us;   /* 最近一次基准（不含手动偏移） */
#if ROBOT_YAW_RETURN_ZERO_ON_LOSS
static bool     s_target_missing;/* 当前处于无目标状态 */
static uint32_t s_target_missing_ms; /* 进入无目标状态的时刻 */
#endif
#if (ROBOT_LIDAR_TILT_MODE == 0)
static float    s_lidar_tilt_hold_deg;   /* 上一次按距离闭环的仰角 */
static uint32_t s_lidar_tilt_hold_ms;    /* 该值刷新的时刻 */
static bool     s_lidar_tilt_hold_valid;
static bool     s_lidar_boot_alt;        /* 搜索阶梯：当前在远档(true)/近档 */
static uint32_t s_lidar_alt_ms;          /* 当前档位开始的时刻 */
#endif

/* K230 横向 7 区边界，与视觉脚本 RATIO_LIST 完全一致。 */
static const float k_yaw_zone_edge[8] = {
    0.00f, 0.18f, 0.32f, 0.44f, 0.54f, 0.66f, 0.80f, 0.98f
};
static uint8_t s_yaw_zone = 3U;
static uint8_t s_yaw_zone_cand = 3U;
static uint8_t s_yaw_zone_votes;
static bool    s_yaw_zone_valid;

/**
 * @brief  算雷达塔应该抬多少度，让波束打在人的腰部而不是小腿。
 *
 * 几何：雷达装在高度 H_LIDAR，瞄准点在 H_AIM，距离 r。
 *       需要的仰角 = atan((H_AIM - H_LIDAR) / r)
 *
 * 例：雷达 0.31 m，腰部 0.85 m，距离 2.5 m
 *     仰角 = atan(0.54 / 2.5) = atan(0.216) ≈ 12.2°，再叠加软件偏移
 *     ROBOT_LIDAR_TILT_OFFSET_DEG（当前 −6.5°，压低机械零位残差）。
 *
 * ★ 为什么用"上一帧的距离"而不是当前距离：
 *   要算仰角需要距离，而距离正是雷达要测的东西——这是个循环依赖。
 *   解法是用上一帧的距离做先验，然后步进、驻留、再测一次。
 *   在 10 Hz 的雷达下，这个滞后只有 100 ms，对走路速度没有影响。
 *
 * ★ 距离小于 0.5 m 时按 2.5 m 算：近距离时 atan 会急剧趋近 90°，
 *   让云台猛抬。钳一个下限能避免目标突然凑近时云台抽风。
 *
 * ★ 距离下限还钳到 ROBOT_LIDAR_TILT_AIM_MIN_R_M（= 发球最近距离 1.5 m），
 *   命令角因此不超过 13.3°。1 m 内的近距回波（路过的人、桌沿）会把
 *   atan 推到 20–35°，波束越过人反而丢目标；那段本来也不能发球。
 *
 * ★ 只有装了舵机才有意义（ROBOT_LIDAR_TILT_SERVO_PRESENT）。
 *   没装的话波束保持水平，下面的修正会归零——这是诚实的值，不是假装。
 */
#if (ROBOT_LIDAR_TILT_SERVO_PRESENT && !ROBOT_LIDAR_TILT_CALIB && \
     (ROBOT_LIDAR_TILT_MODE == 0))
static float lidar_tilt_for(float range_m)
{
    float h = ROBOT_LIDAR_AIM_HEIGHT_M - ROBOT_LIDAR_HEIGHT_M;
    float r = (range_m > 0.5f) ? range_m : ROBOT_LIDAR_TILT_BOOTSTRAP_M;

    if (r < ROBOT_LIDAR_TILT_AIM_MIN_R_M) {
        r = ROBOT_LIDAR_TILT_AIM_MIN_R_M;
    }

    float deg = atanf(h / r) * (180.0f / 3.14159265f) +
                ROBOT_LIDAR_TILT_OFFSET_DEG;

    /* 钳到舵机的机械行程内 */
    if (deg < ROBOT_SERVO_LIDAR_TILT_MIN_DEG) {
        deg = ROBOT_SERVO_LIDAR_TILT_MIN_DEG;
    } else if (deg > ROBOT_SERVO_LIDAR_TILT_MAX_DEG) {
        deg = ROBOT_SERVO_LIDAR_TILT_MAX_DEG;
    }
    return deg;
}
#endif

/**
 * @brief  按 K230 的纵向中心查 7 区俯仰表（脉搏/角度），区中点之间线性插值。
 *
 * ★ 相机**固定在立柱上**（不在云台上）：v 只说明目标在画面里的高低，
 *   不是炮口的闭环反馈。这里做的是"经验高度映射"——目标落在哪一区，
 *   炮口就落到该区预先标定的值；区之间插值，避免最近邻造成的台阶。
 * ★ v 是 K230 的**躯干质心 B**（视觉识别.py `_center_of`）：全躯干可见时
 *   仍取肩/胯四点均值（与旧值一致，本表就是按它标定的）；胯出画时由肩线
 *   中点向下推 ratio×肩宽，ratio 在全身可见的帧里在线学习；脸不参与。
 *   现场实测：站立约在区域 4（1090 µs，对准躯干），弯腰到区域 5
 *   （1040 µs）；区域 6/7 基本不出现，脉宽继续下压到 1020/1010 µs。
 * ★ 有弹道解时本映射不参与——球该飞的角由实测表说了算。
 */
#if ROBOT_AIM_PITCH_FROM_VISION
/* K230 的 7 个纵向分区中点（与视觉识别.py 的 RATIO_LIST 一致）。
 * 0 = 画面顶部（区域 1），6 = 底部（区域 7）。 */
static const float k_pitch_zone_mid[7] = {
    0.09f, 0.25f, 0.38f, 0.49f, 0.60f, 0.73f, 0.89f
};
static const float k_pitch_zone_deg[7] = {
    ROBOT_AIM_PITCH_ZONE_0_DEG, ROBOT_AIM_PITCH_ZONE_1_DEG,
    ROBOT_AIM_PITCH_ZONE_2_DEG, ROBOT_AIM_PITCH_ZONE_3_DEG,
    ROBOT_AIM_PITCH_ZONE_4_DEG, ROBOT_AIM_PITCH_ZONE_5_DEG,
    ROBOT_AIM_PITCH_ZONE_6_DEG
};
/* 7 区脉宽表，按 vert 升序排好（区域 1 → 7）。PITCH_INVERT 在这里
 * 一次性反查，后面就只做插值。
 * ★ 原始脉宽模式绕过 Servo 的角度取反，所以反查必须留在本文件。 */
#if ROBOT_SERVO_GIMBAL_PITCH_INVERT
static const float k_pitch_pulse_eff[7] = {
    (float)ROBOT_AIM_PITCH_PULSE_6, (float)ROBOT_AIM_PITCH_PULSE_5,
    (float)ROBOT_AIM_PITCH_PULSE_4, (float)ROBOT_AIM_PITCH_PULSE_3,
    (float)ROBOT_AIM_PITCH_PULSE_2, (float)ROBOT_AIM_PITCH_PULSE_1,
    (float)ROBOT_AIM_PITCH_PULSE_0
};
#else
static const float k_pitch_pulse_eff[7] = {
    (float)ROBOT_AIM_PITCH_PULSE_0, (float)ROBOT_AIM_PITCH_PULSE_1,
    (float)ROBOT_AIM_PITCH_PULSE_2, (float)ROBOT_AIM_PITCH_PULSE_3,
    (float)ROBOT_AIM_PITCH_PULSE_4, (float)ROBOT_AIM_PITCH_PULSE_5,
    (float)ROBOT_AIM_PITCH_PULSE_6
};
#endif

/* 在 7 个分区中点之间做分段线性插值，区间外钳到端点。
 * 旧的最近邻映射在人停在一区内移动时命令完全不变，跨区才跳 2~4°，
 * 看起来就是"俯仰不动"；插值后命令随 vert 连续变化。 */
static float pitch_lerp(const float *table, float vert)
{
    uint8_t i;

    if (vert <= k_pitch_zone_mid[0]) {
        return table[0];
    }
    if (vert >= k_pitch_zone_mid[6]) {
        return table[6];
    }
    for (i = 0U; i < 6U; ++i) {
        if (vert <= k_pitch_zone_mid[i + 1U]) {
            float k = (vert - k_pitch_zone_mid[i]) /
                      (k_pitch_zone_mid[i + 1U] - k_pitch_zone_mid[i]);
            return table[i] + k * (table[i + 1U] - table[i]);
        }
    }
    return table[6];
}

/* 人物纵向中心 → 俯仰角（连续插值）。 */
static float vision_pitch_for(float vert)
{
    float deg = pitch_lerp(k_pitch_zone_deg, vert);

    if (deg < ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG) {
        deg = ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG;
    } else if (deg > ROBOT_SERVO_GIMBAL_PITCH_MAX_DEG) {
        deg = ROBOT_SERVO_GIMBAL_PITCH_MAX_DEG;
    }
    return deg;
}

/* 人物纵向中心 → 俯仰脉宽（同一张表，连续插值）。 */
static uint16_t vision_pulse_for(float vert)
{
    return (uint16_t)(pitch_lerp(k_pitch_pulse_eff, vert) + 0.5f);
}
#endif

/**
 * @brief  雷达距离 → 四轮共模占空比（弹道表为空时的回退映射）。
 *
 * 近慢远快：按 ROBOT_LAUNCH_DUTY_TABLE 的节点线性插值，区间外钳到端点。
 * ≥3.0 m 取最后一项 480‰。
 * ★ 返回的是占空比不是速度；而且给到 Launcher_SetCommonDuty 时仍会被
 *   标定带（DUTY_MIN..MAX）再拒一次，所以这里不需要自己防越界。
 */
#if ROBOT_LAUNCH_DUTY_AUTO
#define DUTY_EDGE(e, d)  (e),
#define DUTY_VALUE(e, d) (d),
static const float   k_duty_edge_m[] =
    { ROBOT_LAUNCH_DUTY_TABLE(DUTY_EDGE) };
static const int16_t k_duty_permille[] =
    { ROBOT_LAUNCH_DUTY_TABLE(DUTY_VALUE) };

static float   s_duty_range_m;       /* 调速专用的平滑距离 */
static bool    s_duty_range_valid;
static uint8_t s_duty_range_jump_n;  /* 连续越界帧数（野值判定） */

static int16_t range_duty_for(float range_m)
{
    const uint8_t n =
        (uint8_t)(sizeof(k_duty_edge_m) / sizeof(k_duty_edge_m[0]));
    uint8_t i = 0U;

    if (range_m <= k_duty_edge_m[0]) {
        return k_duty_permille[0];
    }
    while ((i + 1U < n) && (range_m >= k_duty_edge_m[i + 1U])) {
        ++i;
    }
    if (i + 1U >= n) {
        return k_duty_permille[n - 1U];
    }
    {
        float k = (range_m - k_duty_edge_m[i]) /
                  (k_duty_edge_m[i + 1U] - k_duty_edge_m[i]);
        return (int16_t)((float)k_duty_permille[i] +
                         k * (float)(k_duty_permille[i + 1U] -
                                     k_duty_permille[i]) + 0.5f);
    }
}

/**
 * @brief  调速用距离滤波：一阶低通 + 单帧野值剔除。
 *
 * 为什么要滤波：雷达探针 160 ms 一次，同一个人静止时相邻测距也能差
 * ±0.5 m。距离→占空比表在 2.8–3.0 m 段斜率是 250‰/m，直接查表会让
 * 摩擦轮转速跟着噪声"忽大忽小"；近处和 >3 m 落在平缓/饱和段，所以
 * 现场只有中段能看出来。
 *
 * 野值：人蹲下时波束越过人、打到背后的墙，会报一个远得多的距离。
 * 这类单帧跳变不能信——否则转速会在一帧里从近距档跳到 480‰，下一帧
 * 又掉回来。连续 ROBOT_LAUNCH_DUTY_RANGE_JUMP_N 帧都越过门限，才认为
 * 人真的换了位置，直接跟上（不吃低通滞后）。
 */
static float duty_range_filter(float raw)
{
    if (!s_duty_range_valid) {
        s_duty_range_m = raw;
        s_duty_range_valid = true;
        s_duty_range_jump_n = 0U;
        return raw;
    }

    if (raw > s_duty_range_m + ROBOT_LAUNCH_DUTY_RANGE_JUMP_M ||
        raw < s_duty_range_m - ROBOT_LAUNCH_DUTY_RANGE_JUMP_M) {
        if (s_duty_range_jump_n < 0xFFU) {
            s_duty_range_jump_n++;
        }
        if (s_duty_range_jump_n < ROBOT_LAUNCH_DUTY_RANGE_JUMP_N) {
            return s_duty_range_m;   /* 单帧野值：不信，速度保持不变 */
        }
        s_duty_range_m = raw;
        s_duty_range_jump_n = 0U;
        return raw;
    }

    s_duty_range_jump_n = 0U;
    s_duty_range_m += (raw - s_duty_range_m) /
                      (float)(1U << ROBOT_LAUNCH_DUTY_RANGE_EMA_SHIFT);
    return s_duty_range_m;
}

/**
 * @brief  把"距离对应出球速度"真正下发到发射轮。
 *
 * @param range_m 雷达测到的目标水平距离
 * @param force   true = 即使算出来的值没变也重新装填（FIRE 前置校验用），
 *                同时把滤波器快照到当前距离（新的一球不从旧距离爬过来）
 *
 * ★ 为什么必须"变了才写"：Launcher_SetCommonDuty 每次都会清掉稳定计时，
 *   而 Launcher_IsReady 要求"到位并保持 100 ms"。跟踪时每 10 ms 写一遍，
 *   ready 就永远为假，每一球都会在 800 ms 后超时放弃。
 * ★ 跟踪时的距离先过低通和野值门限再查表，否则雷达噪声会直接变成
 *   转速波动（现场：人站 1–3 m 时转速忽大忽小）。
 * ★ force 存在的理由：Launcher_Stop 之后四轮目标是 0，但 s_common_duty
 *   还留着旧值。此时"值没变"不等于"轮子在转"，必须重新装填一次。
 */
static void aim_apply_duty(float range_m, bool force)
{
    int16_t duty;
    int16_t cur;

    if (range_m <= 0.0f || range_m > ROBOT_FIRE_MAX_DIST_M) {
        return;   /* 距离还没测出来 / 不可达：不动速度 */
    }

    if (force) {
        s_duty_range_m = range_m;
        s_duty_range_valid = true;
        s_duty_range_jump_n = 0U;
    } else {
        range_m = duty_range_filter(range_m);
    }

    duty = range_duty_for(range_m);
    cur = Launcher_GetCommonDuty();

    if (!force &&
        duty <= (int16_t)(cur + ROBOT_LAUNCH_DUTY_AUTO_QUANT) &&
        duty >= (int16_t)(cur - ROBOT_LAUNCH_DUTY_AUTO_QUANT)) {
        return;
    }
    (void)Launcher_SetCommonDuty(duty);
}
#endif

static uint8_t yaw_zone_raw(float bearing_deg)
{
    float u = 0.5f + bearing_deg / ROBOT_CAM_HFOV_DEG;
    uint8_t i;

    if (u < 0.0f) {
        u = 0.0f;
    } else if (u > 1.0f) {
        u = 1.0f;
    }
    for (i = 0U; i < 7U; ++i) {
        if (u < k_yaw_zone_edge[i + 1U]) {
            return i;
        }
    }
    return 6U;
}

/**
 * @brief 连续 b → 7 区，带边界滞回和 2 帧确认。
 *
 * 视觉层仍上报连续方位角，但瞄准轴只允许落在 7 个 F103 脉宽档位上。
 * 人停在白线附近时，不允许每帧 2/3 区来回跳。
 */
static uint8_t yaw_zone_for_bearing(float bearing_deg)
{
    float u = 0.5f + bearing_deg / ROBOT_CAM_HFOV_DEG;
    float hyst = ROBOT_YAW_ZONE_HYST_DEG / ROBOT_CAM_HFOV_DEG;
    uint8_t raw = yaw_zone_raw(bearing_deg);

    if (u < 0.0f) {
        u = 0.0f;
    } else if (u > 1.0f) {
        u = 1.0f;
    }

    if (!s_yaw_zone_valid) {
        s_yaw_zone = raw;
        s_yaw_zone_cand = raw;
        s_yaw_zone_votes = 0U;
        s_yaw_zone_valid = true;
        return s_yaw_zone;
    }

    if (raw != s_yaw_zone) {
        if (raw > s_yaw_zone) {
            if (u < k_yaw_zone_edge[s_yaw_zone + 1U] + hyst) {
                raw = s_yaw_zone;
            }
        } else {
            if (u > k_yaw_zone_edge[s_yaw_zone] - hyst) {
                raw = s_yaw_zone;
            }
        }
    }

    if (raw != s_yaw_zone) {
        if (raw != s_yaw_zone_cand) {
            s_yaw_zone_cand = raw;
            s_yaw_zone_votes = 1U;
        } else if (s_yaw_zone_votes < 0xFFU) {
            s_yaw_zone_votes++;
            if (s_yaw_zone_votes >= ROBOT_YAW_ZONE_DEBOUNCE) {
                s_yaw_zone = raw;
                s_yaw_zone_votes = 0U;
            }
        }
    } else {
        s_yaw_zone_cand = s_yaw_zone;
        s_yaw_zone_votes = 0U;
    }
    return s_yaw_zone;
}

static void yaw_zone_reset(void)
{
    s_yaw_zone = 3U;
    s_yaw_zone_cand = 3U;
    s_yaw_zone_votes = 0U;
    s_yaw_zone_valid = false;
}

/* 所有俯仰写出都必须经过这两个 helper，否则手动偏移会在某条分支上丢失。 */
static void pitch_write_pulse(uint16_t base_us)
{
    int32_t us;

    s_pitch_base_us = (int32_t)base_us;
    us = s_pitch_base_us + (int32_t)s_manual_pitch_us;

    /* 手动偏移只允许在 7 区表内微调：再往外就是机械限位，
     * 舵机顶着会持续堵转。 */
    if (us < (int32_t)ROBOT_AIM_PITCH_PULSE_0) us = (int32_t)ROBOT_AIM_PITCH_PULSE_0;
    if (us > (int32_t)ROBOT_AIM_PITCH_PULSE_6) us = (int32_t)ROBOT_AIM_PITCH_PULSE_6;
    (void)Servo_SetPulseUs(SERVO_GIMBAL_PITCH, (uint16_t)us);
}

static void pitch_write_deg(float base_deg)
{
    (void)Servo_SetAngle(SERVO_GIMBAL_PITCH,
                         base_deg + (float)s_manual_pitch_us /
                                        ROBOT_SERVO_US_PER_DEG);
}

/**
 * @brief  初始化。舵机层在这里一并初始化（俯仰会被摆到中位）。
 */
void AimControl_Init(uint32_t now_ms)
{
    Servo_Init(now_ms);
    /* F103-calibrated boot pulses: yaw 1160us, pitch 1120us. */
    (void)Servo_SetPulseUsNow(SERVO_GIMBAL_YAW, ROBOT_SERVO_GIMBAL_YAW_BOOT_US);
    (void)Servo_SetPulseUsNow(SERVO_GIMBAL_PITCH, ROBOT_SERVO_PITCH_BOOT_US);
    s_aimed = false;
    s_in_limits = true;
    s_ballistics_ok = false;
    s_settling = false;
    s_yaw_stopped = false;
    s_settle_ms = 0U;
    s_far_pitch = false;
    s_far_id = 0xFFU;          /* 与任何 K230 轨迹 ID 都不相等 */
    s_far_ms = 0U;
    s_pitch_hold_valid = false;
    s_pitch_hold_us = ROBOT_SERVO_PITCH_BOOT_US;
    s_pitch_hold_ms = 0U;
    s_manual_pitch_us = 0;
    s_pitch_base_us = (int32_t)ROBOT_SERVO_PITCH_BOOT_US;
#if ROBOT_LAUNCH_DUTY_AUTO
    s_duty_range_m = 0.0f;
    s_duty_range_valid = false;
    s_duty_range_jump_n = 0U;
#endif
#if ROBOT_YAW_RETURN_ZERO_ON_LOSS
    s_target_missing = true;
    s_target_missing_ms = now_ms;
#endif
    #if (ROBOT_LIDAR_TILT_MODE == 0)
    s_lidar_tilt_hold_deg = 0.0f;
    s_lidar_tilt_hold_ms = 0U;
    s_lidar_tilt_hold_valid = false;
    s_lidar_boot_alt = false;
    s_lidar_alt_ms = now_ms;
#endif
    yaw_zone_reset();
}

/**
 * @brief  语音「抬头/低头」：在自动瞄准结果上叠加一个俯仰偏移。
 * @param  cdeg 偏移量，单位 0.01°；正 = 抬头。单次建议 300（约 3°）。
 * @note   多次命令累加，累计上限 ±ROBOT_AIM_MANUAL_PITCH_MAX_US。
 * @note   偏移再按**当前基准**钳在 7 区表内：抬头最多到区域 1（1280 µs），
 *         低头最多到区域 7（1010 µs）。端点处不再累计，反向立刻能动。
 * @note   没有超时；只有「默认模式」会清零。
 */
void AimControl_NudgePitchCdeg(int16_t cdeg)
{
    int32_t delta = (int32_t)((float)cdeg * ROBOT_SERVO_US_PER_DEG / 100.0f);
    int32_t v = (int32_t)s_manual_pitch_us + delta;
    int32_t lo = (int32_t)ROBOT_AIM_PITCH_PULSE_0 - s_pitch_base_us;
    int32_t hi = (int32_t)ROBOT_AIM_PITCH_PULSE_6 - s_pitch_base_us;

    if (v < lo) v = lo;
    if (v > hi) v = hi;
    if (v > (int32_t)ROBOT_AIM_MANUAL_PITCH_MAX_US) {
        v = (int32_t)ROBOT_AIM_MANUAL_PITCH_MAX_US;
    }
    if (v < -(int32_t)ROBOT_AIM_MANUAL_PITCH_MAX_US) {
        v = -(int32_t)ROBOT_AIM_MANUAL_PITCH_MAX_US;
    }
    s_manual_pitch_us = (int16_t)v;
}

/** @brief 清掉手动俯仰偏移（「默认模式」与初始化）。 */
void AimControl_ClearPitchOffset(void)
{
    s_manual_pitch_us = 0;
}

/**
 * @brief  按当前目标的距离把发射轮装填到对应速度（发球前置校验调用）。
 *
 * 作用：让"按下 FIRE"本身就能把轮子转到该有的速度，而不是要求操作员
 * 先手动选旋球档/设速度。跟踪时的持续调速在 AimControl_Task 里做，
 * 但那里只在发射轮**已经转着**时才动手；STOP 之后要再发球，就靠这里。
 *
 * ★ 每次调用都会重新下发（哪怕是同一个值），因此会重启 100 ms 的稳定计时。
 *   它只该在"这一球即将开始"时调用一次，不要每 10 ms 调。
 */
void AimControl_ArmLaunchDuty(void)
{
#if ROBOT_LAUNCH_DUTY_AUTO
    PerceptionTarget_t t;
    BallisticsSolution_t sol;

    if (!Perception_GetPrimary(&t) || t.ambiguous) {
        return;
    }

    /* 旧协议模式下距离是配置里的固定值，不是测量值：拿它查弹道表
     * 等于用假距离算真速度，所以直接走距离→占空比的回退映射。 */
    if (!Perception_IsVisionOnly() &&
        Ballistics_Solve(Launcher_GetMode(), t.range_m, &sol)) {
        (void)Launcher_SetCommonDuty((int16_t)sol.duty_permille);
        return;
    }
    aim_apply_duty(t.range_m, true);
#else
    /* Fixed-speed build: FIRE must re-arm the wheels even after a STOP or a
     * link-loss stop zeroed the targets. The watchdog / E-stop still owns the
     * final stop; this is only re-loading the configured test speed. */
    (void)Launcher_SetCommonDuty(ROBOT_LAUNCH_DUTY_PERMILLE);
#endif
}

/**
 * @brief  每 10 ms 的瞄准任务。
 *
 * 下面按执行顺序分段说明，代码里的注释也是按这个顺序写的。
 */
void AimControl_Task(uint32_t now_ms)
{
    PerceptionTarget_t t;
    BallisticsSolution_t sol;
    float pitch_deg = ROBOT_AIM_PITCH_DEFAULT_DEG;
    float pitch_err;
    uint16_t pitch_pulse = ROBOT_SERVO_PITCH_BOOT_US;
    bool pitch_use_pulse = false;
    uint8_t yaw_zone;
    bool yaw_ok;

    /* 每帧先复位"俯仰来自弹道表"这个标志，只有真的查到表才置真 */
    s_ballistics_ok = false;

    /* ---- 1. 急停：偏航必须显式停下 ---- */
    if (Safety_IsEstop()) {
        /* An e-stop must not leave the head sweeping at the target. The yaw
         * axis is an absolute-position stepper, so without an explicit stop it
         * would happily finish the move it was given. Pitch keeps its pulse
         * train running so an in-flight slew settles instead of freezing. */
        if (!s_yaw_stopped) {
            s_yaw_stopped = true;   /* 只发一次，否则 10 ms 一帧会灌满串口 */
            Yaw_Stop();
        }
        s_aimed = false;
        s_settling = false;
        Servo_Task(now_ms);         /* 舵机继续收尾，不硬冻 */
        return;
    }
    s_yaw_stopped = false;          /* 急停解除后允许再次停 */

#if ROBOT_GIMBAL_PITCH_ZONE_TEST
    /* 台架标定：不给目标也轮转 7 区。先从中区（区域 4）往上走到顶部，
     * 最后才到区域 1 的 1280 µs。手放在电源旁；顶死就断电并把
     * PULSE_6 / PULSE_5 各收 20–40 µs。 */
    {
        static const uint16_t k_test[7] = {
            ROBOT_AIM_PITCH_PULSE_3,  /* 区域 4 */
            ROBOT_AIM_PITCH_PULSE_2,  /* 区域 5 */
            ROBOT_AIM_PITCH_PULSE_1,  /* 区域 6 */
            ROBOT_AIM_PITCH_PULSE_0,  /* 区域 7 */
            ROBOT_AIM_PITCH_PULSE_4,  /* 区域 3 */
            ROBOT_AIM_PITCH_PULSE_5,  /* 区域 2 */
            ROBOT_AIM_PITCH_PULSE_6   /* 区域 1 */
        };
        static uint32_t test_ms;
        static uint8_t test_idx;

        if (test_ms == 0U || (uint32_t)(now_ms - test_ms) >= 1500U) {
            test_ms = now_ms;
            pitch_write_pulse(k_test[test_idx]);
            test_idx = (uint8_t)((test_idx + 1U) % 7U);
        }
        s_aimed = false;
        s_settling = false;
        Servo_Task(now_ms);
        return;
    }
#endif

#if (ROBOT_LIDAR_TILT_SERVO_PRESENT && ROBOT_LIDAR_TILT_CALIB)
    /* ---- 标定模式：把雷达俯仰舵机钉死在固定角度，**无视距离** ----
     * 放在"有没有目标"判断之前，所以有没有目标都会执行，基准是稳的，
     * 可以直接量角、对中位、记限位。标定完把 ROBOT_LIDAR_TILT_CALIB 改回 0。 */
    (void)Servo_SetAngle(SERVO_LIDAR_TILT, ROBOT_LIDAR_TILT_HOLD_DEG);
#endif
#if (ROBOT_LIDAR_TILT_SERVO_PRESENT && !ROBOT_LIDAR_TILT_CALIB && \
     ROBOT_LIDAR_TILT_FIXED_MID)
    /* ---- 正常模式：雷达俯仰固定中位，不按距离改变 ----
     * 放在"有没有目标"判断之前，两条分支都覆盖。目标不变时 servo.c 的
     * 死区不会重写脉宽，所以这里每 10 ms 重申也不会让舵机嗡嗡响。 */
    (void)Servo_SetAngle(SERVO_LIDAR_TILT, 0.0f);
#endif
#if (ROBOT_LIDAR_TILT_SERVO_PRESENT && !ROBOT_LIDAR_TILT_CALIB && \
     ROBOT_LIDAR_TILT_SWEEP)
    /* ---- 正常模式：雷达俯仰往返扫描 ----
     * 三角波直接从 now_ms 算相位，不需要额外状态；放在"有没有目标"
     * 判断之前，所以有目标/无目标都在扫。2 s 一个完整往返 = 单程
     * 15°/s，远处 300°/s 的斜坡不会限制它。 */
    {
        uint32_t half = ROBOT_LIDAR_TILT_SCAN_PERIOD_MS / 2U;
        uint32_t ph   = now_ms % ROBOT_LIDAR_TILT_SCAN_PERIOD_MS;
        float t;

        if (ph > half) {
            ph = ROBOT_LIDAR_TILT_SCAN_PERIOD_MS - ph;
        }
        t = (half > 0U) ? (float)ph / (float)half : 0.0f;
        (void)Servo_SetAngle(SERVO_LIDAR_TILT,
                             ROBOT_LIDAR_TILT_SCAN_MIN_DEG +
                             t * (ROBOT_LIDAR_TILT_SCAN_MAX_DEG -
                                  ROBOT_LIDAR_TILT_SCAN_MIN_DEG));
    }
#endif

    /* ---- 2. 没有可用目标，或者目标有歧义（两人重叠）→ 保持 ---- */
    if (!Perception_GetPrimary(&t) || t.ambiguous) {
        /* No usable target: hold. Chasing the last known bearing would leave
         * the head pointing at a wall long after the person walked away. */
        s_aimed = false;
        s_settling = false;
        s_in_limits = true;         /* 没有目标谈不上"够不着" */
        yaw_zone_reset();
#if ROBOT_YAW_RETURN_ZERO_ON_LOSS
        if (!s_target_missing) {
            s_target_missing = true;
            s_target_missing_ms = now_ms;
        }
        /* Hold the last bearing through brief K230 dropouts. Returning to zero
         * on the first missed frame made the head visibly snap to centre. */
        if ((uint32_t)(now_ms - s_target_missing_ms) >=
            ROBOT_YAW_RETURN_ZERO_DELAY_MS) {
            (void)Yaw_SetAngleDeg(0.0f);
        }
#endif
        /* 短暂丢目标时保持最后的俯仰脉宽，超时才回中位。K230 对远处小目标
         * 会经常漏检；每漏一帧就写 1120 会让炮口"抬升—回中—再抬升"地循环。
         * ★ 只要雷达在同一方位还有新鲜测距，就说明人还在那里，刷新保持
         *   窗口而不是让 1 s 到期。远处目标 K230 断续丢、雷达还在测到，
         *   这是最常见的"超过 3 m 炮口上下来回"的来源。
         *   雷达也丢了（候选被回收、测距提示过期）才停止刷新，仍按
         *   ROBOT_AIM_PITCH_HOLD_MS 回中位。 */
        if (!Perception_IsVisionOnly() && Perception_GetRangeHint() > 0.5f) {
            s_pitch_hold_ms = now_ms;
        }
        if (s_pitch_hold_valid &&
            (uint32_t)(now_ms - s_pitch_hold_ms) < ROBOT_AIM_PITCH_HOLD_MS) {
            pitch_write_pulse(s_pitch_hold_us);
        } else {
            pitch_write_pulse(ROBOT_SERVO_PITCH_BOOT_US);
            s_pitch_hold_valid = false;
            s_far_pitch = false;
        }
#if (ROBOT_LIDAR_TILT_SERVO_PRESENT && !ROBOT_LIDAR_TILT_CALIB && \
     (ROBOT_LIDAR_TILT_MODE == 0))
        /* ★ 没确认目标时优先沿用上一次按距离闭环算出的仰角，最多保持
         *   ROBOT_LIDAR_TILT_HOLD_MS；超时才回落到 5.7° 驻留角。
         *   5.7° 在 2 m 处只有 0.74 m（大腿），回波数刚好卡在确认阈值上；
         *   确认后闭环抬到该距离的腰部角才稳。没有保持窗口时两者互相打架，
         *   仰角在 5.7°/12.1° 之间来回抖，P1 跟着闪。
         *   水平 0° 时波束离地只有 0.31 m，从人腰下穿过去，永远看不到人。
         *   旧协议直连模式下雷达不参与，不要动它。 */
        if (!Perception_IsVisionOnly()) {
            float hint = Perception_GetRangeHint();
            float deg;

            if (hint > 0.5f) {
                /* 已经测到过距离（哪怕目标还没确认）：按腰部角打，
                 * 比固定驻留角更可能凑够回波数。 */
                deg = lidar_tilt_for(hint);
            } else if (s_lidar_tilt_hold_valid &&
                       (uint32_t)(now_ms - s_lidar_tilt_hold_ms) <
                           ROBOT_LIDAR_TILT_HOLD_MS) {
                deg = s_lidar_tilt_hold_deg;
            } else {
                /* 冷启动：没有任何距离依据，在两个角度之间交替驻留。
                 * 单个固定角覆盖不了 1.5–4.0 m 的整个工作区——近处打腿、
                 * 远处越顶，都凑不够 ROBOT_PERC_MIN_BINS。 */
                deg = lidar_tilt_for(s_lidar_boot_alt
                                         ? ROBOT_LIDAR_TILT_BOOT_FAR_M
                                         : ROBOT_LIDAR_TILT_BOOT_NEAR_M);
                if ((uint32_t)(now_ms - s_lidar_alt_ms) >=
                    ROBOT_LIDAR_TILT_ALT_MS) {
                    s_lidar_alt_ms = now_ms;
                    s_lidar_boot_alt = !s_lidar_boot_alt;
                }
            }
            (void)Servo_SetAngle(SERVO_LIDAR_TILT, deg);
        }
#endif
        Servo_Task(now_ms);
        return;
    }

    /* ---- 3. 偏航：跟目标方位 ----
     * 新协议走连续映射（Yaw_SetBearingDeg）；省赛旧协议为了逐字兼容仍走
     * 7 档表。连续映射的端点与旧表一致，只是中间不再是 15° 台阶。 */
#if ROBOT_YAW_RETURN_ZERO_ON_LOSS
    s_target_missing = false;
#endif
    /* A clamp is reported, not swallowed: "the target is outside the gimbal's
     * travel" is a different failure from "still slewing", and the caller has
     * to tell them apart. */
    if (Perception_IsVisionOnly()) {
        yaw_zone = yaw_zone_for_bearing(t.bearing_deg);
        yaw_ok = Yaw_SetZone(yaw_zone);
    } else {
        yaw_ok = Yaw_SetBearingDeg(t.bearing_deg);
    }
    s_in_limits = yaw_ok &&
                  (t.bearing_deg >= ROBOT_SERVO_GIMBAL_YAW_MIN_DEG) &&
                  (t.bearing_deg <= ROBOT_SERVO_GIMBAL_YAW_MAX_DEG);

    /* ---- 4. 俯仰：优先弹道表；表里没解时用视觉闭环跟人的纵向位置 ---- */
    if (Perception_IsVisionOnly()) {
        /* 旧协议直连：距离是配置里的占位值，弹道表不能参与（用假距离
         * 算真速度是错的）。俯仰仍走视觉闭环，输入是 7 档分区中点，
         * 人落在中区就保持不动。
         * ★ 发射轮不在这里空转：没有距离就没有速度依据。按下 FIRE 时
         *   AimControl_ArmLaunchDuty() 会按占位距离统一装填。 */
        s_ballistics_ok = false;
#if ROBOT_AIM_PITCH_FROM_VISION
        pitch_deg = vision_pitch_for(t.vert);
        pitch_pulse = vision_pulse_for(t.vert);
        pitch_use_pulse = true;
#else
        pitch_deg = ROBOT_AIM_PITCH_DEFAULT_DEG;
#endif
    } else {
        s_ballistics_ok = Ballistics_Solve(Launcher_GetMode(), t.range_m, &sol);
        if (s_ballistics_ok) {
            /* pitch_cdeg 是"百分之一度"的整数，转回浮点度 */
            pitch_deg = (float)sol.pitch_cdeg / 100.0f;
            /* The table also decides how hard the wheels spin: without this the
             * distance changed the pitch but never the exit speed. It used to be
             * computed and thrown away. Out-of-band values are already rejected
             * by Ballistics_Solve(). */
            /* ★ 只在值真的变了才写：SetCommonDuty 每次都清稳定计时，
             *   每 10 ms 写一遍会让 Launcher_IsReady 永远为假，发球必然超时。 */
            {
                int16_t want = (int16_t)sol.duty_permille;
                int16_t cur = Launcher_GetCommonDuty();

                if (want > (int16_t)(cur + ROBOT_LAUNCH_DUTY_QUANT) ||
                    want < (int16_t)(cur - ROBOT_LAUNCH_DUTY_QUANT)) {
                    (void)Launcher_SetCommonDuty(want);
                }
            }
        } else {
#if ROBOT_AIM_PITCH_FROM_VISION
            /* 表里没有这个距离的解：用相机纵向中心把炮口对准人。
             * 这是"K230 控制俯仰舵机"的落点，也是弹道表扫完之前
             * 唯一真实的俯仰来源。 */
            pitch_deg = vision_pitch_for(t.vert);
            pitch_pulse = vision_pulse_for(t.vert);
            pitch_use_pulse = true;
#else
            pitch_deg = ROBOT_AIM_PITCH_DEFAULT_DEG;
#endif
#if ROBOT_LAUNCH_DUTY_AUTO
            /* 距离 → 出球速度（"雷达测距控制发射轮"）。
             * ★ 只在发射轮已经转起来时跟踪：没人选旋球档时不主动空转，
             *   按下 STOP 之后也不会自己又转起来。停转状态下的发球
             *   由 AimControl_ArmLaunchDuty() 在前置校验里装填。 */
            if (Launcher_IsActive()) {
                aim_apply_duty(t.range_m, false);
            }
#endif
        }

        /* >3 m：俯仰固定到 1240 µs（覆盖 K230 7 区映射）。
         * 只放在雷达分支里；旧协议直连模式的距离是占位值，不能据此改俯仰。
         * ★ 进入必须用"已确认远距"（range_stable：连续 2 次被接受的测距
         *   都一致且 >3 m）。单帧墙（人腿只有 1 个回波时雷达报出背后的墙）
         *   不再能把炮口抬上去。
         * ★ 还要求视觉同意（见下面的 vert 门限）：人是蹲着的、雷达只看到
         *   背后的墙时，测距同样"稳定且点数够"，只有 K230 的纵向位置能
         *   拆穿，否则炮口会和雷达塔仰角一起上下找。
         * ★ 用回差 + 锁存，不逐帧比较：人站在 3 m 附近测距抖动时，直接按
         *   3.0 m 判定会让覆盖一帧开一帧关，舵机跟着上下跳。雷达断流
         *   （range_m 报 0）时保持锁存，超过 FAR_HOLD_MS 才放弃。 */
        if (t.id != s_far_id) {
            s_far_id = t.id;
            s_far_pitch = false;
        }
        /* 视觉同意门限：v 在画面上半部才可能是真人远目标。蹲下时雷达
         * 越过人看到背后的墙，测距又稳又够点数——只有 K230 的纵向位置
         * 能拆穿它（蹲低 v 会到区域 5）。进入/退出用不同门限做回差。 */
        {
            bool far_ok = t.range_stable &&
                          t.range_m > ROBOT_LAUNCH_FAR_PITCH_DIST_M;
            bool vision_far =
                t.vert <= (s_far_pitch ? ROBOT_AIM_FAR_EXIT_VERT
                                       : ROBOT_AIM_FAR_ENTER_VERT);

            if (far_ok && vision_far) {
                s_far_pitch = true;
                s_far_ms = now_ms;
            } else if (!vision_far) {
                /* 视觉明确说目标在画面下部（蹲低/很近）：立刻放弃抬角，
                 * 不再等 2.8 m 回差，否则蹲着的人会一直顶着 1240。 */
                s_far_pitch = false;
            } else if (t.range_m > 0.5f) {
                /* 2.8 m 以下立刻退出；2.8–3.0 m 回差带保持当前状态。
                 * 3 m 以上但未连续确认的单帧不参与判定。 */
                if (t.range_m <= ROBOT_AIM_FAR_EXIT_M) {
                    s_far_pitch = false;
                }
            } else if (s_far_pitch &&
                       (uint32_t)(now_ms - s_far_ms) > ROBOT_AIM_FAR_HOLD_MS) {
                s_far_pitch = false;
            }
        }
        if (s_far_pitch) {
            pitch_pulse = ROBOT_LAUNCH_FAR_PITCH_US;
            pitch_use_pulse = true;
        }
    }
    if (pitch_use_pulse) {
        pitch_write_pulse(pitch_pulse);
    } else {
        pitch_write_deg(pitch_deg);
    }
    /* 无目标时沿用"基准脉宽"，不含手动偏移——否则保持分支会二次叠加。 */
    if (pitch_use_pulse) {
        s_pitch_hold_us = pitch_pulse;
    } else {
        int32_t base = (int32_t)Servo_GetTargetPulseUs(SERVO_GIMBAL_PITCH) -
                       (int32_t)s_manual_pitch_us;

        if (base < (int32_t)ROBOT_SERVO_MIN_US) base = (int32_t)ROBOT_SERVO_MIN_US;
        if (base > (int32_t)ROBOT_SERVO_MAX_US) base = (int32_t)ROBOT_SERVO_MAX_US;
        s_pitch_hold_us = (uint16_t)base;
    }
    s_pitch_hold_ms = now_ms;
    s_pitch_hold_valid = true;

    /* ---- 5. 雷达塔俯仰：MODE=2 已在前面统一扫描；MODE=0 时按距离闭环 ---- */
#if (ROBOT_LIDAR_TILT_SERVO_PRESENT && !ROBOT_LIDAR_TILT_CALIB && \
     (ROBOT_LIDAR_TILT_MODE == 0))
    if (!Perception_IsVisionOnly()) {
        /* 雷达暂时没锁住时 range_m 上报 0，但最近的测距提示通常还在：
         * 用它继续把波束压在腰部，比退回上电角更容易重新锁上。 */
        float r = (t.range_m > 0.5f) ? t.range_m : Perception_GetRangeHint();
        float deg = lidar_tilt_for(r);

        s_lidar_tilt_hold_deg = deg;
        s_lidar_tilt_hold_ms = now_ms;
        s_lidar_tilt_hold_valid = true;
        (void)Servo_SetAngle(SERVO_LIDAR_TILT, deg);
    }
#endif

    /* ---- 6. 把舵机按斜坡推进一步（★ 本函数负责，外面别再调） ---- */
    Servo_Task(now_ms);

    /* ---- 7. 把雷达塔的**实际**仰角反馈给感知层 ---- */
    /* Feed the tower's ACTUAL angle back, so the range correction uses what the
     * sensor is doing rather than what was asked for. No servo on the axis means
     * a level beam, and 0 deg is exactly that. */
#if ROBOT_LIDAR_TILT_SERVO_PRESENT
    Perception_SetLidarTiltDeg(Servo_GetAngleDeg(SERVO_LIDAR_TILT));
#else
    Perception_SetLidarTiltDeg(0.0f);
#endif

    /* ---- 8. 判定"真的瞄准了吗" ---- */
    /* Readiness is measured, not assumed. Yaw comes from the drive's encoder:
     * Yaw_IsAtTarget() folds in "homed", "still answering" and "no fault", so
     * an unhomed or offline axis can never report itself as aimed. Pitch has no
     * feedback and stays a command-vs-mapped-angle comparison. */
    if (pitch_use_pulse) {
        int32_t want = (int32_t)Servo_GetTargetPulseUs(SERVO_GIMBAL_PITCH);
        int32_t cur = (int32_t)Servo_GetPulseUs(SERVO_GIMBAL_PITCH);
        pitch_err = fabsf((float)(want - cur));
        if (pitch_err > (float)ROBOT_AIM_PITCH_TOLERANCE_US) {
            pitch_err = (float)ROBOT_AIM_PITCH_TOLERANCE_US + 1.0f;
        }
    } else {
        pitch_err = fabsf(pitch_deg - Servo_GetAngleDeg(SERVO_GIMBAL_PITCH));
    }

    if (s_in_limits && Yaw_IsAtTarget() &&
        ((pitch_use_pulse && pitch_err <= (float)ROBOT_AIM_PITCH_TOLERANCE_US) ||
         (!pitch_use_pulse && pitch_err <= ROBOT_AIM_TOLERANCE_DEG))) {
        if (!s_settling) {
            s_settling = true;
            s_settle_ms = now_ms;    /* 开始计时 */
        }
        /* ★ 必须"稳定保持"够时间：偏航路过目标点时误差会瞬间落进窗口，
         *   立刻判到位会导致那一刻发球打偏。 */
        s_aimed = (uint32_t)(now_ms - s_settle_ms) >= ROBOT_AIM_SETTLE_MS;
    } else {
        /* 任何一个条件一破，立刻复位 */
        s_settling = false;
        s_aimed = false;
    }
}

/** @brief 是否已瞄准并稳定。FIRE 前置校验用。 */
bool AimControl_IsAimed(void)
{
    return s_aimed;
}

/** @brief 目标是否在云台行程内（false = 够不着，不是"还在转"）。 */
bool AimControl_TargetInLimits(void)
{
    return s_in_limits;
}

/** @brief 本次俯仰是否来自实测弹道表。空表时恒为 false。 */
bool AimControl_IsBallisticsReady(void)
{
    return s_ballistics_ok;
}
