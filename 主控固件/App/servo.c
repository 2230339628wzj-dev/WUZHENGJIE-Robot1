/**
 * @file    servo.c
 * @brief   servo.h 的实现：角度 → 脉宽 → 钳位 → 斜坡 → 死区。
 *
 * ============================================================================
 * 一、一次 Servo_SetAngle + Servo_Task 的完整数据流
 * ============================================================================
 *
 *   Servo_SetAngle(ch, 20°)
 *        └→ 检查限位（-10°~25° 之类）
 *        └→ 写 s_target[ch] = 20°
 *           （此时引脚没动，只是记下"想去哪"）
 *
 *   Servo_Task() 每 10 ms 执行
 *        └→ step = 180°/s × 0.010 s = 1.8°
 *        └→ 当前角每次最多靠近目标 1.8°
 *        └→ pulse_for() 把角度换成脉宽：
 *             脉宽 = mid_us + 角度 × 11.11
 *             再钳到 500~2500 µs
 *        └→ write_channel() 比较新旧脉宽：
 *             变化 ≤ 2 µs 就不写（防嗡鸣）
 *             否则写进 CCR
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 11.11 µs/度 是"2000 µs 覆盖 180°"的推导值。换舵机、换安装方向时，
 *    改的是 k_cfg 里的 mid_us 和 min/max_deg，不是这个斜率。
 * 2. present = false 的通道：状态机照常运行，但 write_channel 会提前返回，
 *    一个字节都不会写到引脚。这是"代码里写了、硬件上没有"的显式隔离。
 * 3. 斜坡按 dt 累加，所以 Servo_Task 的调用周期必须稳定在 10 ms。
 */

#include "servo.h"
#include "bsp_pwm.h"
#include "robot_config.h"

/**
 * 单个舵机通道的静态配置。
 * 这些值全部来自 robot_config.h，标定的时候就改那里。
 */
typedef struct {
    uint16_t mid_us;       /* 机械中位对应的脉宽（µs），典型 1500 */
    float    min_deg;      /* 允许的最小角度（度），负值 */
    float    max_deg;      /* 允许的最大角度（度），正值 */
    bool     invert;       /* true = 角度取反，用于舵机安装方向相反时修正 */
    float    boot_deg;     /* 上电立即停在这里，避免回 0 再推到工作角 */
    bool     present;      /* false = 这一路没有实物，只算状态不写引脚 */
    BSP_PwmChannel_t pwm;  /* 对应 bsp_pwm 的哪个通道 */
} ServoCfg_t;

/**
 * 三个通道的配置表，顺序必须与 ServoChannel_t 一致。
 * 所有数值都是 PENDING，等实物标定后替换。
 */
static const ServoCfg_t k_cfg[SERVO_COUNT] = {
    /* SERVO_GIMBAL_YAW —— 偏航舵机（TIM9_CH2 / PE6，50 Hz），present 由
     * ROBOT_SERVO_YAW_PRESENT 控制；42 步进源码已不参与编译 */
    { ROBOT_SERVO_GIMBAL_YAW_MID_US,   ROBOT_SERVO_GIMBAL_YAW_MIN_DEG,
      ROBOT_SERVO_GIMBAL_YAW_MAX_DEG,   ROBOT_SERVO_GIMBAL_YAW_INVERT != 0, 0.0f,
      ROBOT_SERVO_YAW_PRESENT != 0, BSP_PWM_SERVO_YAW },
    /* SERVO_GIMBAL_PITCH —— 发射云台俯仰 */
    { ROBOT_SERVO_GIMBAL_PITCH_MID_US, ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG,
      ROBOT_SERVO_GIMBAL_PITCH_MAX_DEG, ROBOT_SERVO_GIMBAL_PITCH_INVERT != 0,
      ROBOT_AIM_PITCH_BOOT_DEG, true, BSP_PWM_SERVO_PITCH },
    /* SERVO_LIDAR_TILT —— 雷达塔俯仰。安装方向与"正 = 抬头"相反，
     * 由 ROBOT_SERVO_LIDAR_TILT_INVERT 翻转（只翻方向，中位仍由 MID_US 决定）。 */
    { ROBOT_SERVO_LIDAR_TILT_MID_US,   ROBOT_SERVO_LIDAR_TILT_MIN_DEG,
      ROBOT_SERVO_LIDAR_TILT_MAX_DEG,   ROBOT_SERVO_LIDAR_TILT_INVERT != 0,
      ROBOT_LIDAR_TILT_BOOT_DEG,
      ROBOT_LIDAR_TILT_SERVO_PRESENT != 0, BSP_PWM_SERVO_LIDAR },
};

/* ---- 运行时状态 --------------------------------------------------------- */
static float    s_target[SERVO_COUNT];    /* 目标角度（SetAngle 写这里） */
static float    s_current[SERVO_COUNT];   /* 当前角度（斜坡推到这里） */
static uint16_t s_last_us[SERVO_COUNT];   /* 上次真正写进引脚的脉宽 */
static bool     s_have_us[SERVO_COUNT];   /* 是否已经写过（区分"0"和"没写过"） */
static bool     s_pulse_mode[SERVO_COUNT];/* 该通道按原始脉宽控制 */
static uint16_t s_target_us[SERVO_COUNT]; /* 原始目标脉宽 */
static uint16_t s_current_us[SERVO_COUNT];/* 原始当前脉宽 */
static uint32_t s_last_ms;                /* 上次 Task 的调用时刻 */
static uint32_t s_task_calls;             /* Servo_Task 被调用的次数（诊断） */
static uint32_t s_task_dt;                /* 上一次 dt（ms，诊断） */

/**
 * @brief  角度 → 脉宽，含两级钳位。
 *
 * @param  ch  通道号（内部用，不做越界检查，调用方保证合法）
 * @param  deg 目标角度
 * @return     写进 CCR 的微秒数
 *
 * 步骤：
 *   1. 角度先钳到 [min_deg, max_deg]      ← 保护机械不顶死
 *   2. 需要时取反                          ← 修正舵机安装方向
 *   3. 线性换算：脉宽 = mid_us + 角度 × 11.11
 *   4. 脉宽再钳到 [500, 2500] µs           ← 保护舵机不堵转烧毁
 *
 * ★ 为什么要有第 1 步和第 4 步两层钳位：
 *   第 1 步保证"机械上转不过去的角度不会被请求"，
 *   第 4 步保证"就算配置写错了（比如 mid_us 填成 3000），
 *   输出也不会超出舵机的电气安全范围"。两层都要有。
 */
static uint16_t pulse_for(uint8_t ch, float deg)
{
    const ServoCfg_t *c = &k_cfg[ch];
    float d = deg;
    float us;

    /* --- 第 1 层：角度限位（机械保护） --- */
    if (d < c->min_deg) {
        d = c->min_deg;
    } else if (d > c->max_deg) {
        d = c->max_deg;
    }

    /* --- 方向修正：安装方向反了的通道在这里翻转 --- */
    if (c->invert) {
        d = -d;
    }

    /* --- 线性换算：1° = 11.11 µs（2000 µs 覆盖 180° 推导而来） --- */
    us = (float)c->mid_us + d * ROBOT_SERVO_US_PER_DEG;

    /* --- 第 2 层：脉宽硬钳位（电气保护） --- */
    if (us < (float)ROBOT_SERVO_MIN_US) {
        us = (float)ROBOT_SERVO_MIN_US;
    } else if (us > (float)ROBOT_SERVO_MAX_US) {
        us = (float)ROBOT_SERVO_MAX_US;
    }
    return (uint16_t)(us + 0.5f);   /* +0.5 是四舍五入，不是加半个微秒 */
}

/**
 * @brief  把角度换算成脉宽并写进硬件（带死区过滤）。
 *
 * 两个提前返回的分支：
 *   1. present == false —— 这一路没实物，别往悬空脚输出电压
 *   2. 新旧脉宽差 ≤ 死区 —— 不重写，避免舵机持续微调发出"嗡嗡"声
 */
static void write_channel(uint8_t ch, float deg)
{
    uint16_t us = pulse_for(ch, deg);

    if (!k_cfg[ch].present) {
        return;   /* 这一路没有实物：算状态可以，别往引脚上输出电压 */
    }

    if (s_have_us[ch]) {
        uint16_t last = s_last_us[ch];
        uint16_t diff = (us > last) ? (uint16_t)(us - last)
                                    : (uint16_t)(last - us);

        if (diff <= ROBOT_SERVO_DEADBAND_US) {
            return;   /* 变化不到 2 µs：不重写，否则舵机会一直嗡嗡响 */
        }
    }

    BSP_PWM_SetServoUs(k_cfg[ch].pwm, us);
    s_last_us[ch] = us;
    s_have_us[ch] = true;
}

/**
 * @brief  初始化：所有通道立刻摆到中位 0°，不走斜坡。
 *
 * ★ 这里直接调 write_channel 而不是走 Task，是刻意的：
 *   上电瞬间必须"一步到位"到已知姿态，否则舵机会从中位附近慢慢挪，
 *   上电姿态不确定。之后的所有移动才受斜坡限制。
 */
void Servo_Init(uint32_t now_ms)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)SERVO_COUNT; ++i) {
        s_target[i] = k_cfg[i].boot_deg;
        s_current[i] = k_cfg[i].boot_deg;
        s_have_us[i] = false;
        s_pulse_mode[i] = false;
        s_target_us[i] = pulse_for(i, k_cfg[i].boot_deg);
        s_current_us[i] = s_target_us[i];
        write_channel(i, k_cfg[i].boot_deg);   /* boot pose, no 0 -> work-angle jump */
    }
    s_last_ms = now_ms;
}

/**
 * @brief  命令目标角度。
 *
 * @return true = 在限位内；false = 请求超限，已被钳到边界
 *
 * ★ 返回 false **不代表命令没生效**，目标值仍然是钳位后的那个。
 *   调用方通常不需要因为 false 而做什么特殊处理，它只是提示"你要的
 *   角度我做不到，我给你最接近的"。
 */
bool Servo_SetAngle(ServoChannel_t ch, float deg)
{
    const ServoCfg_t *c;
    bool ok = true;

    if ((uint8_t)ch >= (uint8_t)SERVO_COUNT) {
        return false;
    }
    c = &k_cfg[ch];

    if (deg < c->min_deg) {
        deg = c->min_deg;
        ok = false;
    } else if (deg > c->max_deg) {
        deg = c->max_deg;
        ok = false;
    }

    s_target[ch] = deg;
    s_pulse_mode[ch] = false;
    s_target_us[ch] = pulse_for(ch, deg);
    return ok;
}

/** @brief 直接设置原始脉宽目标；ramp 由 Servo_Task 推进。 */
bool Servo_SetPulseUs(ServoChannel_t ch, uint16_t pulse_us)
{
    if ((uint8_t)ch >= (uint8_t)SERVO_COUNT) {
        return false;
    }
    if (pulse_us < ROBOT_SERVO_MIN_US) {
        pulse_us = ROBOT_SERVO_MIN_US;
    } else if (pulse_us > ROBOT_SERVO_MAX_US) {
        pulse_us = ROBOT_SERVO_MAX_US;
    }

    if (!s_pulse_mode[ch]) {
        s_current_us[ch] = s_have_us[ch] ? s_last_us[ch] : s_current_us[ch];
        s_pulse_mode[ch] = true;
    }
    s_target_us[ch] = pulse_us;
    return true;
}

/** @brief 立即写入原始脉宽，并作为当前值。 */
bool Servo_SetPulseUsNow(ServoChannel_t ch, uint16_t pulse_us)
{
    if ((uint8_t)ch >= (uint8_t)SERVO_COUNT) {
        return false;
    }
    if (pulse_us < ROBOT_SERVO_MIN_US) {
        pulse_us = ROBOT_SERVO_MIN_US;
    } else if (pulse_us > ROBOT_SERVO_MAX_US) {
        pulse_us = ROBOT_SERVO_MAX_US;
    }

    s_pulse_mode[ch] = true;
    s_target_us[ch] = pulse_us;
    s_current_us[ch] = pulse_us;
    BSP_PWM_SetServoUs(k_cfg[ch].pwm, pulse_us);
    s_last_us[ch] = pulse_us;
    s_have_us[ch] = true;
    return true;
}

uint16_t Servo_GetTargetPulseUs(ServoChannel_t ch)
{
    return ((uint8_t)ch < (uint8_t)SERVO_COUNT) ? s_target_us[ch] : 0U;
}

/**
 * @brief  每 10 ms 调用：按斜坡把当前角度推向目标。
 *
 * 斜坡算法：
 *   step = 180 °/s × dt(s)
 *   dt = 10 ms → step = 1.8°
 *   当前角度每帧最多靠近目标 1.8°，不会一步跳过去。
 *
 * ★ dt 用"相邻两次调用的时间差"而不是写死 10，是为了抗调度抖动。
 *   但调用周期如果整体变成 20 ms，step 会跟着变成 3.6°，
 *   实际转速仍然是 180°/s —— 只要 dt 是真的。速度之所以还是对，
 *   是因为这里按真实时间算；出问题的是"每帧最多 1.8°"这个观感假设。
 */
void Servo_Task(uint32_t now_ms)
{
    uint32_t dt = now_ms - s_last_ms;
    float step;
    float step_us;
    uint8_t i;

    s_task_calls++;
    if (dt == 0U) {
        return;   /* 同一毫秒内被调了两次：这次不动 */
    }
    s_task_dt = dt;
    s_last_ms = now_ms;

    /* 本帧允许移动的最大角度。300°/s × 0.010 s = 3° */
    step = ROBOT_SERVO_SLEW_DEG_S * ((float)dt / 1000.0f);
    step_us = ROBOT_SERVO_SLEW_DEG_S * ROBOT_SERVO_US_PER_DEG *
              ((float)dt / 1000.0f);

    for (i = 0U; i < (uint8_t)SERVO_COUNT; ++i) {
        float delta = s_target[i] - s_current[i];

        if (s_pulse_mode[i]) {
            int32_t dus = (int32_t)s_target_us[i] - (int32_t)s_current_us[i];
            int32_t lim = (int32_t)(step_us + 0.5f);

            if (dus > lim) {
                dus = lim;
            } else if (dus < -lim) {
                dus = -lim;
            }
            s_current_us[i] = (uint16_t)((int32_t)s_current_us[i] + dus);
            BSP_PWM_SetServoUs(k_cfg[i].pwm, s_current_us[i]);
            s_last_us[i] = s_current_us[i];
            s_have_us[i] = true;
            continue;
        }

        /* 把这一帧的位移限制在 ±step 之内 */
        if (delta > step) {
            delta = step;
        } else if (delta < -step) {
            delta = -step;
        }
        s_current[i] += delta;
        write_channel(i, s_current[i]);
    }
}

/** @brief 读目标角度。上层判断"要不要继续等"时看这个。 */
float Servo_GetTargetDeg(ServoChannel_t ch)
{
    return ((uint8_t)ch < (uint8_t)SERVO_COUNT) ? s_target[ch] : 0.0f;
}

/**
 * @brief 读当前角度（斜坡走到的位置，会滞后于目标）。
 *
 * ★ 注意这是"软件认为的角度"，不是测量值。
 *   舵机没有位置回读，所以云台是否真的到位只能靠
 *   ① 等够斜坡时间 ② 视觉/雷达间接验证。
 */
float Servo_GetAngleDeg(ServoChannel_t ch)
{
    return ((uint8_t)ch < (uint8_t)SERVO_COUNT) ? s_current[ch] : 0.0f;
}

/** @brief 读最后一次实际写进引脚的脉宽（µs）；从没写过返回 0。 */
uint16_t Servo_GetPulseUs(ServoChannel_t ch)
{
    return ((uint8_t)ch < (uint8_t)SERVO_COUNT) ? s_last_us[ch] : 0U;
}

/** @brief 诊断：Servo_Task 被调用的总次数。每 10 ms 应 +1。 */
uint32_t Servo_GetTaskCalls(void)
{
    return s_task_calls;
}

/** @brief 诊断：上一次真正执行的 dt（ms）。0 = 从来没推进过。 */
uint32_t Servo_GetLastDtMs(void)
{
    return s_task_dt;
}
