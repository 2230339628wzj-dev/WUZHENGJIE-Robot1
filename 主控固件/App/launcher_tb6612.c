/**
 * @file    launcher_tb6612.c
 * @brief   launcher_tb6612.h 的实现：旋球偏移表 + 斜坡 + 就绪判定。
 *
 * ============================================================================
 * 一、数据流
 * ============================================================================
 *   基准占空比（雷达调速/默认模式）  s_common_duty，默认 600‰
 *        +
 *   手动偏移（上压力/鸭梨山大）        s_duty_offset，默认 0
 *        ↓ 钳进 DUTY_MIN..DUTY_MAX
 *   旋球偏移（决定旋转方向）            s_spin_offset[档位][轮号]，每行和为 0
 *        =
 *   每个轮子的目标占空比 s_target[4]   （未使能时恒为 0）
 *        ↓ 每 10 ms 走 RAMP_STEP（25‰）
 *   当前占空比 s_current[4]
 *        ↓ apply_motor()
 *   方向脚 + PWM 占空比
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 偏移表每行必须和为 0，否则"换旋球不改出球速度"这个性质就不成立。
 * 2. 轮位按 2026-11-24 手绘确认：1P 右上、2P 右下、3P 左下、4P 左上。
 *    上/下旋按排差速、左/右旋按列差速；极性仍需做记号的球复核。
 * 3. 斜坡每 tick 25‰，0→600 约 240 ms，发球时序要算进去。
 */

#include "launcher_tb6612.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "robot_config.h"

/*
 * 轮子实际位置（2026-11-24 用户手绘确认）：
 *
 *     4P(左上)   1P(右上)
 *     3P(左下)   2P(右下)
 *
 * 数组下标 0..3 = 电机 1..4 = 1P..4P。上/下旋比的是"排"（1/4 vs 2/3），
 * 左/右旋比的是"列"（3/4 vs 1/2）。
 *
 * These are OFFSETS from the common-mode duty, not absolute duties. Every row
 * sums to zero, so changing ROBOT_LAUNCH_DUTY_PERMILLE moves all four wheels
 * together and leaves the spin differential alone.
 *
 * ★ 上一版假设 1/2 一排、3/4 一排，把 1/3 当成了"左排"（实际是对角），
 *   所以四个档位全是斜着差速。± 极性保留原命名约定：左旋 = 左列快。
 *   若实测做记号的球发现左/右弧线反了，对调 SPIN_LEFT / SPIN_RIGHT 两行。
 */
static const int16_t s_spin_offset[SPIN_MODE_COUNT][4] = {
    [SPIN_NONE]  = {   0,    0,    0,    0},   /* 不转球：四轮同速 */
    [SPIN_TOP]   = { 150, -150, -150,  150},   /* 上旋：上排(1,4)快、下排(2,3)慢 */
    [SPIN_BACK]  = {-150,  150,  150, -150},   /* 下旋：上排慢、下排快 */
    [SPIN_LEFT]  = {-150, -150,  150,  150},   /* 左旋：左列(3,4)快、右列(1,2)慢 */
    [SPIN_RIGHT] = { 150,  150, -150, -150},   /* 右旋：左列慢、右列快 */
};

static int16_t s_target[4];      /* 四个轮子的目标占空比（含共模 + 偏移） */
static int16_t s_current[4];     /* 四个轮子的当前占空比（斜坡推进） */
static int16_t s_common_duty = ROBOT_LAUNCH_DUTY_PERMILLE;   /* 基准，默认 600‰ */
static int16_t s_duty_offset;    /* 手动偏移（上压力正 / 鸭梨山大负） */
static bool s_enabled;           /* 使能门：false 时四轮目标恒为 0 */
static SpinMode_t s_mode = SPIN_NONE;
static bool s_brake;             /* 处于刹车态：Task 直接返回，不碰输出 */
static bool s_settling;          /* 正在"到位保持"计时 */
static uint32_t s_settle_start;  /* 进入到位状态的时刻 */

/**
 * @brief  把占空比钳到 -1000~1000（即 ±100%）。
 * @note   负号表示反转，由 apply_motor 翻译成方向脚。
 */
static int16_t clamp_duty(int16_t duty)
{
    if (duty > 1000) return 1000;
    if (duty < -1000) return -1000;
    return duty;
}

/**
 * @brief  有效共模占空比 = 基准 + 手动偏移，钳进标定带。
 *
 * ★ 未使能时由 load_spin_targets() 直接把目标清零，这里不参与。
 */
static int16_t effective_duty(void)
{
    int16_t duty = (int16_t)(s_common_duty + s_duty_offset);

    if (duty < ROBOT_LAUNCH_DUTY_MIN_PERMILLE) {
        duty = ROBOT_LAUNCH_DUTY_MIN_PERMILLE;
    }
    if (duty > ROBOT_LAUNCH_DUTY_MAX_PERMILLE) {
        duty = ROBOT_LAUNCH_DUTY_MAX_PERMILLE;
    }
    return duty;
}

/**
 * @brief  按"有效共模 + 当前档位偏移"重新算出四个轮子的目标占空比。
 *
 * ★ 未使能（上电后、停止后、急停后）时四轮目标恒为 0：改旋球、改基准、
 *   改手动偏移都只存参数，不会让轮子转起来。
 *
 * ★ 这里钳位是必须的：比如共模 850‰ + 偏移 150 = 1000‰，刚好到顶；
 *   如果共模更高就会溢出成 >1000，钳位后差速被吃掉。
 *   所以 SetCommonDuty 在上层就限定了标定带，让这里很少真的触发钳位。
 */
static void load_spin_targets(void)
{
    uint8_t i;
    int16_t duty;

    if (!s_enabled) {
        for (i = 0U; i < 4U; ++i) {
            s_target[i] = 0;
        }
        return;
    }

    duty = effective_duty();
    for (i = 0U; i < 4U; ++i) {
        s_target[i] = clamp_duty((int16_t)(duty + s_spin_offset[s_mode][i]));
    }
}

/**
 * @brief  把某一轮的占空比（带符号）翻译成"方向脚 + PWM"。
 *
 *   duty > 0  正转：IN1=1, IN2=0，PWM = duty
 *   duty < 0  反转：IN1=0, IN2=1，PWM = -duty
 *   duty = 0  滑行：IN1=0, IN2=0，PWM = 0
 *
 * ★ 正向和反向用的是同一路 PWM，只靠方向脚换向。
 *   这也是为什么 s_target/s_current 用有符号数表示速度。
 */
static void apply_motor(uint8_t motor, int16_t duty)
{
    BSP_PwmChannel_t pwm;

    switch (motor) {
    case 1: pwm = BSP_PWM_LAUNCH_1; break;
    case 2: pwm = BSP_PWM_LAUNCH_2; break;
    case 3: pwm = BSP_PWM_LAUNCH_3; break;
    case 4: pwm = BSP_PWM_LAUNCH_4; break;
    default: return;
    }

    duty = clamp_duty(duty);

    if (duty > 0) {
        BSP_GPIO_SetLauncherDir(motor, true, false);
        BSP_PWM_SetDuty(pwm, (uint16_t)duty);
    } else if (duty < 0) {
        BSP_GPIO_SetLauncherDir(motor, false, true);
        BSP_PWM_SetDuty(pwm, (uint16_t)(-duty));
    } else {
        /* 占空比 0 时同时把方向脚拉平 = 滑行，避免电机被短路发热 */
        BSP_GPIO_SetLauncherDir(motor, false, false);
        BSP_PWM_SetDuty(pwm, 0U);
    }
}

/** @brief 初始化：清零目标、清状态、四路输出都写 0。 */
void Launcher_Init(void)
{
    uint8_t i;

    for (i = 0U; i < 4U; ++i) {
        s_target[i] = 0;
        s_current[i] = 0;
    }
    s_mode = SPIN_NONE;
    s_common_duty = ROBOT_LAUNCH_DUTY_PERMILLE;
    s_duty_offset = 0;
    s_enabled = false;
    s_brake = false;
    s_settling = false;
    s_settle_start = 0U;
    for (i = 1U; i <= 4U; ++i) {
        apply_motor(i, 0);
    }
}

/**
 * @brief  使能发射轮：按当前参数装载目标并开始转。
 * @note   只有「发射」预检与确认都通过后才调用。重复调用无害。
 */
void Launcher_Run(void)
{
    s_enabled = true;
    s_brake = false;
    s_settling = false;
    load_spin_targets();
}

/**
 * @brief  切换旋球档位。
 * @note   只改参数。未使能时目标保持 0，不会起转；运行中立即重算。
 */
bool Launcher_SetSpin(SpinMode_t mode)
{
    if (mode >= SPIN_MODE_COUNT) {
        return false;
    }

    s_mode = mode;
    s_brake = false;
    s_settling = false;
    load_spin_targets();
    return true;
}

/**
 * @brief  设置基准占空比（出球速度）。
 * @return false = 超出标定带，参数保持不变
 *
 * 标定带之外直接拒绝，不钳位。原因见头文件：
 * 钳位会让偏移量被吃掉，旋球悄悄变成不转球。
 *
 * @note   只改参数。未使能时不会起转；运行中立即重算（雷达调速走这里）。
 */
bool Launcher_SetCommonDuty(int16_t duty_permille)
{
    if (duty_permille < ROBOT_LAUNCH_DUTY_MIN_PERMILLE ||
        duty_permille > ROBOT_LAUNCH_DUTY_MAX_PERMILLE) {
        return false;
    }

    s_common_duty = duty_permille;
    s_brake = false;
    s_settling = false;
    load_spin_targets();
    return true;
}

/** @brief 读当前基准占空比（不含手动偏移）。 */
int16_t Launcher_GetCommonDuty(void)
{
    return s_common_duty;
}

/**
 * @brief  累加手动占空比偏移（上压力 / 鸭梨山大）。
 * @note   偏移钳在 ±ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE；
 *         有效值再由 effective_duty() 钳进标定带。
 */
void Launcher_NudgeDutyOffset(int16_t delta_permille)
{
    int16_t v = (int16_t)(s_duty_offset + delta_permille);

    if (v > ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE) {
        v = ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE;
    }
    if (v < -ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE) {
        v = -ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE;
    }
    s_duty_offset = v;
    s_settling = false;
    load_spin_targets();
}

/** @brief 手动偏移清零（「默认模式」）。 */
void Launcher_ResetDutyOffset(void)
{
    s_duty_offset = 0;
    s_settling = false;
    load_spin_targets();
}

/** @brief 当前手动偏移（千分比）。 */
int16_t Launcher_GetDutyOffset(void)
{
    return s_duty_offset;
}

/** @brief 发射轮是否已使能。 */
bool Launcher_IsEnabled(void)
{
    return s_enabled;
}

/**
 * @brief  直接给四个轮子单独设目标（绕过旋球表）。
 * @note   台架标定专用。注意它不改 s_mode，所以之后调 Launcher_SetSpin
 *         会用旋球表把这里设的值覆盖掉。
 */
void Launcher_SetDuty4(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    s_brake = false;
    s_settling = false;
    s_target[0] = clamp_duty(m1);
    s_target[1] = clamp_duty(m2);
    s_target[2] = clamp_duty(m3);
    s_target[3] = clamp_duty(m4);
}

/**
 * @brief  平滑停车：目标清零，由 Task 按斜坡降下来，同时撤销使能。
 * @note   不立即生效，停稳需要 (当前占空比 / 25) × 10 ms。
 *         600‰ 大约 240 ms。参数（基准/旋球/偏移）保留。
 */
void Launcher_Stop(void)
{
    uint8_t i;

    s_enabled = false;
    s_brake = false;
    s_settling = false;

    for (i = 0U; i < 4U; ++i) {
        s_target[i] = 0;
    }
}

/**
 * @brief  立即停车：不走斜坡，直接写 0。
 * @note   急停路径用。对电机和驱动有冲击，但快。
 */
void Launcher_EmergencyStop(void)
{
    uint8_t i;

    s_enabled = false;
    s_brake = false;
    s_settling = false;
    for (i = 0U; i < 4U; ++i) {
        s_target[i] = 0;
        s_current[i] = 0;
        apply_motor((uint8_t)(i + 1U), 0);
    }
}

/**
 * @brief  每 10 ms：把当前占空比按斜坡推向目标，并写到硬件。
 *
 * 斜坡：每个 tick 最多走 ROBOT_LAUNCHER_RAMP_STEP（25‰），
 *       所以 0 → 600‰ 约 24 tick = 240 ms。
 *       加这个限制是为了让摩擦轮平缓加速，避免电流尖峰和打滑。
 */
void Launcher_Task(uint32_t now_ms)
{
    uint8_t i;
    (void)now_ms;   /* 斜坡是"每 tick 固定步长"，不按真实时间算，所以用不到时间戳 */

    if (s_brake) {
        return;     /* 刹车态：输出已经写好，别再动它 */
    }

    for (i = 0U; i < 4U; ++i) {
        if (s_current[i] < s_target[i]) {
            s_current[i] = (int16_t)(s_current[i] + ROBOT_LAUNCHER_RAMP_STEP);
            if (s_current[i] > s_target[i]) {
                s_current[i] = s_target[i];   /* 别冲过头 */
            }
        } else if (s_current[i] > s_target[i]) {
            s_current[i] = (int16_t)(s_current[i] - ROBOT_LAUNCHER_RAMP_STEP);
            if (s_current[i] < s_target[i]) {
                s_current[i] = s_target[i];
            }
        }
        apply_motor((uint8_t)(i + 1U), s_current[i]);
    }
}

/** @brief 当前旋球档位。 */
SpinMode_t Launcher_GetMode(void)
{
    return s_mode;
}

/**
 * @brief 发射轮是否在转（任一轮目标非零）。
 * @note  刹车态返回 false。
 */
bool Launcher_IsActive(void)
{
    uint8_t i;

    if (s_brake) {
        return false;
    }
    for (i = 0U; i < 4U; ++i) {
        if (s_target[i] != 0) {
            return true;
        }
    }
    return false;
}

/**
 * @brief 四轮占空比是否都已到位。
 * @note  ★ 只代表"PWM 已写入目标值"，**不代表轮子转速已稳定**。
 *        发球要用 Launcher_IsReady()，不是这个。
 */
bool Launcher_IsAtTarget(void)
{
    uint8_t i;

    if (s_brake) {
        return false;
    }
    for (i = 0U; i < 4U; ++i) {
        if (s_current[i] != s_target[i]) {
            return false;
        }
    }
    return true;
}

/**
 * @brief  ★ 发球真正的就绪判据。
 *
 * 判据：
 *   1. 发射轮在转（否则是"停着也算到位"，会误判）
 *   2. 四轮占空比到位
 *   3. 在这个状态持续保持 ROBOT_LAUNCHER_SETTLE_MS（100 ms）
 *
 * ★ 为什么第 3 条必需：
 *   占空比写到位只是电气状态，摩擦轮的机械转速还在爬升中。
 *   等这 100 ms 是为了让轮子真正稳定到对应转速，否则出球速度会忽快忽慢。
 *
 * ★ 第一次调用总是返回 false（这是"开始计时"的那一次），
 *   所以调用方要在一个循环里持续调用它，不能只调一次。
 */
bool Launcher_IsReady(uint32_t now_ms)
{
    if (!Launcher_IsActive() || !Launcher_IsAtTarget()) {
        s_settling = false;   /* 一旦条件破了，计时作废 */
        return false;
    }

    if (!s_settling) {
        s_settling = true;
        s_settle_start = now_ms;
        return false;         /* 这一帧是计时起点，还不能算就绪 */
    }

    return (uint32_t)(now_ms - s_settle_start) >= ROBOT_LAUNCHER_SETTLE_MS;
}
