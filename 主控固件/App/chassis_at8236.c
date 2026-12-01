/**
 * @file    chassis_at8236.c
 * @brief   chassis_at8236.h 的实现：四路 PWM 换算 + 编码器闭环 PI。
 *
 * ============================================================================
 * 一、★ 四路 PWM 是怎么换算的（set_pwm_raw）
 * ============================================================================
 * 命令值 v 的范围是 ±8400（对应 ±100% 占空）。两路输出这么算：
 *
 *   v > 0（正转）：IN1 = 8400，  IN2 = 8400 − v
 *   v < 0（反转）：IN1 = 8400 + v，IN2 = 8400
 *   v = 0       ：IN1 = IN2 = 8400
 *
 *   由此可推：
 *     v = +8400  → IN1=8400, IN2=0     两路 100% 对 0%  满速正转
 *     v = +4200  → IN1=8400, IN2=4200  两路 100% 对 50% 半速正转
 *     v =  0     → IN1=IN2=8400        两路都 100% → **刹车**
 *
 * ★ 注意最后一条：v=0 在这个方案里是"刹车"不是"滑行"！
 *   所以真正的"滑行"必须显式调 Chassis_Coast()（两路都写 0）。
 *   这是本文件最容易误解的地方。
 *
 * ============================================================================
 * 二、★ PI 的抗积分饱和
 * ============================================================================
 * 输出饱和时不再累加积分。否则目标一直在够不到的地方，
 * 积分会越攒越大，等目标回来时要很久才能退饱和——表现为"冲过头再慢慢回来"。
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 * 1. Chassis_Task 用函数内 static 的 last_ms 做节流，所以主循环调多勤都只
 *    按 10 ms 跑一次 PI。
 * 2. 闭环入口 Chassis_SetSpeed() 目前没有调用者，相关增益和
 *    ROBOT_ENC_COUNTS_PER_M 都是 PENDING 占位值。
 * 3. s_left_sign / s_right_sign 用来修正"某个履带正命令却倒转"，
 *    改这里比改接线安全。
 */

#include "chassis_at8236.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include "robot_config.h"

/* Flip these if a track runs backward for positive commands. */
/* 若某侧"正命令却倒转"，改 robot_config.h 的 ROBOT_CHASSIS_*_SIGN，不用动接线。
 * 符号同时乘在 PWM 输出和编码器回读上，闭环与累计计数保持一致。 */
static int8_t s_left_sign = ROBOT_CHASSIS_LEFT_SIGN;
static int8_t s_right_sign = ROBOT_CHASSIS_RIGHT_SIGN;

static bool s_closed_loop;    /* 当前是否闭环 */
static int16_t s_target_left; /* 闭环目标（每 10 ms 计数） */
static int16_t s_target_right;
static int16_t s_last_left;   /* 上一个周期实测计数 */
static int16_t s_last_right;
static int32_t s_total_left;  /* 上电以来的累计计数（标定用，Stop/Coast 不清） */
static int32_t s_total_right;

static float s_kp = ROBOT_CHASSIS_PI_KP;   /* 比例增益（PENDING 占位） */
static float s_ki = ROBOT_CHASSIS_PI_KI;   /* 积分增益（PENDING 占位） */
static float s_left_integral;              /* 左路积分累加器 */
static float s_right_integral;

/** @brief 把 PWM 值钳到 ±ROBOT_CHASSIS_PWM_PERIOD（±8400）。 */
static int32_t clamp_pwm(int32_t v)
{
    if (v > ROBOT_CHASSIS_PWM_PERIOD) return ROBOT_CHASSIS_PWM_PERIOD;
    if (v < -ROBOT_CHASSIS_PWM_PERIOD) return -ROBOT_CHASSIS_PWM_PERIOD;
    return v;
}

/*
 * Same sign-magnitude / locked-antiphase style as the WHEELTEC example:
 *   positive: IN1=100%, IN2=100%-command
 *   negative: IN1=100%+command, IN2=100%
 */
/**
 * @brief  把"有符号命令值"拆成 AT8236 需要的四路 CCR。
 *
 * ★ 这是本文件的核心换算，务必配合头文件里的解释一起看。
 *   特别注意 v=0 时两条写满 → 是**刹车**，不是滑行。
 *
 * @param  left  左履带命令值，-8400~+8400
 * @param  right 右履带命令值，-8400~+8400
 */
static void set_pwm_raw(int32_t left, int32_t right)
{
    uint16_t ccr_l1;
    uint16_t ccr_l2;
    uint16_t ccr_r1;
    uint16_t ccr_r2;

    left = clamp_pwm(left);
    right = clamp_pwm(right);

    /* ---- 左履带：正转时 IN1 常满、IN2 递减；反转反过来 ---- */
    if (left > 0) {
        ccr_l1 = ROBOT_CHASSIS_PWM_PERIOD;                     /* 100% */
        ccr_l2 = (uint16_t)(ROBOT_CHASSIS_PWM_PERIOD - left);   /* 100% − v */
    } else {
        ccr_l1 = (uint16_t)(ROBOT_CHASSIS_PWM_PERIOD + left);   /* 100% + v（v 为负） */
        ccr_l2 = ROBOT_CHASSIS_PWM_PERIOD;                     /* 100% */
    }

    /* ---- 右履带：完全对称 ---- */
    if (right > 0) {
        ccr_r1 = ROBOT_CHASSIS_PWM_PERIOD;
        ccr_r2 = (uint16_t)(ROBOT_CHASSIS_PWM_PERIOD - right);
    } else {
        ccr_r1 = (uint16_t)(ROBOT_CHASSIS_PWM_PERIOD + right);
        ccr_r2 = ROBOT_CHASSIS_PWM_PERIOD;
    }

    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_L_IN1, ccr_l1);
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_L_IN2, ccr_l2);
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_R_IN1, ccr_r1);
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_R_IN2, ccr_r2);
}

/** @brief 初始化：清状态，输出滑行。 */
void Chassis_Init(void)
{
    s_closed_loop = false;
    s_target_left = 0;
    s_target_right = 0;
    s_last_left = 0;
    s_last_right = 0;
    s_total_left = 0;
    s_total_right = 0;
    s_left_integral = 0.0f;
    s_right_integral = 0.0f;
    set_pwm_raw(0, 0);   /* ★ 注意这里是"刹车"值，见头文件说明 */
}

/**
 * @brief  开环直接给占空比（千分比）。
 *
 * 换算：命令值 = permille × 8400 / 1000
 * 然后乘方向符号，再交给 set_pwm_raw 拆成四路。
 *
 * ★ 本函数会关闭闭环，并**立即**写 PWM，不经过 Chassis_Task。
 */
void Chassis_SetOpenLoop(int16_t left_permille, int16_t right_permille)
{
    int32_t left;
    int32_t right;

    if (left_permille > 1000) left_permille = 1000;
    if (left_permille < -1000) left_permille = -1000;
    if (right_permille > 1000) right_permille = 1000;
    if (right_permille < -1000) right_permille = -1000;

    s_closed_loop = false;
    left = ((int32_t)left_permille * ROBOT_CHASSIS_PWM_PERIOD) / 1000;
    right = ((int32_t)right_permille * ROBOT_CHASSIS_PWM_PERIOD) / 1000;
    set_pwm_raw(left * s_left_sign, right * s_right_sign);
}

/**
 * @brief  把物理速度 mm/s 换成"每 10 ms 的编码器计数"。
 *
 *   counts/10ms = mm/s × counts/m ÷ 1000(mm/m) ÷ 100(10ms/s)
 *               = mm/s × ROBOT_ENC_COUNTS_PER_M / 100000
 *
 * ★ 结果按"正 = 前进"返回，不乘 s_left_sign/s_right_sign；
 *   方向符号由 Chassis_Task 在比较和输出时处理。
 */
int16_t Chassis_MmpsToCounts(int16_t mmps)
{
    float counts = (float)mmps * ROBOT_ENC_COUNTS_PER_M / 100000.0f;
    int32_t v;

    v = (counts >= 0.0f) ? (int32_t)(counts + 0.5f) : (int32_t)(counts - 0.5f);
    if (v > 32767) {
        v = 32767;
    } else if (v < -32768) {
        v = -32768;
    }
    return (int16_t)v;
}

/**
 * @brief  设置闭环目标速度（单位：每 10 ms 的编码器计数）。
 *
 * ★ 只是记下目标并切到闭环，真正的 PWM 由下一次 Chassis_Task 里的 PI 算。
 * ★ 只在"从开环进入"或"目标反号"时清积分：摇杆 10 Hz 持续发帧，
 *   每帧都清会让积分永远攒不起来，PI 退化成 P。
 */
void Chassis_SetSpeed(int16_t left_counts, int16_t right_counts)
{
    if (!s_closed_loop ||
        (s_target_left > 0 && left_counts < 0) ||
        (s_target_left < 0 && left_counts > 0)) {
        s_left_integral = 0.0f;
    }
    if (!s_closed_loop ||
        (s_target_right > 0 && right_counts < 0) ||
        (s_target_right < 0 && right_counts > 0)) {
        s_right_integral = 0.0f;
    }

    s_target_left = left_counts;
    s_target_right = right_counts;
    s_closed_loop = true;
}

/** @brief 手动切换开环/闭环，同时清积分。 */
void Chassis_SetClosedLoop(bool enable)
{
    s_closed_loop = enable;
    s_left_integral = 0.0f;
    s_right_integral = 0.0f;
}

/** @brief 改 PI 增益。★ 换速度单位后旧增益必然失效，必须重标。 */
void Chassis_SetPi(float kp, float ki)
{
    s_kp = kp;
    s_ki = ki;
}

/**
 * @brief  刹车：两路写满。
 * @note   注意 set_pwm_raw(0,0) 就是"两路都 8400"，即刹车。
 *         这和 Chassis_Coast() 的"两路都 0"是相反的效果。
 */
void Chassis_Stop(void)
{
    s_closed_loop = false;
    s_target_left = 0;
    s_target_right = 0;
    set_pwm_raw(0, 0);
}

/**
 * @brief  滑行：四路全写 0，撤掉驱动电流。
 * @note   急停和失联走这条。没有制动电流，车会自然滑停。
 */
void Chassis_Coast(void)
{
    s_closed_loop = false;
    s_target_left = 0;
    s_target_right = 0;
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_L_IN1, 0);
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_L_IN2, 0);
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_R_IN1, 0);
    BSP_PWM_SetTrackRaw(BSP_PWM_TRACK_R_IN2, 0);
}

/**
 * @brief  一步 PI 计算。
 *
 * @param  target   目标速度
 * @param  current  实测速度（本周期编码器增量）
 * @param  integral 该路的积分累加器（会被修改）
 * @return 钳位后的 PWM 命令值
 *
 * ★ 抗积分饱和：
 *   如果输出已经顶到上限而误差还是正的（或者顶到下限而误差还是负的），
 *   就把这一步的积分退回去。否则目标长期够不到时积分会一直涨，
 *   等目标回来要很久才能退饱和——表现为"冲过头再慢慢回来"。
 */
static int32_t pi_step(int16_t target, int16_t current, float *integral)
{
    float err = (float)target - (float)current;
    float out;

    *integral += err;
    out = s_kp * err + s_ki * (*integral);

    /* Anti-windup: stop integrating when the output is saturated. */
    if ((out > (float)ROBOT_CHASSIS_PWM_PERIOD && err > 0.0f) ||
        (out < (float)-ROBOT_CHASSIS_PWM_PERIOD && err < 0.0f)) {
        *integral -= err;
    }

    return clamp_pwm((int32_t)out);
}

/**
 * @brief  每 10 ms：读编码器；闭环时跑 PI 并输出。
 *
 * ★ 节流用的是函数内 static 的 last_ms。第一次调用时 last_ms 是 0，
 *   所以上电后会立刻跑一次——这是对的（尽快进入受控状态）。
 *
 * ★ 即使不开闭环，编码器也每 10 ms 读一次（读后清零），
 *   这样 Chassis_GetLeftSpeed() 始终有最新值，调试行才有东西可看。
 */
void Chassis_Task(uint32_t now_ms)
{
    int32_t left_out;
    int32_t right_out;
    static uint32_t last_ms;   /* 函数内静态：跨调用保持 */

    /* 不足一个周期就返回，保证 PI 严格按 10 ms 跑 */
    if ((uint32_t)(now_ms - last_ms) < ROBOT_CHASSIS_TASK_MS) {
        return;
    }
    last_ms = now_ms;

    /* 读编码器（读后清零），并把方向符号统一成正 = 前进 */
    s_last_left = (int16_t)(BSP_Encoder_ReadLeft() * s_left_sign);
    s_last_right = (int16_t)(BSP_Encoder_ReadRight() * s_right_sign);

    /* 累计计数只增不减：上机标定 counts/rev 时手转轴看 B14 的差值。 */
    s_total_left += s_last_left;
    s_total_right += s_last_right;

    if (!s_closed_loop) {
        return;   /* 开环模式下 PWM 由 SetOpenLoop 直接写，这里不干预 */
    }

    /* 跑 PI，输出再乘回方向符号送给硬件 */
    left_out = pi_step(s_target_left, s_last_left, &s_left_integral);
    right_out = pi_step(s_target_right, s_last_right, &s_right_integral);
    set_pwm_raw(left_out * s_left_sign, right_out * s_right_sign);
}

/** @brief 读左履带上一个周期编码器增量（已乘方向符号）。 */
int16_t Chassis_GetLeftSpeed(void)
{
    return s_last_left;
}

/** @brief 读右履带上一个周期编码器增量。 */
int16_t Chassis_GetRightSpeed(void)
{
    return s_last_right;
}

/** @brief 读左履带上电以来的累计计数（已乘方向符号，标定用）。 */
int32_t Chassis_GetTotalLeft(void)
{
    return s_total_left;
}

/** @brief 读右履带上电以来的累计计数（已乘方向符号，标定用）。 */
int32_t Chassis_GetTotalRight(void)
{
    return s_total_right;
}

/** @brief 读闭环目标（每 10 ms 计数），调试行用。 */
int16_t Chassis_GetTargetLeft(void)
{
    return s_target_left;
}

/** @brief 读闭环目标（每 10 ms 计数），调试行用。 */
int16_t Chassis_GetTargetRight(void)
{
    return s_target_right;
}
