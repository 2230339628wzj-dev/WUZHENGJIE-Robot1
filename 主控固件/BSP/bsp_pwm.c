/**
 * @file    bsp_pwm.c
 * @brief   bsp_pwm.h 的具体实现：把"通道 + 数值"翻译成定时器寄存器操作。
 *
 * ============================================================================
 * 一、本文件依赖 CubeMX 已经建好的定时器
 * ============================================================================
 *   htim3  TIM3  PSC=0   ARR=8399   4 通道   履带（84 MHz → 10 kHz）
 *   htim8  TIM8  PSC=0   ARR=8399   4 通道   发射轮（168 MHz → 20 kHz）
 *   htim9  TIM9  PSC=167 ARR=19999  2 通道   舵机  （168 MHz → 1 MHz → 50 Hz）
 *   htim10 TIM10 PSC=0   ARR=8399   1 通道   供弹  （168 MHz → 20 kHz）
 *   htim11 TIM11 PSC=0   ARR=8399   1 通道   推球  （168 MHz → 20 kHz）
 *
 * 上面这些都在 Core/Src/tim.c 里由 CubeMX 生成，本文件只做 extern 引用。
 *
 * 例外是 TIM12（雷达塔俯仰舵机）：它**故意不放进 CubeMX 工程**，
 * 因为赛前用 .ioc 重新生成代码有可能改动别的定时器配置，风险太大。
 * 所以它的时钟、引脚、通道全部在本文件里手写初始化。
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 本文件不做任何"策略"：不限速、不做斜坡、不做角度换算。
 *    那些在 App/servo.c 与 App/launcher_tb6612.c 里。这里只管写寄存器。
 * 2. 舵机通道没有实物时绝不能输出，否则等于往一根悬空线上打 50 Hz 方波。
 *    是否启动由 robot_config.h 里的 *_PRESENT 宏决定。
 * 3. 修改本文件任何 PSC/ARR 之前，先确认那个定时器挂在 APB1 还是 APB2。
 *    APB1 是 84 MHz、APB2 是 168 MHz，差一倍。
 */

#include "bsp_pwm.h"
#include "main.h"
#include "robot_config.h"

/* ---- 各定时器的自动重装值 ARR -------------------------------------------
 * 计数频率 = 定时器时钟 / (PSC + 1)
 * PWM 频率 = 计数频率 / (ARR + 1)
 *
 *   发射轮 TIM8 ：168 MHz / 1 / 8400 = 20 kHz
 *   履带   TIM3 ： 84 MHz / 1 / 8400 = 10 kHz
 *   推球   TIM11：168 MHz / 1 / 8400 = 20 kHz
 *   供弹   TIM10：168 MHz / 1 / 8400 = 20 kHz
 *   舵机   TIM9 ：168 MHz / 168 / 20000 = 50 Hz
 *
 * 电机 PWM 选 20 kHz 是因为高于人耳听阈，电机不会发出刺耳啸叫；
 * 履带那路是 10 kHz，因为 AT8236 的开关损耗在这个频率下更平衡。
 * ---------------------------------------------------------------------- */
#define LAUNCH_ARR      8399U   /* TIM8 ，168 MHz / 8400 = 20 kHz */
#define TRACK_ARR       8399U   /* TIM3 ， 84 MHz / 8400 = 10 kHz */
#define PUSHER_ARR      8399U   /* TIM11，168 MHz / 8400 = 20 kHz */
#define FEEDER_ARR      8399U   /* TIM10，168 MHz / 8400 = 20 kHz */
#define SERVO_ARR       19999U  /* TIM9 ，1 MHz / 20000 = 50 Hz  */
#define SERVO12_PSC     83U     /* TIM12 在 APB1：84 MHz / 84 = 1 MHz */

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim9;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;

/* ==========================================================================
 * TIM12 —— 雷达塔俯仰舵机（PB14）
 * --------------------------------------------------------------------------
 * 为什么手写而不是丢给 CubeMX：
 *   赛前用 .ioc 重新生成代码，会连带重写 tim.c / gpio.c / msp.c。
 *   为了不给已经调通的 TIM3/TIM8/TIM9 引入风险，这一路单独在这里初始化。
 *
 * 为什么默认不启动（ROBOT_LIDAR_TILT_SERVO_PRESENT = 0）：
 *   雷达俯仰舵机的接线（是否真的走 PB14）还没确认。驱动一个没接的通道
 *   本身无害，但会让"固件里写了、硬件上没有"这种不一致更难排查，所以干脆
 *   用开关关掉。接线确认后把宏改成 1 即可，本文件一个字都不用动。
 *
 * ★ 时基陷阱：TIM12 在 APB1（84 MHz）。
 *     PSC = 83  → 84 MHz / 84  = 1 MHz  → 1 个 CCR 计数 = 1 µs  ✔
 *     PSC = 167 → 84 MHz / 168 = 500 kHz → 脉宽减半、频率变 100 Hz ✘
 *   照抄 TIM9 的 167 是新手最常犯的错，舵机会发热、抖动、甚至烧掉。
 * ====================================================================== */
#if ROBOT_LIDAR_TILT_SERVO_PRESENT
static TIM_HandleTypeDef htim12;

/**
 * @brief  手写初始化 TIM12_CH1 / PB14 为 50 Hz 舵机 PWM。
 * @note   只有 ROBOT_LIDAR_TILT_SERVO_PRESENT = 1 时才参与编译。
 */
static void tim12_servo_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE();

    /* PB14 复用成 TIM12_CH1：AF9 是 STM32F4 上 TIM12 的复用编号 */
    gpio.Pin = GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_AF_PP;         /* 复用推挽，由定时器驱动 */
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;    /* 50 Hz 信号，低速档足够，还能减少 EMI */
    gpio.Alternate = GPIO_AF9_TIM12;
    HAL_GPIO_Init(GPIOB, &gpio);

    htim12.Instance = TIM12;
    htim12.Init.Prescaler = SERVO12_PSC;  /* 83 → 1 MHz，见上面的陷阱说明 */
    htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim12.Init.Period = SERVO_ARR;       /* 19999 → 20 ms → 50 Hz */
    htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim12) != HAL_OK) {
        Error_Handler();
    }

    /* PWM1 模式：CNT < CCR 时输出高电平。
     * 所以 CCR 的值就等于"高电平持续多少个 1 µs 计数" = 脉宽微秒数。 */
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = ROBOT_SERVO_LIDAR_BOOT_US;   /* 上电直接给工作姿态，别先回中再抬 */
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim12, &oc, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    /* CCR 带预装载：配置完立刻触发更新事件，让 1500 µs 在第一拍就生效，
     * 否则上电第一个周期输出 0 宽度，舵机会先甩一下。 */
    (void)HAL_TIM_GenerateEvent(&htim12, TIM_EVENTSOURCE_UPDATE);
}
#endif /* ROBOT_LIDAR_TILT_SERVO_PRESENT */

/**
 * @brief  查表得到某个通道所属定时器的 ARR。
 * @param  ch 通道号
 * @return 该通道所在定时器的自动重装值
 * @note   只有 SetDuty 用到；没列出的通道（履带）返回 TRACK_ARR 当兜底。
 */
static uint32_t channel_arr(BSP_PwmChannel_t ch)
{
    switch (ch) {
    case BSP_PWM_LAUNCH_1:
    case BSP_PWM_LAUNCH_2:
    case BSP_PWM_LAUNCH_3:
    case BSP_PWM_LAUNCH_4:
        return LAUNCH_ARR;
    case BSP_PWM_PUSHER:
        return PUSHER_ARR;
    case BSP_PWM_FEEDER:
        return FEEDER_ARR;
    case BSP_PWM_SERVO_PITCH:
    case BSP_PWM_SERVO_YAW:
    case BSP_PWM_SERVO_LIDAR:
        return SERVO_ARR;
    default:
        return TRACK_ARR;
    }
}

/**
 * @brief  启动所有 PWM 通道，并写入安全初值。
 *
 * 顺序很重要：先把所有通道的 CCR 都设成安全值，再启动输出，
 * 避免上电瞬间电机转一下、舵机甩一下。
 *
 * 本函数结束时整机状态：
 *   发射轮 4 路  = 0%     （不转）
 *   履带   4 路  = 0%     （不动，但注意这里是 0% 不是刹车）
 *   推球/供弹    = 0%
 *   俯仰舵机     = ROBOT_SERVO_PITCH_BOOT_US（启动工作姿态）
 */
void BSP_PWM_Init(void)
{
    /* --- 发射轮 4 路，TIM8_CH1~4 / PC6~PC9 --- */
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

    /* --- 履带 4 路，TIM3_CH1~4 / PA6/PA7/PB0/PB1 --- */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

    /* --- 推球 / 供弹 / 俯仰舵机 --- */
    /* ★ 舵机必须先写 CCR 再启动输出。
     *   tim.c 里所有通道的 Pulse 初始都是 0，而 CCR 带预装载：
     *   如果先 Start 再写 1500，上电第一个 20 ms 周期输出的是 0 宽度，
     *   舵机会先甩到一边再回中。先写 CCR 再手动触发一次更新事件，
     *   预装载值立刻生效，第一拍就是中位。 */
    __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, ROBOT_SERVO_PITCH_BOOT_US);
    (void)HAL_TIM_GenerateEvent(&htim9, TIM_EVENTSOURCE_UPDATE);
    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);   /* 俯仰舵机 PE5 */
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);  /* 供弹 PB8 */
    HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);  /* 推球 PB9 */

    /* 只启动"确实有实物"的舵机通道。
     * 偏航已改回 PE6/TIM9_CH2 的 PWM 舵机，旧的 42 步进代码不再编译；
     * 雷达塔俯仰舵机接线未确认，默认不启动。
     * 悬空引脚保持安静，比输出一路没人用的 50 Hz 方波更容易排查问题。 */
#if ROBOT_SERVO_YAW_PRESENT
    __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2,
                          ROBOT_SERVO_GIMBAL_YAW_BOOT_US);
    (void)HAL_TIM_GenerateEvent(&htim9, TIM_EVENTSOURCE_UPDATE);
    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);
#endif
#if ROBOT_LIDAR_TILT_SERVO_PRESENT
    tim12_servo_init();
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
#endif

    /* --- 写安全初值：电机全停 --- */
    BSP_PWM_SetDuty(BSP_PWM_LAUNCH_1, 0);
    BSP_PWM_SetDuty(BSP_PWM_LAUNCH_2, 0);
    BSP_PWM_SetDuty(BSP_PWM_LAUNCH_3, 0);
    BSP_PWM_SetDuty(BSP_PWM_LAUNCH_4, 0);
    BSP_PWM_SetDuty(BSP_PWM_PUSHER, 0);
    BSP_PWM_SetDuty(BSP_PWM_FEEDER, 0);

    /* 舵机回中位。1500 µs 是绝大多数舵机的机械中位。 */
    BSP_PWM_SetServoUs(BSP_PWM_SERVO_PITCH, ROBOT_SERVO_PITCH_BOOT_US);
#if ROBOT_SERVO_YAW_PRESENT
    BSP_PWM_SetServoUs(BSP_PWM_SERVO_YAW, ROBOT_SERVO_GIMBAL_YAW_BOOT_US);
#endif
#if ROBOT_LIDAR_TILT_SERVO_PRESENT
    BSP_PWM_SetServoUs(BSP_PWM_SERVO_LIDAR, ROBOT_SERVO_LIDAR_BOOT_US);
#endif
}

/**
 * @brief  设置电机通道占空比（千分比）。
 *
 * 换算：CCR = duty_permille × (ARR + 1) / 1000
 *   例：ARR = 8399，duty = 600‰
 *       CCR = 600 × 8400 / 1000 = 5040
 *       占空 = 5040 / 8400 = 60%  ✔
 *
 * @note  只有"单路 PWM 控速"的通道走这里（发射轮/推球/供弹）。
 *        履带是 AT8236 的双 PWM 方向控制，要用 BSP_PWM_SetTrackRaw()。
 */
void BSP_PWM_SetDuty(BSP_PwmChannel_t ch, uint16_t duty_permille)
{
    uint32_t arr;
    uint32_t ccr;

    /* 超过 1000‰ 直接钳住，不返回错误。
     * 上层已经做过合法性检查，这里是最后一道保险。 */
    if (duty_permille > 1000U) {
        duty_permille = 1000U;
    }
    arr = channel_arr(ch);
    ccr = ((uint32_t)duty_permille * (arr + 1U)) / 1000U;

    switch (ch) {
    case BSP_PWM_LAUNCH_1: __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, ccr); break;
    case BSP_PWM_LAUNCH_2: __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, ccr); break;
    case BSP_PWM_LAUNCH_3: __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, ccr); break;
    case BSP_PWM_LAUNCH_4: __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, ccr); break;
    case BSP_PWM_PUSHER:   __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, ccr); break;
    case BSP_PWM_FEEDER:   __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr); break;
    default: break;   /* 舵机/履带不适用这个函数，静默忽略 */
    }
}

/**
 * @brief  直接写履带通道的原始 CCR。
 *
 * @param  ccr 0~8400。8400 表示整周期都是高电平（100% 占空）。
 *
 * 为什么单独一个函数：
 *   AT8236 用两路 PWM 表示"方向 + 速度"：
 *     AIN1 = ccr，AIN2 = 0  → 正转，速度由 ccr 决定
 *     AIN1 = 0，AIN2 = ccr  → 反转
 *     AIN1 = AIN2 = 0       → 滑行（Coast）
 *     AIN1 = AIN2 = 8400    → 刹车（Brake，短路电机）
 *   底盘 PI 控制器直接算 CCR 最直接，中间再套一层千分比会多一处舍入误差。
 */
void BSP_PWM_SetTrackRaw(BSP_PwmChannel_t ch, uint16_t ccr)
{
    if (ccr > (TRACK_ARR + 1U)) {
        ccr = TRACK_ARR + 1U;
    }
    switch (ch) {
    case BSP_PWM_TRACK_L_IN1: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr); break;
    case BSP_PWM_TRACK_L_IN2: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, ccr); break;
    case BSP_PWM_TRACK_R_IN1: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, ccr); break;
    case BSP_PWM_TRACK_R_IN2: __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, ccr); break;
    default: break;
    }
}

/**
 * @brief  设置舵机脉宽，单位微秒。
 *
 * ★ 为什么可以直接把微秒数写进 CCR：
 *   TIM9 ：PSC = 167 → 168 MHz / 168 = 1 MHz，即计数器每 1 µs 加 1
 *   TIM12：PSC = 83  →  84 MHz / 84  = 1 MHz，同上
 *   PWM1 模式下"高电平持续到 CCR"，CCR = 1500 就正好是 1500 µs。
 *
 *   如果换了定时器或改了 PSC，这个"1 CCR = 1 µs"的前提就不成立了，
 *   本函数会立刻失去意义。改时基前务必重算。
 *
 * @param  pulse_us 高电平宽度，单位微秒。
 *
 * 合法范围 500~2500 µs，对应大多数 180° 舵机的 0°~180°：
 *      500 µs  →   0°   （一端极限）
 *     1500 µs  →  90°   （中位）
 *     2500 µs  → 180°   （另一端极限）
 *   换算斜率：2000 µs / 180° ≈ 11.11 µs/度
 *
 * 超出范围会被钳到 500/2500。这一步很重要——脉宽过大舵机会顶死在
 * 机械限位上持续堵转，几分钟就能烧掉。
 *
 * @note   本函数**不做**角度换算、限位、斜坡、死区。
 *         要做平滑必须走 App/servo.c，那里有每通道的标定表
 *         {mid_us, min_deg, max_deg, invert, slew_deg_s, deadband_us}。
 */
void BSP_PWM_SetServoUs(BSP_PwmChannel_t ch, uint16_t pulse_us)
{
    /* 硬限位：无论上层传什么，都落在这两个边界内。
     * 这是"最后一道保险"，不是正常控制路径。 */
    if (pulse_us < 500U) {
        pulse_us = 500U;
    } else if (pulse_us > 2500U) {
        pulse_us = 2500U;
    }

    switch (ch) {
    case BSP_PWM_SERVO_PITCH: __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, pulse_us); break;
#if ROBOT_SERVO_YAW_PRESENT
    case BSP_PWM_SERVO_YAW: __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, pulse_us); break;
#else
    case BSP_PWM_SERVO_YAW: break;
#endif
#if ROBOT_LIDAR_TILT_SERVO_PRESENT
    case BSP_PWM_SERVO_LIDAR: __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, pulse_us); break;
#else
    case BSP_PWM_SERVO_LIDAR: break;   /* 没有实物，别往 PB14 输出电压 */
#endif
    default: break;
    }
}
