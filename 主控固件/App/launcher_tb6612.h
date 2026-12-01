/**
 * @file    launcher_tb6612.h
 * @brief   发射头四个摩擦轮（一片四路 TB6612）的旋球与调速控制。
 *
 * ============================================================================
 * 一、四个轮子怎么配合打出旋球
 * ============================================================================
 * 四个摩擦轮装在 45° / 135° / 225° / 315° 四个位置。球从中间穿过，
 * 四个轮的"速度差"决定球旋转，"共同速度"决定球飞多快：
 *
 *   不转球：四轮同速                     （差速 = 0）
 *   上旋  ：上排两个快、下排两个慢        → 球向前滚
 *   下旋  ：上排两个慢、下排两个快
 *   左旋  ：左侧两个快、右侧两个慢
 *   右旋  ：左侧两个慢、右侧两个快
 *
 *   每个电机 = 1 路 PWM（速度）+ 2 路方向脚。
 *   电机 1：TIM8_CH1 PC6，方向 PE8/PE9
 *   电机 2：TIM8_CH2 PC7，方向 PE10/PE11
 *   电机 3：TIM8_CH3 PC8，方向 PE12/PE13
 *   电机 4：TIM8_CH4 PC9，方向 PE14/PE15
 *
 * ============================================================================
 * 二、★★ 旋球表是"偏移量"，不是绝对占空比
 * ============================================================================
 *   实际占空比 = 有效共模 + 该轮偏移
 *   有效共模   = clamp(基准占空比 + 手动偏移, DUTY_MIN, DUTY_MAX)
 *
 *   基准由雷达调速或「默认模式」写入；手动偏移由「上压力 / 鸭梨山大」
 *   累加。偏移放在本模块里叠加，所以雷达改基准时不会把操作员的调整冲掉。
 *
 *   偏移表 s_spin_offset[5][4]，**每一行加起来都是 0**：
 *       SPIN_NONE  {   0,   0,   0,   0}
 *       SPIN_TOP   { 150, 150,-150,-150}
 *       SPIN_BACK  {-150,-150, 150, 150}
 *       SPIN_LEFT  { 150,-150, 150,-150}
 *       SPIN_RIGHT {-150, 150,-150, 150}
 *
 *   这样设计的好处：
 *     - 改 ROBOT_LAUNCH_DUTY_PERMILLE（出球速度）时，四个轮子整体平移，
 *       **差速不变，旋球特性不受影响**
 *     - 五种旋球的平均占空比都等于共模值，所以理论上换旋球不改变出球速度
 *       （这一条是设计意图，**必须实测验证**后才能对外宣称）
 *
 * ============================================================================
 * 三、★ 为什么"到位"不等于"到速"
 * ============================================================================
 *   Launcher_IsAtTarget() 只能说明"PWM 寄存器已经写到目标值了"。
 *   但摩擦轮有惯性，占空比到位 ≠ 轮子已经转到了对应转速。
 *
 *   所以发球必须等 Launcher_IsReady()：它要求
 *       目标非零 && 占空比已到位 && 并在该状态**保持够 SETTLE_MS（100 ms）**
 *
 *   只等 IsAtTarget 就推球，会在轮子还没加速完的时候把球送进去，
 *   表现为"出球速度忽快忽慢、落点散"。
 *
 * ============================================================================
 * 四、★ 使能门：改参数不等于起转
 * ============================================================================
 *   上电、停止、急停之后 s_enabled = false，四个轮子的目标恒为 0。
 *   这段时间里 SetSpin / SetCommonDuty / NudgeDutyOffset 只改参数，不驱动电机。
 *   只有 Launcher_Run()（语音「发射」经预检与确认键后调用）才把参数装载成目标。
 *
 * ============================================================================
 * 五、注意点
 * ============================================================================
 * 1. Launcher_SetCommonDuty 超出标定带返回 false 且**不修改目标**，
 *    不是钳位。原因见函数注释——钳位会让一对轮子同时饱和，差速悄悄消失，
 *    这比直接报错更危险。
 * 2. 旋球表里的数值全部是待标定的占位值。**必须用做记号的球实测方向**，
 *    正负搞反了会打出反向旋转。
 */

#ifndef LAUNCHER_TB6612_H
#define LAUNCHER_TB6612_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 五种旋球档位。顺序要和 launcher_tb6612.c 的偏移表一致。 */
typedef enum {
    SPIN_NONE = 0,   /* 不转球：四轮共模同速 */
    SPIN_TOP,        /* 上旋 */
    SPIN_BACK,       /* 下旋 */
    SPIN_LEFT,       /* 左旋 */
    SPIN_RIGHT,      /* 右旋 */
    SPIN_MODE_COUNT  /* 档位总数，仅用于计数 */
} SpinMode_t;

/** @brief 初始化：目标清零、方向脚置滑行、四个通道占空比写 0。 */
void Launcher_Init(void);

/**
 * @brief  使能发射轮：装载当前旋球/基准/偏移并开始转。
 * @note   只有「发射」预检与确认都通过后才调用。重复调用无害。
 */
void Launcher_Run(void);

/**
 * @brief  选择旋球档位。
 * @return false = 档位号非法
 * @note   只改参数；未使能（上电/停止后）不会起转。
 */
bool Launcher_SetSpin(SpinMode_t mode);

/**
 * @brief  设置四轮基准占空比（千分比），决定出球速度。
 *
 * @param  duty_permille 标定带内（ROBOT_LAUNCH_DUTY_MIN/MAX_PERMILLE）
 * @return false = 超出标定带，**此时参数保持不变**
 *
 * @note   只改参数；未使能时不会起转。有效值还要叠加手动偏移。
 *
 * ★ 为什么带外是"拒绝"而不是"钳位"：
 *   钳位会让四个轮子的实际值都顶到边界，偏移量被吃掉，
 *   差速（旋球）悄悄消失——球还出得来，但旋转变成了不转球。
 *   这种失败静默且难查，所以宁可让上层拿到 false。
 */
bool Launcher_SetCommonDuty(int16_t duty_permille);

/** @brief 读当前基准占空比（不含手动偏移）。 */
int16_t Launcher_GetCommonDuty(void);

/**
 * @brief  累加/累减手动占空比偏移（上压力 / 鸭梨山大）。
 * @param  delta_permille 每次 ±ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE
 * @note   偏移本身钳在 ±ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE；
 *         有效值再钳进 DUTY_MIN..DUTY_MAX。未使能时只改参数。
 */
void Launcher_NudgeDutyOffset(int16_t delta_permille);

/** @brief 手动偏移清零（「默认模式」）。 */
void Launcher_ResetDutyOffset(void);

/** @brief 当前手动偏移（千分比，可为负）。 */
int16_t Launcher_GetDutyOffset(void);

/** @brief 发射轮是否已使能（正在按参数运行）。 */
bool Launcher_IsEnabled(void);

/**
 * @brief  直接给四个轮子单独设占空比（-1000~1000），绕过旋球表。
 * @note   仅供台架测试与标定使用，正常发球路径不走这个。
 */
void Launcher_SetDuty4(int16_t m1, int16_t m2, int16_t m3, int16_t m4);

/** @brief 按斜坡降到 0（平滑停车，不冲击），同时撤销使能。 */
void Launcher_Stop(void);

/**
 * @brief  立即停车（软件层面直接写 0，不走斜坡），同时撤销使能。
 * @note   急停路径用这个。来得快，但对电机和驱动有冲击。
 */
void Launcher_EmergencyStop(void);

/**
 * @brief  每 10 ms 调用：按 ROBOT_LAUNCHER_RAMP_STEP 把电流值推向目标。
 * @note   每 tick 走 25‰，所以从 0 到 600‰ 约需 24 tick = 240 ms。
 *         这个时间必须算进发球时序预算。
 */
void Launcher_Task(uint32_t now_ms);

/** @brief 当前旋球档位。 */
SpinMode_t Launcher_GetMode(void);

/** @brief 是否有任何一轮的目标非零（即发射轮在转）。 */
bool Launcher_IsActive(void);

/** @brief 四个轮的占空比是否都已到达目标（**不代表转速已稳定**）。 */
bool Launcher_IsAtTarget(void);

/**
 * @brief  ★ 真正可以推球的判据。
 *
 * 条件：发射轮在转 && 四轮都到位 && 并在该状态持续 SETTLE_MS。
 *
 * @note   停止中的发射轮**永远**返回 false。
 * @note   发球序列必须先等这个为真再推球，否则会在轮子没到速时出球。
 */
bool Launcher_IsReady(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* LAUNCHER_TB6612_H */
