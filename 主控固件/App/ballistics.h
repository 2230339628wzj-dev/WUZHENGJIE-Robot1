/**
 * @file    ballistics.h
 * @brief   按实测弹道表把「距离 + 旋球档」换算成「俯仰角 + 轮子占空比」。
 *
 * ============================================================================
 * 一、★ 为什么不用公式算，只能查表
 * ============================================================================
 * 有人会想"抛体运动嘛，套抛物线公式"。但这里不行：
 *
 *   40 mm 乒乓球在 6–9 m/s 下，空气阻力会吃掉 30–50% 的无阻力射程。
 *   用抛物线算，落点误差以**米**计，不是厘米。
 *
 * 而"带阻力的精确模型"需要球的阻力系数、转速、出球速度——这些我们都测不到：
 * 摩擦轮没有轮速传感器，出球速度靠占空比间接决定。
 *
 * 所以唯一诚实的做法是**实测扫表**：
 *   对每种旋球档，用一系列「俯仰角 × 占空比」去打，
 *   量球实际落在多远，把能打准的点存下来。
 *   运行时用两点之间线性插值。
 *
 * ============================================================================
 * 二、★★ 两条硬规则
 * ============================================================================
 *   1. **绝不外推**。距离超出标定带（第一个点之前 / 最后一个点之后）
 *      直接返回 false。外推出来的角度没有任何物理依据，
 *      与其猜一个，不如让上层回 OUT_OF_RANGE 拒绝发球。
 *
 *   2. **空表拒绝一切**。曲线少于 2 个点 = 无法插值 = 什么都不解。
 *      这是刻意的失效安全默认：一台没标定过的机器，不该假装自己能瞄准。
 *
 *   （当前代码里 ROBOT_ALLOW_UNCALIBRATED_PITCH = 1，允许空表时继续发射：
 *     此时俯仰由 K230 纵向 7 区映射提供（ROBOT_AIM_PITCH_FROM_VISION=1），
 *     只有该开关为 0 时才退回固定 ROBOT_AIM_PITCH_DEFAULT_DEG。
 *     这是台架调试用的开关，正式比赛应改成 0。）
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 * 1. 表里的点必须**按距离升序**排列。代码里有防护（发现 b <= a 就跳过那段），
 *    但那只是不让程序崩，不排序的话那一段会静默失效、无法插值。
 * 2. 插值出来的占空比还要过一遍标定带检查：低于下限轮子会失速，
 *    高于上限电池会被拉垮。越界同样返回 false。
 * 3. 本模块纯计算，不碰硬件，主机测试可以完全覆盖。
 */

#ifndef BALLISTICS_H
#define BALLISTICS_H

#include "launcher_tb6612.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 每种旋球最多存多少个实测点。 */
#define BALLISTICS_MAX_POINTS 8U

/**
 * 一个实测点：用这组参数打出去，球落在这个距离。
 * 这就是标定时"打一发、量落点"记录下来的东西。
 */
typedef struct {
    float    distance_m;    /* 落点距离（米） */
    int16_t  pitch_cdeg;    /* 当时的云台俯仰角，单位 0.01°（用整数避免浮点存储） */
    uint16_t duty_permille; /* 当时的共模占空比，千分比 */
} BallisticsPoint_t;

/** 一种旋球档的整条曲线（实测点集合，按距离升序）。 */
typedef struct {
    const BallisticsPoint_t *points;   /* ascending distance */
    uint8_t count;
} BallisticsCurve_t;

/** 解出来的结果。 */
typedef struct {
    int16_t  pitch_cdeg;    /* 俯仰角，单位 0.01° */
    uint16_t duty_permille; /* 共模占空比，千分比 */
    bool     at_knot;       /* 距离正好落在某个实测点上（不是插值出来的） */
} BallisticsSolution_t;

/**
 * @brief  在一条曲线上插值求解。
 *
 * @param  curve      曲线（实测点 + 点数）
 * @param  distance_m 目标距离（米）
 * @param  out        输出解，可为 NULL（只想问"能不能解"时用）
 * @return true  = 解出来了
 * @return false = 曲线不可用（点少于 2）或距离超范围（**不外推**）
 *
 * @note   ★ 即使距离在范围内，如果插值出来的占空比越出标定带，
 *         同样返回 false。
 */
bool Ballistics_SolveCurve(const BallisticsCurve_t *curve, float distance_m,
                           BallisticsSolution_t *out);

/**
 * @brief  按旋球档 + 距离求解（内置表，见 ballistics_table.h）。
 * @return false = 该档位没标定 / 距离超范围 / 占空比越界
 */
bool Ballistics_Solve(SpinMode_t spin, float distance_m,
                      BallisticsSolution_t *out);

/** @brief 取某个旋球档的曲线指针（调试/标定用）。非法档位返回 NULL。 */
const BallisticsCurve_t *Ballistics_Curve(SpinMode_t spin);

/** @brief 某个旋球档有几个实测点。0 表示"没标定过"。 */
uint8_t Ballistics_PointCount(SpinMode_t spin);

/** @brief 是否**所有**旋球档都至少有 2 个实测点（即整表标定完成）。 */
bool Ballistics_IsCalibrated(void);

#ifdef __cplusplus
}
#endif

#endif /* BALLISTICS_H */
