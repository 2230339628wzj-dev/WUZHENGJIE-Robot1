/**
 * @file    ballistics.c
 * @brief   ballistics.h 的实现：分段线性插值 + 越界拒绝。
 *
 * ============================================================================
 * 一、算法
 * ============================================================================
 *   1. 曲线少于 2 个点 → 直接拒绝（没法插值）
 *   2. 距离在第一个点之前或最后一个点之后 → 直接拒绝（**绝不外推**）
 *   3. 找距离落在哪一段 [points[i], points[i+1]] 之间
 *   4. 线性插值出俯仰角和占空比
 *   5. 检查插值出来的占空比是否在标定带内，越界同样拒绝
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 无论成功失败，*out 一定会被写（失败时是全零），所以调用方拿到 false
 *    也不会读到上一次的残留解。
 * 2. 表必须按距离升序。代码对"b <= a"的段做了跳过保护，
 *    但那只是防止除零，不排序的话那一段就是死的。
 * 3. 本文件是纯计算，没有任何硬件依赖，所以主机测试能完全覆盖。
 */

#include "ballistics.h"
#include "ballistics_table.h"
#include "robot_config.h"

#include <math.h>
#include <stddef.h>

/**
 * 旋球档 → 曲线的映射表。
 * 顺序必须和 SpinMode_t 一致（NONE / TOP / BACK / LEFT / RIGHT）。
 */
static const BallisticsCurve_t k_curves[SPIN_MODE_COUNT] = {
    { k_spin_none,  BALLISTICS_COUNT_NONE  },
    { k_spin_top,   BALLISTICS_COUNT_TOP   },
    { k_spin_back,  BALLISTICS_COUNT_BACK  },
    { k_spin_left,  BALLISTICS_COUNT_LEFT  },
    { k_spin_right, BALLISTICS_COUNT_RIGHT },
};

/**
 * @brief  浮点 → 整数角度的四舍五入。
 * @note   C 的 (int) 强转是向零截断，不加这 ±0.5 会系统性偏小。
 *         安装在 0.01° 单位上，半度以下没有意义，但方向性误差要避免。
 */
static int16_t round_cdeg(float v)
{
    return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/**
 * @brief  在一条曲线上做分段线性插值。
 *
 * @param  curve      曲线
 * @param  distance_m 目标距离
 * @param  out        输出解（可为 NULL）
 * @return true = 解出来了；false = 无法求解
 *
 * 失败的五种情形：
 *   1. curve 为空指针
 *   2. points 为空指针
 *   3. 点数少于 2（无法插值）
 *   4. 距离超出 [第一个点, 最后一个点]（不外推）
 *   5. 插值出的占空比越出标定带
 */
bool Ballistics_SolveCurve(const BallisticsCurve_t *curve, float distance_m,
                           BallisticsSolution_t *out)
{
    uint8_t i;
    BallisticsSolution_t s;

    /* 先把输出清成"零解"，这样即使后面失败，调用方也读不到上一次的残留值 */
    s.pitch_cdeg = 0;
    s.duty_permille = 0U;
    s.at_knot = false;

    if (out != NULL) {
        *out = s;
    }

    if (curve == NULL || curve->points == NULL || curve->count < 2U) {
        return false;   /* nothing to interpolate between */
    }
    /* ★ 硬规则：超出标定带直接拒绝，绝不外推 */
    if (distance_m < curve->points[0].distance_m ||
        distance_m > curve->points[curve->count - 1U].distance_m) {
        return false;   /* never extrapolate past the measured band */
    }

    /* 逐段查找目标距离落在哪一段 */
    for (i = 0U; i + 1U < curve->count; ++i) {
        const BallisticsPoint_t *a = &curve->points[i];
        const BallisticsPoint_t *b = &curve->points[i + 1U];
        float span;
        float t;
        float duty;

        /* 保护：表没排序（或两个点距离相同）时，这一段跨度为 0，跳过 */
        if (b->distance_m <= a->distance_m) {
            continue;   /* bad sweep: this pair spans nothing */
        }
        /* 目标不在这段里，跳过 */
        if (distance_m < a->distance_m || distance_m > b->distance_m) {
            continue;
        }

        /* ---- 线性插值 ---- */
        span = b->distance_m - a->distance_m;
        t = (distance_m - a->distance_m) / span;   /* 0 = 在 a 点，1 = 在 b 点 */

        /* 俯仰角：a 点值 + t × (b − a) */
        s.pitch_cdeg = round_cdeg((float)a->pitch_cdeg +
                                  t * (float)(b->pitch_cdeg - a->pitch_cdeg));
        /* 占空比：同样插值。先转 int 再减，避免 uint16 相减下溢 */
        duty = (float)a->duty_permille +
               t * (float)((int)b->duty_permille - (int)a->duty_permille);
        s.duty_permille = (uint16_t)(duty + 0.5f);
        /* 正好落在实测点上（不是插值出来的），标出来便于调试 */
        s.at_knot = (t <= 0.001f) || (t >= 0.999f);

        /* A solution that needs a duty the wheels cannot hold is not a solution:
         * below the floor they stall, above the ceiling the battery sags. */
        /* ★ 插值出来的占空比也必须落在标定带内：
         *   低于下限摩擦轮克服不了静摩擦会失速，
         *   高于上限电池压降会让四轮一起变慢。
         *   越界就当作"这一档打不到这个距离"，返回 false 让上层拒绝发球。 */
        if (s.duty_permille < ROBOT_LAUNCH_DUTY_MIN_PERMILLE ||
            s.duty_permille > ROBOT_LAUNCH_DUTY_MAX_PERMILLE) {
            return false;
        }

        if (out != NULL) {
            *out = s;
        }
        return true;
    }

    /* 所有段都没匹配上（理论上不会走到，因为前面已检查过首尾范围） */
    return false;
}

/**
 * @brief  按旋球档求解。
 * @return false = 档位非法，或该档位解不出来
 */
bool Ballistics_Solve(SpinMode_t spin, float distance_m,
                      BallisticsSolution_t *out)
{
    if ((uint8_t)spin >= (uint8_t)SPIN_MODE_COUNT) {
        return false;
    }
    return Ballistics_SolveCurve(&k_curves[spin], distance_m, out);
}

/** @brief 取某个旋球档的曲线指针（标定工具用）。非法档位返回 NULL。 */
const BallisticsCurve_t *Ballistics_Curve(SpinMode_t spin)
{
    if ((uint8_t)spin >= (uint8_t)SPIN_MODE_COUNT) {
        return NULL;
    }
    return &k_curves[spin];
}

/** @brief 某个旋球档的实测点数。0 或 1 都表示"没标定过"。 */
uint8_t Ballistics_PointCount(SpinMode_t spin)
{
    if ((uint8_t)spin >= (uint8_t)SPIN_MODE_COUNT) {
        return 0U;
    }
    return k_curves[spin].count;
}

/**
 * @brief 整表是否标定完成。
 * @return true 只有五种旋球**每种**都至少 2 个实测点时才成立。
 *
 * ★ 现在表是空的，所以恒为 false。配套开关
 *   ROBOT_ALLOW_UNCALIBRATED_PITCH 决定空表时是否允许继续发射；允许时
 *   俯仰由 K230 纵向 7 区映射给出（ROBOT_AIM_PITCH_FROM_VISION=1），
 *   不是固定 10°。
 */
bool Ballistics_IsCalibrated(void)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)SPIN_MODE_COUNT; ++i) {
        if (k_curves[i].count < 2U) {
            return false;
        }
    }
    return true;
}
