/**
 * @file    perception.c
 * @brief   感知融合层：把 K230 的视觉轨迹和雷达的距离合成"可发射的目标"。
 *
 * ============================================================================
 * 一、这个文件解决什么问题
 * ============================================================================
 *   K230 能答："画面里这个人中心在哪个方位（u）"——但**没有深度**。
 *   雷达 能答："正前方多远有个东西"——但**不知道那是谁**。
 *
 *   两者单独都不够用。本文件做的是：
 *     ├ 用 K230 的方位角去雷达的整圈数据里"取一个窗口"测距
 *     ├ 用驻留时间 + 方位稳定性 + 雷达确认 三重条件筛选"真目标"
 *     ├ 锁定一个"主角"，并抵抗路人的干扰
 *     └ 两人太近时标"歧义"，禁止发射
 *
 * ============================================================================
 * 二、★★ 瞄准资格两关 + 发球门控
 * ============================================================================
 *   ① 驻留（dwell，350 ms）
 *      同一个 ID 连续出现够久。防止"路人一闪而过就被锁定"。
 *
 *   ② 链路新鲜
 *      目标在 K230 链路超时窗口内还出现过。
 *
 *   上一版还把"方位稳定（±3°）"和"雷达连续确认"放在这里。实测发现两件事：
 *     - 人走近时 10 Hz 下每帧方位变化 4~5°，stable 每帧被清零 → P1 掉，
 *       云台冻结、俯仰回初始位，看起来就是"追不上"。
 *     - 雷达在近距/稀疏回波时漏检，硬门控让整个目标消失，而 K230 明明看见。
 *   所以现在：**K230 负责"往哪瞄"，雷达负责"多远、能不能打"**。
 *   雷达没确认时目标仍是 primary（继续跟随），但上报的 bins=0，
 *   发射联锁（ROBOT_FIRE_MIN_BINS）必然拒绝。stable 仍然计算并打到 B12，
 *   只作诊断，不参与判定。
 *
 *   两关全过才算 candidate，才有资格成为 primary（主角）。
 *
 * ============================================================================
 * 三、★ 主角（primary）怎么选、怎么保
 * ============================================================================
 *   先锁定者优先（first_ms 更早的那个）。一旦锁定：
 *     - 允许短暂断流（滑行），不会被路人立刻顶替
 *     - 只能被"通过两关检验"的候选重新获取
 *     - **永不按"最大框"选** —— 那是路人干扰的主要来源
 *
 *   操作员可以用 0x14 TARGET_SELECT 强制指定，覆盖自动选择。
 *
 * ============================================================================
 * 四、★ 歧义（ambiguous）
 * ============================================================================
 *   两个候选相距 < TARGET_MIN_SEP_DEG（8°）且距离差 < 0.5 m 时，
 *   单目相机分不清是哪一个人，标为歧义 → FIRE 直接拒绝。
 *
 *   宁可拒绝，也不要在分不清的时候打出去。
 *
 * ============================================================================
 * 五、★ 几何修正（这部分最容易算错）
 * ============================================================================
 *   track_bearing()             u → 方位角：bearing = (u − 0.5) × HFOV + offset
 *   Perception_LidarAngleDeg()  视差修正：雷达和相机不在同一点，
 *                               打向人的那条雷达射线角度和相机方位角不同
 *   Perception_RangeFromYawAxis() 斜距 → 水平距离：× cos(tilt)
 *
 *   ★ 当前代码**按"K230 与雷达同位"处理，没有做横向视差**。
 *     一旦两者横向挪开超过 10 cm，3 m 处就是 1.9°，已经超过 1.5° 的
 *     瞄准容差——那时必须补视差模型。
 *
 * ============================================================================
 * 六、注意点
 * ============================================================================
 * 1. 本文件不碰硬件，输入来自 K230_GetTrackList() 和 LidarApp_GetWindow()，
 *    所以主机测试能完全覆盖（tests/test_perception.c）。
 * 2. 所有时间判断都用传入的 now_ms，不取全局时钟，便于测试。
 * 3. lidar_tilt 由 aim_control 每帧回填，用于把斜距折算成水平距离。
 *
 * ============================================================================
 * 七、★ 省赛旧协议直连模式（ROBOT_PERC_VISION_ONLY）
 * ============================================================================
 *   K230 现在跑的是省赛 v2.1 脚本：7 档分区、只在变化时发、没有距离、
 *   没有心跳。这种输入进不了上面的融合链（永远凑不齐三关），所以
 *   打开开关后由 vision_only_task() 直接用分区字符合成一个目标：
 *     方位角 / vert 来自分区中点，距离用配置里的固定值占位。
 *   雷达和本文件的其余逻辑完全不参与。换回带心跳的脚本后关掉即可。
 */

#include "perception.h"
#include "k230_app.h"
#include "robot_config.h"

#include <math.h>
#include <stddef.h>

/* ---- 1D constant-velocity Kalman filter --------------------------------
 * State: [position, velocity]. One filter for bearing, one for vertical
 * centre. The K230 only sends a new u/v every ~100 ms; the filter predicts
 * between those updates and supplies a short look-ahead for the actuator.
 *
 * The filter is deliberately per-candidate: when K230 reuses an ID after its
 * cooldown, cand_alloc() resets the state instead of carrying stale velocity.
 */
typedef struct {
    bool     valid;
    float    pos;
    float    vel;
    float    p00;
    float    p01;
    float    p10;
    float    p11;
    uint32_t last_ms;
} Kf1D_t;

static void kf_reset(Kf1D_t *k)
{
    k->valid = false;
    k->pos = 0.0f;
    k->vel = 0.0f;
    k->p00 = 0.0f;
    k->p01 = 0.0f;
    k->p10 = 0.0f;
    k->p11 = 0.0f;
    k->last_ms = 0U;
}

static void kf_predict(Kf1D_t *k, uint32_t now_ms, float q_pos, float q_vel)
{
    float dt;
    float p00;
    float p01;
    float p10;
    float p11;

    if (!k->valid) {
        return;
    }
    dt = (float)(now_ms - k->last_ms) / 1000.0f;
    if (dt <= 0.0f) {
        return;
    }
    if (dt > 0.5f) {
        dt = 0.5f;
    }

    k->pos += k->vel * dt;
    p00 = k->p00 + dt * (k->p01 + k->p10) + dt * dt * k->p11 + q_pos * dt;
    p01 = k->p01 + dt * k->p11;
    p10 = k->p10 + dt * k->p11;
    p11 = k->p11 + q_vel * dt;

    k->p00 = p00;
    k->p01 = p01;
    k->p10 = p10;
    k->p11 = p11;
    k->last_ms = now_ms;
}

static void kf_update(Kf1D_t *k, float z, uint32_t now_ms,
                      float q_pos, float q_vel, float r)
{
    float dt;
    float p00;
    float p01;
    float p10;
    float p11;
    float s;
    float k0;
    float k1;
    float y;

    if (!k->valid) {
        k->valid = true;
        k->pos = z;
        k->vel = 0.0f;
        k->p00 = r;
        k->p01 = 0.0f;
        k->p10 = 0.0f;
        k->p11 = 100.0f;
        k->last_ms = now_ms;
        return;
    }

    dt = (float)(now_ms - k->last_ms) / 1000.0f;
    if (dt < 0.001f) {
        dt = 0.001f;
    } else if (dt > 0.5f) {
        dt = 0.5f;
    }

    k->pos += k->vel * dt;
    p00 = k->p00 + dt * (k->p01 + k->p10) + dt * dt * k->p11 + q_pos * dt;
    p01 = k->p01 + dt * k->p11;
    p10 = k->p10 + dt * k->p11;
    p11 = k->p11 + q_vel * dt;

    s = p00 + r;
    if (s < 1e-6f) {
        s = 1e-6f;
    }
    k0 = p00 / s;
    k1 = p10 / s;
    y = z - k->pos;

    k->pos += k0 * y;
    k->vel += k1 * y;
    k->p00 = (1.0f - k0) * p00;
    k->p01 = (1.0f - k0) * p01;
    k->p10 = p10 - k1 * p00;
    k->p11 = p11 - k1 * p01;
    k->last_ms = now_ms;
}

static float kf_output(const Kf1D_t *k, float lead_s)
{
    return k->valid ? (k->pos + k->vel * lead_s) : k->pos;
}

#define PERC_KF_Q_POS        4.0f
#define PERC_KF_Q_VEL        100.0f
#define PERC_KF_R_BEARING    4.0f
#define PERC_KF_Q_VERT       0.0004f
#define PERC_KF_Q_VRATE      0.01f
#define PERC_KF_R_VERT       0.0025f

/**
 * 一个候选目标（candidate）的内部状态。
 * 它不是"检测到的一个人"，而是"一个正在被观察、可能成为主角的候选"。
 */
typedef struct {
    bool     used;         /* 这个槽位是否在用 */
    uint8_t  id;           /* K230 给的轨迹 ID */
    uint32_t first_ms;     /* 首次出现的时刻，用来排"谁先被锁定" */
    uint32_t last_ms;      /* 最后一次出现的时刻，用来判新鲜度/过期 */
    float    bearing_deg;  /* 当前方位角（已平滑） */
    uint16_t seen;         /* 见过多少帧 */
    uint16_t stable;       /* 连续多少帧方位在容差内 */
    uint8_t  radar_ok;     /* 雷达连续确认了几圈 */
    bool     radar_locked; /* 雷达确认已站稳（单次漏检不清，掉到 0 才清） */
    float    range_m;      /* 雷达测到的距离 */
    uint32_t range_ms;     /* range_m 最近一次**真实命中**的时刻（0 = 从未） */
    uint8_t  range_stable_n; /* 连续多少次被接受的测距与上次一致（探针口径） */
    float    vert;         /* K230 纵向中心（已平滑），0 顶 1 底 */
    uint16_t bins;         /* 雷达置信点数 */
    uint16_t area;         /* K230 框面积（千分比），越大 = 越近 */
    uint8_t  last_hits;    /* K230 上一帧上报的 hits，用于识别轨迹 ID 被复用 */
    /* 最近一次雷达探针：把"窗口问在哪、回来几个点"留下来，
     * 确认不了时才能分清是窗口没套住人还是 bin 数不够。 */
    float    probe_deg;
    uint16_t probe_bins;
    bool     probe_hit;
    Kf1D_t   kf_bearing;
    Kf1D_t   kf_vert;
} Cand_t;

static Cand_t s_cands[PERCEPTION_TARGET_MAX];
static PerceptionTarget_t s_out[PERCEPTION_TARGET_MAX];
static uint8_t s_out_n;
static uint8_t s_primary;          /* 0xFF = none */
static bool    s_vision_only = (ROBOT_PERC_VISION_ONLY != 0);

/* 省赛 k230.py 的分区边界 RATIO_LIST = [0.00,0.18,0.32,0.44,0.54,0.66,0.80,0.98]
 * 这里存的是每个区间中点（两个轴向共用这张表）。 */
static const float s_legacy_mid[7] = {
    0.09f, 0.25f, 0.38f, 0.49f, 0.60f, 0.73f, 0.89f
};
#define PERC_LEGACY_MID_CENTER 0.49f

static PerceptionRangeFn s_range_fn;
static void *s_range_user;
static uint32_t s_last_radar_ms;
static uint8_t s_override_id;
static uint32_t s_override_seen_ms;
static bool    s_dual_mode;
/* 双人模式定时对调：aim id 每 ROBOT_PERC_DUAL_ROTATE_MS 换一次。 */
static bool    s_dual_aim_valid;
static uint8_t s_dual_aim_id;
static uint32_t s_dual_rot_ms;
static float   s_lidar_tilt_deg;
/* 最近一次有意义的测距（任何一个候选的 range_m）。它的用途只有一个：
 * 目标还没确认、甚至刚丢时，给雷达仰角一个比固定驻留角更靠谱的依据。 */
static float   s_range_hint;
static uint32_t s_range_hint_ms;

void Perception_Init(PerceptionRangeFn range_fn, void *user, uint32_t now_ms)
{
    uint8_t i;

    for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
        s_cands[i].used = false;
    }
    s_out_n = 0U;
    s_primary = 0xFFU;
    s_range_fn = range_fn;
    s_range_user = user;
    s_last_radar_ms = now_ms;
    s_override_id = 0U;
    s_override_seen_ms = now_ms;
    s_dual_mode = false;      /* power-on default: one pupil */
    s_dual_aim_valid = false;
    s_dual_aim_id = 0U;
    s_dual_rot_ms = now_ms;
    s_lidar_tilt_deg = 0.0f;
    s_range_hint = 0.0f;
    s_range_hint_ms = now_ms;
    s_vision_only = (ROBOT_PERC_VISION_ONLY != 0);
}

void Perception_SetVisionOnly(bool on)
{
    s_vision_only = on;
}

bool Perception_IsVisionOnly(void)
{
    return s_vision_only;
}

static Cand_t *cand_find(uint8_t id)
{
    uint8_t i;

    for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
        if (s_cands[i].used && s_cands[i].id == id) {
            return &s_cands[i];
        }
    }
    return NULL;
}

static Cand_t *cand_alloc(void)
{
    uint8_t i;

    for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
        if (!s_cands[i].used) {
            return &s_cands[i];
        }
    }
    return NULL;
}

/* The K230 reports a normalised centroid; turn it into a bearing. The camera
 * field of view is a calibration item (ROBOT_CAM_HFOV_DEG is still a
 * placeholder), so the absolute value is only as good as that constant. */
static float track_bearing(const K230_Track_t *t)
{
    float b = (t->u - 0.5f) * ROBOT_CAM_HFOV_DEG;

    /* Continuous ICAN,TK path must use the same camera mirror correction as
     * the legacy 7-zone path. Missing this made a person on the left produce
     * a positive bearing, so the yaw axis drove the wrong way. */
#if ROBOT_CAM_BEARING_INVERT
    b = -b;
#endif
    return b + ROBOT_CAM_YAW_OFFSET_DEG;
}

#define PERC_DEG2RAD 0.01745329252f
#define PERC_RAD2DEG 57.29577951f

float Perception_LidarAngleDeg(float bearing_deg, float range_m)
{
    float t;
    float r = (range_m > 0.5f) ? range_m : 0.5f;

    t = bearing_deg * PERC_DEG2RAD;
    return bearing_deg +
           (ROBOT_LIDAR_FORWARD_M * sinf(t) -
            ROBOT_LIDAR_LATERAL_M * cosf(t)) / r * PERC_RAD2DEG;
}

float Perception_RangeFromYawAxis(float lidar_range_m, float bearing_deg)
{
    float t = bearing_deg * PERC_DEG2RAD;
    float r = lidar_range_m +
              ROBOT_LIDAR_FORWARD_M * cosf(t) +
              ROBOT_LIDAR_LATERAL_M * sinf(t);

    return (r > 0.0f) ? r : 0.0f;
}

static bool cand_fresh(const Cand_t *c, uint32_t now_ms)
{
    return (uint32_t)(now_ms - c->last_ms) <= ROBOT_K230_LINK_LOSS_MS;
}

static bool cand_confirmed(const Cand_t *c, uint32_t now_ms)
{
    if (!c->used || !cand_fresh(c, now_ms)) {
        return false;
    }
    /* 瞄准只看 K230：驻留够久即可。stable 和雷达锁存曾经也是硬门控，
     * 但人在快速横移时 stable 每帧被清零、雷达在近距漏检时整目标消失，
     * 都属于"K230 明明看见了却完全不跟"。发球资格改由上报的 bins=0 把关。 */
    return (uint32_t)(now_ms - c->first_ms) >= ROBOT_PERC_DWELL_MS;
}

void Perception_OnK230(uint32_t now_ms)
{
    K230_Track_t tracks[K230_TRACK_MAX];
    uint8_t count = 0U;
    uint32_t age = 0U;
    uint8_t i;

    if (!K230_LastLineHadTracks()) {
        /* Heartbeat or unknown line: the cached track list was not refreshed.
         * Ignoring this would let a stale list keep candidates "fresh" forever,
         * which is exactly how a lost target would linger on screen. */
        return;
    }

    if (!K230_GetTracks(tracks, &count, &age)) {
        return;   /* tracks line, but it carried nobody */
    }

    for (i = 0U; i < count; ++i) {
        float b = track_bearing(&tracks[i]);
        Cand_t *c = cand_find(tracks[i].id);

        /* K230 的轨迹 ID 会回收（脚本重启、旧轨迹被丢弃后新轨迹继承同一个
         * 号）。若仍按 id 合并，新人会继承旧候选的方位平滑值和
         * first/last，两个槽被僵尸占满，真正的第二人永远分不到槽——现场
         * 表现就是双人模式长期只报一个目标（t=1）。
         * 判据只用 hits：新轨迹从 1 重新计数，远低于旧候选记下的值；方位
         * 跳变不能当判据，云台跟踪时静止目标的方位本来就会大幅变化。 */
        if (c != NULL && c->seen >= 5U && c->last_hits >= 16U &&
            (uint16_t)tracks[i].hits + 8U < (uint16_t)c->last_hits) {
            c->used = false;
            c = NULL;
        }

        if (c == NULL) {
            c = cand_alloc();
            if (c == NULL) {
                continue;   /* both slots busy: the newcomer is ignored */
            }
            c->used = true;
            c->id = tracks[i].id;
            c->first_ms = now_ms;
            c->last_ms = now_ms;
            c->bearing_deg = b;
            c->seen = 1U;
            c->stable = 1U;
            c->radar_ok = 0U;
            c->radar_locked = false;
            c->range_m = 0.0f;
            c->range_ms = 0U;
            c->range_stable_n = 0U;
            c->vert = tracks[i].v;
            c->bins = 0U;
            c->area = (uint16_t)(tracks[i].area * 1000.0f + 0.5f);
            c->last_hits = tracks[i].hits;
            kf_reset(&c->kf_bearing);
            kf_reset(&c->kf_vert);
            kf_update(&c->kf_bearing, b, now_ms,
                      PERC_KF_Q_POS, PERC_KF_Q_VEL, PERC_KF_R_BEARING);
            kf_update(&c->kf_vert, tracks[i].v, now_ms,
                      PERC_KF_Q_VERT, PERC_KF_Q_VRATE, PERC_KF_R_VERT);
            continue;
        }

        if (fabsf(b - c->bearing_deg) <= ROBOT_PERC_BEARING_TOL_DEG) {
            if (c->stable < 0xFFFFU) {
                c->stable++;
            }
        } else {
            c->stable = 1U;
        }
        c->bearing_deg = 0.35f * b + 0.65f * c->bearing_deg;
        /* Same smoothing for the vertical centroid: the pitch servo acts on it
         * every 10 ms, and raw box centroids jitter by several percent of the
         * frame. */
        c->vert = 0.35f * tracks[i].v + 0.65f * c->vert;
        kf_update(&c->kf_bearing, b, now_ms,
                  PERC_KF_Q_POS, PERC_KF_Q_VEL, PERC_KF_R_BEARING);
        kf_update(&c->kf_vert, tracks[i].v, now_ms,
                  PERC_KF_Q_VERT, PERC_KF_Q_VRATE, PERC_KF_R_VERT);
        c->last_ms = now_ms;
        c->area = (uint16_t)(tracks[i].area * 1000.0f + 0.5f);
        c->last_hits = tracks[i].hits;
        if (c->seen < 0xFFFFU) {
            c->seen++;
        }
    }
}

/**
 * @brief  省赛旧协议：把"最后一个横向/纵向分区"合成一个目标。
 *
 * 旧协议没有轨迹 ID、没有距离、没有心跳，所以驻留、稳定、雷达确认、
 * 双人歧义这些概念全部不适用：画面里只可能有一个被 K230 跟踪的人，
 * 存在与否只由 '7' 决定。这是对省赛固件的逐字兼容。
 */
static void vision_only_task(void)
{
    uint8_t region = 0xFFU;
    uint8_t vregion = K230_GetVertical();

    s_out_n = 0U;
    s_primary = 0xFFU;

    if (!K230_GetRegion(&region, NULL) || region > 6U) {
        return;   /* '7'，或者还没收到过：没有目标 */
    }

    s_out[0].valid = true;
    s_out[0].id = 1U;
    s_out[0].bearing_deg =
        (s_legacy_mid[region] - PERC_LEGACY_MID_CENTER) * ROBOT_CAM_HFOV_DEG;
#if ROBOT_CAM_BEARING_INVERT
    s_out[0].bearing_deg = -s_out[0].bearing_deg;
#endif
    s_out[0].vert = (vregion <= 6U) ? s_legacy_mid[vregion] : 0.5f;
    s_out[0].range_m = ROBOT_VISION_DEFAULT_RANGE_M;
    /* No lidar: hand the fire interlock a value that just passes. This is not a
     * measured confidence -- it only gives the bin gate a defined outcome on a
     * path that has no lidar at all. */
    s_out[0].bins = ROBOT_FIRE_MIN_BINS;
    s_out[0].range_stable = false;
    s_out[0].area = 0U;
    s_out[0].ambiguous = false;
    s_out_n = 1U;
    s_primary = 0U;
}

void Perception_Task(uint32_t now_ms)
{
    uint8_t i;

    if (s_vision_only) {
        vision_only_task();
        return;
    }

    /* 1) Drop candidates that have been gone longer than the hold window.
     *    Inside the window the id survives, so somebody briefly occluded keeps
     *    their identity instead of coming back as a stranger. */
    for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
        if (s_cands[i].used &&
            (uint32_t)(now_ms - s_cands[i].last_ms) > ROBOT_PERC_HOLD_MS) {
            s_cands[i].used = false;
        }
    }

    /* 2) Lidar confirmation, paced to the scan rate rather than the task rate. */
    if (s_range_fn != NULL &&
        (uint32_t)(now_ms - s_last_radar_ms) >= ROBOT_PERC_RADAR_PERIOD_MS) {
        s_last_radar_ms = now_ms;

        for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
            Cand_t *c = &s_cands[i];
            float r = 0.0f;
            float guess;
            float ang;
            uint16_t bins = 0U;
            bool hit;

            if (!c->used) {
                continue;
            }

            /* Bootstrap the parallax correction with the last range; one
             * iteration is enough at these distances (the offset is decimetres,
             * the range is metres). */
            guess = (c->range_m > 0.5f) ? c->range_m : 2.5f;
            ang = Perception_LidarAngleDeg(c->bearing_deg, guess);
#if ROBOT_LIDAR_ANGLE_INVERT
            /* 雷达的角度轴与偏航轴方位镜像：查窗口前整体取反。
             * 视差修正也在同一次取反里翻到雷达自己的坐标系。 */
            ang = -ang;
#endif

            c->probe_deg = ang;
            c->probe_bins = 0U;
            c->probe_hit = false;

            hit = s_range_fn(ang, ROBOT_ASSOC_GATE_DEG, &r, &bins, s_range_user);
            c->probe_bins = bins;

            if (hit && bins >= ROBOT_PERC_MIN_BINS) {
                /* A tilted ray measures slant range; the ballistics needs the
                 * horizontal distance. */
                float new_r = Perception_RangeFromYawAxis(r, c->bearing_deg) *
                              cosf(s_lidar_tilt_deg * PERC_DEG2RAD);
                /* 连续性必须看**上一次探针**：中间漏过一次就重新计数，
                 * 否则"单帧墙 + 一次漏检"就能攒出稳定远距。 */
                bool continuous =
                    (c->range_stable_n > 0U) && (c->range_ms != 0U) &&
                    ((uint32_t)(now_ms - c->range_ms) <=
                         ROBOT_PERC_RANGE_HINT_MS) &&
                    (fabsf(new_r - c->range_m) <= ROBOT_PERC_RANGE_STABLE_M);

                c->range_stable_n = continuous
                    ? (uint8_t)((c->range_stable_n < 0xFFU)
                                    ? c->range_stable_n + 1U
                                    : 0xFFU)
                    : 1U;
                c->range_m = new_r;
                c->range_ms = now_ms;
                c->bins = bins;
                c->probe_hit = true;
                if (c->radar_ok < ROBOT_PERC_RADAR_FRAMES) {
                    c->radar_ok++;
                }
                if (c->radar_ok >= ROBOT_PERC_RADAR_FRAMES) {
                    c->radar_locked = true;
                }
            } else {
                c->range_stable_n = 0U;   /* 漏检/点数不足：连续性中断 */
                if (c->radar_ok > 0U) {
                    /* 单次漏检不清零：6.4 Hz 扫描叠在 10 Hz 探针上，同一圈
                     * 可能被问两次，下一圈又可能刚好切在腿缝里。掉一格，
                     * 连漏两次才滑回 0——否则确认会一帧 P1、一帧 P0 地闪。 */
                    c->radar_ok--;
                    if (c->radar_ok == 0U) {
                        c->radar_locked = false;
                    }
                }
            }
        }
    }

    /* 2b) 测距提示：取当前所有候选里最近的一次**新鲜**测距。
     *     哪怕候选还没确认（P1 未成立），这个距离也足以让雷达仰角落在
     *     腰部——仰角打在腿上时回波不够、确认永远起不来，是个死锁。
     *     ★ 必须看 range_ms：range_m 命中后不清零，旧值若被一直当提示，
     *       人一旦换了距离，仰角就锁在旧距离上，雷达反而永远看不到人。 */
    {
        float best = 0.0f;

        for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
            const Cand_t *c = &s_cands[i];

            if (c->used && c->range_m > 0.5f &&
                (uint32_t)(now_ms - c->range_ms) <= ROBOT_PERC_RANGE_HINT_MS &&
                (best <= 0.0f || c->range_m < best)) {
                best = c->range_m;
            }
        }
        if (best > 0.0f) {
            s_range_hint = best;
            s_range_hint_ms = now_ms;
        } else if (s_range_hint > 0.0f &&
                   (uint32_t)(now_ms - s_range_hint_ms) >
                       ROBOT_PERC_RANGE_HINT_MS) {
            s_range_hint = 0.0f;
        }
    }

    /* 3) Everything that qualifies becomes a reported target. */
    s_out_n = 0U;
    for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
        Cand_t *c = &s_cands[i];
        float out_bearing;
        float out_vert;
        bool range_fresh;
        bool radar_now;
        bool stable_now;

        if (!cand_confirmed(c, now_ms)) {
            continue;
        }

        /* Predict the state to this 10 ms tick, then add a short look-ahead.
         * K230 updates at ~10 Hz; without this the actuator chases a target
         * that is already 100 ms old. */
        kf_predict(&c->kf_bearing, now_ms, PERC_KF_Q_POS, PERC_KF_Q_VEL);
        kf_predict(&c->kf_vert, now_ms, PERC_KF_Q_VERT, PERC_KF_Q_VRATE);
        out_bearing = c->kf_bearing.valid
                          ? kf_output(&c->kf_bearing,
                                      ROBOT_PERC_KF_LEAD_MS / 1000.0f)
                          : c->bearing_deg;
        out_vert = c->kf_vert.valid
                       ? kf_output(&c->kf_vert,
                                   ROBOT_PERC_KF_LEAD_MS / 1000.0f)
                       : c->vert;
        if (out_vert < 0.0f) {
            out_vert = 0.0f;
        } else if (out_vert > 1.0f) {
            out_vert = 1.0f;
        }

        /* 瞄准/跟随不依赖雷达，但**发球资格**依赖它：距离必须新鲜，
         * 且雷达锁存仍成立。否则 bins 报 0 —— Safety_CanFire 必然拒绝。
         * 不能直接把 c->bins 报出去：命中后它从不清零，雷达丢锁时
         * 旧值会让一个已经看不见的人仍然"可发射"。 */
        range_fresh = (c->range_ms != 0U) && c->range_m > 0.5f &&
                      (uint32_t)(now_ms - c->range_ms) <=
                          ROBOT_PERC_RANGE_HINT_MS;
        radar_now = range_fresh && c->radar_locked;
        stable_now = radar_now &&
                     c->range_stable_n >= ROBOT_PERC_RANGE_STABLE_FRAMES;

        s_out[s_out_n].valid = true;
        s_out[s_out_n].id = c->id;
        s_out[s_out_n].bearing_deg = out_bearing;
        s_out[s_out_n].range_m = range_fresh ? c->range_m : 0.0f;
        s_out[s_out_n].vert = out_vert;
        s_out[s_out_n].bins = radar_now ? c->bins : 0U;
        s_out[s_out_n].range_stable = stable_now;
        s_out[s_out_n].area = c->area;
        s_out[s_out_n].ambiguous = false;
        s_out_n++;
    }

    /* 4) Two targets the sensors cannot tell apart are both ambiguous: the
     *    ballistics would be aiming at "somewhere between them".
     *
     *    Dual mode deliberately skips this. The operator asked to keep shooting
     *    the person in front while the two overlap, so the lock resolves to the
     *    nearer target instead of refusing. Single mode keeps the interlock: an
     *    overlap there means somebody walked into the shot. */
    if (s_out_n == 2U && !s_dual_mode) {
        float db = fabsf(s_out[0].bearing_deg - s_out[1].bearing_deg);
        float dr = fabsf(s_out[0].range_m - s_out[1].range_m);

        if (db < ROBOT_TARGET_MIN_SEP_DEG && dr < ROBOT_PERC_AMBIG_RANGE_M) {
            s_out[0].ambiguous = true;
            s_out[1].ambiguous = true;
        }
    }

    /* 对调计时只统计"两个目标连续同时上报"的时间：只剩一个或没有目标
     * 时把窗口重置，两人恢复齐全后必须重新攒满 ROBOT_PERC_DUAL_ROTATE_MS
     * 才允许换人。否则两人一遮挡再回来，计时早已过期，恢复的第一帧就
     * 立刻对调一次，云台刚追回原目标又甩走。 */
    if (s_out_n != 2U) {
        s_dual_rot_ms = now_ms;
    }

    /* 瞄准对象的候选槽已被回收（不是滑行，是轨迹真的被丢弃/ID 被复用）：
     * aim 失去意义，清掉，回到正常选择。只是暂时不在 s_out 里不算。 */
    if (s_dual_mode && s_dual_aim_valid && cand_find(s_dual_aim_id) == NULL) {
        s_dual_aim_valid = false;
        if (s_override_id == s_dual_aim_id) {
            s_override_id = 0U;
            s_override_seen_ms = 0U;
        }
    }

    /* 5) Lock: operator override first, otherwise the first target to qualify.
     *    Dual mode with no override prefers the nearer of the two. */
    s_primary = 0xFFU;
    if (s_out_n > 0U) {
        uint8_t best = 0xFFU;
        uint32_t best_first = 0U;
        bool hold_aim = false;

        if (s_override_id != 0U) {
            for (i = 0U; i < s_out_n; ++i) {
                if (s_out[i].id == s_override_id) {
                    best = i;
                    s_override_seen_ms = now_ms;
                    break;
                }
            }

            /* A K230 id is reused after a cooldown, so a stale override would
             * silently adopt whoever inherits that number next. Drop it once the
             * target has been missing for the hold window.
             * ★ 覆盖设置时 seen=0（表示"还没见到过"）。这里必须先起钟，
             *   否则一个从未出现过的 id 会让 seen 永远停在 0，覆盖永不失效。 */
            if (best == 0xFFU) {
                if (s_override_seen_ms == 0U) {
                    s_override_seen_ms = now_ms;
                } else if ((uint32_t)(now_ms - s_override_seen_ms) >
                           ROBOT_PERC_HOLD_MS) {
                    s_override_id = 0U;
                    s_override_seen_ms = 0U;
                }
            }
        }

        if (best == 0xFFU) {
            /* 双人：瞄准的那一位这一帧没进上报（K230 滑行、短遮挡），但
             * 候选还在、只是刚掉帧——保持不指向任何人（s_primary 留在
             * 0xFF），云台停在原方向。否则会回退到画面里剩下的那个人，
             * 两人一短暂互相遮挡云台就甩过去。超过保持窗才认输。 */
            if (s_dual_mode && s_dual_aim_valid && s_out_n == 1U) {
                Cand_t *ac = cand_find(s_dual_aim_id);

                if (ac != NULL &&
                    (uint32_t)(now_ms - ac->last_ms) <=
                        ROBOT_PERC_DUAL_HOLD_MS) {
                    hold_aim = true;
                }
            }

            if (!hold_aim) {
                if (s_dual_mode && s_out_n == 2U) {
                    best = (s_out[0].area >= s_out[1].area) ? 0U : 1U;
                } else {
                    for (i = 0U; i < s_out_n; ++i) {
                        Cand_t *c = cand_find(s_out[i].id);
                        uint32_t first = (c != NULL) ? c->first_ms : now_ms;

                        if (best == 0xFFU || first < best_first) {
                            best = i;
                            best_first = first;
                        }
                    }
                }
            }
        }

        if (!hold_aim) {
            s_primary = best;

            /* 6) 双人模式：每 ROBOT_PERC_DUAL_ROTATE_MS 在两个已确认目标之间
             *    对调一次瞄准。只移动指针，不通知 K230 —— 每发一球发一次
             *    ICAN,SW 会让 K230 丢掉全部轨迹重新捕获，第二人的身份因此
             *    反复重建。 */
            if (s_dual_mode && s_out_n == 2U) {
                bool aim_known = false;

                if (s_dual_aim_valid) {
                    for (i = 0U; i < s_out_n; ++i) {
                        if (s_out[i].id == s_dual_aim_id) {
                            aim_known = true;
                            break;
                        }
                    }
                }

                if (aim_known && s_override_id != 0U &&
                    s_override_id != s_dual_aim_id) {
                    /* 人工指定了另一个人：立刻跟随，并重新起算对调周期。 */
                    s_dual_aim_id = s_override_id;
                    s_dual_rot_ms = now_ms;
                } else if (!aim_known) {
                    s_dual_aim_id = s_out[s_primary].id;
                    s_dual_aim_valid = true;
                    s_dual_rot_ms = now_ms;
                } else if ((uint32_t)(now_ms - s_dual_rot_ms) >=
                           ROBOT_PERC_DUAL_ROTATE_MS) {
                    for (i = 0U; i < s_out_n; ++i) {
                        if (s_out[i].id != s_dual_aim_id) {
                            s_dual_aim_id = s_out[i].id;
                            s_dual_rot_ms = now_ms;
                            break;
                        }
                    }
                }

                for (i = 0U; i < s_out_n; ++i) {
                    if (s_out[i].id == s_dual_aim_id) {
                        s_primary = i;
                        break;
                    }
                }
                s_override_id = s_dual_aim_id;
                s_override_seen_ms = now_ms;
            } else if (s_dual_mode && s_out_n == 1U && s_dual_aim_valid) {
                /* 保持窗已经跳过这里（hold_aim 为真），能走到这说明瞄准
                 * 对象掉出上报超过 ROBOT_PERC_DUAL_HOLD_MS：认输，改瞄仅剩
                 * 的目标，并重新起算对调周期。 */
                if (s_out[0].id != s_dual_aim_id) {
                    s_dual_aim_id = s_out[0].id;
                    s_dual_rot_ms = now_ms;
                    s_override_id = s_dual_aim_id;
                    s_override_seen_ms = now_ms;
                }
                s_primary = 0U;
            } else if (!s_dual_mode) {
                /* 双人模式下偶尔只剩一个目标（K230 滑行的那一帧）不能清 aim，
                 * 否则对调周期每秒被重置一次，永远轮不到第二个人。 */
                s_dual_aim_valid = false;
            }
        }
    }
}

void Perception_SetDualMode(bool dual)
{
    if (dual != s_dual_mode) {
        /* 换模式后重新决定瞄准谁：单人模式留下的 override 在双人模式里
         * 会压过对调，双人模式的 aim 在回到单人模式后也没有意义。 */
        s_dual_aim_valid = false;
        s_override_id = 0U;
        s_override_seen_ms = 0U;
    }
    s_dual_mode = dual;
}

bool Perception_GetDualMode(void)
{
    return s_dual_mode;
}

void Perception_ClearTargets(void)
{
    uint8_t i;

    for (i = 0U; i < PERCEPTION_TARGET_MAX; ++i) {
        s_cands[i].used = false;
    }
    s_out_n = 0U;
    s_primary = 0xFFU;
    s_override_id = 0U;
    s_range_hint = 0.0f;
    s_dual_aim_valid = false;
}

void Perception_SetLidarTiltDeg(float deg)
{
    if (deg > 60.0f) {
        deg = 60.0f;
    } else if (deg < -60.0f) {
        deg = -60.0f;
    }
    s_lidar_tilt_deg = deg;
}

float Perception_GetRangeHint(void)
{
    return s_range_hint;
}

void Perception_Override(uint8_t id)
{
    s_override_id = id;
    s_override_seen_ms = 0U;   /* the next Task that sees it starts the clock */
}

uint8_t Perception_Count(void)
{
    return s_out_n;
}

bool Perception_HasTarget(uint8_t id)
{
    uint8_t i;

    if (id == 0U) {
        return false;
    }
    for (i = 0U; i < s_out_n; ++i) {
        if (s_out[i].id == id) {
            return true;
        }
    }
    return false;
}

bool Perception_GetTarget(uint8_t index, PerceptionTarget_t *out)
{
    if (index >= s_out_n) {
        return false;
    }
    if (out != NULL) {
        *out = s_out[index];
    }
    return true;
}

bool Perception_GetPrimary(PerceptionTarget_t *out)
{
    if (s_primary == 0xFFU) {
        return false;
    }
    if (out != NULL) {
        *out = s_out[s_primary];
    }
    return true;
}

bool Perception_GetCandidateDbg(uint8_t slot, PerceptionCandidateDbg_t *out)
{
    const Cand_t *c;

    if (slot >= PERCEPTION_TARGET_MAX) {
        return false;
    }
    c = &s_cands[slot];
    if (out != NULL) {
        out->used        = c->used;
        out->id          = c->id;
        out->bearing_deg = c->bearing_deg;
        out->stable      = c->stable;
        out->radar_ok    = c->radar_ok;
        out->range_m     = c->range_m;
        out->probe_deg   = c->probe_deg;
        out->probe_bins  = c->probe_bins;
        out->probe_hit   = c->probe_hit;
        out->hits        = c->last_hits;
        out->last_ms     = c->last_ms;
    }
    return true;
}
