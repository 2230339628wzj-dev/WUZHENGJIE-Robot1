/**
 * Host test for the perception fusion layer.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_perception.c ../App/perception.c \
 *       ../App/k230_app.c ../App/comm_protocol.c stub_bsp.c \
 *       -I../App -I../BSP -lm -o test_perception
 */

#include "comm_protocol.h"
#include "k230_app.h"
#include "perception.h"
#include "robot_config.h"
#include "stub_bsp.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

/* ---------------- 假的雷达 --------------- */

typedef struct {
    float    center;
    float    half;
    float    range;
    uint16_t bins;
} Zone;

static Zone g_zones[4];
static uint8_t g_zone_n;

static bool fake_range(float center, float half, float *range_m,
                       uint16_t *bins, void *user)
{
    uint8_t i;

    (void)half;
    (void)user;

    for (i = 0U; i < g_zone_n; ++i) {
        if (fabsf(center - g_zones[i].center) <= g_zones[i].half) {
            *range_m = g_zones[i].range;
            *bins = g_zones[i].bins;
            return true;
        }
    }
    return false;
}

static void scene_reset(void)
{
    g_zone_n = 0U;
}

static void scene_add(float center, float half, float range_m, uint16_t bins)
{
    /* The fake K230 input is specified in raw image coordinates. When the
     * camera is mirrored, the fusion layer reports the opposite bearing, so
     * the fake lidar zone must follow the same coordinate system.
     * The lidar angle axis is mirrored again (ROBOT_LIDAR_ANGLE_INVERT),
     * so a lidar-native zone lands back on the raw image side. */
#if ROBOT_CAM_BEARING_INVERT
    center = -center;
#endif
#if ROBOT_LIDAR_ANGLE_INVERT
    center = -center;
#endif
    if (g_zone_n < 4U) {
        g_zones[g_zone_n].center = center;
        g_zones[g_zone_n].half = half;
        g_zones[g_zone_n].range = range_m;
        g_zones[g_zone_n].bins = bins;
        g_zone_n++;
    }
}

/* ---------------- K230 行注入 --------------- */

static uint8_t xor_sum(const char *s)
{
    uint8_t c = 0U;

    while (*s != '\0') {
        c ^= (uint8_t)*s++;
    }
    return c;
}

static void feed_line(const char *body, uint32_t now_ms)
{
    char line[128];
    uint16_t n;

    (void)snprintf(line, sizeof(line), "%s*%02X\n", body, xor_sum(body));
    n = (uint16_t)strlen(line);
    K230_FeedBytes((const uint8_t *)line, n, now_ms);
    Perception_OnK230(now_ms);
    Perception_Task(now_ms);
}

static void push_tracks(uint32_t now_ms, int count, const uint8_t *ids,
                        const uint16_t *us)
{
    char body[110];
    int len;
    int i;

    len = snprintf(body, sizeof(body), "ICAN,TK,%d", count);
    for (i = 0; i < count; ++i) {
        len += snprintf(body + len, sizeof(body) - (size_t)len,
                        ",%u,5,%u,500,100,0", (unsigned)ids[i], (unsigned)us[i]);
    }
    feed_line(body, now_ms);
}

/* Same, but with a per-track box area (per-mille). Bigger area = nearer. */
static void push_tracks_area(uint32_t now_ms, int count, const uint8_t *ids,
                             const uint16_t *us, const uint16_t *areas)
{
    char body[110];
    int len;
    int i;

    len = snprintf(body, sizeof(body), "ICAN,TK,%d", count);
    for (i = 0; i < count; ++i) {
        len += snprintf(body + len, sizeof(body) - (size_t)len,
                        ",%u,5,%u,500,%u,0",
                        (unsigned)ids[i], (unsigned)us[i], (unsigned)areas[i]);
    }
    feed_line(body, now_ms);
}

/* Same, but with an explicit per-track hits counter (ID-reuse detection). */
static void push_tracks_hits(uint32_t now_ms, int count, const uint8_t *ids,
                             const uint16_t *us, const uint8_t *hits)
{
    char body[110];
    int len;
    int i;

    len = snprintf(body, sizeof(body), "ICAN,TK,%d", count);
    for (i = 0; i < count; ++i) {
        len += snprintf(body + len, sizeof(body) - (size_t)len,
                        ",%u,%u,%u,500,100,0", (unsigned)ids[i],
                        (unsigned)hits[i], (unsigned)us[i]);
    }
    feed_line(body, now_ms);
}

#define FRAME_MS 50U

static void frames_1(uint32_t *t, uint8_t id, uint16_t u, int repeat)
{
    int i;

    for (i = 0; i < repeat; ++i) {
        push_tracks(*t, 1, &id, &u);
        *t += FRAME_MS;
    }
}

static void frames_2(uint32_t *t, uint8_t id0, uint16_t u0,
                     uint8_t id1, uint16_t u1, int repeat)
{
    uint8_t ids[2];
    uint16_t us[2];
    int i;

    ids[0] = id0;
    ids[1] = id1;
    us[0] = u0;
    us[1] = u1;

    for (i = 0; i < repeat; ++i) {
        push_tracks(*t, 2, ids, us);
        *t += FRAME_MS;
    }
}

static void frames_idle(uint32_t *t, int repeat)
{
    int i;

    for (i = 0; i < repeat; ++i) {
        feed_line("ICAN,HB", *t);
        *t += FRAME_MS;
    }
}

/* ---------------- 用例 --------------- */

static void setup(void)
{
    stub_bsp_reset();
    scene_reset();
    K230_Init();
    Perception_Init(fake_range, NULL, 0U);
    /* 融合链测试一律关掉省赛直连模式；它有自己的用例。 */
    Perception_SetVisionOnly(false);
}

/* u = 500 在 HFOV=60° 时对应正前方 0° */
static void test_single_target(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);

    frames_1(&t, 1U, 500U, 4);          /* 200 ms：还不够驻留时间 */
    CHECK(Perception_Count() == 0U);
    CHECK(!Perception_GetPrimary(&p));

    frames_1(&t, 1U, 500U, 8);          /* 到 550 ms：应已确认 */
    CHECK(Perception_Count() == 1U);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 1U);
    CHECK(fabsf(p.bearing_deg) < 0.5f);
    /* fake_range returns what the LIDAR would measure; perception converts that
     * back to range from the yaw axis, so the forward mount offset comes back. */
    CHECK(fabsf(p.range_m - (2.5f + ROBOT_LIDAR_FORWARD_M)) < 0.01f);
    CHECK(p.bins == 8U);
    CHECK(!p.ambiguous);
    /* The default track line reports v = 0.5 (centred), so the exported vertical
     * centroid must be centred too -- aim_control integrally relies on it. */
    CHECK(fabsf(p.vert - 0.5f) < 0.01f);
}

/* The continuous ICAN,TK path must honour the same camera mirror correction as
 * the legacy 7-zone path. Otherwise a person on the left becomes a positive
 * bearing and the yaw stepper drives the wrong way. */
static void test_track_bearing_mirror(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);
    frames_1(&t, 1U, 700U, 12);

    CHECK(Perception_GetPrimary(&p));
#if ROBOT_CAM_BEARING_INVERT
    CHECK(p.bearing_deg < -10.0f);
#else
    CHECK(p.bearing_deg > 10.0f);
#endif
}

/* The vertical centroid must survive the fusion path so the pitch loop can act
 * on it: a target sitting low in the frame (v > 0.5) has to come out low. */
static void push_track_v(uint32_t now_ms, uint8_t id, uint16_t u, uint16_t v)
{
    char body[110];
    int len;

    len = snprintf(body, sizeof(body), "ICAN,TK,1");
    (void)snprintf(body + len, sizeof(body) - (size_t)len,
                   ",%u,5,%u,%u,100,0", (unsigned)id, (unsigned)u, (unsigned)v);
    feed_line(body, now_ms);
}

static void test_vertical_centroid(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    int i;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);

    for (i = 0; i < 12; ++i) {
        push_track_v(t, 1U, 500U, 250U);   /* person high in frame */
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p));
    CHECK(fabsf(p.vert - 0.25f) < 0.02f);
}

/* 路人只出现 150 ms：驻留不够，抢不走锁 */
static void test_passerby_rejected(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);      /* 主角在正前方 */
    scene_add(9.0f, ROBOT_ASSOC_GATE_DEG, 1.8f, 6U);      /* 路人在 9° */

    frames_1(&t, 1U, 500U, 12);                            /* 锁定 id=1 */
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 路人闯进来，只待 150 ms */
    frames_2(&t, 1U, 500U, 2U, 650U, 3);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
    CHECK(Perception_Count() == 1U);

    /* 路人走了，主角仍在 */
    frames_1(&t, 1U, 500U, 5);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
}

static void test_two_targets(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);     /* u=700 → 12° */

    frames_2(&t, 1U, 500U, 2U, 700U, 12);

    CHECK(Perception_Count() == 2U);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 1U);                     /* 先锁定的那个 */

    CHECK(Perception_GetTarget(0U, &p));
    CHECK(Perception_GetTarget(1U, &p));
    /* 12° 间隔大于 8°，不该判歧义 */
    CHECK(!p.ambiguous);
}

static void test_ambiguous_pair(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t a;
    PerceptionTarget_t b;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(5.0f, ROBOT_ASSOC_GATE_DEG, 2.6f, 8U);      /* u=583 → 5° */

    frames_2(&t, 1U, 500U, 2U, 583U, 12);

    CHECK(Perception_Count() == 2U);
    /* 相距 5° < 8° 且距离差 0.1 < 0.5 → 两个都标歧义 */
    CHECK(Perception_GetTarget(0U, &a));
    CHECK(Perception_GetTarget(1U, &b));
    CHECK(a.ambiguous);
    CHECK(b.ambiguous);
}

/* 身份保持：短暂断流回来还是同一个人，不会变成"新来的" */
static void test_identity_holds(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 被挡住 1 秒：不新鲜，暂时不上报 */
    frames_idle(&t, 20);
    CHECK(Perception_Count() == 0U);

    /* 回来了：同一条候选继续用（first_ms 没变） */
    frames_2(&t, 1U, 500U, 2U, 700U, 12);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 1U);                     /* 仍然先锁定者优先 */
    CHECK(Perception_Count() == 2U);

    /* 消失超过 HOLD：候选释放，后来者拿到锁 */
    frames_idle(&t, (int)(ROBOT_PERC_HOLD_MS / FRAME_MS) + 4);
    CHECK(Perception_Count() == 0U);
    frames_1(&t, 3U, 700U, 12);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 3U);
}

static void test_operator_override(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    frames_2(&t, 1U, 500U, 2U, 700U, 12);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    Perception_Override(2U);
    Perception_Task(t);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 2U);                     /* 操作员指定生效 */

    Perception_Override(0U);
    Perception_Task(t);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 指定一个不存在的 id：退回"先锁定者优先" */
    Perception_Override(99U);
    Perception_Task(t);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
}

/* The lidar sits off the yaw axis: querying it at the camera's bearing would
 * look at the wrong place. These two functions are that correction. */
static void test_parallax_math(void)
{
    float rho;
    float back;

    /* Dead ahead at 2.5 m. 台架配置按"雷达轴与偏航轴重合"处理（偏移 0），
     * 所以修正必须是恒等；量出真实横向偏移后，从雷达看正前方会偏到
     * 它自己的零点左侧。两种配置共用这一条判据。 */
    CHECK(fabsf(Perception_LidarAngleDeg(0.0f, 2.5f) -
                (-ROBOT_LIDAR_LATERAL_M / 2.5f * 57.29577951f)) < 0.01f);

    /* The range the lidar sees is short by the forward offset... */
    rho = 2.5f - ROBOT_LIDAR_FORWARD_M;
    /* ...and the inverse puts it back. */
    CHECK(fabsf(Perception_RangeFromYawAxis(rho, 0.0f) - 2.5f) < 0.01f);

    /* Off-axis round trip against the exact geometry. */
    {
        const float th = 20.0f * 0.01745329252f;
        const float r = 3.0f;
        float ax = r * cosf(th);
        float ay = r * sinf(th);
        float ang;
        float rng;

        ang = atan2f(ay - ROBOT_LIDAR_LATERAL_M, ax - ROBOT_LIDAR_FORWARD_M) *
              57.29577951f;
        rng = sqrtf((ax - ROBOT_LIDAR_FORWARD_M) * (ax - ROBOT_LIDAR_FORWARD_M) +
                    (ay - ROBOT_LIDAR_LATERAL_M) * (ay - ROBOT_LIDAR_LATERAL_M));

        /* First-order angle: within a degree is enough at decimetre offsets. */
        CHECK(fabsf(Perception_LidarAngleDeg(20.0f, r) - ang) < 0.6f);

        back = Perception_RangeFromYawAxis(rng, 20.0f);
        CHECK(fabsf(back - r) < 0.05f);
    }
}

/* A tilted lidar measures slant range; the reported range must be the
 * horizontal projection, or every distance handed to the ballistics is long. */
static void test_tilt_correction(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    float flat;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);

    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p));
    flat = p.range_m;

    Perception_SetLidarTiltDeg(20.0f);
    frames_1(&t, 1U, 500U, 6);
    CHECK(Perception_GetPrimary(&p));
    CHECK(fabsf(p.range_m - flat * cosf(20.0f * 0.01745329252f)) < 0.02f);

    /* Back to level: the full range returns. */
    Perception_SetLidarTiltDeg(0.0f);
    frames_1(&t, 1U, 500U, 6);
    CHECK(Perception_GetPrimary(&p));
    CHECK(fabsf(p.range_m - flat) < 0.01f);
}

/* Target selection needs to know whether an id is live right now. */
static void test_has_target(void)
{
    uint32_t t = 0U;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    frames_2(&t, 1U, 500U, 2U, 700U, 12);

    CHECK(Perception_HasTarget(1U));
    CHECK(Perception_HasTarget(2U));
    CHECK(!Perception_HasTarget(3U));   /* never seen */
    CHECK(!Perception_HasTarget(0U));   /* 0 means "no override", not a target */
}

/* 雷达看不到 → 仍然跟随（K230 看见了就该跟），但 bins 必须为 0，
 * 发射联锁据此拒绝发球。这是"瞄准"和"发球资格"分离的核心判据。 */
static void test_no_radar_aims_not_fires(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    /* 场景为空：fake_range 一律返回 false */

    frames_1(&t, 1U, 500U, 20);
    CHECK(Perception_Count() == 1U);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.bins == 0U);
    CHECK(p.range_m == 0.0f);

    /* 回波数不够也不行（小腿只有 3-4 bin，阈值是 4，3 个不通过）：
     * 可瞄准，但同样不可发球。 */
    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 3U);
    frames_1(&t, 7U, 500U, 20);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.bins == 0U);
    CHECK(p.range_m == 0.0f);
}

/* 站住的路人（> 驻留时间）能被瞄准，但如果只有 3 个回波就永远不可发射，
 * 而且抢不走先锁定者的主角位。 */
static void test_passerby_stays_unfireable(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    uint8_t i;

    setup();
    /* 两个窄扇区不重叠，否则 fake_range 会先命中主角那一团。 */
    scene_add(0.0f, 4.0f, 2.5f, 8U);                      /* 主角：8 bin */
    scene_add(9.0f, 4.0f, 1.8f, 3U);                      /* 路人：3 bin，低于 MIN_BINS */

    frames_2(&t, 1U, 500U, 2U, 650U, 12);                  /* 600 ms，两人都过驻留 */

    CHECK(Perception_Count() == 2U);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    for (i = 0U; i < Perception_Count(); ++i) {
        PerceptionTarget_t q;

        CHECK(Perception_GetTarget(i, &q));
        if (q.id == 2U) {
            CHECK(q.bins == 0U);
            CHECK(q.range_m == 0.0f);
        }
    }
}

/* 人快速横移（每帧 5°，EMA 后仍远超 ±3° 容差）：
 * 旧逻辑每帧把 stable 清零，P1 永远起不来；现在只看驻留，必须跟住。 */
static void test_fast_sweep_keeps_primary(void)
{
    uint32_t t = 0U;
    uint8_t id = 1U;
    uint16_t u = 300U;
    PerceptionTarget_t p;
    int i;

    setup();
    /* 雷达用宽扇区覆盖整段横移。 */
    scene_add(0.0f, 30.0f, 2.5f, 8U);

    for (i = 0; i < 10; ++i) {
        push_tracks(t, 1, &id, &u);     /* 驻留：300→750 ms */
        t += FRAME_MS;
        u = (uint16_t)(u + 50U);        /* HFOV 60° 下每帧 +5° */
    }

    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 1U);
    CHECK(p.bins == 8U);
}

/* 雷达单次漏检不得让主目标消失：确认要锁存到 radar_ok 掉到 0 才解锁。
 * 台架上的表现是 P1 一帧有一帧没有，FIRE 的条件永远凑不齐。 */
static void test_radar_single_miss_holds(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 雷达这一圈什么都没看到，但人还在画面里。*/
    scene_reset();
    frames_1(&t, 1U, 500U, 3);          /* 约 150 ms：只够触发一次探针 */
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 下一圈又看到了：立刻回到满格确认。 */
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 6);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
}

/* 连续两圈都漏检 → 雷达解锁。此时 K230 仍在报同一个人：
 * 目标必须继续跟随（P1 不掉），但 bins/range 归零，发球被拒。 */
static void test_radar_double_miss_keeps_aim(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.bins == 8U);

    scene_reset();
    frames_1(&t, 1U, 500U, 8);          /* 约 400 ms：至少两次探针 */
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 1U);
    CHECK(p.bins == 0U);                /* 不可发球 */

    /* 距离在新鲜窗口（800 ms）内仍保留给仰角用，过期后必须归零，
     * 不能拿一个看不见的人身上的旧距离继续瞄准/调速。 */
    frames_1(&t, 1U, 500U, 18);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.range_m == 0.0f);

    /* 人没走，雷达恢复后不必重新攒驻留：候选身份还在。 */
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 8);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
    CHECK(p.bins == 8U);
}

/* 测距提示：目标还没确认时也要给瞄准侧一个距离依据，否则雷达仰角
 * 只能钉在固定角，近处打腿、远处越顶，确认永远起不来（死锁）。
 * ★ 提示必须按"最近一次真实命中"过期，不能拿候选里留着的旧距离一直用。 */
static void test_range_hint(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    PerceptionCandidateDbg_t dbg;
    float hint;

    setup();
    CHECK(Perception_GetRangeHint() == 0.0f);

    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p));
    hint = Perception_GetRangeHint();
    CHECK(fabsf(hint - (2.5f + ROBOT_LIDAR_FORWARD_M)) < 0.05f);

    /* 雷达暂时看不到（仰角打在腿上），但人还在画面里：
     * 新鲜窗口内提示必须保持。 */
    scene_reset();
    frames_1(&t, 1U, 500U, 10);         /* +500 ms，仍在窗口内 */
    CHECK(Perception_GetRangeHint() > 0.5f);

    /* 继续没有新命中：旧距离必须作废，否则仰角会锁在旧距离上，
     * 人换了位置后雷达永远看不到人。候选本身还活着（K230 仍在报）。 */
    frames_1(&t, 1U, 500U, 20);         /* 累计 > 800 ms */
    CHECK(Perception_GetCandidateDbg(0U, &dbg));
    CHECK(dbg.used);
    CHECK(Perception_GetRangeHint() == 0.0f);

    /* 雷达重新命中：提示立刻回来（不需要重新确认）。 */
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 6);
    CHECK(Perception_GetRangeHint() > 0.5f);
}

/* Dual mode deliberately drops the overlap interlock: the operator asked to
 * keep shooting the person in front, so the nearer target wins instead of both
 * being refused. */
static void test_dual_mode_keeps_both(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t a;
    PerceptionTarget_t b;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(5.0f, ROBOT_ASSOC_GATE_DEG, 2.6f, 8U);

    Perception_SetDualMode(true);
    CHECK(Perception_GetDualMode());

    frames_2(&t, 1U, 500U, 2U, 583U, 12);

    CHECK(Perception_Count() == 2U);
    CHECK(Perception_GetTarget(0U, &a));
    CHECK(Perception_GetTarget(1U, &b));
    CHECK(!a.ambiguous);      /* single mode would flag both here */
    CHECK(!b.ambiguous);
}

/* With no override, dual mode locks the nearer of the two (bigger box). */
static void test_dual_mode_prefers_nearer(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    uint8_t ids[2];
    uint16_t us[2];
    uint16_t areas[2];
    int i;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    ids[0] = 1U;  us[0] = 500U;  areas[0] = 100U;   /* id 1 远 */
    ids[1] = 2U;  us[1] = 700U;  areas[1] = 300U;   /* id 2 近 */

    Perception_SetDualMode(true);
    for (i = 0; i < 12; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        Perception_OnK230(t);
        Perception_Task(t);
        t += FRAME_MS;
    }

    CHECK(Perception_Count() == 2U);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.id == 2U);        /* 面积大 = 更近 */
}

/* Dual-mode aim alternates between the two confirmed targets every
 * ROBOT_PERC_DUAL_ROTATE_MS. The rotation clock only counts continuous
 * two-target time: a long single-target gap must not leave the clock expired,
 * otherwise both returning would trigger an immediate swap (gimbal whips back
 * and forth). */
static void test_dual_mode_cycle(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    uint8_t ids[2];
    uint16_t us[2];
    uint16_t areas[2];
    int i;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    ids[0] = 1U;  us[0] = 500U;  areas[0] = 300U;
    ids[1] = 2U;  us[1] = 700U;  areas[1] = 100U;

    Perception_SetDualMode(true);
    for (i = 0; i < 12; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 600 ms：瞄准已初始化（约 350 ms 驻留后），但还没到对调周期。 */
    for (i = 0; i < 12; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 越过 1 s：对调到另一个人。 */
    for (i = 0; i < 6; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 2U);

    /* 中间有一段只剩一个人（超过 300 ms 失联阈值，s_out_n 掉到 1）并持续
     * 1.5 s。对调计时只统计"两人连续同时上报"的时间，这一段不能算数。 */
    for (i = 0; i < 30; ++i) {
        push_tracks(t, 1, &ids[1], &us[1]);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 2U);

    /* 两人恢复后的前 500 ms 不能立刻对调——现场"遮挡一下再回来就甩头"
     * 就来自这里；必须先重新攒满 1 s 才换人。 */
    for (i = 0; i < 10; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 2U);

    /* 再走 0.7 s（恢复后累计 1.2 s）：换回 id 1，从恢复时刻起算。 */
    for (i = 0; i < 14; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
}

/* 双人模式：瞄准的那一位短暂掉出上报（K230 滑行/互相遮挡）时保持原方向，
 * 不许回退到画面里剩下的另一个人；超过 ROBOT_PERC_DUAL_HOLD_MS 才认输。 */
static void test_dual_mode_holds_aim_on_brief_loss(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    uint8_t ids[2];
    uint16_t us[2];
    uint16_t areas[2];
    int i;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    ids[0] = 1U;  us[0] = 500U;  areas[0] = 300U;   /* 近，先瞄他 */
    ids[1] = 2U;  us[1] = 700U;  areas[1] = 100U;

    Perception_SetDualMode(true);
    for (i = 0; i < 12; ++i) {                       /* 驻留后瞄准定为 id 1 */
        push_tracks_area(t, 2, ids, us, areas);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    /* 只报另一个人 400 ms：保持不指向任何人，云台停在原方向。 */
    for (i = 0; i < 8; ++i) {
        push_tracks(t, 1, &ids[1], &us[1]);
        t += FRAME_MS;
    }
    CHECK(Perception_Count() == 1U);
    CHECK(!Perception_GetPrimary(&p));

    /* 超过 500 ms：认输，改瞄仅剩的 id 2。 */
    for (i = 0; i < 4; ++i) {
        push_tracks(t, 1, &ids[1], &us[1]);
        t += FRAME_MS;
    }
    CHECK(Perception_GetPrimary(&p) && p.id == 2U);
}

/* K230 回收轨迹 ID（脚本重启）时，新人 hits 从 1 重新计数。不能按 id 把
 * 它并进旧候选，否则旧槽被僵尸占住、真正的第二人分不到槽。 */
static void test_id_reuse_rebuilds_candidate(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;
    uint8_t id[1] = {1U};
    uint16_t u[1] = {500U};
    uint8_t hits[1];
    int i;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);

    for (i = 0; i < 8; ++i) {                        /* hits 25..32，攒够驻留 */
        hits[0] = (uint8_t)(25 + i);
        push_tracks_hits(t, 1, id, u, hits);
        t += FRAME_MS;
    }
    CHECK(Perception_Count() == 1U);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);

    hits[0] = 1U;                                    /* 同一 id，hits 掉头 */
    push_tracks_hits(t, 1, id, u, hits);
    t += FRAME_MS;
    CHECK(Perception_Count() == 0U);                 /* 旧槽释放，新候选重新驻留 */
    CHECK(!Perception_GetPrimary(&p));

    for (i = 0; i < 8; ++i) {
        hits[0] = (uint8_t)(2 + i);
        push_tracks_hits(t, 1, id, u, hits);
        t += FRAME_MS;
    }
    CHECK(Perception_Count() == 1U);
    CHECK(Perception_GetPrimary(&p) && p.id == 1U);
}

/* Single-mode "换人": everything is dropped so the new subject has to earn the
 * lock from scratch instead of inheriting the old one's dwell. */
static void test_clear_targets(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p));

    Perception_ClearTargets();
    CHECK(Perception_Count() == 0U);
    CHECK(!Perception_GetPrimary(&p));
    CHECK(!Perception_HasTarget(1U));

    /* The same track id comes back but must start over. */
    frames_1(&t, 1U, 500U, 4);          /* 200 ms: shorter than the dwell */
    CHECK(Perception_Count() == 0U);
}

/* Dual-mode "换人" is also a re-acquire: both candidates are dropped and the
 * two biggest people have to earn their dwell from scratch. This is the
 * difference from per-shot rotation, which keeps the already-earned dwell. */
static void test_clear_targets_dual_reacquires(void)
{
    uint32_t t = 0U;
    uint8_t ids[2];
    uint16_t us[2];
    uint16_t areas[2];
    int i;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 2.5f, 8U);
    scene_add(12.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 7U);

    ids[0] = 1U;  us[0] = 500U;  areas[0] = 300U;
    ids[1] = 2U;  us[1] = 700U;  areas[1] = 100U;

    Perception_SetDualMode(true);
    for (i = 0; i < 12; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        Perception_OnK230(t);
        Perception_Task(t);
        t += FRAME_MS;
    }
    CHECK(Perception_Count() == 2U);

    Perception_ClearTargets();
    CHECK(Perception_Count() == 0U);

    /* Same two people come back, but they start over: 200 ms is not enough. */
    for (i = 0; i < 4; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        Perception_OnK230(t);
        Perception_Task(t);
        t += FRAME_MS;
    }
    CHECK(Perception_Count() == 0U);

    for (i = 0; i < 10; ++i) {
        push_tracks_area(t, 2, ids, us, areas);
        Perception_OnK230(t);
        Perception_Task(t);
        t += FRAME_MS;
    }
    CHECK(Perception_Count() == 2U);
}

/* 省赛旧协议直连：分区字符直接变成目标，不经过雷达、也不看行协议。
 * 这条路径就是 k230.py（v2.1）在 F407 上的实际输入。 */
static void test_vision_only(void)
{
    PerceptionTarget_t p;

    setup();
    Perception_SetVisionOnly(true);

    /* 中区；纵向还没收到过 → vert 取正中 */
    K230_FeedBytes((const uint8_t *)"3", 1U, 10U);
    Perception_Task(10U);
    CHECK(Perception_Count() == 1U);
    CHECK(Perception_GetPrimary(&p));
    CHECK(fabsf(p.bearing_deg) < 0.1f);
    CHECK(fabsf(p.vert - 0.5f) < 0.01f);
    CHECK(fabsf(p.range_m - ROBOT_VISION_DEFAULT_RANGE_M) < 0.01f);
    CHECK(p.bins == ROBOT_FIRE_MIN_BINS);
    CHECK(p.id == 1U);

    /* 分区 0，最高。镜像配置下这个索引在物理画面右侧。 */
    K230_FeedBytes((const uint8_t *)"0a", 2U, 20U);
    Perception_Task(20U);
    CHECK(Perception_GetPrimary(&p));
#if ROBOT_CAM_BEARING_INVERT
    CHECK(p.bearing_deg > 20.0f);
#else
    CHECK(p.bearing_deg < -20.0f);
#endif
    CHECK(p.vert < 0.15f);

    /* 分区 6，镜像配置下这个索引在物理画面左侧。 */
    K230_FeedBytes((const uint8_t *)"6", 1U, 30U);
    Perception_Task(30U);
    CHECK(Perception_GetPrimary(&p));
#if ROBOT_CAM_BEARING_INVERT
    CHECK(p.bearing_deg < -20.0f);
#else
    CHECK(p.bearing_deg > 20.0f);
#endif

    /* '7' = 目标丢失（旧协议的"无目标"事件） */
    K230_FeedBytes((const uint8_t *)"7", 1U, 40U);
    Perception_Task(40U);
    CHECK(Perception_Count() == 0U);
    CHECK(!Perception_GetPrimary(&p));

    Perception_SetVisionOnly(false);
}

/* 远距俯仰锁存只认"连续确认"的测距：第一次被接受的测距还不算稳定，
 * 下一次探针给出同一距离后才算。160 ms 探针节拍下要跨过下一次探针
 * （测试里的探针实际落在 200/400/600... ms）。 */
static void test_range_stable_needs_two_probes(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    /* 先在无雷达回波下完成驻留，保持 P1；探针 200/400 全部漏检 */
    frames_1(&t, 1U, 500U, 10);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.range_m == 0.0f);
    CHECK(!p.range_stable);

    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 1.5f, 8U);
    frames_1(&t, 1U, 500U, 3);          /* 走到 600 ms：第一次接受 */
    CHECK(Perception_GetPrimary(&p));
    CHECK(fabsf(p.range_m - (1.5f + ROBOT_LIDAR_FORWARD_M)) < 0.02f);
    CHECK(!p.range_stable);

    frames_1(&t, 1U, 500U, 4);          /* 走到 800 ms：第二次一致 */
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.range_stable);
}

/* 中间漏掉一次探针就打断连续性：两帧之间夹一次漏检，
 * 单个远距读数不能直接当成"已确认远距"。 */
static void test_range_stable_resets_on_miss(void)
{
    uint32_t t = 0U;
    PerceptionTarget_t p;

    setup();
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 1.5f, 8U);
    frames_1(&t, 1U, 500U, 12);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.range_stable);

    /* 一个探针漏检：连续性清零，距离在新鲜窗口内仍留给瞄准 */
    scene_reset();
    frames_1(&t, 1U, 500U, 2);
    CHECK(Perception_GetPrimary(&p));
    CHECK(fabsf(p.range_m - (1.5f + ROBOT_LIDAR_FORWARD_M)) < 0.02f);
    CHECK(!p.range_stable);

    /* 换成远处的墙：第一个远距探针不得算稳定 */
    scene_add(0.0f, ROBOT_ASSOC_GATE_DEG, 3.5f, 8U);
    frames_1(&t, 1U, 500U, 4);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.range_m > 3.0f);
    CHECK(!p.range_stable);

    /* 再来一次一致的远距才算确认 */
    frames_1(&t, 1U, 500U, 4);
    CHECK(Perception_GetPrimary(&p));
    CHECK(p.range_m > 3.0f);
    CHECK(p.range_stable);
}

int main(void)
{
    test_single_target();
    test_track_bearing_mirror();
    test_vertical_centroid();
    test_passerby_rejected();
    test_passerby_stays_unfireable();
    test_fast_sweep_keeps_primary();
    test_two_targets();
    test_ambiguous_pair();
    test_dual_mode_keeps_both();
    test_dual_mode_prefers_nearer();
    test_dual_mode_cycle();
    test_dual_mode_holds_aim_on_brief_loss();
    test_id_reuse_rebuilds_candidate();
    test_clear_targets();
    test_clear_targets_dual_reacquires();
    test_identity_holds();
    test_operator_override();
    test_has_target();
    test_parallax_math();
    test_tilt_correction();
    test_no_radar_aims_not_fires();
    test_radar_single_miss_holds();
    test_radar_double_miss_keeps_aim();
    test_range_hint();
    test_range_stable_needs_two_probes();
    test_range_stable_resets_on_miss();
    test_vision_only();

    if (g_fail == 0) {
        printf("PERCEPTION TESTS PASSED\n");
        return 0;
    }
    printf("%d PERCEPTION TEST(S) FAILED\n", g_fail);
    return 1;
}
