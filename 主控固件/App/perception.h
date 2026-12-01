/**
 * @file    perception.h
 * @brief   感知融合层：把 K230 的视觉轨迹和雷达距离合成"可发射的目标"。
 *
 * ============================================================================
 * 一、这个层决定"谁是主角"
 * ============================================================================
 * K230 已经不按"最大框"选目标了，但那只解决了一半问题——
 * 走过去的路人**照样会产生检测**。所以还要加两道关：
 *
 *   ① 驻留：至少存在 ROBOT_PERC_DWELL_MS（350 ms）
 *   ② 链路新鲜：K230 链路超时窗口内仍在上报
 *
 * 两关全过就有资格成为主角；主角给**最早满足条件**的那个
 * （first stable wins），除非操作员用 0x14 TARGET_SELECT 强制指定。
 *
 * ★ 雷达不是瞄准门控：它只决定上报的 `range_m` / `bins` 是否有效。
 *   雷达没锁住时目标照常跟随，但 `bins=0`，发射联锁会拒绝发球。
 *
 * 两个目标相距太近（< ROBOT_TARGET_MIN_SEP_DEG，且距离差
 * < ROBOT_PERC_AMBIG_RANGE_M）时，两个都标 ambiguous，
 * 调用方应当**拒绝发射**——分不清打谁的时候就不打。
 *
 * ★ 本模块不碰硬件：雷达查询是通过函数指针注入的，
 *   所以整套逻辑能在 PC 上跑主机测试（tests/test_perception.c）。
 */

#ifndef PERCEPTION_H
#define PERCEPTION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 最多同时跟踪几个目标（单人模式内部也跟 2 个，但只上报 1 个）。 */
#define PERCEPTION_TARGET_MAX 2U

/** 一个已确认的目标。 */
typedef struct {
    bool     valid;        /* 这个槽位是否有效 */
    uint8_t  id;           /* K230 的轨迹 ID，单调递增、不复用 */
    float    bearing_deg;  /* 方位角（机器人坐标系，正前 = 0，右为正） */
    float    range_m;      /* 该方位的水平距离；雷达不新鲜时为 0 */
    /* K230 归一化纵向中心，0 = 画面顶，1 = 画面底，0.5 = 光轴正中。
     * 俯仰是开环的（舵机没有位置回读），所以 aim_control 拿它做视觉闭环：
     * 人低于光轴就往下压、高于光轴就往上抬。相机装在云台上时这个闭环
     * 才成立——装在车体上则画面对准人不等于炮口对准人。 */
    float    vert;         /* 目标纵向中心（已平滑） */
    uint16_t bins;         /* 雷达回波数；雷达未锁定或距离不新鲜时为 0（= 禁止发球） */
    bool     range_stable; /* 连续 N 次被接受的测距一致且雷达当前锁定 */
    uint16_t area;         /* K230 框面积（千分比），越大 = 越近 */
    bool     ambiguous;    /* 和另一个目标太近，分不清：禁止自动发射 */
} PerceptionTarget_t;

/**
 * 雷达测距回调（由调用方注入，通常就是 LidarApp_GetWindow）。
 * @return true = 窗口内测到了有效回波
 */
typedef bool (*PerceptionRangeFn)(float center_deg, float half_deg,
                                 float *range_m, uint16_t *bins, void *user);

/** @brief 初始化，并注入雷达测距回调。 */
void Perception_Init(PerceptionRangeFn range_fn, void *user, uint32_t now_ms);

/** @brief 每收到一条 K230 新行就调一次（K230_Poll 返回 true 时）。 */
void Perception_OnK230(uint32_t now_ms);

/** @brief 每 10 ms 调一次：过期清理、雷达确认、主角选择。 */
void Perception_Task(uint32_t now_ms);

/**
 * @brief  省赛旧协议直连模式（无雷达、无融合，见 robot_config.h）。
 *
 * 打开后 Perception_Task 不再看 K230 的行协议与雷达，而是直接用
 * k230_app 收到的最后一个横向/纵向分区字符合成一个目标：
 *   方位角 = (分区中点 − 0.49) × ROBOT_CAM_HFOV_DEG
 *   vert   = 该分区中点（给 aim_control 的俯仰闭环用）
 *   距离   = ROBOT_VISION_DEFAULT_RANGE_M（占位，仅供前置校验）
 *
 * ★ 旧协议没有心跳，目标存在性只由 '7' 决定——静止目标不会超时。
 *   这是对省赛行为的**逐字兼容**，不是"目标永不过期"的安全设计。
 */
void Perception_SetVisionOnly(bool on);
bool Perception_IsVisionOnly(void);

/**
 * @brief  计算"从雷达看过去"的方位角（视差修正）。
 *
 * 雷达装在偏航轴的偏移位置上，所以同一个目标：
 *   从偏航轴看是 bearing_deg，从雷达看是另一个角度。
 * 这个函数把两者换算过来，用来决定雷达窗口该开在哪。
 *
 * @param bearing_deg 目标相对偏航轴的方位
 * @param range_m     目标相对偏航轴的距离
 * @return 应当交给雷达窗口查询的方位角
 *
 * ★ 当前实现按"雷达与偏航轴同位"处理（ROBOT_LIDAR_FORWARD_M/LATERAL_M
 *   还是占位值）。横向偏差一旦超过 10 cm，3 m 处就是 1.9°，
 *   已经超过 1.5° 的瞄准容差——那时必须补上真实视差。
 *
 * ★ 本函数只算几何。本机雷达的角度轴与偏航轴方位镜像
 *   （ROBOT_LIDAR_ANGLE_INVERT=1），窗口查询前要整体取反；
 *   Perception_Task 的调用点已经处理，外部不要再重复取反。
 */
float Perception_LidarAngleDeg(float bearing_deg, float range_m);

/** @brief 把雷达测到的距离换算回"相对偏航轴"的距离。 */
float Perception_RangeFromYawAxis(float lidar_range_m, float bearing_deg);

/**
 * @brief  告诉融合层雷达塔抬了多少度。
 *
 * 射线抬高之后测到的是**斜距**，水平距离要乘 cos(tilt)。
 *
 * ★ 必须传**舵机实测角度**，不是命令角度——两者差着斜坡与死区。
 *   没有舵机时传 0（水平扫描），这也是 app_main 当前的默认行为。
 */
void Perception_SetLidarTiltDeg(float deg);

/**
 * @brief  最近一次有效测距（m），没有则返回 0。
 *
 * 取所有候选中**最近 ROBOT_PERC_RANGE_HINT_MS 内真实命中过**的最小
 * `range_m`，与是否已确认（P1）无关；超过该窗口没有新命中就归零。
 * 用于在目标未确认时给雷达仰角一个比固定驻留角更靠谱的依据。
 *
 * ★ 必须按"命中时刻"过期，不能拿候选里留着的旧 `range_m` 一直用：
 *   人换了距离以后，仰角若锁在旧距离上，雷达就再也看不到人。
 */
float Perception_GetRangeHint(void);

/** @brief 操作员强制指定主角。传 0 取消覆盖，恢复自动选择。 */
void Perception_Override(uint8_t id);

/**
 * @brief  单人 / 双人模式。
 *
 * 单人（上电默认）：内部仍然跟 2 条轨迹，但只上报 1 个目标；
 *                  一旦重叠，只可能是路人挡在前面 → 标歧义拒绝发射。
 *
 * 双人：全画、最多上报 2 个。**重叠时不再标歧义**，
 *      而是选更近的那一个继续打——因为操作员明确要求"继续打前面那个"。
 *      这是对单人互锁的**刻意例外**。
 *
 * ★ 双人瞄准每 ROBOT_PERC_DUAL_ROTATE_MS 在两个目标之间自动对调，
 *   只挪 `s_primary`/override，**不向 K230 发 ICAN,SW**。
 *
 * ★ 单目相机分不清完全重叠的两个人。双人模式下靠**脚踝在画面里的高度**
 *   判前后：固定机位、两人都站地面时这个序是稳的，
 *   而框的位置和大小在重叠时都不可信。
 */
void Perception_SetDualMode(bool dual);
bool Perception_GetDualMode(void);

/**
 * @brief  丢弃全部候选和主角，重新开始。
 *
 * 单人模式下的「换人」用它：意思是"从头来过"——
 * K230 会收到同样的指令，重新捕获画面里面积最大的人，
 * 新主角从零开始攒驻留。
 *
 * ★ 注意「换人」和「对调」是两件事：
 *   对调（双人模式每 1 s）只挪指针，两个人的驻留**保留**；
 *   换人才向 K230 发 ICAN,SW 把两边候选全丢掉，新人必须重新攒满三关。
 */
void Perception_ClearTargets(void);

/** @brief 当前有几个有效目标。 */
uint8_t Perception_Count(void);

/** @brief 当前列表里是否有这个 ID 的已确认目标。 */
bool Perception_HasTarget(uint8_t id);

/** @brief 按下标取一个目标（0 ~ Count-1）。 */
bool Perception_GetTarget(uint8_t index, PerceptionTarget_t *out);

/**
 * @brief  取锁定主角。
 * @return false = 当前没有合格目标
 * @note   返回 true 时 out 里的 bearing_deg / range_m / bins 可以直接拿去瞄准。
 */
bool Perception_GetPrimary(PerceptionTarget_t *out);

/** 候选目标内部状态（调试用，不参与任何判定）。 */
typedef struct {
    bool     used;
    uint8_t  id;
    float    bearing_deg;   /* K230 平滑方位 */
    uint16_t stable;        /* 连续稳定帧数 */
    uint8_t  radar_ok;      /* 雷达连续确认次数 */
    float    range_m;
    float    probe_deg;     /* 最近一次雷达窗口中心角 */
    uint16_t probe_bins;    /* 该窗口返回的有效回波数 */
    bool     probe_hit;     /* 该次是否通过 ROBOT_PERC_MIN_BINS */
    uint8_t  hits;          /* K230 本帧上报的 hits（ID 复用判据用） */
    uint32_t last_ms;       /* 该候选最后一次被看到的时刻（算 age 用） */
} PerceptionCandidateDbg_t;

/**
 * @brief  读第 slot 个候选的内部状态（0 ~ PERCEPTION_TARGET_MAX-1）。
 *
 * 只做拷贝，不改状态。目标确认不了时用它分开看：
 * stable 不够 / radar_ok 不够 / 探针角度与雷达目标角差太远。
 * 注意 stable 已不参与瞄准判定，只用于诊断。
 */
bool Perception_GetCandidateDbg(uint8_t slot, PerceptionCandidateDbg_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PERCEPTION_H */
