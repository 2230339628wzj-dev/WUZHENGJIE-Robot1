/**
 * @file    ydlidar_tmini.h
 * @brief   YDLIDAR T-mini Plus 协议解析 + 前向扇区目标提取。
 *
 * ============================================================================
 * 一、这个模块的定位
 * ============================================================================
 *   **可移植的纯 C99 驱动，不依赖 STM32 HAL。**
 *   上层注入一个"发字节"的回调，收到的字节用 ydlidar_feed() 喂进来。
 *   好处：整套解析和聚类算法可以在 PC 上跑单元测试（tests/test_lidar_host.c）。
 *
 *   STM32 侧的适配层在 App/lidar_app.c（管 UART4 DMA + 时钟）。
 *
 * ============================================================================
 * 二、★ 协议（T-mini Plus，230400 8N1）
 * ============================================================================
 *   系统命令：A5 60 = 开始扫描，A5 65 = 停止扫描
 *
 *   数据包格式：
 *     AA 55 | CT | LSN | FSA(2) | LSA(2) | CS(2) | S0(3) | ... | S(LSN-1)(3)
 *     ├── 帧头 ──┤ 类型  点数  起始角   结束角   校验和   然后每点 3 字节
 *
 *   每个采样点 3 字节（**这个顺序和直觉相反，容易搞错**）：
 *     [0] intensity        光强
 *     [1] 距离低字节 + flag
 *     [2] 距离高字节
 *
 *     距离(mm) = ((b2 << 8) | b1) >> 2
 *     ★ 低 2 位不是距离，是 flag：flag = b1 & 0x03
 *        flag = 2/3 表示环境光或镜面反射干扰，应当丢弃
 *
 *   角度：raw_angle 是 1/64 度为单位，且 **bit0 固定为 1**（校验位）
 *     angle_deg = (raw_angle >> 1) / 64.0
 *
 *   校验和：16 位 XOR，覆盖 0x55AA、CT/LSN、FSA、LSA 以及所有采样点
 *
 * ============================================================================
 * 三、★ 两级"最近簇"提取，别混淆
 * ============================================================================
 *   ① ydlidar_target()
 *      在**前向扇区**里找**最近**的那个簇。用于"前方有人吗、多远"。
 *      但它答不了"某个方位上的东西多远"。
 *
 *   ② ydlidar_window_range()
 *      在**指定方位窗口**里取**中位数**。
 *      配合相机给出的方位角，用来测"这个人"的距离。
 *      两人并排时这是唯一能分开的测法。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. **ydlidar_feed() 必须在主循环调用，不能在 UART 中断里调。**
 *    解析一包最多 775 字节，中断里做会拖垮别的中断。
 * 2. **雷达工作区里的 bins 在每圈结束时会被立刻清空**，
 *    所以外部要看整圈数据必须用 ydlidar_bins_last() 拿快照，
 *    而且只能在下一圈完成之前用。
 * 3. 该模块的坐标：0° = 雷达自身正前方，顺时针为正；
 *    forward_offset_deg 用来把"机械正前方"映射过来。
 * 4. 方向偏差、抖动这些是**标定问题**，不是调参能解决的：
 *    如果实测只有 `L0`（一个 bin 都没有），先查波束是不是打到了小腿或地面。
 */

#ifndef YDLIDAR_TMINI_H
#define YDLIDAR_TMINI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define YDLIDAR_RING_BINS          360U   /* 一圈 360 个 1° 栅格 */
#define YDLIDAR_PACKET_MAX_POINTS  255U   /* 单包最多 255 个点 */
#define YDLIDAR_PACKET_MAX_SIZE    (10U + 3U * YDLIDAR_PACKET_MAX_POINTS)

/** UART 发送回调：把 len 个字节发出去（阻塞或入队都行）。 */
typedef void (*ydlidar_write_fn)(const uint8_t *data, uint16_t len, void *user);

/** 一个 1° 栅格。dist_mm == 0 表示这个角度没有回波。 */
typedef struct {
    uint16_t dist_mm;   /* 该栅格内最近的有效距离（毫米） */
    uint8_t  intensity; /* 光强 */
    uint8_t  flag;      /* 0/1 正常，2/3 干扰（应当被过滤） */
    uint8_t  count;     /* 这个栅格里落进了几个原始点 */
} ydlidar_bin_t;

/**
 * 驱动全部状态。
 * 分成五组：调参 / 解析器 / 当前圈 / 上一圈快照 / 输出。
 */
typedef struct {
    /* ================= 调参（y dlidar_set_defaults 会重置这一组） ========= */
    float    forward_offset_deg;  /**< 机械正前方在雷达坐标系里的角度（见 README） */
    float    sector_half_deg;     /**< 前向扇区半角，0~180；比赛建议 30 */
    float    min_dist_m;          /**< 比这更近的忽略（自己的枪管/支架） */
    float    max_dist_m;          /**< 比这更远的忽略（黑衣服反射弱，别硬填 8 m） */
    float    cluster_gap_deg;     /**< 同一簇内允许的角度空洞 */
    float    cluster_gap_m;       /**< 同一簇内允许的距离跳变 */
    uint8_t  min_cluster_bins;    /**< 少于这么多栅格的簇丢弃；人形一般 10~20 */
    uint16_t max_cluster_bins;    /**< 多于这么多栅格的簇丢弃（墙/背景）；0 = 不限制 */
    uint8_t  debounce_frames;     /**< 连续几圈都是同一目标才算有效 */
    float    ema_alpha;           /**< 距离/角度平滑系数，0~1，越大越快也越抖 */
    uint32_t target_hold_ms;      /**< 丢目标后保持多久（毫秒），不要超过 500 */
    bool     filter_flags;        /**< 是否丢弃 flag 2/3 的干扰点 */
    bool     strict_angle_bit;    /**< 是否强制要求角度 bit0 == 1（协议校验位） */

    /* ================= 解析器状态（外部不要碰） ========================== */
    uint8_t  rx[YDLIDAR_PACKET_MAX_SIZE];  /* 拼包缓冲 */
    uint16_t rx_len;                       /* 已收字节数 */
    float    last_interval_cdeg;           /* 上一包的角度步长，1/64 度 */
    uint32_t packets_ok;                   /* 好包计数（调试用） */
    uint32_t packets_bad;                  /* 坏包计数：长期增长说明线路/电源有问题 */
    uint32_t bytes_in;                     /* 累计收到的字节数 */

    /* ================= 当前正在拼的这一圈 ================================ */
    ydlidar_bin_t bins[YDLIDAR_RING_BINS]; /* 360 个 1° 栅格 */
    uint32_t scan_id;                      /* 圈号 */
    uint32_t scan_start_ms;                /* 本圈开始时刻 */
    bool     scan_active;                  /* 本圈是否在进行中 */
    uint32_t last_packet_ms;               /* 上一包到达时刻（判超时） */

    /* ================= 上一圈的结果（时间滤波之前） ====================== */
    bool     raw_valid;                    /* 上一圈找到目标了 */
    float    raw_dist_m;                   /* 原始距离 */
    float    raw_angle_deg;                /* 原始方位 */
    uint16_t raw_bins;                     /* 簇内栅格数 */
    uint16_t raw_clusters;                 /* 上一圈一共找到几个簇 */

    /* ================= 上一圈的原始栅格统计（只看，不参与判定） ========== */
    /* 目标为 0 时，这几项能区分"一圈都没结算"（scans 不涨）、
     * "整圈没有回波"（nonzero=0）、"回波全被下限/flag 滤掉"（inrange=0）。 */
    uint16_t ring_nonzero;   /* dist_mm != 0 的栅格数 */
    uint16_t ring_inrange;   /* 通过 min/max 距离与 flag 过滤的栅格数 */
    uint16_t ring_flag23;    /* flag == 2/3 的栅格数 */
    uint16_t ring_min_mm;    /* 最近的非零回波（0 = 整圈都没有） */
    uint16_t ring_max_mm;    /* 最远的非零回波 */
    uint16_t ring_near;      /* 比 min_dist_m 更近的栅格数（近场遮挡） */
    uint16_t ring_far;       /* 比 max_dist_m 更远的栅格数 */
    uint16_t ring_sector_nz; /* 前向扇区里的非零栅格数 */
    uint16_t ring_sector_in; /* 前向扇区里通过过滤的栅格数 */
    uint16_t ring_sector_min_mm; /* 扇区内最近的合法回波 */

    /* ================= 上一圈的整圈快照 ================================== */
    /* process_packet() 在 finalize 之后会立刻清空工作区 bins，
     * 所以这里是应用层唯一能看到"整圈数据"的地方。 */
    bool     bins_last_valid;
    ydlidar_bin_t bins_last[YDLIDAR_RING_BINS];

    /* ================= 输出（经过去抖 / EMA / 保持） ===================== */
    bool     target_valid;       /**< ★ 这个为真才能拿去控制发射 */
    bool     filtered_valid;     /**< 滤波器还持有值（哪怕已经判为无效） */
    float    target_dist_m;      /**< 平滑后的距离 */
    float    target_angle_deg;   /**< 平滑后的方位 */
    uint16_t target_bins;        /**< 置信点数，控制层可据此降级 */
    uint8_t  good_frames;        /**< 已连续确认的圈数 */
    uint32_t last_target_ms;     /**< 上次有效目标的时刻（保持计时） */

    /* ================= 杂项 ============================================== */
    uint32_t now_ms;             /* 最近一次 tick 的时刻 */
    uint32_t scans;              /* 完成的圈数 */
    ydlidar_write_fn write;      /* 上层注入的发送函数 */
    void    *write_user;         /* 发送函数的用户指针 */
} ydlidar_t;

/** @brief 初始化：所有调参回默认值，解析和输出状态全部清零。 */
void ydlidar_init(ydlidar_t *lidar, ydlidar_write_fn write, void *user);

/** @brief 只重置调参，不动解析器和输出状态。 */
void ydlidar_set_defaults(ydlidar_t *lidar);

/**
 * @brief  发一条 2 字节系统命令。
 * @param  cmd 0x60 = 开始扫描，0x65 = 停止扫描
 */
void ydlidar_send(ydlidar_t *lidar, uint8_t cmd);

/** @brief 开始扫描（只发 A5 60）。 */
void ydlidar_start(ydlidar_t *lidar);

/**
 * @brief  停止扫描（只发 A5 65）。
 * @note   ★ 正确的启动顺序是"先 stop，等 ≥100 ms，再 start"，
 *         这样能保证从一整圈的开头开始收数据。见 lidar_app.c。
 */
void ydlidar_stop(ydlidar_t *lidar);

/**
 * @brief  喂入收到的 UART 字节。
 *
 * @param  data   数据首地址
 * @param  len    字节数（可以是一整块 DMA 数据，内部会拆包）
 * @param  now_ms 递增的毫秒时钟
 *
 * ★ 必须在**主循环**调用，不能在 UART 中断里调用。
 */
void ydlidar_feed(ydlidar_t *lidar, const uint8_t *data, uint16_t len,
                  uint32_t now_ms);

/**
 * @brief  每 10~20 ms 调用：处理包超时和目标保持到期。
 * @note   不调用的话，丢目标后 target_valid 不会自己变 false，
 *         上层会一直以为目标还在。
 */
void ydlidar_tick(ydlidar_t *lidar, uint32_t now_ms);

/**
 * @brief  读取经过去抖/平滑/保持的目标。
 *
 * @return true = target_valid，此时 dist_m / angle_deg / bins 有效
 * @return false = 没有可信目标，**上层不能拿旧值继续用**
 */
bool ydlidar_target(const ydlidar_t *lidar, float *dist_m, float *angle_deg,
                    uint16_t *bins);

/**
 * @brief  取上一整圈的 360 个栅格快照。
 * @return 指针；第一次扫描完成之前返回 NULL
 * @note   ★ 只在下一次 finalize 之前有效，之后会被覆盖。
 */
const ydlidar_bin_t *ydlidar_bins_last(const ydlidar_t *lidar);

/**
 * @brief  在指定方位窗口内取**最近一团**的距离（不退回全窗中位数）。
 *
 * 为什么需要它（而 target() 不够）：
 *   target() 报的是前向扇区里**最近**的簇，回答不了
 *   "相机看到的这个方位上，那个东西多远"。
 *   有了相机的方位角，"取一个窗口的最近一团"是给单个人测距的唯一办法。
 *
 * ★ 最近一团 = 以最近样本为锚、锚 + 600 mm 以内的样本。
 *   这团只有 1 个样本时也照实返回（bins=1、极差 0），由调用方按
 *   低置信丢弃；**不会**改报整窗中位数——否则人身后 3–4 m 的墙会
 *   被报成一个高 bin 数的"目标"。
 *
 * @param  center_deg 窗口中心方位（机器人坐标系，正前 = 0）
 * @param  half_deg   窗口半角，**内部会钳到 30°** 以限制样本量
 * @param  range_m    最近一团的中位数距离（返回 true 时有效）
 * @param  bins       最近一团的样本数（1 = 单点低置信）
 * @param  spread_mm  最近一团的极差（max−min），可为 NULL
 * @return false = 窗口内没有任何有效回波
 */
bool ydlidar_window_range(const ydlidar_t *lidar, float center_deg,
                          float half_deg, float *range_m, uint16_t *bins,
                          uint16_t *spread_mm);

/** @brief 扫描健康位的可读名字（日志用）。 */
const char *ydlidar_health_bit_name(uint8_t bit);

#ifdef __cplusplus
}
#endif

#endif /* YDLIDAR_TMINI_H */
