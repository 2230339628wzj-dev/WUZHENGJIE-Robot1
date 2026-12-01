/**
 * @file    ydlidar_tmini.c
 * @brief   ydlidar_tmini.h 的实现：协议解析、1° 栅格化、最近簇提取、窗口测距。
 *
 * ============================================================================
 * 一、数据是怎么一路变成"目标"的
 * ============================================================================
 *
 *   UART 字节流
 *     ↓ ydlidar_feed()      找帧头 AA 55、拼包、校验、丢坏包
 *   完整数据包
 *     ↓ process_packet()    每个采样点 → 落到 360 个 1° 栅格里（取最近）
 *   一圈 360 格的 bins[]
 *     ↓ finalize_scan()     圈结束时：立刻拷一份快照 bins_last[]
 *     ↓ extract_target()    在前向扇区里聚类，取最近的那个簇
 *     ↓ update_filter()     去抖（连续 N 圈）+ EMA 平滑 + 丢目标保持
 *   目标：距离 / 方位 / 置信点数
 *
 * ============================================================================
 * 二、★ 三个容易踩的坑
 * ============================================================================
 *   1. **每圈结束时 bins 会被立刻清空**（finalize 后 process_packet 会调
 *      clear_scan）。所以想看整圈数据只能用 bins_last 快照，
 *      而且只在下一圈完成之前有效。
 *
 *   2. **坏包不能整缓冲丢弃**。校验失败时只丢 1 个字节再重新找帧头，
 *      否则一个坏包会连带吃掉后面好几个好包。这就是那个 memmove(rx+1) 的用意。
 *
 *   3. **角度 bit0 是协议校验位，恒为 1**。所以算角度要 (raw >> 1)。
 *      忘了右移会让所有角度错一倍。
 *
 * ============================================================================
 * 三、本文件是纯 C99，不依赖 STM32 HAL
 * ============================================================================
 * 所以整套逻辑可以在 PC 上跑单元测试（tests/test_lidar_host.c），
 * 那个测试**一行都不用改**就是本模块的回归网。
 */

#include "ydlidar_tmini.h"

#include <math.h>
#include <string.h>

#define YDLIDAR_HEADER_SIZE       10U   /* AA 55 CT LSN FSA(2) LSA(2) CS(2) */
#define YDLIDAR_SAMPLE_SIZE        3U   /* 每点 3 字节 */
#define YDLIDAR_ANGLE_UNITS      64.0f  /* 原始角度单位 = 1/64 度 */
#define YDLIDAR_MAX_ANGLE        (360.0f * YDLIDAR_ANGLE_UNITS)   /* 23040 */
#define YDLIDAR_MAX_STEP_CDEG    (10.0f * YDLIDAR_ANGLE_UNITS)    /* 单包内角度步长上限 */
#define YDLIDAR_PACKET_TIMEOUT_MS 500U  /* 超过这么久没收到包就判"雷达没数据" */

/**
 * 聚类累加器。
 * 一边扫描前向扇区一边把连续的栅格攒成簇，
 * 遇到空洞/距离跳变就把 acc 交给 close_cluster() 结算。
 */
typedef struct {
    float    sum;      /* 距离累加，用来算簇的平均距离 */
    uint16_t count;    /* 簇里有多少个栅格 */
    int16_t  first_rel;/* 簇起始的相对角度（相对机械正前方） */
    int16_t  last_rel; /* 簇结束的相对角度 */
} cluster_acc_t;

/** @brief 清空当前圈的工作区（360 个栅格全清零）。 */
static void clear_scan(ydlidar_t *lidar)
{
    memset(lidar->bins, 0, sizeof(lidar->bins));
    lidar->scan_active = false;
}

/**
 * @brief  校验一包的 16 位 XOR 校验和。
 *
 * @param  p   帧首地址
 * @param  lsn 本包采样点数
 * @return true = 校验通过
 *
 * 校验范围：0x55AA 初值 XOR CT/LSN XOR FSA XOR LSA XOR 每个采样点的
 *           intensity 和 16 位 distance/flag。
 *
 * ★ 注意初值是 0x55AA 而不是 0——因为帧头 AA 55 本身也是校验的一部分，
 *   而按小端读进来正好是 0x55AA。
 */
static bool checksum_ok(const uint8_t *p, uint8_t lsn)
{
    uint16_t cs = 0x55AAU;
    uint16_t i;

    cs ^= (uint16_t)p[2] | ((uint16_t)p[3] << 8); /* CT, LSN */
    cs ^= (uint16_t)p[4] | ((uint16_t)p[5] << 8); /* FSA raw  */
    cs ^= (uint16_t)p[6] | ((uint16_t)p[7] << 8); /* LSA raw  */

    for (i = 0; i < lsn; ++i) {
        const uint8_t *s = &p[YDLIDAR_HEADER_SIZE + i * YDLIDAR_SAMPLE_SIZE];
        cs ^= (uint16_t)s[0];                              /* intensity */
        cs ^= (uint16_t)s[1] | ((uint16_t)s[2] << 8);      /* distance/flag */
    }

    return cs == ((uint16_t)p[8] | ((uint16_t)p[9] << 8));
}

/**
 * @brief  结算一个簇：够不够格、距离合不合理、是不是目前最近的。
 *
 * 三道过滤：
 *   1. 栅格数少于 min_cluster_bins  → 太细（细杆、噪声）
 *   2. 栅格数多于 max_cluster_bins  → 太大（墙、大背景）
 *   3. 平均距离不在 [min_dist, max_dist] → 太近（自己的支架）或太远
 *
 * 通过之后参与"最近簇"竞争：谁的平均距离更小，谁就是本圈的目标。
 *
 * ★ 为什么是"最近"而不是"最大"：人通常在前向扇区里最近的那一坨；
 *   背景墙更远。所以最近 = 最可能是人。
 */
static void close_cluster(const ydlidar_t *lidar, const cluster_acc_t *acc,
                          bool *found, float *best_mean, float *best_angle,
                          uint16_t *best_count, uint16_t *valid_clusters)
{
    float mean;

    if (acc->count < lidar->min_cluster_bins) {
        return;   /* 太细：人形一般 10~20 格，细杆会 <6 格 */
    }
    if (lidar->max_cluster_bins != 0U &&
        acc->count > lidar->max_cluster_bins) {
        return;   /* 太大：墙/背景会占满整个扇区 */
    }

    mean = acc->sum / (float)acc->count;
    if (mean < lidar->min_dist_m || mean > lidar->max_dist_m) {
        return;   /* 距离越界 */
    }

    (*valid_clusters)++;   /* 计入"本圈找到几个合法簇"（调试用） */

    if (!*found || mean < *best_mean) {
        *found       = true;
        *best_mean   = mean;
        /* 簇中心角度 = 起止角的平均值 */
        *best_angle  = ((float)acc->first_rel + (float)acc->last_rel) * 0.5f;
        *best_count  = acc->count;
    }
}

/**
 * @brief  把"机械正前方"换算成雷达坐标系里的栅格下标。
 *
 * 例：雷达 0° 朝右偏 30°，机械正前方在雷达的 330° → 返回 330。
 * 结果一定落在 0~359（负数会绕回来）。
 */
static int forward_offset_bins(const ydlidar_t *lidar)
{
    int off = (int)(lidar->forward_offset_deg >= 0.0f
                        ? lidar->forward_offset_deg + 0.5f
                        : lidar->forward_offset_deg - 0.5f);

    off %= 360;
    if (off < 0) {
        off += 360;
    }
    return off;
}

/**
 * Build clusters of adjacent 1-degree bins. A cluster is broken when there is
 * an angular gap, a large range jump, or an invalid/out-of-window bin.
 *
 * @brief  在前向扇区里聚类，找出最近的合法簇，写进 raw_* 字段。
 *
 * 聚类规则（三种情况会断开一个簇）：
 *   ① 遇到无效栅格（没回波 / 距离越界 / flag 2-3 干扰）
 *   ② 相邻有效栅格的角度间隔 > cluster_gap_deg
 *   ③ 新栅格的距离和当前簇平均值差 > cluster_gap_m
 *
 * ★ 第 ③ 条是关键：人和背后的墙在同一个角度范围里，但距离差很大。
 *   用"距离跳变"把它们切成两个簇，人才能被单独识别出来。
 */
static void extract_target(ydlidar_t *lidar)
{
    cluster_acc_t acc;
    bool     in_cluster = false;
    bool     found      = false;
    float    best_mean  = 0.0f;
    float    best_angle = 0.0f;
    uint16_t best_count = 0;
    uint16_t valid_clusters = 0;
    int      half;
    int      off;
    int      rel;

    /* 扇区半角：限幅到 0~180（180 = 整个平面前方） */
    half = (int)(lidar->sector_half_deg + 0.5f);
    if (half < 0) {
        half = 0;
    } else if (half > 180) {
        half = 180;
    }

    off = forward_offset_bins(lidar);

    memset(&acc, 0, sizeof(acc));

    /* rel 是"相对机械正前方的角度偏移"，从 -half 扫到 +half */
    for (rel = -half; rel <= half; ++rel) {
        int idx = off + rel;
        const ydlidar_bin_t *bin;
        float d;

        /* 下标绕回 0~359（扇区可能跨过 0°，所以必须有这一步） */
        while (idx < 0) {
            idx += 360;
        }
        while (idx >= 360) {
            idx -= 360;
        }

        bin = &lidar->bins[idx];
        d = (float)bin->dist_mm / 1000.0f;

        /* ---- 无效栅格：断开当前簇 ---- */
        if (bin->dist_mm == 0U || d < lidar->min_dist_m ||
            d > lidar->max_dist_m ||
            (lidar->filter_flags && (bin->flag == 2U || bin->flag == 3U))) {
            if (in_cluster) {
                close_cluster(lidar, &acc, &found, &best_mean, &best_angle,
                              &best_count, &valid_clusters);
                in_cluster = false;
            }
            continue;
        }

        if (!in_cluster) {
            /* ---- 开启一个新簇 ---- */
            memset(&acc, 0, sizeof(acc));
            acc.first_rel = (int16_t)rel;
            acc.last_rel  = (int16_t)rel;
            acc.sum       = d;
            acc.count     = 1U;
            in_cluster    = true;
        } else {
            /* ---- 已经在簇里：判断要不要断开 ---- */
            float mean = acc.sum / (float)acc.count;
            float gap_deg = (float)(rel - acc.last_rel);

            if (gap_deg > lidar->cluster_gap_deg ||
                fabsf(d - mean) > lidar->cluster_gap_m) {
                /* 角度空洞太大 或 距离跳变太大 → 结算旧簇，开新簇 */
                close_cluster(lidar, &acc, &found, &best_mean, &best_angle,
                              &best_count, &valid_clusters);
                memset(&acc, 0, sizeof(acc));
                acc.first_rel = (int16_t)rel;
                acc.last_rel  = (int16_t)rel;
                acc.sum       = d;
                acc.count     = 1U;
            } else {
                /* 同一个簇，继续累加 */
                acc.last_rel = (int16_t)rel;
                acc.sum += d;
                acc.count++;
            }
        }
    }

    /* 扫到扇区边界还没结算的簇，收尾 */
    if (in_cluster) {
        close_cluster(lidar, &acc, &found, &best_mean, &best_angle,
                      &best_count, &valid_clusters);
    }

    lidar->raw_clusters = valid_clusters;

    /* 写回"本圈原始结果"（时间滤波在 update_filter 里做） */
    if (found) {
        lidar->raw_valid     = true;
        lidar->raw_dist_m    = best_mean;
        lidar->raw_angle_deg = best_angle;
        lidar->raw_bins      = best_count;
    } else {
        lidar->raw_valid  = false;
        lidar->raw_dist_m = 0.0f;
        lidar->raw_angle_deg = 0.0f;
        lidar->raw_bins   = 0U;
    }
}

/**
 * @brief  一圈结束后的时间滤波：去抖 + EMA 平滑 + 丢目标保持。
 *
 * 三层处理，各管一件事：
 *
 *   ① 去抖（debounce_frames）
 *      连续 N 圈都看到目标才算数。防止单圈噪声误触发。
 *      一个圈是 100 ms，3 圈就是 300 ms —— 这也是系统反应延迟的主要来源。
 *
 *   ② EMA 平滑（ema_alpha）
 *      新值 α + 旧值 (1−α)。α 越大跟得越快但也越抖。
 *      0.35 表示"新值占 35%"，相当于时间常数约 2~3 圈。
 *
 *   ③ 丢目标保持（target_hold_ms）
 *      人短暂被遮挡时保持上次的值，不要立刻报"没目标"。
 *      但**不能太长**——丢目标后还在打是安全问题，建议不超过 500 ms。
 *
 * ★ good_frames 在没目标时会递减（不是清零），
 *   这样偶尔丢一圈不会立刻把 target_valid 打掉。
 */
static void update_filter(ydlidar_t *lidar)
{
    if (lidar->raw_valid) {
        if (!lidar->filtered_valid) {
            /* 第一次看到：直接采用原始值，不做平滑（没有历史可比） */
            lidar->target_dist_m    = lidar->raw_dist_m;
            lidar->target_angle_deg = lidar->raw_angle_deg;
            lidar->filtered_valid   = true;
            lidar->good_frames      = 1U;
        } else {
            /* 已经在跟踪：做 EMA 平滑 */
            float a = lidar->ema_alpha;
            /* α 限幅到 [0.05, 1.0]：太小永远跟不上，太大等于没滤波 */
            if (a < 0.05f) {
                a = 0.05f;
            } else if (a > 1.0f) {
                a = 1.0f;
            }
            lidar->target_dist_m =
                a * lidar->raw_dist_m + (1.0f - a) * lidar->target_dist_m;
            lidar->target_angle_deg =
                a * lidar->raw_angle_deg + (1.0f - a) * lidar->target_angle_deg;
            if (lidar->good_frames < 255U) {
                lidar->good_frames++;   /* 饱和在 255，防止溢出 */
            }
        }

        lidar->target_bins  = lidar->raw_bins;
        lidar->last_target_ms = lidar->now_ms;   /* 刷新保持计时 */
        /* ★ 只有连续确认够多圈，才对外宣告"目标有效" */
        lidar->target_valid =
            (lidar->good_frames >= lidar->debounce_frames);
    } else {
        /* 本圈没看到目标：确认计数递减（不是清零） */
        if (lidar->good_frames > 0U) {
            lidar->good_frames--;
        }

        /* 保持期内继续沿用上次的值；超时才真正宣告丢失 */
        if (!lidar->filtered_valid ||
            (uint32_t)(lidar->now_ms - lidar->last_target_ms) >
                lidar->target_hold_ms) {
            lidar->filtered_valid = false;
            lidar->target_valid   = false;
            lidar->target_bins    = 0U;
        }
    }
}

/**
 * @brief  一圈扫描结束时调用：提取目标 + 滤波 + 存整圈快照。
 *
 * ★ 快照必须在**清空之前**存。
 *   process_packet() 在 finalize_scan() 返回后会立刻 clear_scan()，
 *   不清就再也拿不到这一圈的数据了。
 */
static void finalize_scan(ydlidar_t *lidar)
{
    if (!lidar->scan_active) {
        return;
    }

    lidar->scan_active = false;
    lidar->scans++;   /* 累计圈数，可用来算转速 */

    extract_target(lidar);
    update_filter(lidar);

    /* 原始栅格统计：必须在 clear_scan 之前算，否则看到的是一张空表。
     * raw_clusters 为 0 时，靠这几项判断问题出在回波、距离窗口还是 flag。 */
    {
        uint16_t i;
        int half;
        int off;
        int rel;

        lidar->ring_nonzero = 0U;
        lidar->ring_inrange = 0U;
        lidar->ring_flag23  = 0U;
        lidar->ring_min_mm  = 0U;
        lidar->ring_max_mm  = 0U;
        lidar->ring_near    = 0U;
        lidar->ring_far     = 0U;
        lidar->ring_sector_nz = 0U;
        lidar->ring_sector_in = 0U;
        lidar->ring_sector_min_mm = 0U;

        for (i = 0U; i < (uint16_t)YDLIDAR_RING_BINS; ++i) {
            const ydlidar_bin_t *b = &lidar->bins[i];
            float d;
            bool usable;

            if (b->dist_mm == 0U) {
                continue;
            }
            lidar->ring_nonzero++;
            if (lidar->ring_min_mm == 0U || b->dist_mm < lidar->ring_min_mm) {
                lidar->ring_min_mm = b->dist_mm;
            }
            if (b->dist_mm > lidar->ring_max_mm) {
                lidar->ring_max_mm = b->dist_mm;
            }
            if (b->flag == 2U || b->flag == 3U) {
                lidar->ring_flag23++;
            }
            d = (float)b->dist_mm / 1000.0f;
            usable = !(lidar->filter_flags && (b->flag == 2U || b->flag == 3U));
            if (d < lidar->min_dist_m) {
                lidar->ring_near++;
            } else if (d > lidar->max_dist_m) {
                lidar->ring_far++;
            }
            if (usable && d >= lidar->min_dist_m && d <= lidar->max_dist_m) {
                lidar->ring_inrange++;
            }
        }

        /* 前向扇区单独统计：整圈有回波、但扇区里没有，说明扇区对不准，
         * 或者正前方被近场结构挡住。 */
        half = (int)(lidar->sector_half_deg + 0.5f);
        if (half < 0) {
            half = 0;
        } else if (half > 180) {
            half = 180;
        }
        off = forward_offset_bins(lidar);
        for (rel = -half; rel <= half; ++rel) {
            int idx = off + rel;
            const ydlidar_bin_t *b;
            float d;

            while (idx < 0) {
                idx += 360;
            }
            while (idx >= 360) {
                idx -= 360;
            }
            b = &lidar->bins[idx];
            if (b->dist_mm == 0U) {
                continue;
            }
            lidar->ring_sector_nz++;
            d = (float)b->dist_mm / 1000.0f;
            if (d >= lidar->min_dist_m && d <= lidar->max_dist_m &&
                !(lidar->filter_flags && (b->flag == 2U || b->flag == 3U))) {
                lidar->ring_sector_in++;
                if (lidar->ring_sector_min_mm == 0U ||
                    b->dist_mm < lidar->ring_sector_min_mm) {
                    lidar->ring_sector_min_mm = b->dist_mm;
                }
            }
        }
    }

    /* process_packet() calls clear_scan() right after this returns, so a
     * completed revolution only exists here. Keep a copy for the windowed
     * range query. */
    memcpy(lidar->bins_last, lidar->bins, sizeof(lidar->bins));
    lidar->bins_last_valid = true;
}

/**
 * @brief  处理一个校验通过的完整数据包。
 *
 * 三件事：
 *   1. 判断这一包是不是"一圈的开头"（CT bit0 = 1），是就结算上一圈
 *   2. 算本包内相邻采样点的角度步长
 *   3. 把每个采样点落到对应的 1° 栅格里（同一格取最近的）
 *
 * ★ 第 3 条的"取最近"很重要：一个 1° 格里可能落进 2~3 个原始点，
 *   我们只保留最近的那个。因为人的边缘会混进背景回波，
 *   取最近能保证"人"不被背后的墙稀释掉。
 */
static void process_packet(ydlidar_t *lidar, const uint8_t *p)
{
    uint8_t  ct      = p[2];
    uint8_t  lsn     = p[3];
    uint16_t fsa_raw = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
    uint16_t lsa_raw = (uint16_t)p[6] | ((uint16_t)p[7] << 8);
    /* ★ 右移 1 位：丢掉协议规定的"固定为 1"的校验位 */
    float    fsa     = (float)(fsa_raw >> 1);
    float    lsa     = (float)(lsa_raw >> 1);
    float    interval = 0.0f;
    uint8_t  i;

    /* ---- 判断是不是一圈的开头 ---- */
    if ((ct & 0x01U) != 0U) {
        /* CT bit0 = 1：这是新一圈的第一包，把上一圈结算掉 */
        if (lidar->scan_active) {
            finalize_scan(lidar);
        }
        clear_scan(lidar);
        lidar->scan_active  = true;
        lidar->scan_start_ms = lidar->now_ms;
        lidar->scan_id++;
    } else if (!lidar->scan_active) {
        /* First packet after startup/resync may not be a ring-start packet.
         * Accumulate it, then finalize when the real ring-start arrives. */
        /* 开机或重新同步后的第一包可能不是圈首包：
         * 先把它当成一圈的开始攒着，等真正的圈首包来了再结算。 */
        clear_scan(lidar);
        lidar->scan_active  = true;
        lidar->scan_start_ms = lidar->now_ms;
        lidar->scan_id++;
    }

    /* ---- 算本包内相邻采样点的角度步长 ---- */
    if (lsn > 1U) {
        float span = lsa - fsa;
        if (span < 0.0f) {
            span += YDLIDAR_MAX_ANGLE;   /* 跨越 0° 时补一圈 */
        }
        interval = span / (float)(lsn - 1U);
        /* 步长异常（负或过大）就用上一包的值兜底 */
        if (interval < 0.0f || interval > YDLIDAR_MAX_STEP_CDEG) {
            interval = lidar->last_interval_cdeg;
        } else {
            lidar->last_interval_cdeg = interval;
        }
    }

    /* ---- 逐个采样点落格 ---- */
    for (i = 0; i < lsn; ++i) {
        const uint8_t *s = &p[YDLIDAR_HEADER_SIZE + (uint16_t)i * YDLIDAR_SAMPLE_SIZE];
        /* ★ 距离字段是 14 位 + 低 2 位 flag，所以先右移 2 位再取距离 */
        uint16_t raw_dist = (uint16_t)s[1] | ((uint16_t)s[2] << 8);
        uint16_t dist_mm  = raw_dist >> 2;
        uint8_t  flag     = s[1] & 0x03U;
        float    angle;
        int      bin_idx;
        ydlidar_bin_t *bin;

        if (dist_mm == 0U) {
            continue;   /* 这个点没有回波 */
        }

        /* 本点的绝对角度（1/64 度单位） */
        angle = fsa + interval * (float)i;
        while (angle >= YDLIDAR_MAX_ANGLE) {
            angle -= YDLIDAR_MAX_ANGLE;
        }
        while (angle < 0.0f) {
            angle += YDLIDAR_MAX_ANGLE;
        }

        /* 换算成 1° 的栅格下标（+0.5 是四舍五入） */
        bin_idx = (int)((angle + 0.5f) / YDLIDAR_ANGLE_UNITS);
        bin_idx %= 360;
        if (bin_idx < 0) {
            bin_idx += 360;
        }

        /* ★ 同一格只保留**最近**的回波，见函数头说明 */
        bin = &lidar->bins[bin_idx];
        if (bin->dist_mm == 0U || dist_mm < bin->dist_mm) {
            bin->dist_mm   = dist_mm;
            bin->intensity = s[0];
            bin->flag      = flag;
        }
        if (bin->count < 255U) {
            bin->count++;   /* 这一格落进了几个原始点（饱和 255） */
        }
    }
}

/**
 * @brief  把调参字段恢复默认值（**不动解析器和输出状态**）。
 *
 * 默认值的取舍：
 *   sector 60°     前端 ±60°，比赛建议先设 30
 *   min 1.0 m      排除自己的枪管/支架
 *   max 8.0 m      黑衣服反射弱，12 m 版实际只有 4 m 左右
 *   bins 6~35      人形一般 10~20 格
 *   debounce 3 圈  约 300 ms
 *   hold 300 ms    短暂遮挡时保持，不要超过 500
 */
void ydlidar_set_defaults(ydlidar_t *lidar)
{
    lidar->forward_offset_deg = 0.0f;
    lidar->sector_half_deg    = 60.0f;
    lidar->min_dist_m         = 1.0f;
    lidar->max_dist_m         = 8.0f;
    lidar->cluster_gap_deg    = 3.0f;
    lidar->cluster_gap_m      = 0.8f;
    lidar->min_cluster_bins   = 6U;
    lidar->max_cluster_bins   = 35U;
    lidar->debounce_frames    = 3U;
    lidar->ema_alpha          = 0.35f;
    lidar->target_hold_ms     = 300U;
    lidar->filter_flags       = true;
    lidar->strict_angle_bit   = true;
}

/** @brief 完整初始化：清全部状态 + 设默认参数 + 记下发送函数。 */
void ydlidar_init(ydlidar_t *lidar, ydlidar_write_fn write, void *user)
{
    memset(lidar, 0, sizeof(*lidar));
    ydlidar_set_defaults(lidar);
    /* 兜底步长：万一第一包就算不出步长，按 1° 处理，比用 0 安全 */
    lidar->last_interval_cdeg = YDLIDAR_ANGLE_UNITS; /* fallback: 1 deg */
    lidar->write      = write;
    lidar->write_user = user;
}

/** @brief 发一条 2 字节系统命令：0xA5 + cmd。 */
void ydlidar_send(ydlidar_t *lidar, uint8_t cmd)
{
    uint8_t buf[2];
    buf[0] = 0xA5U;
    buf[1] = cmd;
    if (lidar->write != 0) {
        lidar->write(buf, 2U, lidar->write_user);
    }
}

/** @brief 开始扫描（A5 60）。 */
void ydlidar_start(ydlidar_t *lidar)
{
    ydlidar_send(lidar, 0x60U);
}

/** @brief 停止扫描（A5 65）。 */
void ydlidar_stop(ydlidar_t *lidar)
{
    ydlidar_send(lidar, 0x65U);
}

/**
 * @brief  喂入收到的 UART 字节：拼包、校验、派发。
 *
 * 两层结构：
 *   外层：如果一次给的字节数超过缓冲，就切块递归（DMA 一次可能给一大块）
 *   内层：一个 for(;;) 循环，不断"找帧头 → 判长度 → 校验 → 处理 → 挪缓冲"
 *
 * ★ 坏包的处理方式是"只丢 1 个字节然后重新找帧头"，不是整缓冲丢弃。
 *   否则一个坏包会把后面紧跟的好包一起吃掉。
 */
void ydlidar_feed(ydlidar_t *lidar, const uint8_t *data, uint16_t len,
                  uint32_t now_ms)
{
    if (data == 0 || len == 0U) {
        return;
    }

    /* The UART port may hand over a DMA block larger than one packet.
     * Split it so the internal packet buffer can never overflow. */
    if (len > (uint16_t)sizeof(lidar->rx)) {
        while (len > 0U) {
            uint16_t take = (len > (uint16_t)sizeof(lidar->rx))
                                ? (uint16_t)sizeof(lidar->rx)
                                : len;
            ydlidar_feed(lidar, data, take, now_ms);
            data += take;
            len = (uint16_t)(len - take);
        }
        return;
    }

    lidar->now_ms        = now_ms;
    lidar->bytes_in += len;

    /* 缓冲装不下了：说明之前的帧长度判断出过错，清空重来并计一个坏包 */
    if ((uint32_t)lidar->rx_len + len > sizeof(lidar->rx)) {
        lidar->packets_bad++;
        lidar->rx_len = 0U;
    }

    memcpy(&lidar->rx[lidar->rx_len], data, len);
    lidar->rx_len = (uint16_t)(lidar->rx_len + len);

    for (;;) {
        uint16_t header = 0xFFFFU;
        uint16_t i;
        uint8_t  lsn;
        uint16_t total;
        bool     ok;

        /* ---- 找帧头 AA 55 ---- */
        for (i = 0; i + 1U < lidar->rx_len; ++i) {
            if (lidar->rx[i] == 0xAAU && lidar->rx[i + 1U] == 0x55U) {
                header = i;
                break;
            }
        }

        if (header == 0xFFFFU) {
            /* Keep a trailing 0xAA: the 0x55 may arrive in the next chunk. */
            /* 没找到帧头。但如果最后一个字节是 0xAA，可能是 0x55 还在下一块里，
             * 要把它留下来，否则会永久错位。 */
            if (lidar->rx_len > 0U && lidar->rx[lidar->rx_len - 1U] == 0xAAU) {
                lidar->rx[0] = 0xAAU;
                lidar->rx_len = 1U;
            } else {
                lidar->rx_len = 0U;
            }
            break;
        }

        /* 帧头前面有垃圾字节：丢掉它们 */
        if (header > 0U) {
            memmove(lidar->rx, &lidar->rx[header],
                    (size_t)(lidar->rx_len - header));
            lidar->rx_len = (uint16_t)(lidar->rx_len - header);
        }

        /* 头部 10 字节还没收齐，等下一块 */
        if (lidar->rx_len < YDLIDAR_HEADER_SIZE) {
            break;
        }

        lsn = lidar->rx[3];
        if (lsn == 0U) {
            /* 点数为 0 是非法包：只丢 1 字节，重新找帧头 */
            lidar->packets_bad++;
            memmove(lidar->rx, &lidar->rx[1], (size_t)(lidar->rx_len - 1U));
            lidar->rx_len--;
            continue;
        }

        total = (uint16_t)(YDLIDAR_HEADER_SIZE + (uint16_t)lsn * YDLIDAR_SAMPLE_SIZE);
        if (lidar->rx_len < total) {
            break;   /* 包还没收齐 */
        }

        /* ---- 校验 ---- */
        ok = checksum_ok(lidar->rx, lsn);
        if (ok && lidar->strict_angle_bit) {
            /* FSA/LSA low bit is the angle check bit and is fixed to 1. */
            /* 角度的 bit0 是协议校验位，恒为 1。不是 1 说明这包不可信。 */
            if ((lidar->rx[4] & 0x01U) == 0U ||
                (lidar->rx[6] & 0x01U) == 0U) {
                ok = false;
            }
        }

        if (!ok) {
            lidar->packets_bad++;
            memmove(lidar->rx, &lidar->rx[1], (size_t)(lidar->rx_len - 1U));
            lidar->rx_len--;
            continue;
        }

        /* ---- 校验通过：处理并把它从缓冲里移走 ---- */
        lidar->packets_ok++;
        /* ★ 只在校验通过的包上刷新"雷达还活着"。线路噪声/半包不算数，
         *   否则一条被干扰的线会永远显得新鲜，圈超时和丢目标判定都被拖住。 */
        lidar->last_packet_ms = now_ms;
        process_packet(lidar, lidar->rx);

        memmove(lidar->rx, &lidar->rx[total],
                (size_t)(lidar->rx_len - total));
        lidar->rx_len = (uint16_t)(lidar->rx_len - total);
    }
}

/**
 * @brief  每 10~20 ms 调用：包超时检测 + 目标保持到期 + 圈超时。
 *
 * 三种超时：
 *   ① 超过 500 ms 没收到任何包 → 雷达没数据了，清掉进行中的圈
 *   ② 目标保持时间到 → 宣告目标丢失
 *   ③ 一圈超过 1000 ms 还没结束 → 异常（正常 6~12 Hz，一圈 83~167 ms）
 *
 * ★ 不调用本函数的后果：丢目标后 target_valid 永远不会变 false，
 *   上层会一直以为目标还在——这是很危险的。
 */
void ydlidar_tick(ydlidar_t *lidar, uint32_t now_ms)
{
    lidar->now_ms = now_ms;

    if (lidar->last_packet_ms != 0U &&
        (uint32_t)(now_ms - lidar->last_packet_ms) > YDLIDAR_PACKET_TIMEOUT_MS) {
        /* ① 雷达哑了：进行中的圈作废 */
        if (lidar->scan_active) {
            clear_scan(lidar);
        }
        /* ② 顺手也检查目标保持是否到期 */
        if (lidar->filtered_valid &&
            (uint32_t)(now_ms - lidar->last_target_ms) >
                lidar->target_hold_ms) {
            lidar->filtered_valid = false;
            lidar->target_valid   = false;
            lidar->target_bins    = 0U;
        }
    } else if (lidar->filtered_valid &&
               (uint32_t)(now_ms - lidar->last_target_ms) >
                   lidar->target_hold_ms) {
        /* ② 数据正常，只是目标保持到期了 */
        lidar->filtered_valid = false;
        lidar->target_valid   = false;
        lidar->target_bins    = 0U;
    }

    if (lidar->scan_active &&
        (uint32_t)(now_ms - lidar->scan_start_ms) > 1000U) {
        /* A revolution should never take this long (6-12 Hz). */
        /* ③ 一圈超过 1 秒：肯定丢了圈首包，清掉重新开始 */
        clear_scan(lidar);
    }
}

/**
 * @brief  读经过滤波的目标。
 *
 * @return false 时会把输出全部写成 0，所以调用方**不会**拿到上一次的旧值。
 *         这是刻意的：上层拿不到 true 就不该用任何距离/角度。
 */
bool ydlidar_target(const ydlidar_t *lidar, float *dist_m, float *angle_deg,
                    uint16_t *bins)
{
    if (!lidar->target_valid) {
        if (dist_m != 0) {
            *dist_m = 0.0f;
        }
        if (angle_deg != 0) {
            *angle_deg = 0.0f;
        }
        if (bins != 0) {
            *bins = 0U;
        }
        return false;
    }
    if (dist_m != 0) {
        *dist_m = lidar->target_dist_m;
    }
    if (angle_deg != 0) {
        *angle_deg = lidar->target_angle_deg;
    }
    if (bins != 0) {
        *bins = lidar->target_bins;
    }
    return true;
}

/** @brief 扫描健康位的可读名字（日志里用）。 */
const char *ydlidar_health_bit_name(uint8_t bit)
{
    switch (bit) {
    case 0: return "Sensor";
    case 1: return "Encoder";
    case 2: return "WiFiPower";
    case 3: return "LaserPD";
    case 4: return "LaserLD";
    case 5: return "Data";
    default: return "Reserved";
    }
}

/** @brief 取上一整圈的 360 格快照；还没扫完第一圈时返回 NULL。 */
const ydlidar_bin_t *ydlidar_bins_last(const ydlidar_t *lidar)
{
    if (lidar == NULL || !lidar->bins_last_valid) {
        return NULL;
    }
    return lidar->bins_last;
}

/* half_deg is clamped to 30, so a window holds at most 61 bins. */
#define YDLIDAR_WINDOW_MAX_BINS 61

/* "最近一团"的判定参数（见 ydlidar_window_range 的说明）。
 * 关联窗里同时会有人（1–2 m）和他身后的墙（3–4 m）。墙是连续平面，
 * 在 ±10° 里能贡献十几个回波；人只有腿上那几条。全窗口中位数会被墙
 * 拉走——2026-11-19 的 B12 就是这样信了 3.96 m 的墙（qb=11），确认后
 * 雷达塔按墙的距离压到 4°，人立刻丢了。
 * 规则：以最近样本为锚，同一团 = 锚 + 600 mm 以内；**只报这一团**。
 * 单个野值不再退回全窗中位数（那条路会把墙报成目标、bins 还是墙的点数），
 * 而是照实报 1 个点，由 ROBOT_PERC_MIN_BINS 当低置信丢弃。 */
#define YDLIDAR_WINDOW_NEAR_GROUP_MM   600

/**
 * @brief  在指定方位窗口内取**最近一团**的距离。
 *
 * 为什么要分组而不是直接取全窗口中位数：
 *   窗口里往往同时有近处的人和身后的墙。点少的一方会被点多的一方
 *   压过中位数，结果就是"一会儿测到人、一会儿测到墙"。先按距离排序，
 *   再取最近的一团（锚 + 600 mm 内）的中位数与样本数。
 *
 * ★ 最近一团只有 1 个样本时也照实返回（bins=1），**不**退回全窗中位数：
 *   那种回退会让墙以十几个 bin 冒充满意度通过感知层，进而把
 *   远距俯仰锁存打开。低置信交给调用方的 ROBOT_PERC_MIN_BINS 判。
 *
 * 步骤：
 *   1. 把 center ± half 范围内的有效回波收集到 vals[]
 *   2. 插入排序（最多 61 个，够快了）
 *   3. 取最近一团；样本数和极差只报这一团
 */
bool ydlidar_window_range(const ydlidar_t *lidar, float center_deg,
                          float half_deg, float *range_m, uint16_t *bins,
                          uint16_t *spread_mm)
{
    uint16_t vals[YDLIDAR_WINDOW_MAX_BINS];
    uint16_t n = 0U;
    int half;
    int c;
    int off;
    int rel;

    /* 先把输出清零，失败时调用方读到的是 0 而不是垃圾 */
    if (range_m != NULL) {
        *range_m = 0.0f;
    }
    if (bins != NULL) {
        *bins = 0U;
    }
    if (spread_mm != NULL) {
        *spread_mm = 0U;
    }

    if (lidar == NULL || !lidar->bins_last_valid) {
        return false;
    }

    /* ★ 半角钳到 [0.5, 30]：0.5 保证至少一格，30 限制样本数（数组只有 61 个） */
    if (half_deg < 0.5f) {
        half_deg = 0.5f;
    } else if (half_deg > 30.0f) {
        half_deg = 30.0f;
    }
    half = (int)(half_deg + 0.5f);

    /* 中心角四舍五入到整度 */
    c = (int)(center_deg >= 0.0f ? center_deg + 0.5f : center_deg - 0.5f);
    off = forward_offset_bins(lidar);

    /* ---- 收集窗口内的有效回波 ---- */
    for (rel = c - half; rel <= c + half; ++rel) {
        int idx = off + rel;
        const ydlidar_bin_t *bin;
        float d;

        idx %= 360;
        if (idx < 0) {
            idx += 360;
        }

        bin = &lidar->bins_last[idx];
        if (bin->dist_mm == 0U) {
            continue;
        }
        d = (float)bin->dist_mm / 1000.0f;
        if (d < lidar->min_dist_m || d > lidar->max_dist_m) {
            continue;
        }
        if (lidar->filter_flags && (bin->flag == 2U || bin->flag == 3U)) {
            continue;
        }
        if (n < (uint16_t)YDLIDAR_WINDOW_MAX_BINS) {
            vals[n++] = bin->dist_mm;
        }
    }

    if (n == 0U) {
        return false;   /* 窗口里一个有效回波都没有 */
    }

    /* Insertion sort, then take the middle sample. A median ignores a stray
     * return at the window edge, which a mean would happily average in. */
    {
        uint16_t i;

        for (i = 1U; i < n; ++i) {
            uint16_t v = vals[i];
            uint16_t k = i;

            while (k > 0U && vals[k - 1U] > v) {
                vals[k] = vals[k - 1U];
                --k;
            }
            vals[k] = v;
        }
    }

    /* 排序后取最近的一团：vals[] 升序，从锚（最近样本）往上数 600 mm。
     * 只报这一团，哪怕只有 1 个样本——绝不退回全窗中位数。 */
    {
        uint16_t m = 0U;
        uint16_t anchor = vals[0];

        while (m < n &&
               (uint16_t)(vals[m] - anchor) <= YDLIDAR_WINDOW_NEAR_GROUP_MM) {
            ++m;
        }
        n = m;   /* 墙和背景留在外面；单点野值的 bins=1 由上层丢弃 */
    }

    if (range_m != NULL) {
        *range_m = (float)vals[n / 2U] / 1000.0f;   /* 这一团的中位数 */
    }
    if (bins != NULL) {
        *bins = n;                                  /* 样本数 = 置信度 */
    }
    if (spread_mm != NULL) {
        *spread_mm = (uint16_t)(vals[n - 1U] - vals[0]);   /* 极差 */
    }
    return true;
}
