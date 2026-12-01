/**
 * @file    lidar_app.c
 * @brief   lidar_app.h 的实现：UART4 循环 DMA 搬运 + 配置下发。
 *
 * ============================================================================
 * 一、循环 DMA 是怎么"读进度"的
 * ============================================================================
 * DMA 配成 Circular 之后，硬件会在 2048 字节的 s_dma[] 里不停往前写，
 * 写到末尾自动绕回 0。它不产生"收完了"的中断，所以只能靠**计数器**问：
 *
 *   __HAL_DMA_GET_COUNTER(&hdma_usart4_rx)
 *       = 还剩多少字节没写
 *
 *   pos = 缓冲大小 − 剩余
 *       = 当前写到了第几个字节
 *
 * 主循环每 10 ms 看一次 pos，和上次记的 s_dma_pos 一比，
 * 中间那段就是新收到的数据。
 *
 * ============================================================================
 * 二、★ 绕回的处理
 * ============================================================================
 *   正常：pos > s_dma_pos  → 一次喂完 [s_dma_pos, pos)
 *   绕回：pos < s_dma_pos  → 要塞两段：
 *                             [s_dma_pos, 缓冲末尾) 然后 [0, pos)
 *
 * 这就是 Poll 里那个 if/else 的用意。漏掉绕回的话，
 * 缓冲区跨末尾那一瞬间会丢一大段数据。
 *
 * ============================================================================
 * 三、★ 初始化顺序为什么是这样的
 * ============================================================================
 *   1. 灌配置进驱动
 *   2. 检查 DMA 是不是 Circular（不是就强制改）
 *   3. 启动 DMA 接收
 *   4. **stop 雷达 → 等 150 ms → 清溢出标志 → start 雷达**
 *
 * 第 4 步的 stop/wait/start 是为了让数据从"一整圈的开头"开始，
 * 否则第一圈是残的，聚类结果会莫名其妙。
 */

#include "lidar_app.h"
#include "robot_config.h"
#include "ydlidar_tmini.h"

#include <string.h>

extern UART_HandleTypeDef huart4;
extern DMA_HandleTypeDef  hdma_usart4_rx;

/* DMA 环形缓冲。2048 字节在 230400 下约等于 89 ms 的数据量。 */
static uint8_t  s_dma[ROBOT_LIDAR_DMA_SIZE];
static uint16_t s_dma_pos;                 /* 上次读到的位置 */
static volatile uint8_t s_restart_dma;     /* 中断置位、Poll 里清零的标志 */
static ydlidar_t s_lidar;                  /* 驱动实例（占几 KB，必须静态） */

/**
 * @brief  驱动要发命令时调用的写函数（注入给 ydlidar_init）。
 * @note   只有 2 字节的系统命令（start/stop），阻塞发送完全没问题。
 */
static void lidar_uart_write(const uint8_t *data, uint16_t len, void *user)
{
    (void)user;
    (void)HAL_UART_Transmit(&huart4, (uint8_t *)data, len, 20U);
}

/**
 * @brief  初始化雷达链路。
 *
 * 见文件头第三节的步骤说明。
 */
void LidarApp_Init(uint32_t now_ms)
{
    /* 1. 初始化驱动，注入写函数 */
    ydlidar_init(&s_lidar, lidar_uart_write, NULL);

    /* 2. 把 robot_config.h 里的标定值灌进去 */
    s_lidar.forward_offset_deg = ROBOT_LIDAR_FORWARD_OFFSET_DEG;
    s_lidar.sector_half_deg    = ROBOT_LIDAR_SECTOR_HALF_DEG;
    s_lidar.min_dist_m         = ROBOT_LIDAR_MIN_DIST_M;
    s_lidar.max_dist_m         = ROBOT_LIDAR_MAX_DIST_M;
    s_lidar.min_cluster_bins   = ROBOT_LIDAR_MIN_CLUSTER_BINS;
    s_lidar.max_cluster_bins   = ROBOT_LIDAR_MAX_CLUSTER_BINS;
    s_lidar.debounce_frames    = ROBOT_LIDAR_DEBOUNCE_FRAMES;
    s_lidar.target_hold_ms     = ROBOT_LIDAR_TARGET_HOLD_MS;

    s_dma_pos = 0U;
    s_restart_dma = 0U;

    /* 3. ★ 强制 Circular。Normal 模式收一次就停，表现为雷达几秒后就没数据。
     *    这里改是"最后一道保险"，CubeMX 里也应该一次配对。 */
    if (hdma_usart4_rx.Init.Mode != DMA_CIRCULAR) {
        hdma_usart4_rx.Init.Mode = DMA_CIRCULAR;
        (void)HAL_DMA_Init(&hdma_usart4_rx);
    }

    /* 4. 启动 DMA 接收 */
    (void)HAL_UART_Receive_DMA(&huart4, s_dma, ROBOT_LIDAR_DMA_SIZE);

    /* 5. 让雷达从一整圈的开头重新开始 */
    ydlidar_stop(&s_lidar);
    HAL_Delay(150U);                      /* 等它真的停下来 */
    __HAL_UART_CLEAR_OREFLAG(&huart4);    /* 清溢出标志，别把旧数据算进来 */
    s_dma_pos = 0U;
    ydlidar_start(&s_lidar);
    ydlidar_tick(&s_lidar, now_ms);
}

/**
 * @brief  每 10~20 ms 调用：搬运 DMA 数据 + 跑超时检测。
 *
 * 两段逻辑：
 *   A. 如果中断报过错，在这里重启 DMA（不在中断里重启）
 *   B. 用 DMA 计数器算出新增区间，喂给解析器（含绕回处理）
 */
void LidarApp_Poll(uint32_t now_ms)
{
    uint16_t pos;

    /* ---- A. 错误恢复：真正重启 DMA 的地方 ---- */
    if (s_restart_dma != 0U) {
        s_restart_dma = 0U;
        (void)HAL_UART_AbortReceive(&huart4);
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        (void)HAL_UART_Receive_DMA(&huart4, s_dma, ROBOT_LIDAR_DMA_SIZE);
        s_dma_pos = 0U;   /* 从头开始，旧数据作废 */
    }

    /* ---- B. 算当前写到了哪 ---- */
    pos = (uint16_t)(ROBOT_LIDAR_DMA_SIZE -
                     __HAL_DMA_GET_COUNTER(&hdma_usart4_rx));
    if (pos >= ROBOT_LIDAR_DMA_SIZE) {
        pos = 0U;   /* 计数器异常时兜底，别越界 */
    }

    if (pos != s_dma_pos) {
        if (pos > s_dma_pos) {
            /* 正常：一段连续数据 */
            ydlidar_feed(&s_lidar, &s_dma[s_dma_pos],
                         (uint16_t)(pos - s_dma_pos), now_ms);
        } else {
            /* ★ 绕回：先喂到缓冲末尾，再喂开头到 pos 这一截 */
            ydlidar_feed(&s_lidar, &s_dma[s_dma_pos],
                         (uint16_t)(ROBOT_LIDAR_DMA_SIZE - s_dma_pos), now_ms);
            if (pos > 0U) {
                ydlidar_feed(&s_lidar, s_dma, pos, now_ms);
            }
        }
        s_dma_pos = pos;
    }

    /* 超时检测 + 目标保持到期。不调用的话丢目标后 target_valid 不会变 false */
    ydlidar_tick(&s_lidar, now_ms);
}

/** @brief 读前向扇区最近目标（转调驱动）。 */
bool LidarApp_GetTarget(float *dist_m, float *angle_deg, uint16_t *bins)
{
    return ydlidar_target(&s_lidar, dist_m, angle_deg, bins);
}

/** @brief 在指定方位窗口内测距（转调驱动）。 */
bool LidarApp_GetWindow(float center_deg, float half_deg, float *range_m,
                        uint16_t *bins, uint16_t *spread_mm)
{
    return ydlidar_window_range(&s_lidar, center_deg, half_deg, range_m, bins,
                                spread_mm);
}

/**
 * @brief  取雷达链路的诊断计数。
 *
 * 直接把驱动里的三个计数器暴露出来，不做任何加工。
 * 用途见头文件——这三者的**相对变化**比绝对值有用得多。
 */
void LidarApp_GetStats(uint32_t *ok, uint32_t *bad, uint32_t *bytes)
{
    if (ok != NULL) {
        *ok = s_lidar.packets_ok;
    }
    if (bad != NULL) {
        *bad = s_lidar.packets_bad;
    }
    if (bytes != NULL) {
        *bytes = s_lidar.bytes_in;
    }
}

/** @brief 取上一整圈的原始栅格统计（见头文件）。 */
void LidarApp_GetRingStats(LidarRingStats_t *st)
{
    if (st == NULL) {
        return;
    }
    st->nonzero       = s_lidar.ring_nonzero;
    st->inrange       = s_lidar.ring_inrange;
    st->flag23        = s_lidar.ring_flag23;
    st->min_mm        = s_lidar.ring_min_mm;
    st->max_mm        = s_lidar.ring_max_mm;
    st->near          = s_lidar.ring_near;
    st->far           = s_lidar.ring_far;
    st->sector_nz     = s_lidar.ring_sector_nz;
    st->sector_in     = s_lidar.ring_sector_in;
    st->sector_min_mm = s_lidar.ring_sector_min_mm;
    st->clusters      = s_lidar.raw_clusters;
    st->scans         = s_lidar.scans;
}

/**
 * @brief  UART4 错误回调转入口。
 *
 * ★ 这里**只置标志**，不重启 DMA。
 *   在中断上下文里调 HAL_UART_AbortReceive / Receive_DMA 可能和
 *   正在进行的传输打架，甚至死锁。真正的重启放在 Poll 里做。
 */
void LidarApp_OnUartError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        s_restart_dma = 1U;
    }
}
