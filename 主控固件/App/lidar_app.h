/**
 * @file    lidar_app.h
 * @brief   雷达 T-mini Plus 在 F407 上的适配层：UART4 + 循环 DMA。
 *
 * ============================================================================
 * 一、本文件与 Modules/ydlidar_tmini 的分工
 * ============================================================================
 *   ydlidar_tmini.c   纯 C99，负责协议解析、栅格化、聚类、滤波。不碰 HAL。
 *   lidar_app.c（本文件）
 *       ├ 管 UART4 的 DMA 环形缓冲
 *       ├ 把配置从 robot_config.h 灌进驱动
 *       └ 把 DMA 里的新增字节喂给解析器
 *
 * ============================================================================
 * 二、★ 为什么用"循环 DMA"而不是中断收字节
 * ============================================================================
 *   雷达 230400 波特率，一圈约 4000 个点 × 3 字节 ≈ 12 KB/s。
 *   逐字节中断的话每 43 µs 打断一次 CPU，会严重拖累别的工作。
 *
 *   循环 DMA 让硬件自己往 2048 字节的环形缓冲里写，
 *   主循环每 10 ms 看一眼"写到哪了"，把新增的那段取走。
 *   CPU 占用几乎为零。
 *
 * ============================================================================
 * 三、★ 硬件配置（CubeMX 里必须是这些）
 * ============================================================================
 *   UART4  230400 8N1，PC10 = TX，PC11 = RX
 *   UART4_RX DMA：DMA1 Stream2 Channel4，**Circular**，2048 字节
 *   UART4 全局中断打开（错误恢复用）
 *
 *   ★ DMA 必须是 Circular。Normal 模式只收一次就停了，
 *     表现为"雷达只工作几秒钟，然后 L0"。
 *
 * ============================================================================
 * 四、★ 接线
 * ============================================================================
 *   雷达 TX  → F407 PC11（UART4_RX）
 *   雷达 RX  → F407 PC10（UART4_TX）
 *   雷达 GND → 逻辑地
 *   雷达 VCC → **独立 5V/1A**（启动电流 840 mA，不要和其它逻辑共用）
 *
 * ============================================================================
 * 五、注意点
 * ============================================================================
 * 1. **UART 错误不能在中断里直接重启 DMA**。中断里只置一个标志，
 *    真正的重启放在 LidarApp_Poll() 里做——在中断里调 HAL 的 DMA 重启
 *    可能和正在进行的传输打架。
 * 2. 初始化时会先 stop、等 150 ms、清 ORE、再 start。
 *    这是为了保证从**一整圈的开头**开始收数据，否则第一圈数据是残的。
 * 3. LidarApp_Poll() 必须每 10~20 ms 调一次。调得太慢会积压，
 *    太慢的话 2048 字节缓冲（约 89 ms 的数据）会被覆盖。
 */

#ifndef LIDAR_APP_H
#define LIDAR_APP_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  初始化：配置 DMA、启动 UART4 接收、让雷达开始扫描。
 *
 * 内部顺序：init 驱动 → 灌配置 → 检查并强制 DMA 为 Circular
 *           → 启动 DMA → stop 雷达 → 等 150 ms → 清 ORE → start 雷达
 *
 * @param now_ms 当前毫秒时钟
 * @note   必须在 MX_UART4_Init / MX_DMA_Init 之后调用。
 */
void LidarApp_Init(uint32_t now_ms);

/**
 * @brief  每 10~20 ms 调用：把 DMA 里的新增字节喂给解析器，并跑一次 tick。
 *
 * 两件事：
 *   1. 如果中断报了错误，在这里重启 DMA
 *   2. 用 DMA 计数器算出"新增了多少字节"，把这段喂给解析器
 *
 * ★ 代码会自动处理环形缓冲的**绕回**（新位置 < 上次位置时，
 *   说明跨过了缓冲末尾，要分两段喂）。
 */
void LidarApp_Poll(uint32_t now_ms);

/**
 * @brief  读前向扇区里最近的合法目标。
 * @return true = 有可信目标
 * @note   false 时输出会被写成 0，调用方不能用旧值。
 */
bool LidarApp_GetTarget(float *dist_m, float *angle_deg, uint16_t *bins);

/**
 * @brief  在指定方位窗口内测距（取中位数）。
 *
 * center_deg / half_deg 都是**机器人坐标系**（正前 = 0），
 * half_deg 会被模块内部钳到 30°。
 *
 * 这个接口是给融合层用的：相机给出"人在画面里哪个方位"，
 * 雷达只测那一个方位上的距离。两人并排时这是唯一能分开的测法。
 *
 * @param  spread_mm 窗口内回波的极差（max−min），可为 NULL
 * @return false = 窗口内没有任何有效回波
 */
bool LidarApp_GetWindow(float center_deg, float half_deg, float *range_m,
                        uint16_t *bins, uint16_t *spread_mm);

/**
 * @brief  取雷达链路的诊断计数（调试用）。
 *
 * @param ok     累计解析成功的数据包数
 * @param bad    累计坏包数（校验错 / 点数 0 / 缓冲溢出）
 * @param bytes  累计收到的字节数
 *
 * ★ 这三个数组合起来能一眼定位故障：
 *     bytes 涨、ok 不涨  → 收到字节但全是坏包（接线/共地/波特率）
 *     bytes 完全不动      → 一个字节都没收到（DMA 停了 / TX-RX 反了）
 *     ok 涨但 L0          → 包是好的，聚类把目标丢了（波束角度 / BIN 阈值）
 */
void LidarApp_GetStats(uint32_t *ok, uint32_t *bad, uint32_t *bytes);

/**
 * @brief  上一整圈的原始栅格统计（只用于诊断，不参与任何判定）。
 *
 * 目标为 0 时，这些数字能把"哪一层丢的"拆开：
 *   scans 不涨        → 一圈都没结算
 *   nonzero=0         → 整圈没有回波
 *   inrange=0         → 回波全被 min/max 距离或 flag 2/3 滤掉
 *   sector_in=0       → 整圈有有效点，但前向扇区里没有（对中/遮挡）
 *   inrange>0,clusters=0 → 有点但簇不够 min_cluster_bins
 */
typedef struct {
    uint16_t nonzero;       /* 整圈 dist != 0 的栅格数 */
    uint16_t inrange;       /* 通过 min/max + flag 过滤的栅格数 */
    uint16_t flag23;        /* flag == 2/3 的栅格数 */
    uint16_t min_mm;        /* 最近的非零回波 */
    uint16_t max_mm;        /* 最远的非零回波 */
    uint16_t near;          /* 比 min_dist_m 更近（近场遮挡） */
    uint16_t far;           /* 比 max_dist_m 更远 */
    uint16_t sector_nz;     /* 前向扇区内的非零栅格数 */
    uint16_t sector_in;     /* 前向扇区内通过过滤的栅格数 */
    uint16_t sector_min_mm; /* 扇区内最近的合法回波 */
    uint16_t clusters;      /* 上一圈聚出几个合法簇 */
    uint32_t scans;         /* 开机以来完成的圈数 */
} LidarRingStats_t;

void LidarApp_GetRingStats(LidarRingStats_t *st);

/**
 * @brief  UART4 错误回调的转入口（由 bsp_uart.c 调用）。
 * @note   只置标志，不在这里重启 DMA。
 */
void LidarApp_OnUartError(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_APP_H */
