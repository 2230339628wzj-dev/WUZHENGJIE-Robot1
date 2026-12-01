/**
 * @file    stm32f4_uart4_example.c
 * @brief   STM32F407 + USART4 + DMA circular port for ydlidar_tmini.c
 *
 * CubeMX setup
 *   USART4: Asynchronous, 230400 baud, 8 data bits, no parity, 1 stop bit.
 *           PC10 = USART4_TX, PC11 = USART4_RX.
 *   DMA:    USART4_RX, DMA1 Stream2 Channel 4 (check your F407 variant),
 *           peripheral-to-memory, byte, memory increment, CIRCULAR mode.
 *   NVIC:   USART4 global interrupt enabled (for error handling).
 *
 * Wiring
 *   LiDAR 5V  -> separate 5V/1A supply (not the board 3V3)
 *   LiDAR GND -> board GND (common star ground)
 *   LiDAR TX  -> PC11 / USART4_RX
 *   LiDAR RX  -> PC10 / USART4_TX
 *
 * Call LidarApp_Init() once after MX_DMA_Init()/MX_USART4_UART_Init(),
 * then call LidarApp_Poll(HAL_GetTick()) every 10-20 ms from the main loop.
 *
 * Merge HAL_UART_ErrorCallback() with your existing callback if you already
 * define it elsewhere.
 */

#include "main.h"
#include "ydlidar_tmini.h"

extern UART_HandleTypeDef huart4;
extern DMA_HandleTypeDef  hdma_usart4_rx;

#define LIDAR_DMA_SIZE  2048U   /* 2048 bytes = 89 ms at 230400 baud */

static uint8_t  s_dma[LIDAR_DMA_SIZE];
static uint16_t s_dma_pos;
static volatile uint8_t s_restart_dma;
static ydlidar_t s_lidar;

static void lidar_uart_write(const uint8_t *data, uint16_t len, void *user)
{
    (void)user;
    HAL_UART_Transmit(&huart4, (uint8_t *)data, len, 20U);
}

void LidarApp_Init(uint32_t now_ms)
{
    ydlidar_init(&s_lidar, lidar_uart_write, 0);

    /* Defaults: +-60 deg, 1.0-8.0 m, 4 bins minimum, 3-frame debounce.
     * Change forward_offset_deg after the mechanical mount is fixed. */
    s_lidar.forward_offset_deg = 0.0f;
    s_lidar.sector_half_deg    = 30.0f;
    s_lidar.min_dist_m         = 1.0f;
    s_lidar.max_dist_m         = 4.0f;
    s_lidar.min_cluster_bins   = 6U;
    s_lidar.max_cluster_bins   = 35U;
    s_lidar.debounce_frames    = 3U;
    s_lidar.target_hold_ms     = 300U;

    s_dma_pos = 0U;
    s_restart_dma = 0U;

    /* The polling scheme requires circular DMA. Fix it even if CubeMX was
     * configured with Normal mode by mistake. */
    if (hdma_usart4_rx.Init.Mode != DMA_CIRCULAR) {
        hdma_usart4_rx.Init.Mode = DMA_CIRCULAR;
        (void)HAL_DMA_Init(&hdma_usart4_rx);
    }

    (void)HAL_UART_Receive_DMA(&huart4, s_dma, LIDAR_DMA_SIZE);

    /* Make sure a previous session is not still scanning. */
    ydlidar_stop(&s_lidar);
    HAL_Delay(150U);
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    s_dma_pos = 0U;
    ydlidar_start(&s_lidar);
    ydlidar_tick(&s_lidar, now_ms);
}

void LidarApp_Poll(uint32_t now_ms)
{
    uint16_t pos;

    if (s_restart_dma != 0U) {
        s_restart_dma = 0U;
        (void)HAL_UART_AbortReceive(&huart4);
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        (void)HAL_UART_Receive_DMA(&huart4, s_dma, LIDAR_DMA_SIZE);
        s_dma_pos = 0U;
    }

    pos = (uint16_t)(LIDAR_DMA_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart4_rx));
    if (pos >= LIDAR_DMA_SIZE) {
        pos = 0U;
    }

    if (pos != s_dma_pos) {
        if (pos > s_dma_pos) {
            ydlidar_feed(&s_lidar, &s_dma[s_dma_pos],
                         (uint16_t)(pos - s_dma_pos), now_ms);
        } else {
            ydlidar_feed(&s_lidar, &s_dma[s_dma_pos],
                         (uint16_t)(LIDAR_DMA_SIZE - s_dma_pos), now_ms);
            if (pos > 0U) {
                ydlidar_feed(&s_lidar, s_dma, pos, now_ms);
            }
        }
        s_dma_pos = pos;
    }

    ydlidar_tick(&s_lidar, now_ms);
}

void LidarApp_Stop(void)
{
    ydlidar_stop(&s_lidar);
}

void LidarApp_Start(void)
{
    ydlidar_stop(&s_lidar);
    HAL_Delay(150U);
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    s_dma_pos = 0U;
    ydlidar_start(&s_lidar);
}

bool LidarApp_GetTarget(float *dist_m, float *angle_deg, uint16_t *bins)
{
    return ydlidar_target(&s_lidar, dist_m, angle_deg, bins);
}

const ydlidar_t *LidarApp_GetHandle(void)
{
    return &s_lidar;
}

/* Call this from your existing HAL_UART_ErrorCallback, or define
 * LIDAR_APP_PROVIDE_ERROR_CALLBACK=1 if this project has no such callback. */
void LidarApp_OnUartError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        s_restart_dma = 1U;
    }
}

#ifndef LIDAR_APP_PROVIDE_ERROR_CALLBACK
#define LIDAR_APP_PROVIDE_ERROR_CALLBACK 0
#endif

#if LIDAR_APP_PROVIDE_ERROR_CALLBACK
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    LidarApp_OnUartError(huart);
}
#endif
