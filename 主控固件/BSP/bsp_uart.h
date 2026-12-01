/**
 * @file    bsp_uart.h
 * @brief   串口的统一入口：发数据走阻塞发送，收数据走中断 + 环形缓冲。
 *
 * ============================================================================
 * 一、四路串口各自的角色
 * ============================================================================
 *   枚举值              外设    引脚       接的是什么            波特率
 *   ------------------  ------  ---------  -------------------  --------
 *   BSP_UART_ESP32      USART1  PA9/PA10   ESP32-A 蓝牙网关      115200
 *   BSP_UART_K230       USART3  PB10/PB11  K230 视觉模块         115200
 *   BSP_UART_DEBUG      UART5   PC12/PD2   USB-TTL 调试口        115200
 *   BSP_UART_STEPPER    USART2  PA2/PA3    42 闭环步进（偏航）   115200
 *
 * ★ 注意：雷达走的是 **UART4 (PC10/PC11, 230400)**，但它**不在本文件里**。
 *   雷达数据量大、而且是整块 DMA 传输，单独由 App/lidar_app.c 用
 *   DMA Circular 处理。本文件的四个端口全部是"中断收单字节 + 环形缓冲"。
 *
 * ============================================================================
 * 二、注意点（这些都是踩过的坑）
 * ============================================================================
 * 1. **发送是阻塞的。** BSP_UART_Send 内部调 HAL_UART_Transmit，会一直等到
 *    所有字节发完才返回。115200 波特率下：
 *        31 字节 ≈ 31 × 10 / 115200 ≈ 2.7 ms
 *    这个时间必须计入主循环预算。看门狗 IWDG 是 1 s，目前安全，
 *    但如果以后有人把调试行加长到几百字节，就有喂不上狗的风险。
 *    （发送环形缓冲还没做，属于已知待优化项。）
 *
 * 2. **环形缓冲满了丢最新的字节，并计数。** 中断只写 head、主循环只写
 *    tail，是严格的无锁单生产者/单消费者结构；拒绝新字节而不是推进
 *    tail，避免两个上下文互相覆盖读写指针。丢字节数可用
 *    BSP_UART_GetDropCount() 查，非零说明主循环被拖慢了。
 *
 * 3. **本文件定义了 HAL_UART_RxCpltCallback 和 HAL_UART_ErrorCallback**，
 *    这两个是 HAL 的全局弱符号。如果你的工程别处也要定义它们，
 *    必须把分支合并进本文件，否则链接器只会保留一个，另一个端口的接收
 *    会静默停摆（症状：该端口一开始能收到几个字节，之后再也不动）。
 *
 * 4. UART4 的错误回调会转给 LidarApp_OnUartError()，由雷达模块自己重启 DMA。
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 串口端口编号。顺序可以改，但 bsp_uart.c 的 switch 必须跟着改。
 */
typedef enum {
    BSP_UART_ESP32 = 0,   /* USART1 PA9/PA10  ← ESP32-A 网关 */
    BSP_UART_K230,        /* USART3 PB10/PB11 ← K230 视觉   */
    BSP_UART_DEBUG,       /* UART5  PC12/PD2  → USB-TTL 调试 */
    BSP_UART_STEPPER,     /* USART2 PA2/PA3   42 步进偏航   */
    BSP_UART_COUNT        /* 端口总数，仅用于计数 */
} BSP_UartPort_t;

/**
 * @brief  初始化四个串口的接收中断，并清空环形缓冲。
 * @note   必须在所有 MX_USARTx_UART_Init() 之后调用。
 */
void BSP_UART_Init(void);

/**
 * @brief  阻塞发送一段数据。
 *
 * @param  port 端口号
 * @param  data 数据首地址
 * @param  len  字节数
 *
 * @note   ★ 阻塞调用，约 (len × 10 / 波特率) 秒后才返回。
 *         不要在中断里调用，也不要在主循环里连续发大块数据。
 * @note   端口无效、data 为空、len 为 0 时静默返回，不报错。
 */
void BSP_UART_Send(BSP_UartPort_t port, const uint8_t *data, uint16_t len);

/**
 * @brief  从环形缓冲里取一个字节（非阻塞）。
 *
 * @param  port 端口号
 * @param  byte 取到的字节写到这里
 * @return true = 取到了；false = 当前没有新数据
 *
 * @note   典型用法是主循环里 while(BSP_UART_ReadByte(...)) 一直取到返回 false。
 */
bool BSP_UART_ReadByte(BSP_UartPort_t port, uint8_t *byte);

/**
 * @brief  读某端口累计因缓冲满而丢弃的字节数（饱和在 65535）。
 * @note   只用于诊断；正常应一直为 0。
 */
uint16_t BSP_UART_GetDropCount(BSP_UartPort_t port);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
