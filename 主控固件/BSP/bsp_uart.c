/**
 * @file    bsp_uart.c
 * @brief   bsp_uart.h 的实现：中断收字节 → 环形缓冲 → 主循环取用。
 *
 * ============================================================================
 * 一、数据是怎么流动的
 * ============================================================================
 *   接收方向：
 *     硬件收到 1 个字节
 *       → 触发 HAL_UART_RxCpltCallback（中断上下文）
 *       → ring_push() 放进该端口的环形缓冲
 *       → 立刻重新挂上下一个字节的接收
 *     主循环里调 BSP_UART_ReadByte() 慢慢取
 *
 *   发送方向：
 *     BSP_UART_Send() → HAL_UART_Transmit（阻塞，发完才返回）
 *
 * ============================================================================
 * 二、为什么接收要"一次只收 1 个字节"
 * ============================================================================
 * HAL_UART_Receive_IT(huart, &buf, 1) 每收满 1 字节就进一次中断。
 * 这种做法中断次数多，但实现最简单、最不容易出错，而且四个端口的
 * 波特率都不高（115200），中断负担可以接受。
 *
 * 雷达 UART4 是唯一的例外：它 230400 波特率、每圈数据量大，
 * 用逐字节中断会吃掉太多 CPU，所以单独走 DMA Circular，不在本文件。
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 * 1. 本文件定义的是 HAL 的全局回调 HAL_UART_RxCpltCallback /
 *    HAL_UART_ErrorCallback。它们是弱符号，全工程只能有一份实现。
 *    若别处也定义了，必须合并，否则只有一份生效，另一路的接收会静默停摆。
 *
 * 2. 环形缓冲满了**丢新字节**并计数，不丢最老的字节。
 *    旧实现让中断去推进 tail（丢老），但消费者也用局部 tail 写回，
 *    两者会互相覆盖，可能把 tail 倒退回去重新读旧字节。
 *    现在中断只写 head、主循环只写 tail，是严格的单生产者/单消费者。
 *
 * 3. 调试口 UART5 也在本文件里收。它平时只发不收，但保留接收是为了
 *    将来做"从调试口发命令"的台架功能。
 */

#include "bsp_uart.h"
#include "lidar_app.h"
#include "main.h"

#include <string.h>

/* 每个端口的环形缓冲大小（字节）。
 * 115200 下 512 字节约等于 44 ms 的数据量；主循环 10 ms 档来取一次绰绰有余，
 * 也能吸收一次阻塞发送（最长 50 ms）造成的积压。 */
#define UART_RING_SIZE 512U

/**
 * 单生产者的环形缓冲。
 * head = 写入位置（只在中断里改）
 * tail = 读取位置（只在主循环里改）
 * 两者相等表示空；head+1 == tail 表示满。
 * 因为要区分"空"和"满"，实际只能存 UART_RING_SIZE - 1 个字节。
 * ★ 两个指针各只有一个写者，这是无锁 SPSC 成立的前提。
 */
typedef struct {
    uint8_t  buf[UART_RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint16_t dropped;   /* 满时丢掉的字节数，饱和在 0xFFFF */
} uart_ring_t;

static uart_ring_t s_ring[BSP_UART_COUNT];

/* HAL_UART_Receive_IT 要求提供一个"落地地址"，每收一个字节写这里，
 * 然后中断回调再把内容搬进环形缓冲。所以每个端口需要独立的 1 字节变量。 */
static uint8_t s_rx_byte[BSP_UART_COUNT];

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;   /* 雷达，本文件不直接用，保留以便排查 */
extern UART_HandleTypeDef huart5;

/**
 * @brief  端口枚举 → HAL 句柄。
 * @return 无效端口返回 NULL，调用方必须判空。
 */
static UART_HandleTypeDef *port_handle(BSP_UartPort_t port)
{
    switch (port) {
    case BSP_UART_ESP32: return &huart1;
    case BSP_UART_K230:  return &huart3;
    case BSP_UART_DEBUG: return &huart5;
    case BSP_UART_STEPPER: return &huart2;
    default:             return NULL;
    }
}

/**
 * @brief  把一个字节压进指定端口的环形缓冲（中断上下文调用）。
 *
 * 满时丢弃**新**字节并递增 dropped。中断绝不写 tail——tail 的唯一写者
 * 是主循环的 BSP_UART_ReadByte()。
 */
static void ring_push(BSP_UartPort_t port, uint8_t byte)
{
    uart_ring_t *r = &s_ring[port];
    uint16_t next = (uint16_t)((r->head + 1U) % UART_RING_SIZE);

    if (next == r->tail) {
        if (r->dropped != 0xFFFFU) {
            r->dropped++;
        }
        return;
    }
    r->buf[r->head] = byte;
    r->head = next;
}

/**
 * @brief  清空缓冲并把四路接收中断都挂起来。
 *
 * 只挂 USART1/2/3 和 UART5。
 * UART4（雷达）刻意不在这里——它由 lidar_app.c 用 DMA 处理，
 * 在这里再挂一次中断会和 DMA 抢同一个外设。
 */
void BSP_UART_Init(void)
{
    memset(s_ring, 0, sizeof(s_ring));
    memset(s_rx_byte, 0, sizeof(s_rx_byte));

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte[BSP_UART_ESP32], 1);
    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte[BSP_UART_K230], 1);
    (void)HAL_UART_Receive_IT(&huart5, &s_rx_byte[BSP_UART_DEBUG], 1);
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte[BSP_UART_STEPPER], 1);
}

/**
 * @brief  阻塞发送。
 *
 * ★ 50 是超时毫秒数。115200 下 31 字节约 2.7 ms，留 50 ms 余量很宽松。
 *   之所以要给超时，是为了防止外设异常时函数永远卡死——那样看门狗会复位整机。
 *
 * ★ 这个函数会占住 CPU 直到发完。调用点必须放在主循环，不能在中断里调用，
 *   也不要在一次循环里连续发多帧大报文。
 */
void BSP_UART_Send(BSP_UartPort_t port, const uint8_t *data, uint16_t len)
{
    UART_HandleTypeDef *huart = port_handle(port);

    if (huart == NULL || data == NULL || len == 0U) {
        return;
    }
    (void)HAL_UART_Transmit(huart, (uint8_t *)data, len, 50U);
}

/**
 * @brief  从环形缓冲取一个字节（非阻塞）。
 *
 * @return true = 取到；false = 缓冲空（或参数非法）
 *
 * 注意读的是 tail，并与 head 比较判断是否有数据。
 * 这两个变量分别在不同上下文改，所以用 volatile 声明，
 * 且单生产者/单消费者模型下不需要关中断。
 */
bool BSP_UART_ReadByte(BSP_UartPort_t port, uint8_t *byte)
{
    uart_ring_t *r;
    uint16_t tail;

    if (port >= BSP_UART_COUNT || byte == NULL) {
        return false;
    }

    r = &s_ring[port];
    tail = r->tail;
    if (tail == r->head) {
        return false;   /* 空 */
    }
    *byte = r->buf[tail];
    r->tail = (uint16_t)((tail + 1U) % UART_RING_SIZE);
    return true;
}

/**
 * @brief  读某端口累计丢弃的字节数（缓冲满时丢新）。
 *
 * 只用于诊断：非零说明主循环来不及取，应检查是否被阻塞发送拖住。
 */
uint16_t BSP_UART_GetDropCount(BSP_UartPort_t port)
{
    if (port >= BSP_UART_COUNT) {
        return 0U;
    }
    return s_ring[port].dropped;
}

/**
 * @brief  串口接收完成回调（HAL 弱函数，全工程唯一实现）。
 *
 * 每收到 1 个字节就进来一次：搬进环形缓冲 → 重新挂接收。
 * ★ 最后那次 HAL_UART_Receive_IT 绝对不能漏。漏了的话这个端口
 *   只会收到一个字节就再也不动了，而且不会有任何报错。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        ring_push(BSP_UART_ESP32, s_rx_byte[BSP_UART_ESP32]);
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte[BSP_UART_ESP32], 1);
    } else if (huart->Instance == USART3) {
        ring_push(BSP_UART_K230, s_rx_byte[BSP_UART_K230]);
        (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte[BSP_UART_K230], 1);
    } else if (huart->Instance == UART5) {
        ring_push(BSP_UART_DEBUG, s_rx_byte[BSP_UART_DEBUG]);
        (void)HAL_UART_Receive_IT(&huart5, &s_rx_byte[BSP_UART_DEBUG], 1);
    } else if (huart->Instance == USART2) {
        ring_push(BSP_UART_STEPPER, s_rx_byte[BSP_UART_STEPPER]);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte[BSP_UART_STEPPER], 1);
    }
    /* UART4 走 DMA Circular，没有逐字节回调，不在这里处理 */
}

/**
 * @brief  串口错误回调（溢出、帧错误、噪声等）。
 *
 * 出现错误时 HAL 会中止接收，所以必须重新挂上，否则该端口会永久停摆。
 * 这是"串口一开始好好的，跑一会儿就再也收不到"最常见的原因。
 *
 * UART4（雷达）交给雷达模块自己处理：它会重启 DMA 并丢弃半包数据。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        LidarApp_OnUartError(huart);
        return;
    }

    if (huart->Instance == USART1) {
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte[BSP_UART_ESP32], 1);
    } else if (huart->Instance == USART3) {
        (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte[BSP_UART_K230], 1);
    } else if (huart->Instance == UART5) {
        (void)HAL_UART_Receive_IT(&huart5, &s_rx_byte[BSP_UART_DEBUG], 1);
    } else if (huart->Instance == USART2) {
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte[BSP_UART_STEPPER], 1);
    }
}
