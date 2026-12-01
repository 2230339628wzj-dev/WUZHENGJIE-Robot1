/**
 * @file    comm_app.h
 * @brief   网关链路（USART1）的应用层适配：收帧、去重、回包。
 *
 * ============================================================================
 * 一、这一层管什么
 * ============================================================================
 *   收：把 BSP_UART 的字节流喂给协议解析器，拼出一帧就返回
 *   发：只发两种东西
 *       ① ACK（永远是 v1、7 字节，状态码放在 ARG 字段里）
 *       ② v2 负载帧（QUERY_RESP / TELEMETRY 等）
 *
 * 除这两种之外，**不会主动往外发任何东西**。
 *
 * ============================================================================
 * 二、★ 重复帧为什么要"照样返回"而不是丢掉
 * ============================================================================
 * A frame that duplicates one accepted inside COMM_DEDUP_MS is still returned,
 * with *duplicate set: the caller must acknowledge it but must not act on it
 * again.
 *
 * 换句话说：
 *   返回 true + *duplicate = true  → **要回 ACK，但不要再执行一次**
 *   返回 true + *duplicate = false → 正常执行 + 回 ACK
 *
 * ★ 为什么不能直接丢：
 *   发送端在没收到 ACK 时会重发。如果我们把重复帧丢掉、也不回 ACK，
 *   发送端会一直以为失败——一个**已经成功执行**的命令看起来像丢了。
 *
 * ★ 为什么不能照常执行：
 *   FIRE 这类有副作用的命令重放一次就是多发一颗球。
 */

#ifndef COMM_APP_H
#define COMM_APP_H

#include "comm_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化解析器和去重表。 */
void Comm_Init(void);

/**
 * @brief  从网关链路取下一帧（非阻塞）。
 *
 * @param  out       取到的帧
 * @param  now_ms    当前时刻（去重窗口判定用）
 * @param  duplicate 输出：这一帧是否是重复帧（可为 NULL）
 * @return true = 取到一帧；false = 当前没有新帧
 *
 * @note   ★ 重复帧也会返回，只是把 *duplicate 置真。
 *         调用方必须 **回 ACK 但不重复执行副作用**。
 */
bool Comm_Poll(CommFrame_t *out, uint32_t now_ms, bool *duplicate);

/**
 * @brief  回一帧 ACK（v1，7 字节）。
 * @param  src    原命令的来源（回给同一个人）
 * @param  seq    原命令的序号（发送端靠它对上号）
 * @param  status 状态码（COMM_STATUS_*）
 */
void Comm_SendAck(uint8_t src, uint8_t seq, uint8_t status);

/**
 * @brief  发一帧 v2 负载帧（用于 QUERY_RESP / TELEMETRY）。
 * @param  len 负载长度，超过上限会被 Comm_BuildFrameV2 拒绝
 */
void Comm_SendPayload(uint8_t src, uint8_t seq, uint8_t cmd,
                      const uint8_t *payload, uint8_t len);

/** @brief USART1 上累计读到的字节数（调试用：判断线上到底有没有数据）。 */
uint32_t Comm_RxBytes(void);

/** @brief 累计从文本摇杆行合成出的帧数（调试用）。 */
uint32_t Comm_TextFrames(void);

#ifdef __cplusplus
}
#endif

#endif /* COMM_APP_H */
