/**
 * @file    comm_protocol.h
 * @brief   网关链路（USART1）的帧编解码：v1 / v2 双版本 + CRC8 + 去重。
 *
 * ============================================================================
 * 一、★★ 两个版本共存在同一条线上，靠第二个头字节区分
 * ============================================================================
 *   v1：AA 55 | SRC | SEQ | CMD | ARG | CRC8                  （7 字节）
 *   v2：AA 56 | SRC | SEQ | CMD | LEN | PAYLOAD[LEN] | CRC8   （6 + LEN + 1）
 *
 * ★ v1 和手机 App 的省赛版本**逐字节相同，永久兼容**。
 *   这是刻意的：App 源码不在本工程里、改不了，一旦改帧格式
 *   手机就会显示错乱。所以 v2 只能作为**增量**存在。
 *
 *   CRC8：多项式 0x07，初值 0x00，覆盖范围从 SRC 到负载最后一个字节。
 *
 * ============================================================================
 * 二、★ 孤立的 0x58（'X'）是"停止"令牌
 * ============================================================================
 * 它不属于任何帧，只要在寻找帧头时遇到就直接当 STOP 处理。
 *
 * 这是 ESP32 网关在 BLE 掉线时发的（同时还会发一帧真正的 v1 STOP），
 * 目的是让"手机死了"这件事**立刻**变成"停止"，而不是等 500 ms 失联超时。
 *
 * ★ 注意：这个令牌是 F103 时代留下的，F407 必须也认它，
 *   否则升级网关固件后 STOP 就失效了。
 *
 * ============================================================================
 * 三、★ 去重只作用于"一次性命令"
 * ============================================================================
 * 会去重：FIRE / SET_SPIN / RESET_ESTOP / CONFIRM / MODE_SET /
 *         TABLE_ARM / TARGET_SELECT / DUAL_MODE / SWITCH_TARGET / FEED_RUN /
 *         FEED_LEVEL_NUDGE / LAUNCH_DUTY_NUDGE / RESET_DEFAULTS
 * 不去重：CHASSIS_VEL 这类流式命令
 *
 * ★ 为什么流式命令永不去重：
 *   它**全部的作用**就是刷新时间戳。丢掉一帧就等于少刷新一次，
 *   累积下去会把死区（200 ms）误触发。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. 本模块是纯代码，不依赖 HAL，主机测试可完全覆盖
 *    （tests/test_comm_protocol.c 和 test_comm_v2.c 就是它的回归网）。
 * 2. 解析器是"逐字节喂"的状态机，遇到 CRC 错不会崩溃，而是回到 HUNT
 *    重新找帧头——所以线路噪声只会丢帧，不会卡死。
 * 3. ACK 永远用 v1：SEQ 会原样回显，发送端凭 SEQ 就知道在确认哪一条，
 *    再加负载没有意义。
 */

#ifndef COMM_PROTOCOL_H
#define COMM_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 帧头 ---------------------------------------------------------------- */
#define COMM_HEADER_0       0xAAU
#define COMM_HEADER_1       0x55U   /* v1 第二个头字节 */
#define COMM_HEADER_1_V2    0x56U   /* v2 第二个头字节 */
#define COMM_FRAME_SIZE     7U      /* v1 在线上占 7 字节 */

#define COMM_PAYLOAD_MAX    24U
#define COMM_FRAME_V2_MAX   (6U + COMM_PAYLOAD_MAX + 1U)
#define COMM_BODY_MAX       (4U + COMM_PAYLOAD_MAX + 1U)

/* ---- 来源（SRC） --------------------------------------------------------- */
#define COMM_SRC_APP        0U      /* 手机 App                     */
#define COMM_SRC_VOICE      1U      /* 语音手持端 ESP32-B            */
#define COMM_SRC_GATEWAY    2U      /* ESP32-A 网关本身              */
#define COMM_SRC_BENCH      3U      /* 台架 / 上位机工具             */
#define COMM_SRC_COUNT      4U

/* ---- 命令码 -------------------------------------------------------------- */
#define COMM_CMD_CHASSIS_VEL  0x01U   /* v2：int16 left_mmps, int16 right_mmps */
#define COMM_CMD_AIM_SET      0x02U   /* v2：见 文档/蓝牙网关协议.md          */
#define COMM_CMD_AIM_SELECT   0x03U   /* v2：u8 target_id, u8 mode             */
#define COMM_CMD_GIMBAL_JOG   0x05U   /* v2：int16 yaw_cdeg, int16 pitch_cdeg  */
#define COMM_CMD_CHASSIS_JOG  0x06U   /* v2：int16 left_mmps, int16 right_mmps,
                                       *     u8 duration_100ms (1..10)        */
#define COMM_CMD_MODE_SET     0x04U   /* arg = 模式（0 对人 / 1 对台）        */
#define COMM_CMD_SET_SPIN     0x10U   /* arg = 旋球档位                       */
#define COMM_CMD_LAUNCH_DUTY  0x11U   /* arg = 共模占空比（‰/10）             */
#define COMM_CMD_FEED_RATE    0x12U   /* v2：u16 喂球力度, u16 推球时长        */
#define COMM_CMD_TARGET_SELECT 0x14U  /* arg = 目标 ID；0 = 取消操作员覆盖     */
#define COMM_CMD_REPEAT       0x13U   /* v2：u8 球数, u16 间隔；球数 0 = 停止  */
#define COMM_CMD_DUAL_MODE    0x15U   /* arg = 1 双人 / 0 单人                 */
#define COMM_CMD_SWITCH_TARGET 0x16U  /* arg = 0：「换人」，语义随模式变       */
#define COMM_CMD_FEED_RUN     0x17U   /* arg = 1 启动送球 / 0 停止（已被发射取代） */
#define COMM_CMD_FEED_LEVEL_NUDGE 0x18U /* v2：int16 送球档位增量（百分比）      */
#define COMM_CMD_LAUNCH_DUTY_NUDGE 0x19U /* v2：int16 发射占空比偏移增量（‰）     */
#define COMM_CMD_RESET_DEFAULTS 0x1AU /* arg = 0：参数复位到上电值，不启停电机 */
#define COMM_CMD_FIRE         0x20U   /* arg = 0                               */
#define COMM_CMD_TABLE_ARM    0x23U   /* arg = 1 授权 / 0 取消（对台模式）     */
#define COMM_CMD_STOP         0x30U   /* arg = 0                               */
#define COMM_CMD_RESET_ESTOP  0x31U   /* v2：解除软件急停锁存                  */
#define COMM_CMD_CONFIRM      0x32U   /* arg = 0：提交语音待确认的 FIRE        */
#define COMM_CMD_QUERY        0x40U   /* 回复是 COMM_CMD_QUERY_RESP            */
#define COMM_CMD_QUERY_RESP   0x41U   /* v2，F407 → 网关                      */
#define COMM_CMD_TELEMETRY    0x42U   /* v2，F407 → 网关，主动上报             */
#define COMM_CMD_HEARTBEAT    0x7FU   /* arg = 0                               */
#define COMM_CMD_ACK          0x80U   /* arg = 状态码                          */

/* ---- ACK 状态码 ---------------------------------------------------------- */
#define COMM_STATUS_OK           0U   /* 成功 */
#define COMM_STATUS_REJECT       1U   /* 拒绝 */
#define COMM_STATUS_NOT_READY    2U   /* 条件不满足（最常见） */
#define COMM_STATUS_BUSY         3U   /* 正忙（例如发球进行中） */
#define COMM_STATUS_ESTOP        4U   /* 急停锁存中 */
#define COMM_STATUS_OUT_OF_RANGE 5U   /* 超出范围（距离/角度/行程） */
#define COMM_STATUS_LINK_LOSS    6U   /* 链路或感知失联 */
#define COMM_STATUS_BAD_ARG      7U   /* 参数非法 */
/* The voice FIRE was accepted as a *request*, not executed: a physical CONFIRM
 * from the same source must arrive inside the confirmation window. */
#define COMM_STATUS_PENDING_CONFIRM 8U   /* 语音已受理，等物理确认键 */

/* 同一个 SEQ 在这个窗口内重复出现 = 重传，不是新命令。 */
#define COMM_DEDUP_MS       1000U

/* 帧外孤立出现这个字节 = STOP 令牌。 */
#define COMM_STOP_TOKEN     0x58U

/* ---- 解析器状态 ---------------------------------------------------------- */
#define COMM_PARSE_HUNT     0U   /* 找帧头 */
#define COMM_PARSE_HEADER   1U   /* 已见 AA，等第二个头字节 */
#define COMM_PARSE_BODY     2U   /* 正在收帧体 */

/**
 * 一帧解析结果。
 * v1 只有 4 个字段；v2 额外带 len + payload。
 * ★ arg 在 v2 里等价于 payload[0]（len>0 时），方便老代码直接读。
 */
typedef struct {
    uint8_t src;
    uint8_t seq;
    uint8_t cmd;
    uint8_t arg;                        /* v1 参数；v2 时等于 payload[0] */
    uint8_t len;                        /* v1 恒为 0                     */
    uint8_t payload[COMM_PAYLOAD_MAX];  /* v2 负载，前 len 个字节有效    */
} CommFrame_t;

/** 解析器状态。外部不要碰，交给 Comm_ParserFeedByte 维护。 */
typedef struct {
    uint8_t state;
    uint8_t version;                    /* 正在解析的帧是 1 还是 2      */
    uint8_t buf[COMM_BODY_MAX];         /* 帧体（含尾部 CRC）           */
    uint8_t need;                       /* 帧体总长（v2 收到 LEN 后才知道） */
    uint8_t idx;
} CommParser_t;

/** 去重表：每个来源各记一份（同一来源才可能"重传"）。 */
typedef struct {
    uint8_t  last_seq[COMM_SRC_COUNT];
    uint32_t last_ms[COMM_SRC_COUNT];
    bool     valid[COMM_SRC_COUNT];
} CommDedup_t;

/**
 * @brief  CRC8 计算（多项式 0x07，初值 0x00）。
 * @note   这是最经典的 CRC-8/ATM 变体，逐位算，不查表（省 ROM）。
 */
uint8_t Comm_Crc8(const uint8_t *data, uint16_t len);

/** @brief 构造一帧 v1（7 字节）。ACK 走的也是这个。 */
void Comm_BuildFrame(uint8_t src, uint8_t seq, uint8_t cmd, uint8_t arg,
                     uint8_t out[COMM_FRAME_SIZE]);

/**
 * @brief  构造一帧 v2。
 * @param  len 负载长度；超过 COMM_PAYLOAD_MAX 会被**截断**到上限
 * @return 写入 out 的字节数（6 + len + 1）
 */
uint8_t Comm_BuildFrameV2(uint8_t src, uint8_t seq, uint8_t cmd,
                          const uint8_t *payload, uint8_t len,
                          uint8_t out[COMM_FRAME_V2_MAX]);

/** @brief 清空解析器状态。 */
void Comm_ParserInit(CommParser_t *p);

/**
 * @brief  喂一个字节。
 *
 * @return true = 拼出了一帧合法帧（或者识别到 STOP 令牌）
 * @note   ★ 返回 true 时 out 会被**完整覆盖**过（先 memset 再填），
 *         所以调用方不必自己清理。
 * @note   CRC 错时不返回、也不崩溃，解析器回到 HUNT 重新找帧头。
 */
bool Comm_ParserFeedByte(CommParser_t *p, uint8_t byte, CommFrame_t *out);

/** @brief 清空去重表。 */
void Comm_DedupInit(CommDedup_t *d);

/**
 * @brief  去重检查。
 *
 * 只对一次性命令生效（见文件头第三节的白名单）。
 * 流式命令（CHASSIS_VEL）永远返回 true，永不去重。
 *
 * @return true  = 这一帧应当派发
 * @return false = 是窗口内的重传，应当回 ACK 但不再执行
 */
bool Comm_DedupCheck(CommDedup_t *d, const CommFrame_t *frame, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* COMM_PROTOCOL_H */
