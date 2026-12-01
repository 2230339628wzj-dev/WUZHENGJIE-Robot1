/**
 * @file    ican_frame.h
 * @brief   F407 v1 frame build and ACK parsing. Pure C, no Arduino deps.
 */

#ifndef ICAN_FRAME_H
#define ICAN_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ICAN_HDR0        0xAAU
#define ICAN_HDR1        0x55U
#define ICAN_HDR1_V2     0x56U
#define ICAN_V1_SIZE     7U
#define ICAN_PAYLOAD_MAX 24U
#define ICAN_V2_MAX      (6U + ICAN_PAYLOAD_MAX + 1U)

#define ICAN_SRC_VOICE   1U

#define ICAN_CMD_SET_SPIN     0x10U
#define ICAN_CMD_CHASSIS_JOG  0x06U   /* v2: int16 left_mmps, int16 right_mmps, u8 dur_100ms */
#define ICAN_CMD_GIMBAL_JOG   0x05U   /* v2: int16 yaw_cdeg, int16 pitch_cdeg */
#define ICAN_CMD_LAUNCH_DUTY  0x11U
#define ICAN_CMD_FEED_RATE    0x12U
#define ICAN_CMD_REPEAT       0x13U
#define ICAN_CMD_DUAL_MODE    0x15U   /* arg: 1 dual pupil, 0 single */
#define ICAN_CMD_SWITCH_TARGET 0x16U  /* arg: 0; "换人", meaning depends on mode */
#define ICAN_CMD_FEED_RUN     0x17U   /* arg: 1 start feed/push, 0 stop (legacy) */
#define ICAN_CMD_FEED_LEVEL_NUDGE  0x18U /* v2: int16 percent delta of feed level */
#define ICAN_CMD_LAUNCH_DUTY_NUDGE 0x19U /* v2: int16 permille offset delta */
#define ICAN_CMD_RESET_DEFAULTS 0x1AU /* arg: 0; reset params, no motor start/stop */
#define ICAN_CMD_FIRE         0x20U
#define ICAN_CMD_STOP         0x30U
#define ICAN_CMD_CONFIRM      0x32U
#define ICAN_CMD_HEARTBEAT    0x7FU
#define ICAN_CMD_ACK          0x80U
/* A -> B 私有控制帧（不上 F407 线）：arg=1 表示手机已连上网关。
 * 和 ACK 同为 v1 七字节，解析器两种都收，用 cmd 字段区分。 */
#define ICAN_CMD_PHONE_EVENT  0x7EU

#define ICAN_STATUS_OK              0U
#define ICAN_STATUS_REJECT          1U
#define ICAN_STATUS_NOT_READY       2U
#define ICAN_STATUS_BUSY            3U
#define ICAN_STATUS_ESTOP           4U
#define ICAN_STATUS_OUT_OF_RANGE    5U
#define ICAN_STATUS_LINK_LOSS       6U
#define ICAN_STATUS_BAD_ARG         7U
#define ICAN_STATUS_PENDING_CONFIRM 8U

uint8_t Ican_Crc8(const uint8_t* d, uint16_t n);

/** @return bytes written (always ICAN_V1_SIZE). out must hold that many. */
uint8_t Ican_BuildV1(uint8_t src, uint8_t seq, uint8_t cmd, uint8_t arg,
                     uint8_t* out);

/** @return bytes written (6 + len + 1). out must hold ICAN_V2_MAX. */
uint8_t Ican_BuildV2(uint8_t src, uint8_t seq, uint8_t cmd,
                     const uint8_t* payload, uint8_t len, uint8_t* out);

typedef struct {
    uint8_t state;
    uint8_t buf[5];
    uint8_t idx;
    uint8_t cmd;      /* 0x80 = ACK，0x7E = 手机连接事件 */
    uint8_t src;
    uint8_t seq;
    uint8_t status;
} IcanAckParser_t;

void IcanAck_Init(IcanAckParser_t* p);

/**
 * Feed one byte from the gateway.
 * @return true when a CRC-valid ACK (0x80) or phone event (0x7E) arrived;
 *         read cmd/src/seq/status from p. The caller decides what to do.
 */
bool IcanAck_Feed(IcanAckParser_t* p, uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif /* ICAN_FRAME_H */