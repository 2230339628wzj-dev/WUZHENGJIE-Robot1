/**
 * @file    ican_frame.c
 * @brief   F407 v1 frame build and ACK parsing. No I/O, no Arduino.
 */

#include "ican_frame.h"

#include <stddef.h>

uint8_t Ican_Crc8(const uint8_t* d, uint16_t n)
{
    uint8_t crc = 0x00U;
    uint16_t i;
    uint8_t b;

    if (d == NULL) {
        return 0U;
    }
    for (i = 0U; i < n; ++i) {
        crc ^= d[i];
        for (b = 0U; b < 8U; ++b) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t Ican_BuildV1(uint8_t src, uint8_t seq, uint8_t cmd, uint8_t arg,
                     uint8_t* out)
{
    out[0] = ICAN_HDR0;
    out[1] = ICAN_HDR1;
    out[2] = src;
    out[3] = seq;
    out[4] = cmd;
    out[5] = arg;
    out[6] = Ican_Crc8(&out[2], 4U);
    return ICAN_V1_SIZE;
}

uint8_t Ican_BuildV2(uint8_t src, uint8_t seq, uint8_t cmd,
                     const uint8_t* payload, uint8_t len, uint8_t* out)
{
    uint8_t i;

    if (len > ICAN_PAYLOAD_MAX) {
        len = ICAN_PAYLOAD_MAX;
    }

    out[0] = ICAN_HDR0;
    out[1] = ICAN_HDR1_V2;
    out[2] = src;
    out[3] = seq;
    out[4] = cmd;
    out[5] = len;
    for (i = 0U; i < len; ++i) {
        out[6U + i] = (payload != NULL) ? payload[i] : 0U;
    }
    out[6U + len] = Ican_Crc8(&out[2], (uint16_t)(4U + len));
    return (uint8_t)(6U + len + 1U);
}

void IcanAck_Init(IcanAckParser_t* p)
{
    if (p == NULL) {
        return;
    }
    p->state = 0U;
    p->idx = 0U;
    p->cmd = 0U;
    p->src = 0U;
    p->seq = 0U;
    p->status = 0U;
}

bool IcanAck_Feed(IcanAckParser_t* p, uint8_t byte)
{
    if (p == NULL) {
        return false;
    }

    switch (p->state) {
    case 0:   /* hunt for the first header byte */
        if (byte == ICAN_HDR0) {
            p->state = 1U;
        }
        break;

    case 1:
        if (byte == ICAN_HDR1) {
            p->state = 2U;
            p->idx = 0U;
        } else if (byte != ICAN_HDR0) {
            p->state = 0U;
        }
        break;

    case 2:
        p->buf[p->idx++] = byte;
        if (p->idx >= 5U) {
            p->state = 0U;
            if (Ican_Crc8(p->buf, 4U) == p->buf[4] &&
                (p->buf[2] == ICAN_CMD_ACK ||
                 p->buf[2] == ICAN_CMD_PHONE_EVENT)) {
                p->cmd = p->buf[2];
                p->src = p->buf[0];
                p->seq = p->buf[1];
                p->status = p->buf[3];
                return true;
            }
        }
        break;

    default:
        p->state = 0U;
        break;
    }

    return false;
}