/**
 * @file    voice_frame.c
 * @brief   CI1302 module frame parser. No I/O, no Arduino.
 */

#include "voice_frame.h"

#include <stddef.h>

void Voice_Init(VoiceParser_t* p)
{
    if (p == NULL) {
        return;
    }
    p->state = 0U;
    p->idx = 0U;
}

bool Voice_Feed(VoiceParser_t* p, uint8_t byte, uint8_t* type, uint8_t* id)
{
    if (p == NULL) {
        return false;
    }

    switch (p->state) {
    case 0:
        if (byte == VOICE_HDR0) {
            p->state = 1U;
        }
        break;

    case 1:
        if (byte == VOICE_HDR1) {
            p->state = 2U;
            p->idx = 0U;
        } else if (byte != VOICE_HDR0) {
            p->state = 0U;
        }
        break;

    case 2:
        p->f[p->idx++] = byte;
        if (p->idx >= VOICE_SIZE - 2U) {   /* B3, B4, FB */
            p->state = 0U;
            if (p->f[2] == VOICE_TAIL) {
                if (type != NULL) {
                    *type = p->f[0];
                }
                if (id != NULL) {
                    *id = p->f[1];
                }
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

uint8_t Voice_BuildSpeak(uint8_t id, uint8_t* out)
{
    out[0] = VOICE_HDR0;
    out[1] = VOICE_HDR1;
    out[2] = VOICE_TYPE_SPEAK;
    out[3] = id;
    out[4] = VOICE_TAIL;
    return VOICE_SIZE;
}

uint8_t Voice_BuildReplay(uint8_t id, uint8_t* out)
{
    /* 命令词行为被动播报时，词表的「接收协议」就是 AA 55 00 <id> FB。 */
    out[0] = VOICE_HDR0;
    out[1] = VOICE_HDR1;
    out[2] = VOICE_TYPE_COMMAND;
    out[3] = id;
    out[4] = VOICE_TAIL;
    return VOICE_SIZE;
}