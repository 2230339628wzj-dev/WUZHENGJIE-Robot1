/**
 * @file    voice_frame.h
 * @brief   CI1302 module frame parser and playback request builder. Pure C.
 *
 * Wire format (115200 8N1, no checksum):
 *   AA 55 | B3 | B4 | FB
 *     B3 = 0x00  command word  -> B4 = command id
 *     B3 = 0x01..0x0A  functional word (wake, volume, ...) -> B4 = 0x00
 *     B3 = 0xFF  playback request (host -> module) -> B4 = content id
 */

#ifndef VOICE_FRAME_H
#define VOICE_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VOICE_HDR0        0xAAU
#define VOICE_HDR1        0x55U
#define VOICE_TAIL        0xFBU
#define VOICE_SIZE        5U

#define VOICE_TYPE_COMMAND 0x00U
#define VOICE_TYPE_SPEAK   0xFFU

typedef struct {
    uint8_t state;
    uint8_t f[VOICE_SIZE];
    uint8_t idx;
} VoiceParser_t;

void Voice_Init(VoiceParser_t* p);

/**
 * Feed one byte from the module.
 * @return true on a complete frame; *type and *id are then valid.
 */
bool Voice_Feed(VoiceParser_t* p, uint8_t byte, uint8_t* type, uint8_t* id);

/** @return bytes written (always VOICE_SIZE). */
uint8_t Voice_BuildSpeak(uint8_t id, uint8_t* out);

/** 被动播报触发：命令词行的接收协议 AA 55 00 <id> FB（type 仍为 0x00）。 */
uint8_t Voice_BuildReplay(uint8_t id, uint8_t* out);

#ifdef __cplusplus
}
#endif

#endif /* VOICE_FRAME_H */