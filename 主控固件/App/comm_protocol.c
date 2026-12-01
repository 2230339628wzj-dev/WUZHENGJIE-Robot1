/**
 * @file    comm_protocol.c
 * @brief   comm_protocol.h 的实现：CRC8、构帧、逐字节解析状态机、去重。
 *
 * ============================================================================
 * 一、解析器是一个三状态机
 * ============================================================================
 *
 *   HUNT ──见到 0xAA──► HEADER ──见到 0x55──► BODY（v1，收 5 字节）
 *     ▲                    │                └► BODY（v2，先收 4 字节得 LEN）
 *     │                    └─见到 0x56────────┘
 *     │
 *     └── CRC 错 / 长度非法 / 其它头字节 ── 回到 HUNT 重新找
 *
 * ★ 关键设计：**CRC 错不丢弃整段，而是回到 HUNT 重新找帧头**。
 *   这样一段线路噪声最多丢一帧，不会连锁丢掉后面的好帧。
 *
 * ============================================================================
 * 二、去重为什么按"来源"分开记
 * ============================================================================
 * 手机和手持端可能碰巧发出相同的 SEQ。如果只记一个全局 last_seq，
 * 一方的命令会把另一方正在重传的命令"去重掉"——把对方的命令吃了。
 * 所以每个 SRC 一张小表。
 */

#include "comm_protocol.h"

#include <string.h>

/**
 * @brief  CRC8 计算，多项式 0x07，初值 0x00。
 *
 * 逐位算法（不查表，省 ROM）：
 *   每处理一个字节，异或进 crc；然后重复 8 次：
 *     最高位是 1 → 左移后异或多项式 0x07
 *     最高位是 0 → 只左移
 *
 * @param data 数据首地址（NULL 时返回 0）
 * @param len  字节数
 */
uint8_t Comm_Crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;
    uint16_t i;
    uint8_t bit;

    if (data == NULL) {
        return 0U;
    }

    for (i = 0; i < len; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/**
 * @brief  构造一帧 v1（固定 7 字节）。
 *
 * 布局：AA 55 | SRC | SEQ | CMD | ARG | CRC8
 * ★ CRC 只覆盖 SRC..ARG 这 4 个字节，**不含帧头**。
 */
void Comm_BuildFrame(uint8_t src, uint8_t seq, uint8_t cmd, uint8_t arg,
                     uint8_t out[COMM_FRAME_SIZE])
{
    out[0] = COMM_HEADER_0;
    out[1] = COMM_HEADER_1;
    out[2] = src;
    out[3] = seq;
    out[4] = cmd;
    out[5] = arg;
    out[6] = Comm_Crc8(&out[2], 4U);   /* 从 SRC 起算 4 字节 */
}

/**
 * @brief  构造一帧 v2。
 *
 * 布局：AA 56 | SRC | SEQ | CMD | LEN | PAYLOAD[LEN] | CRC8
 *
 * @return 写入字节数（6 + len + 1）
 * @note   ★ len 超上限会被**截断**而不是报错。调用方应当自己保证不超，
 *         这里的截断只是防止越界写内存。
 */
uint8_t Comm_BuildFrameV2(uint8_t src, uint8_t seq, uint8_t cmd,
                          const uint8_t *payload, uint8_t len,
                          uint8_t out[COMM_FRAME_V2_MAX])
{
    uint8_t i;

    if (len > COMM_PAYLOAD_MAX) {
        len = COMM_PAYLOAD_MAX;   /* 保护 out 不被写爆 */
    }

    out[0] = COMM_HEADER_0;
    out[1] = COMM_HEADER_1_V2;
    out[2] = src;
    out[3] = seq;
    out[4] = cmd;
    out[5] = len;
    for (i = 0U; i < len; ++i) {
        out[6U + i] = (payload != NULL) ? payload[i] : 0U;
    }
    out[6U + len] = Comm_Crc8(&out[2], (uint16_t)(4U + len));

    return (uint8_t)(6U + len + 1U);
}

/** @brief 清空解析器状态（回到 HUNT）。 */
void Comm_ParserInit(CommParser_t *p)
{
    if (p != NULL) {
        memset(p, 0, sizeof(*p));
    }
}

/**
 * @brief  v1 帧收齐后：校验 CRC 并填 out。
 *
 * @return true = CRC 对，帧有效
 * @note   无论成败都先把状态置回 HUNT —— 一帧结束（无论好坏）
 *         都必须重新找帧头，否则会在半个帧里打转。
 */
static bool finish_v1(CommParser_t *p, CommFrame_t *out)
{
    /* p->buf 里现在有 SRC/SEQ/CMD/ARG（4 字节），第 5 个是 CRC */
    uint8_t crc = Comm_Crc8(p->buf, 4U);

    p->state = COMM_PARSE_HUNT;
    if (crc != p->buf[4]) {
        return false;   /* CRC 错：悄悄丢掉，回 HUNT 重新找 */
    }

    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->src = p->buf[0];
        out->seq = p->buf[1];
        out->cmd = p->buf[2];
        out->arg = p->buf[3];
        out->len = 0U;
    }
    return true;
}

/**
 * @brief  v2 帧收齐后：校验 CRC 并填 out。
 *
 * p->buf 布局：SRC | SEQ | CMD | LEN | PAYLOAD[LEN] | CRC
 *               0     1     2     3
 */
static bool finish_v2(CommParser_t *p, CommFrame_t *out)
{
    uint8_t len = p->buf[3];
    uint8_t total = (uint8_t)(4U + len + 1U);
    uint8_t crc = Comm_Crc8(p->buf, (uint16_t)(total - 1U));

    p->state = COMM_PARSE_HUNT;
    if (crc != p->buf[total - 1U]) {
        return false;
    }

    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->src = p->buf[0];
        out->seq = p->buf[1];
        out->cmd = p->buf[2];
        out->len = len;
        if (len > 0U) {
            /* arg 同时指向 payload[0]，方便"老代码只读 arg"的路径继续工作 */
            out->arg = p->buf[4];
            memcpy(out->payload, &p->buf[4], len);
        }
    }
    return true;
}

/**
 * @brief  喂一个字节进解析器。
 *
 * @return true = 拼出一帧合法帧，或识别到帧外的 STOP 令牌
 *
 * 三个状态的处理逻辑见文件头。
 */
bool Comm_ParserFeedByte(CommParser_t *p, uint8_t byte, CommFrame_t *out)
{
    if (p == NULL) {
        return false;
    }

    switch (p->state) {
    case COMM_PARSE_HUNT:
        if (byte == COMM_HEADER_0) {
            p->state = COMM_PARSE_HEADER;
        } else if (byte == COMM_STOP_TOKEN) {
            /* Bare token, not part of any frame: the gateway lost its peer. */
            /* ★ 帧外的 0x58 直接当 STOP。用来让"网关掉线"立刻停机，
             *   不必等 500 ms 失联超时。 */
            if (out != NULL) {
                memset(out, 0, sizeof(*out));
                out->src = COMM_SRC_GATEWAY;   /* 冒充网关发的，权限最低 */
                out->cmd = COMM_CMD_STOP;
            }
            return true;
        }
        break;

    case COMM_PARSE_HEADER:
        if (byte == COMM_HEADER_1) {
            p->version = 1U;   /* 见到 0x55 → v1 */
            p->idx = 0U;
            p->state = COMM_PARSE_BODY;
        } else if (byte == COMM_HEADER_1_V2) {
            p->version = 2U;   /* 见到 0x56 → v2 */
            p->idx = 0U;
            p->need = 0U;
            p->state = COMM_PARSE_BODY;
        } else if (byte != COMM_HEADER_0) {
            /* 既不是 0x55 也不是 0x56：这段不是帧头，回 HUNT。
             * 但如果这个字节本身又是 0xAA，就保持在 HEADER
             * （可能是 "AA AA 55" 这种前面多一个 AA 的情况）。 */
            p->state = COMM_PARSE_HUNT;
        }
        break;

    case COMM_PARSE_BODY:
        p->buf[p->idx++] = byte;

        if (p->version == 1U) {
            /* v1 帧体固定 5 字节：SRC SEQ CMD ARG CRC */
            if (p->idx >= 5U) {
                return finish_v1(p, out);
            }
        } else {
            /* v2：先收 4 字节，第 4 个是 LEN，据此算出总长 */
            if (p->idx == 4U) {
                if (p->buf[3] > COMM_PAYLOAD_MAX) {
                    /* Impossible length: drop and hunt for the next header. */
                    /* ★ 超长 LEN 说明这不是真帧（或线路错乱），
                     *   立刻放弃，避免按一个离谱的长度傻等后面几百字节。 */
                    p->state = COMM_PARSE_HUNT;
                    break;
                }
                p->need = (uint8_t)(4U + p->buf[3] + 1U);
            }
            if (p->need != 0U && p->idx >= p->need) {
                return finish_v2(p, out);
            }
        }
        break;

    default:
        /* 状态变量被写坏了：安全地回到 HUNT */
        p->state = COMM_PARSE_HUNT;
        break;
    }

    return false;
}

/** @brief 清空去重表。 */
void Comm_DedupInit(CommDedup_t *d)
{
    if (d != NULL) {
        memset(d, 0, sizeof(*d));
    }
}

/**
 * @brief  这条命令要不要参与去重。
 *
 * ★ 只有"有一次性副作用"的命令才需要去重：
 *   重放一次 = 多发一颗球 / 多切一次模式 / 多复位一次。
 *
 * ★ 流式命令（CHASSIS_VEL）刻意不在这里：
 *   它的全部作用就是刷新时间戳，丢掉就等于少刷一次，
 *   累积下去会误触发 200 ms 死区。
 *
 * ★ 两种 JOG 必须在这里：手持端等不到 ACK（200 ms）会用同一个 SEQ 重发，
 *   重发一次 = 俯仰再走 300 cdeg / 底盘再点动一轮。实测日志里
 *   "PJ +300" 成对出现就是这么来的。CHASSIS_JOG 虽有 400 ms 冷却，
 *   但重发落在冷却后仍会执行，同样不能放行。
 */
static bool dedup_applies(uint8_t cmd)
{
    return cmd == COMM_CMD_FIRE ||
           cmd == COMM_CMD_SET_SPIN ||
           cmd == COMM_CMD_GIMBAL_JOG ||
           cmd == COMM_CMD_CHASSIS_JOG ||
           cmd == COMM_CMD_RESET_ESTOP ||
           cmd == COMM_CMD_CONFIRM ||
           cmd == COMM_CMD_MODE_SET ||
           cmd == COMM_CMD_TABLE_ARM ||
           cmd == COMM_CMD_TARGET_SELECT ||
           cmd == COMM_CMD_DUAL_MODE ||
           cmd == COMM_CMD_SWITCH_TARGET ||
           cmd == COMM_CMD_FEED_RUN ||
           cmd == COMM_CMD_FEED_LEVEL_NUDGE ||
           cmd == COMM_CMD_LAUNCH_DUTY_NUDGE ||
           cmd == COMM_CMD_RESET_DEFAULTS;
}

/**
 * @brief  去重检查。
 *
 * 判定重复的条件（三者同时满足）：
 *   ① 这个来源之前收到过
 *   ② SEQ 与上次相同
 *   ③ 距上次不超过 COMM_DEDUP_MS（1000 ms）
 *
 * ★ 按来源分开记：手机和手持端的 SEQ 是独立的计数器，
 *   混在一起记会把对方的命令误判成重传而吃掉。
 *
 * @return true = 应当派发；false = 是重传，回 ACK 但别执行
 */
bool Comm_DedupCheck(CommDedup_t *d, const CommFrame_t *frame, uint32_t now_ms)
{
    uint8_t idx;

    if (d == NULL || frame == NULL) {
        return false;
    }

    /* 流式命令和只读命令：永不去重，直接放行 */
    if (!dedup_applies(frame->cmd)) {
        return true;
    }

    /* 非法来源（>= COMM_SRC_COUNT）：不可归因，不执行。
     * ★ 不能像旧实现那样折叠进 0 号槽：那会让一个野帧的 SEQ 占住 APP 的
     *   去重记录，把手机紧接着发来的同 SEQ 真命令当成重传吃掉。 */
    if (frame->src >= COMM_SRC_COUNT) {
        return false;
    }
    idx = frame->src;

    if (d->valid[idx] &&
        d->last_seq[idx] == frame->seq &&
        (uint32_t)(now_ms - d->last_ms[idx]) < COMM_DEDUP_MS) {
        return false; /* duplicate：窗口内的同来源同 SEQ */
    }

    /* 记下这一帧，供下次比较 */
    d->last_seq[idx] = frame->seq;
    d->last_ms[idx] = now_ms;
    d->valid[idx] = true;
    return true;
}
