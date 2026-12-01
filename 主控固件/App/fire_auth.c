/**
 * @file    fire_auth.c
 * @brief   fire_auth.h 的实现：来源权限表 + 待确认窗口 + 取消规则。
 *
 * ============================================================================
 * 一、只有三个状态变量
 * ============================================================================
 *   s_pending     是否有请求在等确认
 *   s_pending_src 这条请求来自哪个来源（确认必须同源才算数）
 *   s_pending_ms  请求打开的时刻（用来算 3 秒超时）
 *   s_req         请求内容（单发还是连发、几球、间隔多少）
 *
 * 没有定时器，超时是懒判定。
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 单一槽位：第二个请求覆盖第一个，不排队。
 * 2. TakeRequest 无论成功与否都清窗口，防重放。
 * 3. NoteCommand 的白名单是关键，见下面注释。
 */

#include "fire_auth.h"
#include "comm_protocol.h"
#include "robot_config.h"

#include <stddef.h>

static bool     s_pending;       /* 是否有请求在等确认 */
static uint8_t  s_pending_src;   /* 请求来源 */
static uint32_t s_pending_ms;    /* 请求打开时刻 */
static FireAuth_Request_t s_req; /* 请求内容 */

/** @brief 初始化：清空待确认槽。 */
void FireAuth_Init(uint32_t now_ms)
{
    (void)now_ms;
    s_pending = false;
    s_pending_src = 0xFFU;   /* 0xFF = 无来源 */
    s_pending_ms = 0U;
    s_req.kind = FIRE_AUTH_REQ_SHOT;
    s_req.count = 0U;
    s_req.period_ms = 0U;
}

/**
 * @brief  能否直接发射。
 * @return 只有手机(SRC=0)和台架(SRC=3)为 true。
 *
 * ★ 网关(SRC=2)永远为 false：它只是一个转发器，
 *   如果允许它发射，"谁发的"这个信息就丢了，溯源和权限都无从谈起。
 */
bool FireAuth_MayFireNow(uint8_t src)
{
    return src == COMM_SRC_APP || src == COMM_SRC_BENCH;
}

/**
 * @brief  能否发起待确认请求。
 * @return 只有语音(SRC=1)为 true。
 *
 * ★ 手机和台架不需要走这条路——它们本来就允许直接发射。
 */
bool FireAuth_CanRequest(uint8_t src)
{
    return src == COMM_SRC_VOICE;
}

/** @brief 打开待确认窗口，内容为"单发一球"。 */
void FireAuth_Pend(uint8_t src, uint32_t now_ms)
{
    FireAuth_Request_t req;

    req.kind = FIRE_AUTH_REQ_SHOT;
    req.count = 0U;
    req.period_ms = 0U;
    FireAuth_PendRequest(src, &req, now_ms);
}

/**
 * @brief  通用形式：打开（或刷新）待确认窗口。
 *
 * ★ 是"刷新"不是"排队"：
 *   A second request refreshes the window rather than queueing behind the
 *   first: there is only ever one action waiting for a confirmation.
 *   因为同一时刻只可能有一个动作在等确认，排队没有意义，
 *   还会带来"按一次确认键执行了两个动作"的风险。
 */
void FireAuth_PendRequest(uint8_t src, const FireAuth_Request_t *req,
                          uint32_t now_ms)
{
    if (req == NULL) {
        return;
    }
    s_pending = true;
    s_pending_src = src;
    s_pending_ms = now_ms;
    s_req = *req;
}

/**
 * @brief  校验并消费待确认请求。
 *
 * 两步：
 *   1. ConfirmMatches()：必须**同源**且在窗口内
 *   2. 匹配才 FireAuth_Clear() 并交出请求
 *
 * ★ 为什么来源不匹配时**保留**窗口：
 *   错误的确认不能消耗掉合法的待确认请求（例如手机端的 CONFIRM 不能顶掉
 *   语音发起的请求）；只有真正执行的那一次才清。
 *
 * ★ 拿到 true 之后，调用方必须重跑完整前置校验再发球。
 *   请求那一刻通过，不代表 3 秒后还成立（人可能走开了）。
 */
bool FireAuth_TakeRequest(uint8_t src, uint32_t now_ms,
                          FireAuth_Request_t *out)
{
    if (!FireAuth_ConfirmMatches(src, now_ms)) {
        return false;
    }
    if (out != NULL) {
        *out = s_req;
    }
    FireAuth_Clear();
    return true;
}

/** @brief 清窗口。发球开始、STOP、急停、失联、切模式都会走到这里。 */
void FireAuth_Clear(void)
{
    s_pending = false;
    s_pending_src = 0xFFU;
}

/**
 * @brief  是否还有请求在窗口内（懒判定超时）。
 *
 * 窗口长度 = ROBOT_VOICE_CONFIRM_MS（3 秒）。
 *
 * ★ 3 秒的取舍：
 *   太短——操作员来不及按确认键；
 *   太长——一个很久以前的误识别突然被确认，风险变大。
 *   3 秒大约是"听完播报 → 抬手按一下"的时间。
 */
bool FireAuth_IsPending(uint32_t now_ms)
{
    if (!s_pending) {
        return false;
    }
    if ((uint32_t)(now_ms - s_pending_ms) >= ROBOT_VOICE_CONFIRM_MS) {
        s_pending = false;   /* 超时：就地失效 */
        return false;
    }
    return true;
}

/**
 * @brief  来自这个来源的请求是否有效。
 *
 * ★ 必须**同源**：语音发起的请求，只能用语音（手持端确认键）提交。
 *   手机发的 CONFIRM 不能替语音确认——那等于绕过了"两次独立误判"的设计。
 */
bool FireAuth_ConfirmMatches(uint8_t src, uint32_t now_ms)
{
    return FireAuth_IsPending(now_ms) && (s_pending_src == src);
}

/**
 * @brief  收到一条被派发的命令，按白名单决定要不要取消待确认。
 *
 * ★ 这是整个模块最容易改错的地方，规则写在这里集中管理：
 *
 * 【不取消】HEARTBEAT / QUERY / CHASSIS_VEL
 *     The remote heartbeats every 500 ms. Treating "any other command" as a
 *     cancel would kill every request well inside its window.
 *     手持端每 500 ms 一次心跳；如果一刀切"任何命令都取消"，
 *     3 秒窗口活不过一次心跳。
 *     CHASSIS_VEL 是摇杆的连续速度流（文本链路每帧一条），操作员在瞄准
 *     时几乎一直在推摇杆——它同样必须豁免，否则确认窗永远攒不满。
 *
 * 【不取消】FIRE / CONFIRM / ACK / QUERY_RESP / TELEMETRY
 *     它们有自己的处理路径：
 *     - 真的开始发球的那条路径会自己调 FireAuth_Clear()
 *     - 一个**被拒绝**的 FIRE 不应该顺手清掉别人的待确认
 *
 * 【取消】其它一切（SET_SPIN / STOP / RESET_ESTOP / REPEAT / MODE_SET …）
 *     操作员做了别的动作，说明注意力已经转移，待确认应当作废。
 */
void FireAuth_NoteCommand(uint8_t cmd)
{
    switch (cmd) {
    case COMM_CMD_HEARTBEAT:
    case COMM_CMD_QUERY:
    case COMM_CMD_CHASSIS_VEL:
        return;

    case COMM_CMD_FIRE:
    case COMM_CMD_CONFIRM:
    case COMM_CMD_ACK:
    case COMM_CMD_QUERY_RESP:
    case COMM_CMD_TELEMETRY:
        return;

    default:
        FireAuth_Clear();
        return;
    }
}
