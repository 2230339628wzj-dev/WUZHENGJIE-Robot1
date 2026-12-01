/**
 * @file    fire_auth.h
 * @brief   发射来源权限 + 语音二次确认窗口。
 *
 * ============================================================================
 * 一、★★ 四种来源，权限完全不同
 * ============================================================================
 *   来源            代码常量                能否直接发射
 *   ------------    ----------------------  ----------------------------------
 *   SRC=0 手机      COMM_SRC_APP            ✅ 直接发射（行为与省赛一致）
 *   SRC=1 语音      COMM_SRC_VOICE          ❌ **只能发起请求**，需物理确认键
 *   SRC=2 网关      COMM_SRC_GATEWAY        ❌ 永远不发射（它只是转发器）
 *   SRC=3 台架工具  COMM_SRC_BENCH          ✅ 直接发射（调试用）
 *
 * ============================================================================
 * 二、★★ 语音为什么要"两次确认"
 * ============================================================================
 * 语音识别会误触发（环境噪声、相似发音），物理按键也会误触。
 * 这两件事**必须同时发生**，才可能真的打出一球：
 *
 *   ① 说"发射" → 模块识别 → 手持端发 FIRE(SRC=1)
 *        └→ 固件**不发射**，只打开一个 3 秒窗口，回 PENDING_CONFIRM
 *   ② 操作员按下手持端的物理确认键 → 发 CONFIRM(SRC=1)
 *        └→ 固件重跑一遍完整前置校验，通过才真正发球
 *
 * 单靠语音误识别打不出球；单靠按键误触也打不出球。
 *
 * ============================================================================
 * 三、★ 窗口什么时候被清掉（这条规则很微妙）
 * ============================================================================
 * 白名单思路：**只有白名单之外**的命令才取消待确认。
 *
 *   不取消：HEARTBEAT（手持端每 500 ms 发一次！）
 *           QUERY / ACK / QUERY_RESP / TELEMETRY
 *           FIRE / CONFIRM（它们有自己的处理路径）
 *   取消：  SET_SPIN、STOP、RESET_ESTOP、REPEAT、切模式…… 其余全部
 *
 * ★ 为什么心跳必须豁免：
 *   手持端每 500 ms 发一次心跳。如果"任何其它命令都取消"，
 *   待确认窗口连 500 ms 都活不过，语音确认永远来不及按。
 *
 * ★ 为什么 FIRE 也豁免：
 *   手机发一球（SRC=0）时，实际开始发球的那条路径会自己调 FireAuth_Clear()。
 *   如果 FIRE 无差别取消，那么一个**被拒绝**的 FIRE 也会把语音待确认清掉，
 *   这显然不对。
 *
 * ★ 另一个隐蔽的坑：任何 FireSeq_Start() 都必须清待确认。
 *   否则"手机先发一球、语音确认在那球结束后才落地"会造成多发一颗。
 *
 * ============================================================================
 * 四、注意点
 * ============================================================================
 * 1. 窗口是"刷新"而不是"排队"：只有**一个**待确认槽，新请求覆盖旧的。
 * 2. CONFIRM 必须来自**同一来源**才算数（语音请求只能用语音确认键提交）。
 * 3. FireAuth_TakeRequest() 无论成功失败都会清窗口，防止重放。
 * 4. 超时是懒判定，在 IsPending/ConfirmMatches 被调用时才算。
 * 5. 本模块纯状态机，无硬件依赖，主机测试可完全覆盖。
 */

#ifndef FIRE_AUTH_H
#define FIRE_AUTH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 待确认请求的类型（0x13 连发已拒绝，只剩单发）。 */
#define FIRE_AUTH_REQ_SHOT    0U

/** 确认之后到底要执行什么动作。 */
typedef struct {
    uint8_t  kind;        /* FIRE_AUTH_REQ_SHOT */
    uint8_t  count;       /* 保留字段，恒 0 */
    uint16_t period_ms;   /* 保留字段，恒 0 */
} FireAuth_Request_t;

/** @brief 初始化：清空待确认槽。 */
void FireAuth_Init(uint32_t now_ms);

/**
 * @brief  这个来源能直接发射吗？
 * @return true 仅对 SRC=0（手机）和 SRC=3（台架）
 */
bool FireAuth_MayFireNow(uint8_t src);

/**
 * @brief  这个来源能"发起请求"吗？
 * @return true 仅对 SRC=1（语音）
 */
bool FireAuth_CanRequest(uint8_t src);

/** @brief 打开（或刷新）待确认窗口，请求内容为"单发一球"。 */
void FireAuth_Pend(uint8_t src, uint32_t now_ms);

/**
 * @brief  上面函数的通用形式。
 * @note   ★ 只有**一个**待确认槽。第二个请求会覆盖第一个，
 *         不是排队。因为同一时刻只可能有一个动作在等确认。
 */
void FireAuth_PendRequest(uint8_t src, const FireAuth_Request_t *req,
                          uint32_t now_ms);

/** @brief 来自这个来源的请求是否还在窗口内且未过期。 */
bool FireAuth_ConfirmMatches(uint8_t src, uint32_t now_ms);

/**
 * @brief  校验并**消费**待确认请求。
 *
 * @param  out 取到的请求内容（可为 NULL）
 * @return true = 存在一个来自该来源的有效请求，且已被消费
 *
 * @note   ★ 无论成功失败窗口都会被清，所以 CONFIRM 不可能被重放。
 * @note   拿到 true 之后调用方还要**重跑一遍完整前置校验**——
 *         请求那一刻通过不代表现在还能打（人可能已经走开）。
 */
bool FireAuth_TakeRequest(uint8_t src, uint32_t now_ms, FireAuth_Request_t *out);

/** @brief 是否还有请求在窗口内（懒判定超时）。 */
bool FireAuth_IsPending(uint32_t now_ms);

/**
 * @brief  清掉窗口。
 * @note   触发时机：一次发球真的开始了、STOP 到达、急停、失联、模式切换。
 */
void FireAuth_Clear(void);

/**
 * @brief  ★ 把每一条被派发的命令都喂进来，取消规则集中在这一个函数里。
 *
 * 白名单（**不取消**）：HEARTBEAT、QUERY、FIRE、CONFIRM、ACK、
 *                       QUERY_RESP、TELEMETRY
 * 其它命令一律取消待确认。
 *
 * @param cmd 命令码（COMM_CMD_*）
 */
void FireAuth_NoteCommand(uint8_t cmd);

#ifdef __cplusplus
}
#endif

#endif /* FIRE_AUTH_H */
