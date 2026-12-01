/**
 * @file    yaw_stepper.c
 * @brief   yaw_stepper.h 的实现：帧构造、回包解析、回零与到位状态机。
 *
 * ============================================================================
 * 一、本文件完全不碰硬件
 * ============================================================================
 * "怎么发出去"由外部注入一个函数指针（YawSendFn），回包从 Yaw_OnFrame()
 * 喂进来。好处是整个状态机可以脱离实机、在 PC 上跑单元测试
 * （tests/test_yaw_stepper.c 就是这样测的）。
 *
 * ============================================================================
 * 二、★★ 两套角度单位（和头文件对应，这里再强调一次）
 * ============================================================================
 *   发出去的命令：脉冲数，3200 脉冲/圈   → Yaw_DegToPulses
 *   收回来的回包：编码器计数，65536/圈   → Yaw_RawReplyDeg
 *
 *   两者差 20.48 倍。混用的话"命令 30°，读回 614°"，非常难查。
 *
 * ============================================================================
 * 三、状态机怎么判断"能发射"
 * ============================================================================
 *   Yaw_IsAtTarget() = 已回零 && 在线 && 无故障 && 稳定在窗口内满 SETTLE_MS
 *
 * 四个条件缺一不可。特别是"已回零"——驱动器掉线（急停切 VM 就是）
 * 会丢掉位置参考，此时必须把回零标记作废，等它回来重新回零。
 */

#include "yaw_stepper.h"
#include "robot_config.h"

#include <math.h>
#include <stddef.h>

/* 各种帧的长度，和手册第 5 章的字节数一一对应 */
#define YAW_POS_FRAME_LEN   13U   /* 地址+功能码+方向+转速2+加速度+脉冲4+模式+同步+校验 */
#define YAW_READ_FRAME_LEN   3U   /* 地址+功能码+校验 */
#define YAW_HOME_FRAME_LEN   5U   /* 地址+功能码+回零模式+同步+校验 */
#define YAW_STOP_FRAME_LEN   5U   /* 地址+功能码+辅助码+同步+校验 */
#define YAW_ENABLE_FRAME_LEN 6U   /* 地址+功能码+辅助码+使能+同步+校验 */
#define YAW_POS_REPLY_LEN    8U   /* 地址+功能码+符号+脉冲4+校验 */

/* ---- 运行时状态 --------------------------------------------------------- */
static YawSendFn s_send;               /* 外部注入的发送函数 */

static uint32_t  s_last_poll_ms;       /* 上次主动发"读位置"的时刻 */
static uint32_t  s_last_flags_ms;      /* 上次读状态标志（0x3B）的时刻 */
static uint32_t  s_last_reply_ms;      /* 上次收到任何回包的时刻（在线判据） */
static uint32_t  s_home_start_ms;      /* 回零开始的时刻（超时判据） */
static uint32_t  s_fault_ms;           /* 置故障的时刻（重试计时基准） */
static uint32_t  s_settle_ms;          /* 进入"误差窗口内"的时刻 */

/* 拼帧用的接收缓冲。最大帧就是读位置回复的 8 字节。 */
static uint8_t s_rx[YAW_POS_REPLY_LEN];
static uint8_t s_rx_n;                 /* 已收字节数 */
static uint8_t s_rx_need;              /* 本帧还差多少字节（收到功能码后才能确定） */

static float s_target_deg;             /* 目标角度 */
static float s_measured_deg;           /* 实测角度（来自驱动器回读） */
static bool  s_homed;                  /* 已回零 */
static bool  s_homing;                 /* 正在回零 */
static bool  s_fault;                  /* 驱动器报过故障 */
static bool  s_online;                 /* 驱动器在线 */
static bool  s_need_home;              /* 掉线恢复后需要自动重做回零 */
static bool  s_settling;               /* 正在"误差窗口内"计时 */
static bool  s_at_target;              /* 稳定保持够时间，判定到位 */
static uint8_t s_last_code;            /* 最近一次状态回包的字节（诊断用） */
static uint8_t s_last_func;            /* 上面那个回包对应的功能码（诊断用） */
static uint8_t s_flags;                /* 0x3B 状态标志（诊断用） */
static uint8_t s_home_tries;           /* 已发起的回零次数（防无限重试） */
static bool    s_home_verify_pending;   /* 收到 0x9F，等位置回读确认 */
static uint32_t s_home_verify_ms;       /* 进入位置确认的时刻 */

/* ---- 发送节流 ------------------------------------------------------------
 * ★ 驱动器把"同一突发里的两帧"当成一包，回 01 00 EE 6B（功能码 00 表示
 *   它没认出命令）。所以任何两帧之间都必须隔开至少 ROBOT_YAW_CMD_GAP_MS。
 *   主循环是 10 ms 档，这个规则实际等价于"同一拍只发一帧"。
 *   发不出去的帧不能丢：回零排队、位置帧留到下一拍补发。 */
static uint32_t s_now_ms;              /* 最近一次交给本模块的时刻 */
static uint32_t s_last_tx_ms;          /* 上一帧发出的时刻 */
static bool     s_tx_ever;             /* 是否发过帧（第一帧不受间隔限制） */
static bool     s_home_queued;         /* 回零已排到下一拍（使能先发） */
static bool     s_pos_pending;         /* 位置帧发不出去，等下一拍 */
static uint8_t  s_pos_frame[YAW_POS_FRAME_LEN];
static bool     s_stop_pending;        /* 停止帧发不出去，等下一拍 */
static uint8_t  s_stop_frame[YAW_STOP_FRAME_LEN];

/* 原始接收/发送字节捕获（诊断用）：绕开拼帧，记录线上真实内容。
 * ★ 用环形缓冲只保留**最近** YAW_CAP_LEN 个字节：驱动器上电比 F407 晚，
 *   开头那一段全是悬空噪声，只有最近一段才包含真正的收发往返。 */
static uint8_t  s_cap[YAW_CAP_LEN];
static uint32_t s_cap_total;           /* 累计收到的字节数（环形写指针） */
static uint8_t  s_cap_out[YAW_CAP_LEN];/* 取用时展开成线性顺序的副本 */
static uint8_t  s_tx_cap[YAW_CAP_LEN];
static uint32_t s_tx_total;
static uint8_t  s_tx_cap_out[YAW_CAP_LEN];

/* ---------------------------------------------------------------- 帧构造 -- */

/**
 * @brief  写一个 32 位大端整数。
 *
 * ★ ZDT 协议的多字节字段全部是**高位在前**（大端）。
 *   写成小端的话，脉冲数会变成一个天差地别的值——比如 800(0x00000320)
 *   被读成 0x20030000，电机就会疯转。
 */
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

/**
 * @brief  构造位置模式帧（13 字节）。
 *
 * 字节布局：
 *   [0] 地址
 *   [1] 0xFD 功能码
 *   [2] 方向 0=CW / 1=CCW
 *   [3..4] 转速（RPM，大端）
 *   [5] 加速度档位 0~255（0 = 直接启停，不做加减速曲线）
 *   [6..9] 脉冲数（大端，★ 3200/圈）
 *   [10] 运动模式 0/1/2
 *   [11] 同步标志 0=立即 / 1=缓存
 *   [12] 0x6B 校验
 *
 * @return 写入字节数；参数非法返回 0（调用方应当检查）
 */
uint8_t Yaw_BuildPos(uint8_t *out, uint8_t addr, bool cw, uint16_t rpm,
                     uint8_t acc, int32_t pulses, uint8_t move_mode, bool sync)
{
    if (out == NULL || rpm > 3000U || move_mode > 2U) {
        return 0U;
    }

    out[0]  = addr;
    out[1]  = YAW_ZDT_FUNC_POS;
    out[2]  = cw ? 0x00U : 0x01U;
    out[3]  = (uint8_t)(rpm >> 8);
    out[4]  = (uint8_t)rpm;
    out[5]  = acc;
    put_u32(&out[6], (uint32_t)pulses);
    out[10] = move_mode;
    out[11] = sync ? 0x01U : 0x00U;
    out[12] = YAW_ZDT_TAIL;
    return YAW_POS_FRAME_LEN;
}

/** @brief 构造读位置帧：地址 + 0x36 + 0x6B，一共 3 字节。 */
uint8_t Yaw_BuildReadPos(uint8_t *out, uint8_t addr)
{
    if (out == NULL) {
        return 0U;
    }
    out[0] = addr;
    out[1] = YAW_ZDT_FUNC_READ;
    out[2] = YAW_ZDT_TAIL;
    return YAW_READ_FRAME_LEN;
}

/** @brief 构造读状态标志帧：地址 + 0x3B + 0x6B，也是 3 字节。 */
uint8_t Yaw_BuildReadFlags(uint8_t *out, uint8_t addr)
{
    if (out == NULL) {
        return 0U;
    }
    out[0] = addr;
    out[1] = YAW_ZDT_FUNC_FLAGS;
    out[2] = YAW_ZDT_TAIL;
    return YAW_READ_FRAME_LEN;
}

/**
 * @brief  构造回零帧。
 * @param  home_mode 0 = 单圈就近（本项目用这个，因为没有机械硬限位）
 */
uint8_t Yaw_BuildHome(uint8_t *out, uint8_t addr, uint8_t home_mode, bool sync)
{
    if (out == NULL || home_mode > 5U) {
        return 0U;
    }
    out[0] = addr;
    out[1] = YAW_ZDT_FUNC_HOME;
    out[2] = home_mode;
    out[3] = sync ? 0x01U : 0x00U;
    out[4] = YAW_ZDT_TAIL;
    return YAW_HOME_FRAME_LEN;
}

/** @brief 构造立即停止帧。注意它是"停住"，不是"松开轴"。 */
uint8_t Yaw_BuildStop(uint8_t *out, uint8_t addr, bool sync)
{
    if (out == NULL) {
        return 0U;
    }
    out[0] = addr;
    out[1] = YAW_ZDT_FUNC_STOP;
    out[2] = YAW_ZDT_SUB_STOP;
    out[3] = sync ? 0x01U : 0x00U;
    out[4] = YAW_ZDT_TAIL;
    return YAW_STOP_FRAME_LEN;
}

/** @brief 构造使能帧。enable=false = 松开轴，此时可以用手拧动。 */
uint8_t Yaw_BuildEnable(uint8_t *out, uint8_t addr, bool enable, bool sync)
{
    if (out == NULL) {
        return 0U;
    }
    out[0] = addr;
    out[1] = YAW_ZDT_FUNC_ENABLE;
    out[2] = YAW_ZDT_SUB_ENABLE;
    out[3] = enable ? 0x01U : 0x00U;
    out[4] = sync ? 0x01U : 0x00U;
    out[5] = YAW_ZDT_TAIL;
    return YAW_ENABLE_FRAME_LEN;
}

/** @brief 构造设置单圈零点帧：地址|0x93|0x88|存储|0x6B。 */
uint8_t Yaw_BuildSetZero(uint8_t *out, uint8_t addr, bool store)
{
    if (out == NULL) {
        return 0U;
    }
    out[0] = addr;
    out[1] = YAW_ZDT_FUNC_SET_ZERO;
    out[2] = YAW_ZDT_SUB_SET_ZERO;
    out[3] = store ? 0x01U : 0x00U;
    out[4] = YAW_ZDT_TAIL;
    return 5U;
}

/* ------------------------------------------------------------ 单位换算 -- */

/**
 * @brief  轴角度（度）→ 脉冲数。★ 3200 脉冲/圈这一套。
 *
 * 公式：脉冲 = 角度 / 360 × STEPS_PER_REV × GEAR_RATIO
 *       90°  → 90/360 × 3200 × 1.0 = 800 脉冲
 *
 * @note   最后那个 ±0.5 是"四舍五入到最近的整数"，不是加半度。
 *         C 的 (int) 强转是向零截断，不加这半就会系统性偏小。
 */
int32_t Yaw_DegToPulses(float axis_deg)
{
    float p = axis_deg / 360.0f * (float)ROBOT_YAW_STEPS_PER_REV *
              ROBOT_YAW_GEAR_RATIO;

    return (int32_t)((p >= 0.0f) ? (p + 0.5f) : (p - 0.5f));
}

/** @brief 脉冲数 → 轴角度（度），是上面那个公式的逆运算。 */
float Yaw_PulsesToDeg(int32_t pulses)
{
    if (ROBOT_YAW_GEAR_RATIO <= 0.0f) {
        return 0.0f;   /* 防止除零；配置写错时宁可返回 0 也不要崩 */
    }
    return (float)pulses * 360.0f /
           ((float)ROBOT_YAW_STEPS_PER_REV * ROBOT_YAW_GEAR_RATIO);
}

/**
 * @brief  驱动器回读的原始编码器值 → 角度。★ 65536 计数/圈这一套。
 *
 * @param  negative 符号位
 * @param  raw      编码器计数（只取低 16 位，因为轴是单圈的）
 *
 * 换算：角度 = (raw & 0xFFFF) × 360 / 65536
 *
 * ★ 这里的 65536 和命令里的 3200 是两回事：
 *   命令里的"脉冲"是步进细分数，回读里的"计数"是磁编码器分辨率。
 *   两者相差 20.48 倍，混用会让角度整体放大 20 倍。
 *
 * ★ 最后那段折叠是为了"零点在行程中间"的安装方式：
 *   如果读出来是 190°，实际应该理解为 -170°，
 *   否则轴在零点两侧小幅摆动时，读数会在 0/360 两端来回跳，
 *   看起来像"云台在发疯"。
 */
float Yaw_RawReplyDeg(uint8_t negative, uint32_t raw)
{
    float d = (float)(raw & 0xFFFFU) * 360.0f / 65536.0f;

    if (negative != 0U) {
        d = -d;
    }
    /* Keep it inside -180..180 so a zero-at-middle axis never wraps. */
    if (d > 180.0f) {
        d -= 360.0f;
    } else if (d <= -180.0f) {
        d += 360.0f;
    }

    /* Physical-direction correction must be applied to feedback as well as
     * commands, otherwise absolute positioning compares a negated target
     * against an un-negated encoder reading. */
#if ROBOT_YAW_DIR_INVERT
    d = -d;
#endif
    return d;
}

/**
 * @brief  解析读位置回复 "地址 36 符号 脉冲(4) 6B"。
 *
 * @param  buf      帧首地址
 * @param  len      帧长度（必须 ≥ 8）
 * @param  axis_deg 输出角度，可为 NULL
 * @return true = 是一帧合法的读位置回复
 *
 * ★ 注意 byte[2] 是**符号位**，不是状态码。所以这里不能去读"状态"，
 *   也正因如此 Yaw_ParseCode 要专门把 0x36 排除掉。
 */
bool Yaw_ParsePos(const uint8_t *buf, uint16_t len, float *axis_deg)
{
    uint32_t raw;
    float motor_deg;

    if (buf == NULL || len < YAW_POS_REPLY_LEN || buf[1] != YAW_ZDT_FUNC_READ) {
        return false;
    }

    /* 脉冲字段 [3..6]，大端 */
    raw = ((uint32_t)buf[3] << 24) | ((uint32_t)buf[4] << 16) |
          ((uint32_t)buf[5] << 8) | (uint32_t)buf[6];
    motor_deg = Yaw_RawReplyDeg(buf[2], raw);

    if (axis_deg != NULL) {
        /* 减速比 = 1（直驱），这里除法其实不改变数值，但保留以便将来加减速 */
        *axis_deg = (ROBOT_YAW_GEAR_RATIO > 0.0f)
                        ? (motor_deg / ROBOT_YAW_GEAR_RATIO)
                        : motor_deg;
    }
    return true;
}

/**
 * @brief  取短回复里的状态字节。
 *
 * @return 状态字节；如果这是读位置回复（0x36）则返回 0
 *
 * ★ 为什么 0x36 要返回 0：
 *   读位置回复的 byte[2] 是符号位（0/1），不是 0x02/0xE2 这种状态码。
 *   如果不排除，负方向读数会被误判成"状态 0x01"，状态机就乱了。
 */
uint8_t Yaw_ParseCode(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len < 4U) {
        return 0U;
    }
    if (buf[1] == YAW_ZDT_FUNC_READ) {
        return 0U;        /* position reply: byte 2 is the sign, not a code */
    }
    return buf[2];
}

/* -------------------------------------------------------------- 运行时 -- */

/** @brief 距离上一帧是否已经过了最小间隔。 */
static bool yaw_gap_ok(uint32_t now_ms)
{
    return !s_tx_ever ||
           (uint32_t)(now_ms - s_last_tx_ms) >= ROBOT_YAW_CMD_GAP_MS;
}

/**
 * @brief 把一帧发出去并记录原始字节。
 * @return false = 没发（发送函数为空，或离上一帧太近）。**调用方必须决定
 *         是重试还是放弃**——静默丢掉会让"目标已设、命令没发"变成隐形故障。
 */
static bool yaw_send_at(const uint8_t *buf, uint8_t len, uint32_t now_ms)
{
    uint8_t i;

    if (s_send == NULL || len == 0U || !yaw_gap_ok(now_ms)) {
        return false;
    }
    s_send(buf, (uint16_t)len);
    s_last_tx_ms = now_ms;
    s_tx_ever = true;

    for (i = 0U; i < len; i++) {
        s_tx_cap[s_tx_total % YAW_CAP_LEN] = buf[i];
        s_tx_total++;
    }
    return true;
}

/** @brief 主动发一次"读位置"。发不出去就留到下一拍，不改轮询计时。 */
static void yaw_send_read(uint32_t now_ms)
{
    uint8_t f[YAW_READ_FRAME_LEN];

    (void)Yaw_BuildReadPos(f, ROBOT_YAW_ADDR);
    if (yaw_send_at(f, YAW_READ_FRAME_LEN, now_ms)) {
        s_last_poll_ms = now_ms;
    }
}

/**
 * @brief 发一次"使能"。
 *
 * ★ 每次自动回零之前都补发一次，是因为开机那一帧使能也可能被驱动器漏掉
 *   （它比 F407 晚醒）。轴没使能时回零命令等于空转，白白再等一个超时。
 *
 * @return false = 被间隔挡住，下一拍再试
 */
static bool yaw_send_enable(uint32_t now_ms)
{
    uint8_t f[YAW_ENABLE_FRAME_LEN];

    (void)Yaw_BuildEnable(f, ROBOT_YAW_ADDR, true, false);
    return yaw_send_at(f, YAW_ENABLE_FRAME_LEN, now_ms);
}

/**
 * @brief 主动读一次状态标志（0x3B）。
 *
 * ★ 纯诊断用途：回零被拒（EE/E2）时，要靠这个字节区分
 *   "编码器没校准"（Cal_Rdy=0）/ "编码器没就绪"（Enc_Rdy=0）/
 *   "回零进行中"（Org 位）/ "过温过流"。没有它只能瞎猜。
 */
static void yaw_send_flags(uint32_t now_ms)
{
    uint8_t f[YAW_READ_FRAME_LEN];

    (void)Yaw_BuildReadFlags(f, ROBOT_YAW_ADDR);
    if (yaw_send_at(f, YAW_READ_FRAME_LEN, now_ms)) {
        s_last_flags_ms = now_ms;
    }
}

/**
 * @brief  初始化：清状态，并主动发一次"使能"。
 *
 * ★ 使能是必须的。驱动器上电后不一定自动锁轴，不发使能的话轴是松的，
 *   后续位置命令会"发出去但没反应"（靠这个排查过很久）。
 *
 * ★ 这里**故意不直接回零**：开机瞬间驱动器还没醒，那一帧必丢。
 *   现在把 s_need_home 置真、把"上次回包时刻"推到超时之前（于是初始
 *   判为离线），等 Yaw_Task 看到驱动器真的回过话之后再发回零。
 */
void Yaw_Init(YawSendFn send, uint32_t now_ms)
{
    s_send = send;
    s_now_ms = now_ms;
    s_last_poll_ms = now_ms;
    s_last_flags_ms = now_ms;
    /* 用一个"已经超时"的初值：任何真实回包都会把在线标志翻真，
     * 这样"在线"就不再是上电就成立的假设，而是收发握手的结论。 */
    s_last_reply_ms = now_ms - ROBOT_YAW_REPLY_TIMEOUT_MS;
    s_home_start_ms = now_ms;
    s_fault_ms = now_ms;
    s_settle_ms = now_ms;
    s_last_tx_ms = now_ms;
    s_tx_ever = false;

    s_target_deg = 0.0f;
    s_measured_deg = 0.0f;
    s_homed = false;
    s_homing = false;
    s_fault = false;
    s_online = false;
    s_settling = false;
    s_at_target = false;
    s_need_home = true;     /* 上电必须回零，但等握手之后再发 */
    s_home_queued = false;
    s_pos_pending = false;
    s_stop_pending = false;
    s_last_code = 0U;
    s_last_func = 0U;
    s_flags = 0U;
    s_home_tries = 0U;
    s_home_verify_pending = false;
    s_home_verify_ms = now_ms;
    s_rx_n = 0U;
    s_rx_need = 0U;
    s_cap_total = 0U;
    s_tx_total = 0U;

    (void)yaw_send_enable(now_ms);
}

/**
 * @brief  每 10 ms 调用一次：补发、在线判据、回零超时/重试、轮询、到位判定。
 *
 * ★ 发送节流：驱动器不能接受同一突发里的两帧（实测回 01 00 EE 6B）。
 *   所以这里按"先补发 → 再回零 → 最后轮询"的优先级走，任一时刻最多
 *   发一帧；ROBOT_YAW_CMD_GAP_MS 会把同拍的第二帧挡下来，留到下拍。
 */
void Yaw_Task(uint32_t now_ms)
{
    s_now_ms = now_ms;

    /* ---- 0. 先补发上一拍没发出去的帧（停止 > 位置） ---- */
    if (s_stop_pending && yaw_send_at(s_stop_frame, YAW_STOP_FRAME_LEN, now_ms)) {
        s_stop_pending = false;
    }
    if (s_pos_pending && yaw_send_at(s_pos_frame, YAW_POS_FRAME_LEN, now_ms)) {
        s_pos_pending = false;
    }

    /* ---- 0b. 排队中的回零：使能已经先发过，隔一拍再发回零 ---- */
    if (s_home_queued && !s_homing) {
        s_home_queued = !Yaw_RequestHome(now_ms);   /* 被间隔挡住就继续排 */
    }

    /* ---- 1. 在线判据：超时没收到任何回包就算掉线 ---- */
    /* The drive answers every command; silence means it is gone. */
    s_online = ((uint32_t)(now_ms - s_last_reply_ms) <
                ROBOT_YAW_REPLY_TIMEOUT_MS);

    if (!s_online) {
        /* 驱动器掉线就意味着它的位置参考没了——急停切断 VM 时正是这样。
         * 回零标记必须跟着作废：否则它重新上电后位置是"未知"，而 F407 还
         * 以为已经回过零，"到位"就可能被误判为真。 */
        s_homed = false;
        s_at_target = false;
        s_settling = false;
        s_need_home = true;
        s_home_queued = false;
        s_home_verify_pending = false;
        s_pos_pending = false;   /* 没回零的位置指令没有意义 */
        s_home_tries = 0U;   /* 驱动器重新上电是一次全新的机会 */
    }

    /* ---- 2. 回零超时：等太久还没完成就判故障 ---- */
    if (s_homing &&
        (uint32_t)(now_ms - s_home_start_ms) > ROBOT_YAW_HOME_TIMEOUT_MS) {
        /* Homing never reported back: the axis position is unknown, so the
         * safest answer is "not usable" rather than "probably fine". */
        s_homing = false;
        s_fault = true;
        s_fault_ms = now_ms;
    }

    /* The driver said "done", but the encoder must confirm that the axis is
     * actually near zero. This rejects a drive that treats the power-on
     * position as zero and returns 0x9F without moving. */
    if (s_home_verify_pending &&
        (uint32_t)(now_ms - s_home_verify_ms) >
            ROBOT_YAW_HOME_VERIFY_TIMEOUT_MS) {
        s_home_verify_pending = false;
        s_homed = false;
        s_at_target = false;
        s_fault = true;
        s_fault_ms = now_ms;
    }

    /* ---- 3. 需要回零 / 故障自愈 ----
     * ★ 先补使能，回零排到下一拍（两帧不能挤成一包）。
     * ★ 没有重试，一次开机丢帧就会让整机永久停在"锁着当前角度、
     *   不许发射"。重试次数有上限，驱动器真有问题时不会无限驱动机械。 */
    if (s_online && !s_homing && !s_home_queued) {
        if (s_need_home) {
            if (yaw_send_enable(now_ms)) {
                s_need_home = false;
                s_home_queued = true;
            }
        } else if (s_fault &&
                   s_home_tries < ROBOT_YAW_HOME_MAX_TRIES &&
                   (uint32_t)(now_ms - s_fault_ms) >= ROBOT_YAW_HOME_RETRY_MS) {
            if (yaw_send_enable(now_ms)) {
                s_home_queued = true;   /* 回零下一拍发 */
            }
        }
    }

    /* ---- 4. 周期轮询放在最后：这一拍被上面占用了就下一拍再发 ----
     *   读位置刷新实测角度和在线状态；0x3B 只做诊断。两者都不能
     *   挤掉回零——回零要在开机后尽快完成，轮询晚 10 ms 无所谓。 */
    if ((uint32_t)(now_ms - s_last_poll_ms) >= ROBOT_YAW_READ_PERIOD_MS) {
        yaw_send_read(now_ms);
    }
    if ((uint32_t)(now_ms - s_last_flags_ms) >= ROBOT_YAW_FLAGS_PERIOD_MS) {
        yaw_send_flags(now_ms);
    }

    /* ---- 4. 到位判定：误差进窗口并持续 SETTLE_MS 才算到位 ---- */
    /* ★ 为什么要"持续"而不是"一进窗口就算"：
     *   电机路过目标点时会瞬间扫过窗口，如果立刻判到位，
     *   这时允许发射会打偏。要求稳定保持 50 ms 才能过滤掉这种瞬时穿越。 */
    if (fabsf(s_target_deg - s_measured_deg) <= ROBOT_YAW_OK_WINDOW_DEG) {
        if (!s_settling) {
            s_settling = true;
            s_settle_ms = now_ms;   /* 开始计时 */
        }
        s_at_target = (uint32_t)(now_ms - s_settle_ms) >= ROBOT_YAW_SETTLE_MS;
    } else {
        /* 一出窗口就立刻复位：中途穿越不算数 */
        s_settling = false;
        s_at_target = false;
    }
}

/**
 * @brief  逐字节拼帧。
 *
 * 驱动器回包没有长度字段，所以帧长只能靠功能码推断：
 *   功能码 0x36（读位置）→ 8 字节
 *   其它（ACL/回零/故障）→ 4 字节
 *
 * 状态机：
 *   收第 0 字节：必须是本机地址，否则丢弃（总线上可能有别的设备或噪声）
 *   收第 1 字节：功能码，据此确定帧长
 *   收后续字节：攒够 s_rx_need 个后检查末字节是不是 0x6B，
 *              是就交给 Yaw_OnFrame，然后无论对错都重新开始
 */
void Yaw_FeedByte(uint8_t byte, uint32_t now_ms)
{
    s_now_ms = now_ms;

    /* 先原样存一份，再做任何过滤。拼帧逻辑再出错也不影响这份证据。 */
    s_cap[s_cap_total % YAW_CAP_LEN] = byte;
    s_cap_total++;

    if (s_rx_n == 0U) {
        if (byte != ROBOT_YAW_ADDR) {
            return;              /* not ours (or line noise) */
        }
        s_rx[0] = byte;
        s_rx_n = 1U;
        return;
    }

    if (s_rx_n == 1U) {
        s_rx[1] = byte;
        s_rx_n = 2U;
        /* ★ 这里决定本帧有多长。搞错的话会把后面的字节也吞掉。 */
        s_rx_need = (byte == YAW_ZDT_FUNC_READ) ? YAW_POS_REPLY_LEN : 4U;
        return;
    }

    if (s_rx_n < sizeof(s_rx)) {
        s_rx[s_rx_n++] = byte;
    } else {
        /* 溢出保护：理论上不会走到，走到了说明帧长判断错了，直接重来 */
        s_rx_n = 0U;
        return;
    }

    if (s_rx_n >= s_rx_need) {
        if (s_rx[s_rx_need - 1U] == YAW_ZDT_TAIL) {
            Yaw_OnFrame(s_rx, s_rx_need, now_ms);
        }
        /* 不管校验通没通过都重新开始，避免半帧卡死状态机 */
        s_rx_n = 0U;
    }
}

/**
 * @brief  处理一个拼好的完整帧。
 *
 * 分两类：
 *   读位置回复 → 更新实测角度
 *   状态回复   → 按状态码改状态机（回零完成 / 故障 / 普通 ACK）
 */
void Yaw_OnFrame(const uint8_t *buf, uint16_t len, uint32_t now_ms)
{
    uint8_t code;
    float deg;

    if (buf == NULL || len < 3U) {
        return;
    }
    if (buf[0] != ROBOT_YAW_ADDR) {
        return;           /* someone else's reply on the bus */
    }

    s_now_ms = now_ms;    /* SetAngle/Stop 用这个时刻判断发送间隔 */

    /* 收到任何合法帧都算"驱动器还活着" */
    s_last_reply_ms = now_ms;
    s_online = true;

    /* ---- 状态标志回复（0x3B）：只记字节内容 ----
     * ★ 必须抢在状态码分派之前：这个字节里的 bit 组合可能正好等于
     *   0x9F（完成）或 0xE2（错误），不拦就会被误判成动作结果。 */
    if (buf[1] == YAW_ZDT_FUNC_FLAGS) {
        s_flags = (len >= 4U) ? buf[2] : 0U;

        /* 0x3B bit3 = Org_CF：回零失败。没有把它转成故障的话，调试行会
         * 显示 f0，但 h 一直是 0，FIRE 和偏航跟随都不会动，很难定位。 */
        if ((s_flags & 0x08U) != 0U) {
            s_homing = false;
            s_homed = false;
            s_at_target = false;
            s_settling = false;
            s_home_queued = false;
            s_home_verify_pending = false;
            s_fault = true;
            s_fault_ms = now_ms;
        }
        return;
    }

    /* ---- 读位置回复：更新实测角度，不参与状态码判断 ---- */
    if (Yaw_ParsePos(buf, len, &deg)) {
        s_measured_deg = deg;

        /* Homing isn't complete just because 0x9F arrived. Accept it only
         * after the encoder says the axis is actually at the stored zero. */
        if (s_home_verify_pending &&
            fabsf(deg) <= ROBOT_YAW_HOME_VERIFY_DEG) {
            s_home_verify_pending = false;
            s_homed = true;
            s_need_home = false;
            s_fault = false;
            s_home_tries = 0U;
            s_at_target = false;
            s_settling = false;
        }
        return;
    }

    /* ---- 其它回复：按状态字节处理 ---- */
    code = Yaw_ParseCode(buf, len);
    if (code != 0U) {
        s_last_code = code;   /* 给调试行用：0x02 正常 / 0x9F 完成 / 0xE2 拒绝 */
        s_last_func = buf[1]; /* 0xF3 使能 / 0x9A 回零 / 0xFD 位置 */
    }
    switch (code) {
    case YAW_ZDT_ACK:
        break;   /* 普通"收到"，不用做事 */

    case YAW_ZDT_AT_ZERO:    /* 回零时本来就在零点 */
    case YAW_ZDT_AT_LIMIT:   /* 限位已触发 */
    case YAW_ZDT_DONE:       /* 到位 / 回零完成 */
        /* Do not trust 0x9F by itself. A drive without a stored single-turn
         * zero may report "done" while sitting at its power-on position.
         * Ask for the encoder position; only the position reply can set
         * s_homed. */
        s_homing = false;
        s_homed = false;
        s_home_queued = false;
        s_home_verify_pending = true;
        s_home_verify_ms = now_ms;
        s_at_target = false;
        s_settling = false;
        yaw_send_read(now_ms);   /* 立刻读一次真实位置，别等下一个轮询周期 */
        break;

    case YAW_ZDT_ERR_PARAM:    /* 0xE2：条件不满足，最常见的是没上电 */
    case YAW_ZDT_ERR_FORMAT:   /* 0xEE：帧格式错（驱动器没认出命令） */
        s_fault = true;
        s_homing = false;
        s_home_queued = false;
        s_home_verify_pending = false;
        s_fault_ms = now_ms;   /* 从这里开始计时，2 s 后自动重试 */
        break;

    default:
        break;
    }
}

/**
 * @brief  命令偏航转到指定角度。
 *
 * @return true = 请求在软限位内；false = 超限（已被钳到边界）
 *
 * ★ 有几个容易误读的行为，都保持原样：
 *   1. 超限时目标会被钳到边界，但函数返回 false —— 命令仍然生效。
 *   2. **未回零或有故障时直接返回，不发帧**。这时返回值仍然是 in_limits，
 *      也就是说"没发出去"和"发了但超限"从返回值上分不出来。
 *      上层应该额外查 Yaw_IsHomed() / Yaw_HasFault()。
 *   3. 脉冲数为 0 时改成 1：驱动器会忽略零长度运动，不发就永远到不了位。
 *   4. 同一个目标角重复下发（每 10 ms 一次）**不会**清掉到位计时；
 *      只有目标真的变了才重新计。
 */
bool Yaw_SetAngleDeg(float deg)
{
    float clamped = deg;
    bool in_limits = true;
    bool same_target;
    int32_t pulses;
    bool cw;
    uint32_t mag;

    /* ---- 软限位 ---- */
    if (clamped < ROBOT_YAW_MIN_DEG) {
        clamped = ROBOT_YAW_MIN_DEG;
        in_limits = false;
    } else if (clamped > ROBOT_YAW_MAX_DEG) {
        clamped = ROBOT_YAW_MAX_DEG;
        in_limits = false;
    }

    same_target = (fabsf(clamped - s_target_deg) <= 0.01f);

    /* Absolute-from-zero positioning keeps the axis repeatable across moves;
     * without homing the zero is meaningless, so refuse rather than guess. */
    if (!s_homed || s_fault) {
        return in_limits;   /* 没回零 / 有故障：不发，宁可不动 */
    }

    /* ---- 角度换成脉冲（3200/圈那套），并把符号拆成方向和幅值 ---- */
    pulses = Yaw_DegToPulses(clamped);
#if ROBOT_YAW_DIR_INVERT
    /* Drive/axis mounted opposite to the camera bearing convention. Flip the
     * command here and the encoder reply in Yaw_RawReplyDeg(); s_target_deg
     * stays in the logical (camera) coordinate system. */
    pulses = -pulses;
#endif
    cw = (pulses >= 0);
    mag = (uint32_t)((pulses >= 0) ? pulses : -pulses);
    if (mag == 0U) {
        mag = 1U;         /* the driver ignores a zero-length move */
    }

    /* 运动模式 = 1（相对零点绝对定位）：每次都从同一个参考点算，
     * 不会因为上一次停在哪而累积误差。 */
    if (Yaw_BuildPos(s_pos_frame, ROBOT_YAW_ADDR, cw, ROBOT_YAW_RPM,
                     ROBOT_YAW_ACC, (int32_t)mag, YAW_ZDT_MOVE_ABS_ZERO,
                     false) == 0U) {
        return in_limits;
    }

    s_target_deg = clamped;
    /* ★ 目标没变就不要清到位计时。aim_control 每 10 ms 都调一次本函数，
     *   每次都清零的话 Yaw_IsAtTarget() 在瞄准判据读到它之前就已经是假，
     *   云台明明停稳了也永远"没到位"，FIRE 必然被拒。
     *   目标真的变了才重新计时。 */
    if (!same_target) {
        s_settling = false;
        s_at_target = false;
    }

    /* ★ 如果这一拍刚发过轮询，位置帧不能立刻挤上去（会被驱动器当成
     *   一包拒掉）。留着，下一拍由 Yaw_Task 补发；下一拍的新目标会覆盖它。 */
    s_pos_pending = !yaw_send_at(s_pos_frame, YAW_POS_FRAME_LEN, s_now_ms);
    return in_limits;
}

/**
 * @brief  急停：立即停住并丢弃目标。
 *
 * ★ 停止后把目标改成"当前实测角度"，这样到位判定不会因为
 *   "目标还在很远的地方"而一直为假，日志上看起来是"停在原地且到位"。
 *   注意 s_at_target 被直接置 true，但 Yaw_IsAtTarget() 还有
 *   homed/online/!fault 三个条件兜着，不会因此允许发射。
 */
void Yaw_Stop(void)
{
    (void)Yaw_BuildStop(s_stop_frame, ROBOT_YAW_ADDR, false);

    /* 停止是安全动作，但也不能和上一帧挤成一包（挤了会被拒，
     * 反而停不下来）。发不出去就留到下一拍补发。 */
    s_stop_pending = !yaw_send_at(s_stop_frame, YAW_STOP_FRAME_LEN, s_now_ms);

    s_target_deg = s_measured_deg;
    s_settling = false;
    s_at_target = true;
}

/**
 * @brief  发起回零。
 *
 * ★ 回零会先把 s_homed 清掉：在驱动器回报"完成"之前，
 *   Yaw_IsHomed() 一直是 false，FIRE 会被拒绝。这是刻意的失效安全。
 *
 * @return false = 发送函数为空，或离上一帧太近被间隔挡下。**被挡下时
 *         状态机不做任何改变**，调用方（Yaw_Task）会在下一拍重试。
 */
bool Yaw_RequestHome(uint32_t now_ms)
{
    uint8_t f[YAW_HOME_FRAME_LEN];

    if (Yaw_BuildHome(f, ROBOT_YAW_ADDR, ROBOT_YAW_HOME_MODE, false) == 0U) {
        return false;
    }
    if (!yaw_send_at(f, YAW_HOME_FRAME_LEN, now_ms)) {
        return false;
    }

    s_homing = true;
    s_homed = false;
    s_home_verify_pending = false;
    s_fault = false;
    s_need_home = false;
    s_home_start_ms = now_ms;
    if (s_home_tries < 0xFFU) {
        s_home_tries++;
    }
    return true;
}

/**
 * @brief 一次性设置单圈零点：01 93 88 01 6B。
 *
 * 只在机械中位手动摆正后调用。不要放进正常上电流程。
 */
bool Yaw_SetHomeZero(uint32_t now_ms)
{
    uint8_t f[5];

    if (Yaw_BuildSetZero(f, ROBOT_YAW_ADDR, true) == 0U) {
        return false;
    }
    if (!yaw_send_at(f, 5U, now_ms)) {
        return false;
    }

    /* The stored zero changed; any previous homing result is no longer valid. */
    s_homed = false;
    s_home_verify_pending = false;
    return true;
}

/** @brief 读目标角度（度）。 */
float Yaw_GetTargetDeg(void)
{
    return s_target_deg;
}

/** @brief 读实测角度（度）。这是驱动器回读的真实值。 */
float Yaw_GetMeasuredDeg(void)
{
    return s_measured_deg;
}

/**
 * @brief  四个条件全满足才算"到位可发射"。
 *
 *   已回零   —— 零点有意义，绝对定位才可信
 *   在线     —— 掉线时读数是陈旧的
 *   无故障   —— 驱动器报过错就不能信它的位置
 *   稳定保持 —— 不是路过目标点的瞬间
 */
bool Yaw_IsAtTarget(void)
{
    return s_homed && s_online && !s_fault && s_at_target;
}

/** @brief 是否已回零。FIRE 前置校验会查这个。 */
bool Yaw_IsHomed(void)
{
    return s_homed;
}

/** @brief 驱动器最近是否在线（直接按时间戳算，不依赖 Task 是否被调用过）。 */
bool Yaw_IsOnline(uint32_t now_ms)
{
    return ((uint32_t)(now_ms - s_last_reply_ms) < ROBOT_YAW_REPLY_TIMEOUT_MS);
}

/** @brief 驱动器是否报过故障。 */
bool Yaw_HasFault(void)
{
    return s_fault;
}

/**
 * @brief 清故障标志。
 *
 * ★ 顺手把"需要回零"也置真：驱动器报过故障之后位置参考不可信，
 *   清完必须重新回零一次才允许发射。下一次 Yaw_Task 会自己发出去。
 */
void Yaw_ClearFault(void)
{
    s_fault = false;
    s_need_home = true;
    s_home_verify_pending = false;
    s_home_tries = 0U;   /* 人工清故障 = 再给一次完整的机会 */
}

/** @brief 最近一次状态回包的字节（0 = 还没收到过）。调试行 `s%02X` 用它。 */
uint8_t Yaw_GetLastStatus(void)
{
    return s_last_code;
}

/** @brief 最近一次状态回包对应的功能码：F3 使能 / 9A 回零 / FD 位置 / 36 读。 */
uint8_t Yaw_GetLastFunc(void)
{
    return s_last_func;
}

/** @brief 最近一次 0x3B 状态标志。调试行 `t%02X` 用它。 */
uint8_t Yaw_GetFlags(void)
{
    return s_flags;
}

/** @brief 已发起的回零次数。调试行 `n%d` 用它：卡在 MAX_TRIES 就是重试用完了。 */
uint8_t Yaw_GetHomeTries(void)
{
    return s_home_tries;
}

/** @brief 原始字节捕获（诊断用）。返回最近一段字节数并给出线性副本指针。 */
uint8_t Yaw_GetCapture(const uint8_t **buf)
{
    uint8_t n = (s_cap_total > YAW_CAP_LEN) ? YAW_CAP_LEN : (uint8_t)s_cap_total;
    uint8_t i;

    for (i = 0U; i < n; i++) {
        s_cap_out[i] = s_cap[(s_cap_total - n + i) % YAW_CAP_LEN];
    }
    if (buf != NULL) {
        *buf = s_cap_out;
    }
    return n;
}

/** @brief 累计收到的字节数（环形缓冲之外的计数，用来判断链路是否真有流量）。 */
uint32_t Yaw_GetRxTotal(void)
{
    return s_cap_total;
}

/** @brief 最近一段发送字节（诊断用），用来和 Yaw_GetCapture 对比是否是回显。 */
uint8_t Yaw_GetTxCapture(const uint8_t **buf)
{
    uint8_t n = (s_tx_total > YAW_CAP_LEN) ? YAW_CAP_LEN : (uint8_t)s_tx_total;
    uint8_t i;

    for (i = 0U; i < n; i++) {
        s_tx_cap_out[i] = s_tx_cap[(s_tx_total - n + i) % YAW_CAP_LEN];
    }
    if (buf != NULL) {
        *buf = s_tx_cap_out;
    }
    return n;
}
