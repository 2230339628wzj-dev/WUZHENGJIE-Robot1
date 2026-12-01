/**
 * @file    fire_seq.c
 * @brief   fire_seq.h 的实现：一次发球的状态机。
 *
 * ============================================================================
 * 一、本模块**不驱动供弹/推球电机**
 * ============================================================================
 * 两路送球电机由刚性管道连在一起，必须同启同停，唯一的启停入口是
 * feed_run.c。这里只负责"一次发射窗口"：
 *   - 300 ms 前置等待后检查摩擦轮是否到速；
 *   - 维护 s_active / s_aborted，供连发调度判断这一球成功还是放弃。
 *
 * 状态机只有两个阶段：
 *
 *   阶段 A（s_push_started == false）
 *       等三件事之一：
 *         a) 还没到 300 ms              → 继续等
 *         b) 到了 300 ms 且轮到速        → 进阶段 B
 *         c) 到了 300+800 ms 还没到速    → 中止
 *
 *   阶段 B（s_push_started == true）
 *       推球窗口计时，到点 → 结束（不改动任何电机）
 *
 * 任何阶段遇到急停 → 立即中止。
 *
 * ============================================================================
 * 二、注意点
 * ============================================================================
 * 1. 中止（abort）和正常结束的区别只体现在 s_aborted 上，
 *    连发调度靠 s_aborted 决定要不要继续。
 * 2. 发射前的目标复查不在这里，由 app_main 的 app_feed_wait_task 在启动
 *    送球前重跑 app_fire_precheck()。
 * 3. 送球两路的实际动作（正转/停止）完全由 feed_run.c 决定，
 *    FIRE 命令不再改变它们的占空比。
 */

#include "fire_seq.h"

#include <stddef.h>
#include "launcher_tb6612.h"
#include "robot_config.h"
#include "safety.h"

/* ---- 状态 ---------------------------------------------------------------- */
static bool s_active;        /* 有一次发球正在进行 */
static bool s_push_started;  /* 已经进入"推球"阶段 */
static bool s_aborted;       /* 上一球是否中途放弃（没推球） */
static uint32_t s_start_ms;  /* 本次发球开始的时刻 */
static uint32_t s_push_ms;   /* 推球窗口开始的时刻 */

/* ---- 推球窗口时长（旧接口保留，0x12 FEED_RATE 已不再从命令路径调用） ----- */
static uint16_t s_push_len_ms = ROBOT_PUSH_MS;

/** @brief 初始化：清状态。 */
void FireSeq_Init(void)
{
    s_active = false;
    s_push_started = false;
    s_aborted = false;
    s_start_ms = 0U;
    s_push_ms = 0U;
    s_push_len_ms = ROBOT_PUSH_MS;
}

/**
 * @brief  开始一次发球窗口：不启动任何电机。
 * @return false = 已有发球在跑
 */
bool FireSeq_Start(uint32_t now_ms)
{
    if (s_active) {
        return false;   /* 一次只能有一个 */
    }

    s_active = true;
    s_push_started = false;
    s_aborted = false;   /* 新的一球，清掉上次的放弃标记 */
    s_start_ms = now_ms;
    s_push_ms = 0U;
    return true;
}

/**
 * @brief  立即结束本次窗口，并清掉运行标志。
 * @note   不改动供弹/推球电机 —— 它们归 feed_run.c 管。
 *         不清 s_aborted —— 那是给连发调度看的"这一球是否失败"，
 *         由调用方在调用 Stop 之前自己置位。
 */
void FireSeq_Stop(void)
{
    s_active = false;
    s_push_started = false;
}

/**
 * @brief  每 10 ms 推进一次发球时序。
 *
 * 代码结构就是两个阶段，见文件头的说明。
 */
void FireSeq_Task(uint32_t now_ms)
{
    uint32_t elapsed;

    if (!s_active) {
        return;
    }

    /* ---- 任何阶段遇到急停都立即中止 ---- */
    if (Safety_IsEstop()) {
        s_aborted = true;
        FireSeq_Stop();
        return;
    }

    /* ================= 阶段 A：等前置时间与摩擦轮到速 ================= */
    if (!s_push_started) {
        elapsed = now_ms - s_start_ms;

        /* 前置时间（300 ms）还没到：继续等 */
        if (elapsed < ROBOT_FEEDER_PRE_MS) {
            return;
        }

        /* 到了 300 ms，检查摩擦轮是否真的到速了 */
        if (Launcher_IsReady(now_ms)) {
            s_push_started = true;
            s_push_ms = now_ms;
            return;
        }

        /* 等了 ARM_TIMEOUT（800 ms）还没到速：放弃 */
        if (elapsed >= (ROBOT_FEEDER_PRE_MS + ROBOT_FIRE_ARM_TIMEOUT_MS)) {
            s_aborted = true;
            FireSeq_Stop();
        }
        return;
    }

    /* ================= 阶段 B：推球窗口到点，结束 ================= */
    if ((uint32_t)(now_ms - s_push_ms) >= s_push_len_ms) {
        FireSeq_Stop();   /* 正常结束，s_aborted 保持 false */
    }
}

/** @brief 是否有发球正在进行。 */
bool FireSeq_IsActive(void)
{
    return s_active;
}

/** @brief 上一次发球是否没把球推出去就结束了（超时或前置校验失败）。 */
bool FireSeq_LastAborted(void)
{
    return s_aborted;
}
