/**
 * @file    launch_mode.h
 * @brief   整机工作模式（对人 / 对台）以及"对台模式"的两步授权。
 *
 * ============================================================================
 * 一、两种模式
 * ============================================================================
 *   LAUNCH_MODE_PERSON   对人发射（上电默认）
 *        目标来源：K230 认人 + 雷达测距
 *        用途：练反应，瞄准点可以刻意偏离人的可及范围
 *
 *   LAUNCH_MODE_TABLE    对乒乓球台发球
 *        目标来源：台面落点（需要实测弹道表）
 *        用途：多球陪练
 *
 * ★ 上电默认 PERSON。这是刻意的：手机 App 如果压根不知道"模式"这回事，
 *   行为和以前完全一样，不会因为升级固件就变。
 *
 * ============================================================================
 * 二、★★ 对台模式必须两步：先切模式，再 ARM
 * ============================================================================
 *   切模式（MODE_SET）  → 只改变"瞄准逻辑和弹道求解"，**不会出球**
 *   ARM                → 才真正允许发球
 *   ARM 超时           → 10 秒内没有发球就自动失效
 *   每次发球后顺延      → RefreshArm()，让一轮连发不会被从中间掐断
 *
 * 这套设计的意义：
 *   评委在展台随手拨开关，最坏的结果也只是**云台动一下**，绝不会出球。
 *   而且"模式是真的"这件事可以被亲手验证——拨过去、按 ARM、才发球。
 *
 * ============================================================================
 * 三、注意点
 * ============================================================================
 * 1. **任何模式切换都会立刻取消 ARM**。切回来再切过去也得重新 ARM。
 * 2. ARM 超时是"懒判定"：只在 LaunchMode_IsArmed() 被调用时才检查，
 *    没有后台定时器。所以不调用它的地方不会感知到超时——
 *    但也正因为如此，任何判断"能不能发球"的地方都必须走
 *    LaunchMode_FirePermitted()，不能自己缓存模式。
 * 3. LaunchMode_Set() 返回的是协议状态码（COMM_STATUS_*），
 *    由命令派发层直接回给上位机。
 * 4. 本模块不含任何硬件操作，主机测试可完全覆盖。
 */

#ifndef LAUNCH_MODE_H
#define LAUNCH_MODE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 工作模式。 */
typedef enum {
    LAUNCH_MODE_PERSON = 0,   /* 对人发射（上电默认） */
    LAUNCH_MODE_TABLE  = 1,   /* 对乒乓球台发球 */
    LAUNCH_MODE_COUNT         /* 模式总数，仅用于计数 */
} LaunchMode_t;

/** @brief 初始化：固定进入 PERSON 模式，未 ARM。 */
void LaunchMode_Init(uint32_t now_ms);

/** @brief 读当前模式。 */
LaunchMode_t LaunchMode_Get(void);

/**
 * @brief  切换模式。
 *
 * @return COMM_STATUS_OK      = 已切换（或本来就是这个模式）
 * @return COMM_STATUS_BAD_ARG = 模式号非法
 *
 * @note   ★ 切换成功后会**无条件取消 ARM**，即使是从 TABLE 切到 TABLE 的
 *         相邻状态也一样。想发球必须重新 ARM。
 */
uint8_t LaunchMode_Set(LaunchMode_t mode, uint32_t now_ms);

/**
 * @brief  对台模式的两步授权第一步。
 * @return false = 当前不是 TABLE 模式（对人模式不需要 ARM）
 */
bool LaunchMode_Arm(uint32_t now_ms);

/** @brief 取消授权。切模式、急停、STOP 都会走到这里。 */
void LaunchMode_Disarm(void);

/**
 * @brief  当前是否处于"已授权且未超时"状态。
 * @note   超时在这里**懒判定**并顺手清掉 s_armed。
 */
bool LaunchMode_IsArmed(uint32_t now_ms);

/**
 * @brief  发完一球后把超时时间往后推。
 * @note   只在已经 ARM 的状态下有效，用来避免连发跑到一半被超时掐断。
 */
void LaunchMode_RefreshArm(uint32_t now_ms);

/**
 * @brief  现在允许请求发球吗？
 *
 *   PERSON 模式 → 永远 true（其余安全条件在别处检查）
 *   TABLE  模式 → 只有 ARM 且未超时才 true
 *
 * @note   ★ 这是"模式层面"的闸门，不是完整的发射校验。
 *         完整校验还要查急停、目标、云台到位、链路、弹道。
 */
bool LaunchMode_FirePermitted(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* LAUNCH_MODE_H */
