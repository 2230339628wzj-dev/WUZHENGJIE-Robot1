/**
 * @file    bsp_encoder.c
 * @brief   bsp_encoder.h 的实现：启动编码器模式 + 读后清零。
 *
 * 硬件由 CubeMX 配好（Core/Src/tim.c）：
 *   TIM2  编码器模式 TI1，PSC=0，ARR=65535，CH1/CH2 = PA0/PA1
 *   TIM4  编码器模式 TI1，PSC=0，ARR=65535，CH1/CH2 = PB6/PB7
 *
 * 本文件只做三件事：启动、读、清零。没有滤波、没有换算、没有方向修正。
 * 换算成"每秒多少米"是 App/chassis_at8236.c 的事。
 */

#include "bsp_encoder.h"
#include "main.h"

extern TIM_HandleTypeDef htim2;   /* 左编码器 */
extern TIM_HandleTypeDef htim4;   /* 右编码器 */

/**
 * @brief  启动两路编码器并把计数器归零。
 *
 * TIM_CHANNEL_ALL 表示两路输入捕获都使能（A 相计边沿、B 相判方向），
 * 少一路就分不出正反转。
 */
void BSP_Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    /* 上电从 0 起算。不清零的话，计数器可能停在任意值上，
     * 第一次读回来的增量就是无意义的。 */
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
}

/**
 * @brief  读左编码器增量并清零。
 *
 * ★ 为什么要强转 int16_t：
 *   硬件计数器是 16 位的无符号值 0~65535。电机正转时它会 0,1,2,...
 *   涨到 65535 再回到 0；反转时从 0 掉到 65535 再递减。
 *   直接按 int16_t 解释这段二进制，正向超过 32767 会变成负数、
 *   反向越过 0 会变成正数，但只要"一个周期内的真实增量"在
 *   ±32767 之内，补码回绕后的结果恰好就是正确的有符号增量。
 *
 *   本项目读取周期是 10 ms，电机转速远达不到 32767 counts/10ms，
 *   所以这个假设是安全的。如果以后把读取周期放到几百毫秒，
 *   就需要改成 32 位累计计数。
 */
int16_t BSP_Encoder_ReadLeft(void)
{
    int16_t count = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
    __HAL_TIM_SET_COUNTER(&htim2, 0);   /* 读后清零：下次只算新增量 */
    return count;
}

/**
 * @brief  读右编码器增量并清零。
 * @note   语义与 BSP_Encoder_ReadLeft 完全相同，只是换到 TIM4。
 */
int16_t BSP_Encoder_ReadRight(void)
{
    int16_t count = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    return count;
}
