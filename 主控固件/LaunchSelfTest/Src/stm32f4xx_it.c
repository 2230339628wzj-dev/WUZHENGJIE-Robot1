/**
 * @file    stm32f4xx_it.c
 * @brief   自检工程只保留 SysTick 与 HardFault。
 */

#include "main.h"

void SysTick_Handler(void)
{
    HAL_IncTick();
    HAL_SYSTICK_IRQHandler();
}

void HardFault_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
