/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.h
  * @brief   F407 main controller common definitions.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

void Error_Handler(void);

/* UART handles */
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;

/* Timer handles */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim9;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;

/* DMA / watchdog */
extern DMA_HandleTypeDef  hdma_usart4_rx;
extern IWDG_HandleTypeDef hiwdg;

/* E-stop input */
#define ESTOP_Pin        GPIO_PIN_7
#define ESTOP_GPIO_Port  GPIOE

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
