/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   USART/UART initialization.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "usart.h"

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;

DMA_HandleTypeDef hdma_usart4_rx;

static void uart_init(UART_HandleTypeDef *huart, USART_TypeDef *instance,
                      uint32_t baud)
{
    huart->Instance = instance;
    huart->Init.BaudRate = baud;
    huart->Init.WordLength = UART_WORDLENGTH_8B;
    huart->Init.StopBits = UART_STOPBITS_1;
    huart->Init.Parity = UART_PARITY_NONE;
    huart->Init.Mode = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(huart) != HAL_OK) {
        Error_Handler();
    }
}

void MX_USART1_UART_Init(void)
{
    uart_init(&huart1, USART1, 115200);
}

void MX_USART2_UART_Init(void)
{
    uart_init(&huart2, USART2, 115200);
}

void MX_USART3_UART_Init(void)
{
    uart_init(&huart3, USART3, 115200);
}

void MX_UART4_UART_Init(void)
{
    uart_init(&huart4, UART4, 230400);
}

void MX_UART5_UART_Init(void)
{
    uart_init(&huart5, UART5, 115200);
}
