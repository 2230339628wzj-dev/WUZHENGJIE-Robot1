#ifndef STUB_BSP_H
#define STUB_BSP_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_pwm.h"
#include "bsp_gpio.h"
#include "bsp_encoder.h"
#include "bsp_uart.h"

extern uint16_t g_pwm_duty[BSP_PWM_COUNT];
extern uint16_t g_servo_us[BSP_PWM_COUNT];
extern uint32_t g_servo_writes;
extern uint16_t g_pwm_raw[4];
extern uint8_t  g_launcher_dir[5][2];
extern uint8_t  g_pusher_dir[2];
extern uint8_t  g_feeder_dir[2];
extern bool     g_estop;
extern int16_t  g_enc_left;
extern int16_t  g_enc_right;

void stub_bsp_reset(void);

/* 往 BSP_UART_ESP32 的接收缓冲里塞字节，供 Comm_Poll 等上层解析。
 * 缓冲区是小的环形队列（256 B），溢出直接丢新数据。 */
void stub_uart_rx_push(const uint8_t *data, uint16_t len);
void stub_uart_rx_clear(void);

#endif
