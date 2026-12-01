#include "stub_bsp.h"

#include <string.h>

uint16_t g_pwm_duty[BSP_PWM_COUNT];
uint16_t g_servo_us[BSP_PWM_COUNT];
uint32_t g_servo_writes;
uint16_t g_pwm_raw[4];
uint8_t  g_launcher_dir[5][2];
uint8_t  g_pusher_dir[2];
uint8_t  g_feeder_dir[2];
bool     g_estop;
int16_t  g_enc_left;
int16_t  g_enc_right;

#define STUB_UART_RX_MAX 256U
static uint8_t  s_uart_rx[STUB_UART_RX_MAX];
static uint16_t s_uart_rx_head;   /* 写入位置 */
static uint16_t s_uart_rx_tail;   /* 读取位置 */

void stub_uart_rx_clear(void)
{
    s_uart_rx_head = 0U;
    s_uart_rx_tail = 0U;
}

void stub_uart_rx_push(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    for (i = 0U; i < len; ++i) {
        uint16_t next = (uint16_t)((s_uart_rx_head + 1U) % STUB_UART_RX_MAX);
        if (next == s_uart_rx_tail) {
            return;   /* 满了：丢后面的字节 */
        }
        s_uart_rx[s_uart_rx_head] = data[i];
        s_uart_rx_head = next;
    }
}

void stub_bsp_reset(void)
{
    memset(g_pwm_duty, 0, sizeof(g_pwm_duty));
    memset(g_servo_us, 0, sizeof(g_servo_us));
    g_servo_writes = 0;
    memset(g_pwm_raw, 0, sizeof(g_pwm_raw));
    memset(g_launcher_dir, 0, sizeof(g_launcher_dir));
    memset(g_pusher_dir, 0, sizeof(g_pusher_dir));
    memset(g_feeder_dir, 0, sizeof(g_feeder_dir));
    g_estop = false;
    g_enc_left = 0;
    g_enc_right = 0;
    stub_uart_rx_clear();
}

void BSP_PWM_Init(void) {}
void BSP_PWM_SetDuty(BSP_PwmChannel_t ch, uint16_t duty_permille)
{
    if (ch < BSP_PWM_COUNT) {
        g_pwm_duty[ch] = duty_permille;
    }
}
void BSP_PWM_SetTrackRaw(BSP_PwmChannel_t ch, uint16_t ccr)
{
    uint8_t idx = 0xFFU;
    if (ch == BSP_PWM_TRACK_L_IN1) idx = 0U;
    else if (ch == BSP_PWM_TRACK_L_IN2) idx = 1U;
    else if (ch == BSP_PWM_TRACK_R_IN1) idx = 2U;
    else if (ch == BSP_PWM_TRACK_R_IN2) idx = 3U;
    if (idx < 4U) {
        g_pwm_raw[idx] = ccr;
    }
}
void BSP_PWM_SetServoUs(BSP_PwmChannel_t ch, uint16_t pulse_us)
{
    if (ch < BSP_PWM_COUNT) {
        g_servo_us[ch] = pulse_us;
        g_servo_writes++;
    }
}

void BSP_GPIO_Init(void) {}
void BSP_GPIO_Write(BSP_Gpio_t pin, bool high) { (void)pin; (void)high; }
void BSP_GPIO_SetLauncherDir(uint8_t motor, bool in1, bool in2)
{
    if (motor >= 1U && motor <= 4U) {
        g_launcher_dir[motor][0] = in1 ? 1U : 0U;
        g_launcher_dir[motor][1] = in2 ? 1U : 0U;
    }
}
void BSP_GPIO_SetPusherDir(bool in1, bool in2)
{
    g_pusher_dir[0] = in1 ? 1U : 0U;
    g_pusher_dir[1] = in2 ? 1U : 0U;
}
void BSP_GPIO_SetFeederDir(bool in1, bool in2)
{
    g_feeder_dir[0] = in1 ? 1U : 0U;
    g_feeder_dir[1] = in2 ? 1U : 0U;
}
void BSP_GPIO_SetStby(bool high) { (void)high; }
bool BSP_GPIO_ReadEstop(void) { return g_estop; }

void BSP_Encoder_Init(void) {}
int16_t BSP_Encoder_ReadLeft(void) { return g_enc_left; }
int16_t BSP_Encoder_ReadRight(void) { return g_enc_right; }

/* No UART on the host: tests drive parsers through their feed functions. */
void BSP_UART_Init(void) {}
void BSP_UART_Send(BSP_UartPort_t port, const uint8_t *data, uint16_t len)
{
    (void)port;
    (void)data;
    (void)len;
}
bool BSP_UART_ReadByte(BSP_UartPort_t port, uint8_t *byte)
{
    if (port != BSP_UART_ESP32 || s_uart_rx_head == s_uart_rx_tail) {
        return false;
    }
    *byte = s_uart_rx[s_uart_rx_tail];
    s_uart_rx_tail = (uint16_t)((s_uart_rx_tail + 1U) % STUB_UART_RX_MAX);
    return true;
}
