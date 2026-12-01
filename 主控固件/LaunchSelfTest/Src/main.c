/**
 * @file    main.c
 * @brief   独立发射自检固件：只驱动四个发射轮 + 送料 + 推球，不接感知与通信。
 *
 * 上电 → 静置 3 s → 进入 4 s 周期：
 *   0–2000 ms  ON：Launcher_Run；+300 ms 送料 700‰；+1200 ms 推球 300‰ 持续 300 ms
 *   2000–4000 ms OFF：三路全部停止（发射轮按 25‰/10 ms 斜坡降速）
 *
 * 急停 PE7（低有效）按下即全停；松开后重新静置 3 s 再循环。
 *
 * 台架判据见计划：PC6–PC9 20 kHz / 60% 占空；PE8/10/12/14 高、PE9/11/13/15 低；
 * PE0/PE2 高、PE1/PE3 低；PB8 70%、PB9 30%（仅推球窗口）。
 */

#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "robot_config.h"
#include "launcher_tb6612.h"
#include "pusher_tb6612.h"
#include "bsp_gpio.h"

#define SELFTEST_IDLE_MS        3000U
#define SELFTEST_ON_MS          2000U
#define SELFTEST_OFF_MS         2000U
#define SELFTEST_FEED_START_MS  300U
#define SELFTEST_PUSH_START_MS  1200U
#define SELFTEST_PUSH_HOLD_MS   ROBOT_PUSH_MS
#define SELFTEST_TASK_MS        10U
#define SELFTEST_FEEDER_DUTY    ROBOT_FEED_RUN_FEEDER_DUTY
#define SELFTEST_PUSHER_DUTY    ROBOT_FEED_RUN_PUSHER_DUTY

typedef enum {
    ST_IDLE = 0,      /* 上电 / 急停释放后的静置 */
    ST_RUN,           /* ON 窗口 */
    ST_REST,          /* OFF 窗口 */
    ST_ESTOP_DOWN     /* 急停按住 */
} selftest_state_t;

static void SystemClock_Config(void);
static void selftest_tick(uint32_t now);
static void selftest_enter_idle(uint32_t now);

static selftest_state_t s_state = ST_IDLE;
static uint32_t s_state_start;
static uint32_t s_task_next;
static bool s_feed_on;
static bool s_push_on;

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM8_Init();
    MX_TIM10_Init();
    MX_TIM11_Init();

    (void)HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);
    (void)HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);

    Launcher_Init();
    Pusher_Init();

    s_state_start = HAL_GetTick();
    s_task_next = s_state_start;
    s_feed_on = false;
    s_push_on = false;

    while (1) {
        uint32_t now = HAL_GetTick();

        if (BSP_GPIO_ReadEstop()) {
            if (s_state != ST_ESTOP_DOWN) {
                Launcher_EmergencyStop();
                Feeder_Stop();
                Pusher_Stop();
                s_feed_on = false;
                s_push_on = false;
                s_state = ST_ESTOP_DOWN;
            }
        } else {
            if (s_state == ST_ESTOP_DOWN) {
                selftest_enter_idle(now);
            }
            selftest_tick(now);
        }

        /* 斜坡按调用次数推进，必须稳定每 10 ms 进一次。 */
        if ((int32_t)(now - s_task_next) >= 0) {
            s_task_next = now + SELFTEST_TASK_MS;
            Launcher_Task(now);
        }
    }
}

static void selftest_enter_idle(uint32_t now)
{
    Launcher_Stop();
    Feeder_Stop();
    Pusher_Stop();
    s_feed_on = false;
    s_push_on = false;
    s_state = ST_IDLE;
    s_state_start = now;
}

static void selftest_tick(uint32_t now)
{
    uint32_t t = now - s_state_start;

    switch (s_state) {
    case ST_IDLE:
        if (t >= SELFTEST_IDLE_MS) {
            Launcher_Run();
            s_feed_on = false;
            s_push_on = false;
            s_state = ST_RUN;
            s_state_start = now;
        }
        break;

    case ST_RUN:
        if (!s_feed_on && t >= SELFTEST_FEED_START_MS) {
            Feeder_SetDuty(SELFTEST_FEEDER_DUTY);
            s_feed_on = true;
        }

        if (!s_push_on && t >= SELFTEST_PUSH_START_MS &&
            t < (SELFTEST_PUSH_START_MS + SELFTEST_PUSH_HOLD_MS)) {
            Pusher_SetDuty(SELFTEST_PUSHER_DUTY);
            s_push_on = true;
        }
        if (s_push_on && t >= (SELFTEST_PUSH_START_MS + SELFTEST_PUSH_HOLD_MS)) {
            Pusher_Stop();
            s_push_on = false;
        }

        if (t >= SELFTEST_ON_MS) {
            Launcher_Stop();
            Feeder_Stop();
            Pusher_Stop();
            s_feed_on = false;
            s_push_on = false;
            s_state = ST_REST;
            s_state_start = now;
        }
        break;

    case ST_REST:
        if (t >= SELFTEST_OFF_MS) {
            Launcher_Run();
            s_feed_on = false;
            s_push_on = false;
            s_state = ST_RUN;
            s_state_start = now;
        }
        break;

    case ST_ESTOP_DOWN:
    default:
        break;
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
