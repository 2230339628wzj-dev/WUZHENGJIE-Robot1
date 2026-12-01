# CubeMX 配置清单（STM32F407VGT6）

> 当前工程已包含 `Core/Drivers/Makefile`，可直接 `build.bat` 编译，不需要先跑 CubeMX。
> 本文档用于核对引脚/外设，或在 CubeMX 中重建工程时使用。


> **重要：F407 核心板的 LCD 排线必须拔掉。** 本项目不用 LCD，SPI-LCD/FSMC-LCD 排线座会占用 PA6/PA7、PB6/PB7、PE8–PE15 等引脚，插着会干扰 TIM3、编码器和发射方向 GPIO。

## 1. 新建工程

- MCU：**STM32F407VGTx**
- Toolchain：**MDK-ARM**（Keil）
- 工程名：`F407_Main`
- 固件包：STM32F4xx HAL
- 不启用 USB、FATFS、LCD、ADC

## 2. 时钟

- RCC：HSE **Crystal/Ceramic Resonator**
- SYS：Debug **Serial Wire**
- Clock Configuration：
  - HSE = 8 MHz
  - PLL Source = HSE
  - PLLM = 8
  - PLLN = 336
  - PLLP = 2
  - PLLQ = 7
  - SYSCLK = **168 MHz**
  - AHB = 1
  - APB1 = 4（42 MHz）
  - APB2 = 2（84 MHz）
  - Flash Latency = 5

## 3. GPIO

### 输出

| 引脚 | 用途 | 初始电平 |
|---|---|---|
| PE0 / PE1 | 推球 IN1/IN2 | Low |
| PE2 / PE3 | 中心供弹 IN1/IN2 | Low |
| PE4 | TB6612 STBY（如有） | High |
| PE8–PE15 | 发射 1–4 方向 | Low |

- Mode：Output Push Pull
- Speed：Low
- 不上拉/下拉

### 输入

| 引脚 | 用途 | 配置 |
|---|---|---|
| PE7 | 急停输入 | Input，Pull-up，低有效 |

### 复用

| 引脚 | 外设 |
|---|---|
| PA0/PA1 | TIM2_CH1/CH2 |
| PA2/PA3 | USART2_TX/RX |
| PA6/PA7 | TIM3_CH1/CH2 |
| PA9/PA10 | USART1_TX/RX |
| PB0/PB1 | TIM3_CH3/CH4 |
| PB6/PB7 | TIM4_CH1/CH2 |
| PB8 | TIM10_CH1 |
| PB9 | TIM11_CH1 |
| PB10/PB11 | USART3_TX/RX |
| PC6–PC9 | TIM8_CH1–CH4 |
| PC10/PC11 | UART4_TX/RX |
| PC12/PD2 | UART5_TX/RX |
| PE5 | TIM9_CH1（PE6 已退役，TIM9_CH2 不配置） |

## 4. 定时器

### TIM8 — 发射四路 PWM

- Clock Source：Internal Clock
- Prescaler：0
- Counter Mode：Up
- Period（ARR）：**8399**
- Auto-reload preload：Enable
- PWM Generation CH1–CH4：
  - Mode：PWM mode 1
  - Pulse：0
  - Output compare preload：Enable
  - Fast Mode：Disable
  - Polarity：High
- GPIO：PC6/PC7/PC8/PC9
- 频率：168 MHz / 8400 = **20 kHz**

### TIM3 — 履带四路 PWM

- Prescaler：0
- ARR：**8399**
- PWM CH1–CH4：PWM mode 1，Pulse=0，OC preload Enable
- GPIO：PA6/PA7/PB0/PB1
- 频率：84 MHz / 8400 = **10 kHz**

### TIM9 — 舵机

- Prescaler：**167**（168 MHz / 168 = 1 MHz）
- ARR：**19999**
- PWM CH1/CH2：PWM mode 1，Pulse=1500
- GPIO：PE5（PE6 已退役）
- 频率：1 MHz / 20000 = **50 Hz**

### TIM10 — 中心供弹

- Prescaler：0
- ARR：**8399**
- PWM CH1：PWM mode 1，Pulse=0
- GPIO：PB8
- 频率：**20 kHz**

### TIM11 — 推球

- Prescaler：0
- ARR：**8399**
- PWM CH1：PWM mode 1，Pulse=0
- GPIO：PB9
- 频率：**20 kHz**

### TIM2 — 左编码器

- Combined Channels：**Encoder Mode**
- Encoder Mode：**TI1**（或 TI1 and TI2，按实际计数倍频）
- Prescaler：0
- ARR：**65535**
- Input Filter：6
- Pull-up/Pull-down：Pull-up
- GPIO：PA0/PA1
- 在代码中 `HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL)`

### TIM4 — 右编码器

- 同 TIM2
- GPIO：PB6/PB7
- `HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL)`

## 5. USART

| 外设 | 引脚 | 波特率 | 配置 |
|---|---|---|---|
| USART1 | PA9/PA10 | 115200 或 230400 | 8N1，RX 中断 |
| USART2 | PA2/PA3 | 115200 | 8N1，备用 |
| USART3 | PB10/PB11 | 115200 | 8N1，RX 中断 |
| UART4 | PC10/PC11 | **230400** | 8N1，RX DMA Circular |
| UART5 | PC12/PD2 | **115200** | 8N1，RX 中断 |

### UART4 DMA

- DMA1 Stream2 Channel4（以 CubeMX 自动分配为准）
- Direction：Peripheral To Memory
- Priority：High
- Mode：**Circular**
- Increment Address：Memory
- Data Width：Byte / Byte
- UART4 global interrupt：Enable

### NVIC

- USART1、USART3、UART5 全局中断：Enable
- UART4 全局中断：Enable
- DMA1 Stream2（UART4_RX）：Enable
- 优先级建议：
  - UART4/DMA：1
  - USART1/3/5：2
  - SysTick：15

## 6. IWDG

- IWDG：Enable
- Prescaler：32
- Down-counter：1000
- 约 1 s 超时
- 主循环里 `HAL_IWDG_Refresh(&hiwdg)`

## 7. 工程设置

- Toolchain：MDK-ARM V5
- C/C++：
  - `USE_HAL_DRIVER`
  - `STM32F407xx`
  - Optimization：`-O1` 或 `-O2`
- 生成外设初始化 `.c/.h`
- 不生成 `main()` 之外的示例代码冲突
- 如果使用 `printf`：
  - 重定向到 UART5
  - 需要浮点时加 `-u _printf_float`；本项目调试输出已改成整数，不需要浮点 printf

## 8. 把 App/BSP/Modules 加进 Keil

在 Keil 工程里新建 Groups：

```text
App
  app_main.c
  launcher_tb6612.c
  chassis_at8236.c
  pusher_tb6612.c
  safety.c
  comm_protocol.c
  comm_app.c
  k230_app.c
  lidar_app.c
BSP
  bsp_pwm.c
  bsp_gpio.c
  bsp_encoder.c
  bsp_uart.c
Modules
  ydlidar_tmini.c
```

Include Paths：

```text
../App
../BSP
../Modules
```

## 9. main.c 集成

```c
#include "app_main.h"

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM8_Init();
    MX_TIM9_Init();
    MX_TIM10_Init();
    MX_TIM11_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_USART3_UART_Init();
    MX_UART4_UART_Init();
    MX_UART5_UART_Init();
    MX_IWDG_Init();

    App_Init(HAL_GetTick());

    while (1) {
        App_Loop(HAL_GetTick());
        HAL_IWDG_Refresh(&hiwdg);
    }
}
```

注意：

- `MX_DMA_Init()` 要在 UART4 初始化之前调用（CubeMX 会自动生成顺序）。
- `App_Init` 里会调用 `HAL_Delay(150)` 启动雷达，因此必须在 HAL 初始化之后调用。
- `HAL_UART_RxCpltCallback` 和 `HAL_UART_ErrorCallback` 已由 `bsp_uart.c` 定义；如果 `stm32f4xx_it.c` 或用户代码里也有，合并不要重复定义。
- `LidarApp_OnUartError` 由 `bsp_uart.c` 的 UART4 错误分支调用。

## 10. 编译前检查

- [ ] `huart1/3/4/5`、`htim2/3/4/8/9/10/11`、`hdma_usart4_rx` 名称与代码一致。
- [ ] USART1/3/5 的 RX 中断已使能。
- [ ] UART4 RX DMA 为 Circular。
- [ ] PE7 急停输入为上拉。
- [ ] PE0–PE4、PE8–PE15 为输出。
- [ ] 没有启用 USB/LCD/ADC，避免引脚冲突。
- [ ] `App_Init` 在 `MX_*_Init()` 之后。
