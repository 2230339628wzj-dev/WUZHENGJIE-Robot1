# F407 CubeMX + Keil 工程（ICAN 国赛）

主控：**STM32F407VGT6**（LQFP100 核心板）  
生成工具：**STM32CubeMX 6.17**  
编译工具：**Keil MDK ARMCC V5.06**  
固件包：`D:\stm\STM32Cube_FW_F4_V1.28.3`

> **重要：F407 核心板的 LCD 排线必须拔掉。**  
> 本项目不用 LCD；SPI-LCD/FSMC-LCD 排线会占用 PA6/PA7、PB6/PB7、PE8–PE15，插着会干扰 TIM3、编码器和发射方向 GPIO。

> 工程结构参考 `C:/Users/wzj/DeskBox/K230/ICAN(2.1)`：`Core/Inc` + `Core/Src` + `Drivers` + `MDK-ARM` + `.mxproject` + `.ioc`。

## 1. 目录

```text
主控固件/          # 正式 F407 主控工程
├─ F407_Main.uvprojx      # Keil 工程入口，根目录直接打开
├─ F407_Main.uvoptx       # Keil 调试/窗口配置
├─ Core/                  # CubeMX 生成的核心代码
│  ├─ Inc/                # 头文件：main.h / gpio.h / tim.h / usart.h / dma.h / iwdg.h
│  └─ Src/                # 源文件：main.c / gpio.c / tim.c / usart.c / dma.c / iwdg.c
│                          stm32f4xx_it.c / stm32f4xx_hal_msp.c / system_stm32f4xx.c
├─ Drivers/               # STM32F4 HAL + CMSIS
├─ DebugConfig/           # Keil 调试配置
├─ RTE/                   # Keil RTE 组件
├─ MDK-ARM/               # Keil 启动文件、编译输出
│  ├─ startup_stm32f407xx.s
│  └─ F407_Main/          # 编译输出：axf / hex / map
├─ App/                   # 业务层：模式、发球、通信、链路守卫、K230、雷达
├─ BSP/                   # 板级驱动：PWM、GPIO、编码器、串口
├─ Modules/               # 雷达解析模块
├─ 文档/                  # 接线总说明（唯一接线依据）、上机放行清单、指标表、演示脚本、网关协议、语音模块
├─ tests/                 # PC 端主机测试，17 个套件
├─ .mxproject             # CubeMX 内部工程记录
├─ F407_Main.ioc          # CubeMX 工程配置
├─ build_keil.bat         # 一键编译
└─ flash_keil.bat         # 一键烧录
```

> 业务层每个模块各自负责什么，见工作区根目录 `README.md` 的「固件架构」表。

> 为了少跳目录，`F407_Main.uvprojx` 直接放在工程根目录。  
> CubeMX 默认会把它生成到 `MDK-ARM\F407_Main.uvprojx`；如果以后在 CubeMX 里重新 Generate Code，需要把工程文件移回根目录并重新核对路径。

## 2. 编译

### Keil GUI

打开：

```text
F407_Main.uvprojx
```

按 `F7` 编译。

### 命令行

双击：

```text
build_keil.bat
```

或：

```bat
"D:\Keil\UV4\UV4.exe" -b "F407_Main.uvprojx" -j0 -o "MDK-ARM\build.log"
```

> bat 末尾有 `pause`，适合双击。脚本化/自动化调用请直接调 `UV4.exe`——`cmd /c build_keil.bat` 在这个中文路径下会报"不是内部或外部命令"。
> UV4 退出码：`0` = 无错无警告，`1` = 有警告，`2` = 有错误。

当前构建结果：

```text
Code  = 38408 B
RO    =  2120 B
RW    =   396 B
ZI    = 14028 B
0 Error(s), 0 Warning(s)
```

> ARMCC 会对**文件末尾缺换行**报 `#1-D` 警告。新增 C 文件请带结尾换行，否则会破坏"零警告"这个基线。

输出：

```text
MDK-ARM\F407_Main\F407_Main.axf
MDK-ARM\F407_Main\F407_Main.hex
```

## 3. 烧录

ST-Link 接核心板顶部 SWD：`GND / DIO / CLK`，板子外部 5V 供电。

双击：

```text
flash_keil.bat
```

脚本使用：

```text
D:\仿真软件\ST-LINK Utility\ST-LINK_CLI.exe
```

也可以在 Keil 中直接点 `Load` / `F8`。

如果 Keil 提示没有调试器：`Options for Target -> Debug -> Use: ST-Link Debugger`，再选 `Port: SW`。

已验证：

```text
Target voltage = 3.3 V
Device ID = 0x413
Device flash = 1024 KB
Verification...OK
Application started.
```


## 4. 关键引脚

| 功能 | 引脚 |
|---|---|
| 四路发射 PWM | TIM8 PC6–PC9 |
| 四路发射方向 | PE8–PE15 |
| 履带 PWM | TIM3 PA6/PA7/PB0/PB1 |
| 履带编码器 | TIM2 PA0/PA1、TIM4 PB6/PB7 |
| 推球 | TIM11 PB9 + PE0/PE1 |
| 中心供弹 | TIM10 PB8 + PE2/PE3 |
| 偏航 | **PWM 舵机**，PE6 / TIM9_CH2，50 Hz，6V；42 步进源码保留但不编译 |
| 舵机 | TIM9 CH1 PE5 = 发射云台**俯仰**（APB2/预分频 167）；TIM12 CH1 PB14 = **雷达俯仰**（APB1/**预分频 83**），已启用，PB14 接线需复核 |
| 急停 | PE7 |
| ESP32-A | USART1 PA9/PA10，115200 |
| K230 | USART3 PB10/PB11，115200 |
| 雷达 | UART4 PC10/PC11，230400，RX DMA Circular |
| 调试 | UART5 PC12/PD2，115200 |

完整表见 `文档/接线总说明.md`。

## 5. CubeMX 与自定义代码的关系

- `.ioc` 已配置：MCU、HSE 8 MHz、SWD、所有引脚、TIM/USART/UART 模式、GPIO 输入/输出。
- **时钟树、UART 波特率、定时器 ARR/PSC、DMA、NVIC、IWDG** 在 `Core/Src/main.c`、`Core/Src/gpio.c`、`Core/Src/tim.c`、`Core/Src/usart.c`、`Core/Src/iwdg.c` 和 `Core/Src/stm32f4xx_hal_msp.c` 中手工设置，已按最终方案写好。
- 因此：
  - 直接编译/烧录没有问题。
  - **不要在 CubeMX 里点 Generate Code 后直接覆盖**；重新生成会覆盖 `Core/Src/main.c`、`Core/Src/gpio.c`、`Core/Src/tim.c`、`Core/Src/usart.c`、`Core/Src/iwdg.c`、`Core/Src/stm32f4xx_hal_msp.c`、`Core/Src/stm32f4xx_it.c`。如果要改引脚，请先备份这些文件，生成后再合并。
- 如果希望 CubeMX 完全管理参数，可以把 `main.c` 里的初始化搬回 CubeMX 配置，再把 `App_Init/App_Loop` 放到 USER CODE 段。

## 6. 上电前检查

1. 拔掉 LCD 排线。
2. TB6612 四路发射板 `VM = 5V`，不是 12V。
3. 履带 AT8236 `VM = 12V`，共地。
4. 推球第二片、送料第三片 TB6612：第二片 `STBY` 没引出就不用管；第三片的 `STBY` 用跳线帽短到高电平，`VCC` 接逻辑 5 V，`VM` 接 12 V。
5. 先不接电机，烧录后看 UART5 115200 启动日志。
6. 确认急停 PE7 平时高电平，按下低电平。
7. **偏航舵机**红线接 6V/5A BEC，棕线回功率地，橙线接 PE6；42 步进 12V/3A 与 PA2/PA3 不再使用。
8. **上电前手动把偏航摆到机械中位**；舵机没有绝对回零，`Yaw_IsAtTarget()` 只是软件斜坡判据。
9. 42 步进源码 `App/yaw_stepper.c/h` 保留，但已从 Keil 工程移除；不要同时编译，否则会和 `yaw_servo.c` 重复定义。

## 7. 待标定参数

所有可调参数集中在 `App/robot_config.h`，`.c` 里不再有魔数。

还没实测的常数在头文件里由 `ROBOT_PENDING_CFG_LIST` 列出，个数用 X-macro 自动算出，启动时打印：

```text
CFG pending=22
  pending ROBOT_LIDAR_HEIGHT_M
  pending ROBOT_LIDAR_AIM_HEIGHT_M
  ...
```

删掉列表里的一行，计数就自动减一——靠这个数字收敛，不要靠记性。当前 22 项：

| 类别 | 内容 | 数量 |
|---|---|---|
| 安装几何 | 雷达高度、雷达到偏航轴前伸、横向偏移、雷达机械零位、腰部瞄准高度 | 5 |
| 相机 | 水平/垂直视场角、相机相对偏航零位 | 3 |
| 底盘 | 编码器每米计数（TIM2/TIM4 是 TI1 两倍频） | 1 |
| 舵机 | 俯仰与雷达俯仰的中位脉宽 + 俯仰/雷达四项角度限位 + 雷达仰角软件偏移 | 7 |
| 偏航舵机 | 7 区脉宽两端（=软限位）、到位窗口（当前 PWM 舵机后端） | 3 |
| 发射 | 共模占空比的可用上下限（静摩擦 / 电池压降） | 2 |
| 瞄准 | 无弹道表时的默认俯仰角（等实测扫描给出） | 1 |

下面这些不是"测量值"，但需要在真机上整定：

- `launcher_tb6612.c`：四路发射方向与旋球表（旋球方向要用做记号的球验证）
- `robot_config.h`：供弹/推球时序与占空比、`ROBOT_LAUNCHER_SETTLE_MS`
- `chassis_at8236.c`：编码器 PI 增益——启用 `CHASSIS_VEL` 之前必须重标，现有增益是按 raw counts 整定的
- `lidar_app.c`：`min_cluster_bins` 等聚类参数。雷达对着**人的腰部/下腹**，腰部在 3 m 处约 7–8 个 bin，现在的阈值 6 是按这个定的；如果波束落到小腿（2–3 个 bin）会整簇被丢，先查俯仰角而不是降阈值。
