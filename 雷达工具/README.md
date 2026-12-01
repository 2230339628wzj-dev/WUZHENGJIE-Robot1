# T-mini Plus 雷达调试与 F407 集成

本目录是国赛发射机的雷达模块工作区。目标不是“能看到点云”，而是让 F407 稳定拿到一个可用于发射控制的结果：

```
目标距离 (m) + 目标方位角 (deg) + 置信点数 + 有效标志
```

当前进度：

- PC 端解析/可视化/CSV 工具已完成，自带协议自测，**自测通过**。
- 可移植 C 解析器 + 前向扇区目标提取已完成，主机端单元测试**通过**。
- F407 侧已正式接入：`主控固件/App/lidar_app.c`（UART4 + DMA Circular）+ `Modules/ydlidar_tmini.c`，
  在 Keil 里 **0 Error / 0 Warning** 编译通过，主机测试 `test_lidar_host` 通过。
- **实机雷达尚未接线验证**，下一步按 `主控固件/文档/上机放行清单.md` 第 6 级做。

---

## 1. 目录结构

```
雷达工具/
├─ pc/
│  ├─ lidar_tool.py        PC 端调试工具（解析、统计、扇区目标、绘图、CSV）
│  ├─ run.bat              双击运行
│  ├─ test.bat             运行自测
│  └─ requirements.txt     pyserial
├─ driver/
│  ├─ ydlidar_tmini.h      C 驱动接口
│  ├─ ydlidar_tmini.c      协议解析 + 1° 最近点图 + 聚类 + 滤波
│  ├─ test_host.c          主机端单元测试
│  └─ stm32f4_uart4_example.c  F407 USART4 DMA 移植示例
└─ docs/
   ├─ protocol_notes.md    协议要点与校验公式
   ├─ f407_pinmap.md       F407 引脚表（已迁移，见 主控固件/文档/接线总说明.md）
   └─ bringup_checklist.md 实机调试清单
```

---

## 2. 接线与供电（先看这一节）

T-mini Plus 是 4 线 GH1.25 接口，线序以你的模块丝印/资料为准，常见为：

| 雷达线 | 接到 |
|---|---|
| VCC | **独立 5V / 1A** 电源正极 |
| GND | 电源负极 + F407/CP2102 的 GND（共地） |
| TX | USB-TTL 的 RX，或 F407 USART4_RX (PC11) |
| RX | USB-TTL 的 TX，或 F407 USART4_TX (PC10) |

注意事项：

1. **不要用 F407 的 3.3V 或 USB 口给雷达供电。** 启动电流约 840 mA，平均 340–480 mA，USB 口/板载 LDO 容易掉压，表现为“能亮但不出数”或转速不稳。
2. 雷达 UART 是 3.3V 电平。用 CP2102/CH340 的 3.3V 版本；如果 USB-TTL 的 TX 是 5V，必须加电平转换或串电阻分压，不要直接接。
3. 如果转接板上有 3V3 引脚，**悬空不接**，雷达只吃 5V。
4. 5V 电源和 F407 必须共地，最好星形接地；电机地和大电流地不要串进雷达地线。
5. 首次上电先只接 5V/GND，确认雷达能转、激光窗口亮，再接 UART。
6. 激光是 Class I，正常使用安全，但不要直视窗口或用放大镜看光束。

---

## 3. PC 端 Phase 0：先证明雷达本身是好的

### 3.1 安装依赖

```bat
cd C:\Users\wzj\Desktop\ICAN国赛版\雷达工具\pc
python -m pip install pyserial
```

如果 `python` 不是命令，用你机器上的 `D:\python\Python310\python.exe`，或在 `run.bat` 里改成绝对路径。

### 3.2 找串口

```bat
python lidar_tool.py --list
```

看到 `COM5` 之类的端口后：

```bat
python lidar_tool.py --port COM5 --duration 20
```

正常输出示例（数值会不同）：

```
Device: T-mini Plus  fw 1.13  hw 1  sn ...
health: OK (status=0x00)
Scan started. Waiting for packets ...

[  1.0s]  9.9 Hz   3900 pts/s  target  3.02 m  -2.1 deg (14 bins)  pkt 980/0
[  2.0s] 10.0 Hz   3980 pts/s  target  3.01 m  -2.0 deg (15 bins)  pkt 1962/0
```

判读：

- `Hz` 应在 6–12 之间，典型 10 Hz。
- `pts/s` 应接近 4000。
- `pkt ok/bad` 的 bad 应长期为 0；偶发 1–2 个可接受，持续增长要查线/电源/波特率。
- `target` 是前向扇区内、1–4 m 内、6–35 个 1° 栅格组成的最近簇（工具默认 ±60°，比赛建议 ±30°）。
- 没有目标时显示 `target ---`，这是正常的。

如果雷达已经在扫描（例如刚用过官方查看器），只想监听、不发送启动/停止命令：

```bat
python lidar_tool.py --port COM5 --no-start --no-query
```

### 3.3 看极坐标图

```bat
python lidar_tool.py --port COM5 --plot
```

- 0° 在正上方，顺时针为正（雷达角度定义）。
- 绿色是正常点，橙色是 flag=2/3 的干扰点。
- 红色叉是当前目标。
- 蓝色两条线是前向扇区边界。

### 3.4 记录数据

```bat
python lidar_tool.py --port COM5 --duration 30 --csv test1.csv --summary test1.json
```

CSV 每个点一行，字段：`timestamp_ms, scan_id, angle_deg, distance_m, intensity, flag`。后面标定“距离→发射参数”时直接用它。

### 3.5 不接雷达也能先验证软件

```bat
python lidar_tool.py --self-test
```

会跑：

1. 手册里的 19 点样例包（校验和、角度、距离、flag）。
2. 坏校验和拒绝。
3. 合成一圈“前方 3 m 人 + 6 m 墙”的目标提取。
4. 逐字节喂包（模拟串口拆包）。

当前结果：`SELF-TEST PASSED`。

---

## 4. 参数怎么调

先保证 `--min-dist` 和 `--max-dist` 正确，再调聚类。

| 参数 | 默认 | 作用 | 怎么改 |
|---|---:|---|---|
| `--sector` | 60 | 前向半角，±60° | 比赛建议先设为 30；人可能大幅横向走动再放宽 |
| `--min-dist` | 1.0 | 最近有效距离 | 发射机自己的枪管/支架出现在近处时，加到 1.2–1.5 |
| `--max-dist` | 8.0 | 最远有效距离 | 12 m 版黑色衣服可能只有 4 m；25 m 版可到 8–12 m |
| `--min-points` | 6 | 一个簇最少占几个 1° 栅格 | 人形目标一般 10–20 格；细杆 <6 格会被丢掉。误触发多可加到 7–8 |
| `--max-points` | 35 | 一个簇最多占几个 1° 栅格 | 墙/大背景会占满扇区；35 能和人形簇分开。0 = 关闭 |
| `--gap-deg` | 3 | 簇内允许的角度空洞 | 点云稀时加到 4–5；不要超过 8 |
| `--gap-m` | 0.8 | 簇内允许的距离跳变 | 人和背景墙距离差通常 >1 m；背景复杂可减到 0.5 |
| `--debounce` | 3 | 连续几圈才有效 | 10 Hz 下 3 圈 ≈ 300 ms；要快改 2，要稳改 4 |
| `--ema` | 0.35 | 距离/角度平滑 | 抖动大改 0.2；跟随慢改 0.5–0.6 |
| `--hold` | 300 | 丢目标后保持多久 (ms) | 人短暂遮挡时保持；不要超过 500，否则丢目标后还在打 |
| `--forward` | 0 | 机械正前方在雷达坐标系的角度 | 见下 |

### `--forward` 的正负

规则一句话：**`forward` 填“机械正前方”在雷达坐标系里的角度。**

- 雷达 0° 正好朝正前方：`0`。
- 雷达 0° 朝右偏 30°，机械正前方在雷达的 330°：填 `330` 或 `-30`。
- 雷达 0° 朝左偏 30°，机械正前方在雷达的 30°：填 `30`。

输出角度正值为顺时针（右），负值为逆时针（左）。云台舵机方向另做一次符号标定。

### 黑色衣服/低反射率

T-mini Plus 12 m 版在 10% 反射率下约 4 m，25 m 版约 8 m。国赛如果人穿黑衣服站在 4–5 m，12 m 版可能拿不到稳定点。处理顺序：

1. 先实测黑衣服在 2/3/4/5 m 的回波点数和 flag。
2. 把 `--max-dist` 设到实测可靠上限，不要硬填 8 m。
3. 雷达安装高度尽量对准人胸口/腹部，不要只扫腿。
4. 避免阳光直射窗口和强反光地面；flag=3 是环境光干扰，flag=2 是镜面反射干扰。
5. 如果仍然不稳，考虑换 25 m 版或加反射标记（规则允许的话）。

---

## 5. F407 集成

完整引脚/定时器分配见 `C:\Users\wzj\Desktop\ICAN国赛版\主控固件\文档\接线总说明.md`（最终定稿）。下面只列雷达相关部分。

### 5.1 CubeMX 配置

- `USART4`：Asynchronous，**230400**，8 data bits，no parity，1 stop bit。
  - `PC10 = USART4_TX`
  - `PC11 = USART4_RX`
- `USART4_RX` 加 DMA：
  - DMA1 Stream2 Channel4（以你的 F407 型号为准，CubeMX 会自动选）
  - Peripheral To Memory
  - Byte
  - Memory increment
  - **Circular mode**
- NVIC 打开 `USART4 global interrupt`（错误恢复用）。
- 雷达电源仍然独立 5V/1A，和 F407 共地。

### 5.2 加文件

把这三个文件加入 Keil/CubeIDE 工程：

```
driver/ydlidar_tmini.h
driver/ydlidar_tmini.c
driver/stm32f4_uart4_example.c
```

`stm32f4_uart4_example.c` 里的 `extern` 句柄名要和 CubeMX 生成的一致：

```c
extern UART_HandleTypeDef huart4;
extern DMA_HandleTypeDef  hdma_usart4_rx;
```

如果你工程里叫 `hdma_usart4_rx` 之外的名字，改一下。

### 5.3 初始化与主循环

```c
/* 所有 MX_xxx_Init() 之后 */
LidarApp_Init(HAL_GetTick());

while (1) {
    uint32_t now = HAL_GetTick();

    LidarApp_Poll(now);          /* 必须每 10–20 ms 调一次 */

    float dist_m, angle_deg;
    uint16_t bins;
    if (LidarApp_GetTarget(&dist_m, &angle_deg, &bins)) {
        /* 有效目标，拿去做距离→PWM/俯仰角映射 */
    } else {
        /* 超时/无目标：停止发射或保持安全角 */
    }

    /* 你的其他 20 ms 控制任务 */
}
```

要点：

- **不要在 UART 中断里调用 `LidarApp_Poll()`**。解析一包最多 775 字节，放主循环。
- 主循环单次阻塞不要超过 20 ms；2048 字节 DMA 缓冲在 230400 下约 89 ms，留了余量。
- `LidarApp_GetTarget()` 返回 `true` 时，距离/角度已经过 3 帧确认、EMA 平滑和 300 ms 保持；返回 `false` 时不要用旧值继续打。
- 如果你已经有 `HAL_UART_ErrorCallback`，在它里面调用 `LidarApp_OnUartError(huart)`；如果你的工程没有这个回调，可以在示例文件里定义 `LIDAR_APP_PROVIDE_ERROR_CALLBACK=1`，让示例提供默认回调。
- DMA 必须是 Circular。示例里会检查并强制改为 `DMA_CIRCULAR`，但 CubeMX 里最好一次配对。

### 5.4 推荐的控制接口

```c
typedef struct {
    bool     valid;
    float    distance_m;
    float    angle_deg;      /* +右 / -左 */
    uint16_t bins;           /* 置信点数，可用于降级 */
} LidarTarget_t;
```

控制层建议：

```c
if (bins < 6) {
    /* 目标很弱：降速/不发射，或要求更近 */
}
if (distance_m < 1.5f || distance_m > 6.0f) {
    /* 超出比赛有效距离：不发射 */
}
```

距离→发射参数的标定不要拍脑袋。先用 PC 工具采 20 组不同距离的 CSV，再在静止台上测落点，做表 + 线性插值。雷达只负责“人有多远/偏多少”，不负责判断“能不能打中”。

### 5.5 安装

- 雷达尽量固定在**不随云台旋转**的底盘上，避免滑环和线缆缠绕。
- 高度 0.8–1.2 m，水平安装，前方不要有枪管、支架、亚克力板遮挡。
- 普通亚克力对 905 nm 有衰减，最好开窗或改用红外透过材料；先用 PC 工具对比“有罩/无罩”的点数和距离。
- 雷达窗口脏了会显著缩短距离，比赛前擦干净。
- 发射机振动会让点云抖动，先做整机振动测试，再决定 `debounce`/`ema`。

---

## 6. 协议与调试要点

详细见 `docs/protocol_notes.md`。最容易错的三个点：

1. **每个采样点是 3 字节**：`intensity(1) + distance/flag(2, little endian)`。
2. **flag 在低字节的低 2 位**：`flag = b1 & 0x03`，不是高字节。
3. **角度单位是 1/64°**：`angle_deg = (raw_angle >> 1) / 64.0`，`raw_angle` 的 bit0 是固定为 1 的校验位。

校验和是 16 位 XOR：

```
CS = 0x55AA ^ (CT | LSN<<8) ^ FSA ^ LSA ^ 每个点的 intensity ^ 每个点的 16 位 distance/flag
```

手册里的样例包：

```
AA 55 20 13 95 A9 63 00 5A E8 ...
```

解析结果：19 点，起始角 339.156°，结束角 0.766°，首点距离 11.842 m。PC 工具自测就是拿它做的。

---

## 7. 常见问题

| 现象 | 优先检查 |
|---|---|
| `--list` 没有串口 | CP210x/CH340 驱动；换数据线；换 USB 口 |
| 查询设备信息无响应 | TX/RX 是否交叉；雷达是否 5V 供电；是否共地；USB-TTL 是否 3.3V |
| 有数据但 `packets_bad` 持续增长 | 波特率不是 230400；地线不良；5V 纹波；线太长；DMA 溢出 |
| 大量 `angle check bit` | 正常固件不该出现；先查波特率/地线。确认协议变体后可把 `strict_angle_bit` 设为 `false` |
| 点云一圈缺很多 | 5V 电流不足；雷达转速不稳；窗口脏；强光 |
| 距离普遍偏近/跳变 | 近处支架/枪管进入视野；把 `min_dist` 加到 1.2–1.5；加物理遮光 |
| 所有点 flag=2/3 | 镜面反射/阳光；换角度；擦窗口；不要正对玻璃 |
| 黑衣服测不到 | 12 m 版 10% 反射率只有约 4 m；降 `max_dist`；换 25 m 版；调整安装高度 |
| F407 收不到 | DMA 是否 Circular；USART4 中断；`LidarApp_Poll` 是否每 20 ms 调用；PC10/PC11 是否接反 |
| 目标左右跳 | 人形簇和背景墙分裂；调 `gap_m`/`min_points`；检查 `forward`；加 `debounce` |
| 目标反应慢 | 10 Hz 一圈 100 ms + 3 帧确认 ≈ 300–400 ms；可降 `debounce=2`、`hold=200`，但会更抖 |

---

## 8. 下一步

1. 按 `docs/bringup_checklist.md` 完成 PC 端 Phase 0，记录 1/2/3/5 m 和黑衣服数据。
2. 把 F407 USART4 DMA 跑通，确认 `packets_bad` 长期为 0。
3. 用 PC 工具采距离→落点数据，做发射参数表。
4. 装到四轮 X 发射机上，做振动/遮挡/移动目标测试。
5. 最后再做“距离→PWM/俯仰”的闭环，不要先做复杂视觉融合。

雷达只是传感器，国赛真正要稳的是：**目标有效才发射、超距不发射、丢目标立即停、发射参数表可复现。**
