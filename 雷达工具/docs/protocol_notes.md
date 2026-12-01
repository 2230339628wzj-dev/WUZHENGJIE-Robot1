# T-mini Plus 协议要点

资料来源：

- `YDLIDAR T-mini Plus 开发手册_V1.0 (232122).pdf`
- `YDLIDAR T-mini Plus 数据手册_V1.1 (240129).pdf`
- YDLidar-SDK `YDlidarDriver.cpp`（12 m / 25 m 两个版本的解析逻辑一致）

串口：**230400, 8N1, 3.3V TTL**，无流控。

---

## 1. 系统命令

所有命令 2 字节，首字节固定 `0xA5`：

| 命令 | 含义 | 应答 |
|---|---|---|
| `A5 60` | 开始扫描，持续输出点云 | 持续应答 |
| `A5 65` | 停机，停止扫描 | 无 |
| `A5 90` | 获取设备信息 | 单次 |
| `A5 92` | 获取健康状态 | 单次 |
| `A5 09` | 扫描频率 +0.1 Hz | 单次 |
| `A5 0A` | 扫描频率 -0.1 Hz | 单次 |
| `A5 0B` | 扫描频率 +1 Hz | 单次 |
| `A5 0C` | 扫描频率 -1 Hz | 单次 |
| `A5 0D` | 查询当前扫描频率 | 单次 |
| `A5 40` | 软重启 | 无 |

默认 10 Hz。比赛一般不需要改；改频率后要重新确认 `LSN` 和点率。

---

## 2. 单次应答帧

```
A5 5A | LEN(30 bits) + MODE(2 bits), little endian 4 bytes | TYPE(1) | CONTENT(LEN)
```

- `LEN` 是内容字节数，30 位。
- `MODE`：0 = 单次应答，1 = 持续应答。
- 起始标志是 `A5 5A`（注意和点云包的 `AA 55` 不同）。

扫描命令的应答头示例：

```
A5 5A 05 00 00 40 81
```

- 4 字节 word = `0x40000005`
- LEN = `0x00000005`，MODE = 1（持续），TYPE = `0x81`
- 后面跟点云数据。

设备信息 `A5 90`：TYPE=`0x04`，LEN=20：

| 偏移 | 内容 |
|---:|---|
| 0 | 型号：T-mini Plus = **151 (0x97)** |
| 1–2 | 固件版本：低字节主版本，高字节次版本 |
| 3 | 硬件版本 |
| 4–19 | 16 字节序列号 |

健康 `A5 92`：TYPE=`0x06`，LEN=3：

| 偏移 | 内容 |
|---:|---|
| 0 | 状态码，bit0 Sensor，bit1 Encoder，bit2 WiFiPower，bit3 LaserPD，bit4 LaserLD，bit5 Data；1=异常 |
| 1–2 | 错误代码，little endian |

上电查询一次即可；实时健康可从点云包的 CT/Health 字段看，但比赛用不上。

---

## 3. 点云包

```
偏移  0    1    2    3    4    5    6    7    8    9    10 ...
      AA   55   CT   LSN  FSA_L FSA_H LSA_L LSA_H CS_L CS_H S0 ...
```

- `AA 55`：包头（16 位值 `0x55AA`，低字节在前）。
- `CT`：包类型/扫描频率。`CT bit0 = 1` 表示一圈的起始包；此时 `LSN = 1`，只带 1 个点。
- `LSN`：本包采样点数，1–255。
- `FSA`：起始角，16 位 little endian，bit0 是固定为 1 的校验位。
- `LSA`：结束角，同上。
- `CS`：16 位校验和，little endian。
- `S0...`：每个点 3 字节，共 `3 * LSN` 字节。

包总长 = `10 + 3 * LSN`。

> 有些固件会在“零位包”前面多放 1 字节 `LastCRC`（上一圈 CT 的 CRC8）。解析时不要假设包一定从缓冲区第 0 字节开始：**扫描 `AA 55` 同步**，多出来的字节会被跳过。YDLidar SDK 也是这么做的。

### 3.1 采样点 3 字节

```
byte 0: Intensity[7:0]
byte 1: Distance[5:0] | Flag[1:0]      (低 6 位距离低段，高 2 位 Flag)
byte 2: Distance[13:6]
```

解码：

```c
uint16_t raw = (uint16_t)b1 | ((uint16_t)b2 << 8);
uint16_t distance_mm = raw >> 2;
uint8_t  flag = b1 & 0x03;
```

- `distance_mm` 单位 mm，0 表示无效/无回波。
- `flag`：
  - 0/1：正常（可用）
  - 2：镜面反射干扰（建议过滤）
  - 3：环境光干扰（建议过滤）

**常见错误：把 `flag` 写成 `b2 & 0x03`。** 这样会把距离高位当成 flag，导致大量正常点被误删。正确是 `b1 & 0x03`。

### 3.2 角度

```c
float angle_deg = ((raw_angle >> 1) / 64.0f);
```

- `raw_angle` 的 bit0 是校验位，固定 1。
- 单位是 1/64°。
- 中间点线性插值：

```
span = LSA - FSA
if (span < 0) span += 360 * 64
step = span / (LSN - 1)
angle_i = FSA + i * step
```

如果 `LSN == 1`，直接用 FSA。

### 3.3 校验和

16 位 XOR：

```c
uint16_t cs = 0x55AA;
cs ^= (uint16_t)CT | ((uint16_t)LSN << 8);
cs ^= FSA_raw;
cs ^= LSA_raw;
for (i = 0; i < LSN; i++) {
    cs ^= sample[i].intensity;                 // 只影响低 8 位
    cs ^= sample[i].b1 | (sample[i].b2 << 8);  // 16 位 distance/flag
}
if (cs != CS) reject;
```

等价于把 `PH`、`CT/LSN`、`FSA`、`LSA` 和每个点的 `intensity`、`distance/flag` 全部按 16 位异或。

### 3.4 手册样例包

```
AA 55 20 13 95 A9 63 00 5A E8
01 08 B9  01 AC B8  01 F8 B6  01 88 B5  01 58 AE  01 C0 AB
01 04 AA  01 78 A9  01 34 A9  01 C4 AD  01 34 AF  01 78 AE
01 2C AD  01 02 00  00 62 AD  01 60 AD  01 F0 AB  01 88 AD
01 FE AD
```

解析结果：

| 字段 | 值 |
|---|---|
| LSN | 19 |
| FSA | `0xA995 >> 1 = 21706` → **339.156°** |
| LSA | `0x0063 >> 1 = 49` → **0.766°**（跨 0°） |
| 点数 | 19 |
| 首点 | 11.842 m, intensity 1, flag 0 |
| 末点 | 11.135 m, intensity 1, flag 2 |
| CS | `0xE85A` |

注意首点到末点跨了 0°，所以插值时要处理 `LSA < FSA` 的情况（加 360°）。

---

## 4. 解析状态机建议

1. 在缓冲区里找 `AA 55`，找不到就丢掉，只保留末尾可能的 `AA`。
2. 不足 10 字节等待。
3. 读 `LSN`；`LSN==0` 视为坏包，丢 1 字节重同步。
4. 不足 `10 + 3*LSN` 等待。
5. 校验和 + 角度校验位；失败丢 1 字节重同步。
6. 成功则处理，然后删除整包。
7. 缓冲区满了仍找不到包头，清空并计数。

F407 上建议：

- UART4 RX 用 **DMA Circular**，主循环轮询 DMA 计数器，把新数据喂给 `ydlidar_feed()`。
- 不要在中断里解析。
- 解析器自己维护 775 字节缓冲，足够最大包。
- 1° 最近点图 360 个 bin，每圈结束做一次聚类，计算量很小。

---

## 5. 目标提取逻辑（本驱动）

1. 每圈维护 360 个 1° bin，每个 bin 只保留最近的有效回波。
2. 在前向 `±sector_half` 内按相对角从 `-half` 到 `+half` 扫描。
3. 过滤：
   - `dist < min_dist`（自身/支架）
   - `dist > max_dist`
   - `flag == 2/3`（可关）
4. 相邻 bin 满足以下条件归为同一簇：
   - 角间隔 ≤ `cluster_gap_deg`
   - 距离与簇均值差 ≤ `cluster_gap_m`
5. 簇内 bin 数 ≥ `min_cluster_bins` 且 ≤ `max_cluster_bins` 才有效；上限用于拒绝墙/大面积背景。
6. 选**最近**的簇作为目标；记录距离（中位数/均值）、角度（簇中心）、bin 数。
7. 时间滤波：
   - 连续 `debounce_frames` 圈都有目标才置 `target_valid`
   - 距离/角度 EMA
   - 丢目标后保持 `target_hold_ms`，超时清零

这套逻辑故意做得“保守”：宁可短暂丢目标，也不要把墙/桌子当成人的距离去打。

---

## 6. 参考资料

- 手册 PDF：`C:\Users\wzj\Desktop\RADAR\TminiPlus雷达资料\08.雷达通用资料\`
- SDK 源码：`...\09.程序源码\ROS1\Tmini-plus-12m源码\YDLidar-SDK-master\`
- 官方查看器：`C:\Users\wzj\Desktop\RADAR\LidarViewer_V0.3.5\LidarViewer_V0.3.5.exe`
