# ESP32-S3 BLE ↔ UART 桥（ICAN 国赛版）

## 1. 作用

把江协 App 的 BLE 数据与 F407 的 UART 双向透传：

```
手机 App ──BLE──> ESP32-S3 ──UART1 115200──> F407
手机 App <──BLE── ESP32-S3 <──UART1 115200── F407
```

- ESP32 不解析雷达、不做四轮控制；
- 雷达走 F407 的 USART4；
- K230 走 F407 的 USART3；
- ESP32 只负责 BLE 桥、断线停止、状态灯和测试回环。

**下行按内容分流**（2026-11-23 起）：F407 的同一个串口上既有 ASCII 文本又有
`AA 55`/`AA 56` 二进制帧，两个客户端要的东西不同：

| 内容 | 发给谁 | 说明 |
|---|---|---|
| 文本行（`[A] S1:...`、调试行） | 未声明 `SRC`、且未被接管（`demoted`）的连接（手机 App） | App 是纯文本显示，二进制会造成满屏乱码 |
| v1 帧（`AA 55`，ACK） | 已声明 `SRC` 的连接（手持 `SRC=1`、台架 `SRC=3`） | 手持端按 SRC/SEQ 过滤自己那条 |
| v2 帧（`AA 56`，遥测/查询回复） | 不上 BLE | 手机不看、手持不解析，顺带降低射频负载 |

拆帧只按帧头找边界（`AA 55` 固定 7 字节，`AA 56` 的第 6 字节是负载长度），
不校验 CRC、不重新组帧。**连接身份不按 MAC**：网关从某条连接写入的第一帧读 `SRC`，
首占先得；唯一例外是 `SRC=1`（语音手持端）允许被后来的连接接管——B 重启后旧连接
还挂在表里时，新 B 仍能收到 ACK。被接管的旧连接标记 `demoted`：不再收文本、
不再被当作手机、断线也不再发 STOP。手机保持未声明（`0xFF`），只收文本。
将来若要做二进制 App，另开通知特征值，不要恢复全广播。

### 1.1 手机在场事件 `0x7E`（2026-11-25）

手机连上时，A 要让语音端播一句「蓝牙连接」。事件帧**不上 F407 线**，只发给
已认领 `SRC=1` 的那条连接：

```text
AA 55 01 <seq> 7E 01 <CRC8>
```

- 手机在场判定：存在 `SRC=1` 连接，且存在一条 `src=0xFF`、未 `demoted`、
  已存在 ≥ `PHONE_EVENT_GRACE_MS`（1500 ms）的连接。宽限期用来避免 B 刚连上、
  还没声明 SRC 时被误判成手机。
- 触发：在场由假变真（上升沿），或语音端完成一次新的 `SRC=1` 认领
  （覆盖"手机先连、B 后连"）。日志 `[BLE] event phone-on -> voice`。
- 被接管的旧语音连接不算手机；B 收到事件后只播报，不碰链路验证状态。
- 手机与 App 按钮的完整说明见 `主控固件/文档/蓝牙网关协议.md` §7。

## 2. 硬件

- 板子：ESP32-S3-N16R8（16MB Flash + 8MB OPI PSRAM，双 USB-C）
- **COM 口**：板载 USB-UART（CH340/CP2102），用于烧录和看 `Serial0` 调试；
- **USB 口**：ESP32-S3 原生 USB-OTG，备用；
- UART1：**GPIO17 = TX → F407 RX，GPIO18 = RX ← F407 TX**；
- 电平 3.3V，共地；
- 供电：机器人 5V 或 USB；**不要同时插两个 USB 和 5V**，避免倒灌；
- 状态灯默认 GPIO2（外接 LED 或板上可用 IO）；BOOT 键（GPIO0）用于切换回环测试。

## 3. 用 Arduino IDE 编译（推荐，最快）

你的电脑已安装 ESP32 Arduino Core **3.3.8**，直接用它，不需要再下 PlatformIO 工具链。

1. 打开 `ESP32_BLE_Bridge.ino`；
2. 开发板选择 **ESP32S3 Dev Module**；
3. 关键设置：
   - **USB CDC on Boot**：`Enabled`（`build.bat`/`upload.bat` 已统一为 `CDCOnBoot=cdc`，
     用原生 USB 看日志）；若你的板子改用 CH340 COM 口调试，IDE 里选 `Disabled`，
     但不要再用 `build.bat` 的产物；
   - **Flash Size**：`16MB (128Mb)`；
   - **Partition Scheme**：`16M Flash (3MB APP/9.9MB FATFS)` 或 `Huge APP`；
   - **PSRAM**：`Disabled`；**Flash Mode**：`DIO`
   （实测这块板子用 `OPI PSRAM + QIO` 编译会看门狗重启，改成这组才正常；网关不用 PSRAM）
   - **Upload Speed**：`512000`（该板选项里没有 460800）；
4. 库管理器安装 **NimBLE-Arduino 2.x**（h2zero）；
5. 选择 COM 口（设备管理器里的 `USB-SERIAL CH340` 或 `CP210x`），上传。

> 如果只有原生 USB：USB CDC on Boot 改为 `Enabled`，用 USB 口烧录；代码会自动用 `Serial` 作为调试口。

## 4. 用 PlatformIO（可选）

`platformio.ini` 已带两个环境：

- `esp32s3_com`：COM 口，`ARDUINO_USB_CDC_ON_BOOT=0`；
- `esp32s3_native`：原生 USB，`ARDUINO_USB_CDC_ON_BOOT=1`。

```bash
pio run -e esp32s3_com -t upload
pio device monitor -b 115200
```

PlatformIO 首次会下载 pioarduino 平台和工具链；如果网络慢，直接用 Arduino IDE。

## 5. App 设置

参考你发的截图：

- 文本编码：GBK（命令是 ASCII，不影响）；
- 换行：`\r\n`；
- 发送区发送间隔：20ms；
- **数据包发送间隔：建议 50ms**（当前 100ms 也能用，约 10Hz）；
- 数据包末尾换行：不勾；
- 数据包短格式：不勾；
- 接收/发送 UUID：列表为空时，连上 ESP32 后一般会自动发现；ESP32 同时开了 NUS、FFE0 和自定义服务。

**控制按钮**：用「自定义文本按钮」发送 `[V,TOKEN]`（如 `[V,TOP]`、`[V,FIRE]`、
`[V,STOP]`、`[V,FWD]`）。完整 22 个 token（另加台架专用 `[V,FEED]`）与按钮配置见
`主控固件/文档/蓝牙网关协议.md` §7；彩蛋词没有 App 按钮。App 命令不额外回 ACK 文本，
操作反馈看 `[A] S1:...` 状态行；`[V,FIRE]` 有 1 s 冷却，双击不会连发。

## 6. 冷启动与自恢复

**先排除 ROM 下载模式。** 冷上电后灯全灭、串口 60 s 零输出时，用
`esptool --before no_reset read_mac` 试连：**能连上就是停在 ROM 下载模式**（3.3 V
爬坡慢，GPIO0 的 BOOT strap 被采成低电平），固件和下面的守卫都不会运行。按一次
RST 重新采样，或在 GPIO0→3V3 加 10 kΩ 上拉；加之前先量上电后 GPIO0 对 GND 电压。

在固件能正常启动的前提下：

- `NimBLEDevice::init()` 可能永久卡死（库内无超时）：灯全灭、不广播。固件在初始化
  超过 3 s 未返回时自动整机重启，最多连续 5 次；断电或按 RST 会清零计数。
- init 成功但广播被内核停掉（`isAdvertising()==false`）时，只要连接数未满（`< MAX_CONNECTIONS`）
  每 2 s 自动重开广播，日志出现 `[BLE] adv restart=1`。有残留连接也能自愈，B 重连不会扫不到。
- 灯语：500 ms 慢闪 = 无连接、正在广播；1 s 周期双闪 = 有连接但还没有语音端
  （`SRC=1`）认领；常亮 = 语音端已认领、ACK 能路由回去；
  **100 ms 快闪 = 连续 5 次初始化失败**，检查 5V 供电和地线。
- 5 s 一次的 `[STAT]` 行带 `conns/voice/phone/adv`，每条连接另有
  `handle/src/mtu/age/d`（`d=1` 表示已被接管）；`voice=1` 才表示网关已认领语音端，
  `phone=1` 表示手机在场（满足 1.5 s 宽限、未被接管）。
- 启动日志 `[SYS] reset_reason=N restarts=M`：`N=3` 是软件复位（`M>0` 即守卫重启过），
  `N=9` 是欠压（供电不足），`N=1` 是正常断电上电。

## 7. GATT 服务

| 服务 | UUID | 特性 |
|---|---|---|
| NUS | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | RX `...0002`（写）、TX `...0003`（通知） |
| FFE0 | `0000FFE0-0000-1000-8000-00805F9B34FB` | FFE1（写 + 通知） |
| 自定义 | 见 `config.h` | RX/TX 分开 |

连接参数：请求 15~30ms（两条连接分享射频）、MTU 247、从机延迟 0、监督超时 4s。手机最终接受多少以实测为准。

## 8. 断线与停止

- BLE 断开：ESP32 立即向 F407 连发 3 个 `X`，对应现有急停命令；
- 收到单字节 `X`：ESP32 清空 BLE→UART 队列并优先转发；
- 摇杆最新帧：队列满时丢最旧字节；
- F407 端失联窗口 500ms（收到任何一帧即刷新），超时硬停兜底；摇杆断流另有 200ms 死区。

## 9. 测试

### 8.1 BLE 服务

手机装 **nRF Connect**：

1. 扫描 `ICAN-ESP32`（**必须用 active scan**：名字在 scan response 里，见 §10）；
2. 连接后应看到 NUS、FFE0、自定义服务；
3. 在 NUS RX 写入 `A`，看 `Serial0` 是否打印 `[BLE] RX 1 bytes`。

### 8.2 UART 回环

1. 按一下 BOOT（GPIO0），串口打印 `[TEST] loopback=1`；
2. nRF Connect 写入 `hello`；
3. 同一连接的 notify 应收到 `hello`；
4. 再接 F407，把回环关掉，验证 App → F407 → App。

### 8.3 延迟

- App 发送间隔 20/50/100ms 各测 1000 帧；
- 记录丢包、停止延迟、5 秒长推后的过冲；
- 目标：平均 <100ms、停止 <350ms、无明显过冲。

### 8.4 手机在场事件

1. B 已连、`voice=1` 且 `verified` 后，手机连上 A：1.5 s 内串口出现
   `[BLE] event phone-on -> voice`，B 播「蓝牙连接」。
2. 手机先连、B 后连：B 认领 `SRC=1` 后同样发一次事件，B 先播「语音模块连接」，
   约 6 s 后播「蓝牙连接」。
3. B 重启但 A 还挂着旧连接：旧连接被标 `d=1`，**不会再被当成手机**，
   不会因它触发表内重复播报。

## 10. 常见问题

| 现象 | 处理 |
|---|---|
| 设备管理器没有 COM | 装 CH340/CP210x 驱动；换 COM 口；按 BOOT 再 RESET |
| 上传失败 | 降低 Upload Speed 到 115200/460800；确认选对 COM |
| **烧录成功但串口无输出、灯不亮、不广播** | 原生 USB（`303A:1001`）刷机后停在下载模式：`Hard resetting via RTS pin` 不会真正复位。用 `esptool --chip esp32s3 -p COMx --after watchdog-reset read_mac`，或按一下 RST；`upload.bat` 已自动做这一步 |
| 蓝灯不亮、COM 口反复消失 | **供电不足**：日志会有 `E BOD: Brownout detector was triggered`，BLE 射频初始化的电流尖峰把 5V 拉跌就复位。直插电脑后面板 USB 口（或带电源适配器的 HUB），不要用挂着多个设备的总线供电 HUB |
| BLE 搜不到 | 确认只用 BLE（非经典）；手机蓝牙开启；重启 ESP32。本机广播包只有 31 字节，flags+NUS+FFE0 已占 25，**名字和自定义 UUID 放在 scan response**，扫描工具必须用 active scan 才看得到 `ICAN-ESP32`；启动日志应打印 `[BLE] adv name=1 nus=1 ffe0=1 custom=1 start=1`，任一为 0 就是广播数据没装进去 |
| App 连上但无数据 | 检查 UUID/服务；看 `Serial0` 是否有 `[BLE] RX` |
| F407 收不到 | 检查 GPIO17/18 是否交叉、共地、115200 |
| 松手还在动 | F407 端做最新帧 + 200ms 死区，失联 500ms 硬停；ESP32 已做丢旧帧 |

## 11. 文件

```
ESP32_BLE_Bridge/
  ESP32_BLE_Bridge.ino   # 主程序
  config.h               # 引脚/UUID/参数
  platformio.ini         # 可选 PlatformIO 工程
  docs/protocol.md       # 协议说明
  docs/test.md           # 测试清单
  README.md              # 本文件
```
