#pragma once

// ===================== 固件信息 =====================
#define FW_NAME    "ICAN-Voice-Remote"
#define FW_VERSION "0.1.0"

// ===================== 目标网关 =====================
#define BLE_TARGET_NAME "ICAN-ESP32"
#define BLE_SCAN_MS     4000

// ===== BLE 冷启动自恢复 =====
// 冷上电时若 BLE 控制器/主机同步失败，NimBLEDevice::init() 会无限等下去，
// setup 永远不返回（灯全灭、不扫描）。靠 RST 重启能好，说明是上电瞬态。
// 下面的守卫在 init 超过 3 s 未返回时自动重启，最多 5 次。
#define BLE_BOOT_SETTLE_MS     300U  // 上电后等电源稳定再初始化
#define BLE_INIT_GUARD_MS      3000U // init 超过这么久没返回 → 判定卡死
#define BLE_BOOT_MAX_RESTARTS  5U    // 连续自动重启上限
#define BLE_GUARD_SELFTEST     0     // 1 = init 前故意死循环，验证自恢复
// 连接失败不应把 loop 卡住：库默认 30 s × 2 次重试，最坏 90 s。
// 注意 NimBLEClient::setConnectTimeout() 的单位是毫秒（默认 30000）。
#define BLE_CONNECT_TIMEOUT_MS 5000U
#define BLE_SCAN_FAIL_LIMIT    3U    // 连续 scan 启动失败上限，到顶重启

// ===================== 语音模块 CI1302 =====================
// 模块串口 115200 8N1，协议 AA 55 | B3 | B4 | FB（无校验）
// 电气：模块是 5V 开漏 + 外部上拉，必须做开漏电平转换再接 ESP32
#define VOICE_UART_TX 17
#define VOICE_UART_RX 18
#define VOICE_BAUD    115200

// 临时诊断：把 Serial1 收到的原始字节每 2 s 打一次（含前 8 字节 HEX），
// 用来区分"线上没信号"和"有字节但帧/波特率不对"。查完改回 0。
// 2026-11-22 已确认：开关在烧录位时只有 A5 调试流；切到 STC8 串口模式后
// 收到 AA 55 00 07 FB，诊断结束，保持 0。
#define VOICE_RAW_DEBUG 0

// ===================== 按键 =====================
// 全部按下为低（内部上拉）。本机不安装三键（2026-11-24 定案），
// 引脚定义保留，以后装键可直接启用；停止目前只能靠语音「停止」、
// 网关断链 500 ms 或硬件急停。
#define PTT_PIN     4      // 按住才接受识别结果（未安装）
#define CONFIRM_PIN 5      // 提交语音发射请求（未安装）
#define STOP_PIN    6      // 直接发 STOP（未安装）
// 本机无 PTT 键：正式配置即 0（2026-11-24 定案）。任何被识别词条直接执行，
// 没有 PTT 防误触；旁人说话、播报音二次识别都可能触发命令。
// 若以后装键，改回 1 即恢复"按住才受理"。
#define VOICE_REQUIRE_PTT 0
// 本机无确认键：正式配置保留 300 ms 自动确认——收到 PENDING_CONFIRM 后
// 自动回 CONFIRM（2026-11-24 定案）。0 表示必须按物理确认键。
// 风险：误识别「发射」会在 0.3 s 后直接出球，只有 F407 预检（目标/瞄准/
// 行程）兜底；超出云台行程回 OUT_OF_RANGE 不启动。
#define BENCH_AUTO_CONFIRM_MS 300

// ===================== 指示 =====================
#define STATUS_LED_PIN 2
#define LED_ACTIVE_HIGH 1
#define BUZZER_PIN     7   // 可选，无源蜂鸣器用 tone()

// ===================== 电池（可选） =====================
// 0xFF = 不接（编译期直接关掉采样）。分压比按实际电阻改。
// 台架手持端没装电池，先关掉；装上电池后改回实际引脚。
#define BATTERY_PIN       0xFF
#define BATTERY_DIVIDER   2.0f
#define BATTERY_LOW_MV    3400
// 未接电池时引脚悬空，ADC 实测可到 1.3 V；真电池经 2:1 分压后最低也有 ~1.5 V。
// 引脚电压低于这个值按"没接"处理，避免误报低电、LED 快闪和反复三声。
// 改 BATTERY_DIVIDER 时要按新分压比重新标定（阈值是分压后的引脚电压）。
#define BATTERY_ABSENT_RAW_MV 1450

// ===================== 行为 =====================
#define ACK_TIMEOUT_MS   200    // 等不到 ACK 就重发
#define ACK_MAX_RETRIES  2      // 连同首发一共 3 次
// 收到 PENDING_CONFIRM 后本地等确认的上限。必须与 F407 的
// ROBOT_VOICE_CONFIRM_MS 一致：两边各自计时，超时后都清。
#define VOICE_CONFIRM_MS 3000U
#define CODE_DEBOUNCE_MS 3000   // 同一个词条在这个窗口内只认一次；要盖住模块 ~2 s 的播报时长
// 一次说话内模块可能吐出多个不同 ID（读成表格下一行）。这个窗口内只认第一个，
// 后面的直接丢弃，避免把下一行的命令也执行掉。比赛语速下 800 ms 够用。
#define CODE_BURST_MS    800
// ===================== 链路判据 =====================
// 连上 BLE 不等于能用：A 只有看到本机的第一帧才把 SRC=1 绑定到这条连接，
// 之后的 ACK 才会路由回来。探针是一帧被跟踪的 v1 心跳（F407 对 0x7F 回 OK ACK），
// 收到 ACK 才算 B→A→F407→A→B 全通。
#define VOICE_LINK_PROBE_MS         2000U  // 已通后每 2 s 再验一次
#define VOICE_LINK_PROBE_TIMEOUT_MS  400U  // 单次 ACK 等待
#define VOICE_LINK_PROBE_RETRIES       2U  // 同 SEQ 重发次数
#define VOICE_LINK_FAIL_RECONNECT      2U  // 连续几轮探针失败后主动断开重连

// ===================== 播报回帧 =====================
// 词表 E 列是「被」：模块识别后只吐帧、不自己播；由本机在受理后回一帧
// 接收协议 AA 55 00 <id> FB 触发一次播报（见 语音遥控.md §3.2.3）。
// 改成 0 = 完全静默，功能不受影响，用于回帧导致异常时现场消循环。
#define VOICE_REPLAY_ENABLE 1
// 普通不同 ID 的最小间隔：要盖住一次识别突发（CODE_BURST_MS），
// 但不能像原来那样把 3 s 内的下一条正常命令的播报也吃掉。
#define VOICE_REPLAY_GAP_MS 800
// 同一个 ID 在 3 s 内不重复播：模块会连续重复触发同一个词条。
#define VOICE_REPLAY_SAME_MS 3000
// 彩蛋互播对（0x26↔0x27、0x28↔0x29）在 3 s 内不互播，否则会"你念我、我念你"。
// 只抑制播报，不影响命令执行。
#define VOICE_REPLAY_PARTNER_MS 3000

// ===================== 语音词条 -> 命令 =====================
// 这张表要和「命令词播报词协议列表V3_ICAN.xlsx」里的 B4 ID 一一对应。
// 改一处不改另一处，现象就是"说了没反应"。
#define VOICE_ID_TOP       0x01   // 上旋球
#define VOICE_ID_BACK      0x02   // 下旋球
#define VOICE_ID_LEFT      0x03   // 左旋球
#define VOICE_ID_RIGHT     0x04   // 右旋球
#define VOICE_ID_NONE      0x05   // 默认模式（参数复位，不启停电机）
#define VOICE_ID_FIRE      0x06   // 发射（需确认键；同时开送球与发射轮）
#define VOICE_ID_STOP      0x07   // 停止（停发射轮与送球，不改参数）
#define VOICE_ID_FASTER    0x08   // 快一点（送球档位 +10%）
#define VOICE_ID_SLOWER    0x09   // 慢一点（送球档位 -10%）
// 0x0C / 0x0D / 0x0E 是占位：填之前先去 CI1302 的码表上把这三个词条真的
// 加上并烧进模块，否则说了不会有任何反应（码表对不上＝静默丢弃）。
#define VOICE_ID_DUAL_ON   0x0C   // 双人模式
#define VOICE_ID_DUAL_OFF  0x0D   // 单人模式
#define VOICE_ID_SWITCH    0x0E   // 换人（单人＝重新捕获，双人＝切到另一个人）

// 手动控制词。B4 必须和 ICAN 词表第 24–34 行一致。
#define VOICE_ID_FORWARD     0x10   // 前进
#define VOICE_ID_BACKWARD    0x11   // 后退
#define VOICE_ID_TURN_LEFT   0x12   // 左转
#define VOICE_ID_TURN_RIGHT  0x13   // 右转
#define VOICE_ID_NUDGE_LEFT  0x14   // 往左边一点
#define VOICE_ID_NUDGE_RIGHT 0x15   // 往右边一点
#define VOICE_ID_PRESSURE    0x16   // 上压力（发射基准 +50‰）
#define VOICE_ID_PRESSURE_DOWN 0x17 // 鸭梨山大（发射基准 -50‰）
#define VOICE_ID_PITCH_UP    0x20   // 抬头
#define VOICE_ID_PITCH_DOWN  0x21   // 低头

// 彩蛋词：CI1302 自己播报 D 列，手持端收到码后直接丢弃，不发给 F407。
#define VOICE_ID_EASTER_WJL      0x26   // 吴俊磊 -> 播报「叼毛」
#define VOICE_ID_EASTER_DAOMAO   0x27   // 叼毛   -> 播报「吴俊磊」
#define VOICE_ID_EASTER_KONGZHI  0x28   // 控制题 -> 播报「甘诚煜」
#define VOICE_ID_EASTER_DIANSAI  0x29   // 电赛   -> 播报「控制题」
#define VOICE_ID_EASTER_GCY      0x3B   // 甘诚煜 -> 播报「你不要跑到别人那边去」

// 连接播报（本机主动触发，不是给用户说的）：链路验证通过播「语音模块连接」，
// 手机连上网关播「蓝牙连接」。模块自听回吐这两个 ID 时直接丢弃，防止循环。
#define VOICE_ID_ANN_VOICE       0x2A   // 语音模块连接
#define VOICE_ID_ANN_PHONE       0x2B   // 蓝牙连接
// 两条播报的最小间隔，避免「语音模块连接」还没播完就叠上「蓝牙连接」。
// 实测模块在 2.5 s / 4 s 间隔下会丢掉第二条或只播半句，6 s 才稳定。
#define VOICE_ANNOUNCE_GAP_MS    6000U

// 点动参数：一句话只走一次，F407 到点自己刹车。
// 2026-11-24 台架嫌快，直行/转向都降到原来一半（标称 600 mm/s = 1000‰）。
#define JOG_FWD_MMPS      150
#define JOG_TURN_MMPS     75
#define JOG_LONG_100MS    10     // 前进/后退 1.0 s
#define JOG_TURN_100MS    8      // 左转/右转 0.8 s
#define JOG_SHORT_100MS   4      // 往左/右一点 0.4 s
#define PITCH_NUDGE_CDEG  300    // 3°

// ===================== 默认参数区间 =====================
// 快/慢：送球两路按同一百分比缩放，每次 ±10%，F407 侧钳在 40–150%。
#define FEED_LEVEL_STEP_PCT          10
// 上压力/鸭梨山大：发射基准占空比每次 ±50‰，F407 侧偏移钳 ±250‰。
#define LAUNCH_OFFSET_STEP_PERMILLE  50

// ===================== 调试 =====================
#define DEBUG_BAUD 115200