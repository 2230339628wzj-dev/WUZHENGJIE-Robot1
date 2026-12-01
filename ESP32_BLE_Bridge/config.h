#pragma once

// ===================== 固件信息 =====================
#define FW_NAME    "ICAN-ESP32-BLE-Bridge"
#define FW_VERSION "1.1.0"

// ===================== BLE =====================
#define BLE_DEVICE_NAME "ICAN-ESP32"

// 连接间隔：单位 1.25ms。6=7.5ms，12=15ms
// 两条连接（手机 + 手持）会分享射频时间，间隔留一点余量。
#define BLE_MIN_INTERVAL 12
#define BLE_MAX_INTERVAL 24
#define BLE_LATENCY 0
#define BLE_SUPERVISION_TIMEOUT 400   // 单位 10ms，400=4s
#define BLE_MTU 247

// ===== BLE 冷启动自恢复 =====
// 冷上电时若 BLE 控制器/主机同步失败，NimBLEDevice::init() 会无限等下去，
// setup 永远不返回（灯全灭、不广播）。守卫任务超时后整机重启，最多 5 次。
#define BLE_BOOT_SETTLE_MS     300U  // 上电后等电源稳定再初始化
#define BLE_INIT_GUARD_MS      3000U // init 超过这么久没返回 → 判定卡死
#define BLE_BOOT_MAX_RESTARTS  5U    // 连续自动重启上限
#define BLE_GUARD_SELFTEST     0     // 1 = init 前故意死循环，验证自恢复
#define BLE_ADV_RETRY_MS       2000U // 无连接但广播停了 → 自愈周期

// 同时连接的设备数上限：手机 + 手持，再留一个余量。
// 注意：NimBLE 的 CONFIG_BT_NIMBLE_MAX_CONNECTIONS 也必须 >= 这个数，
// 否则第二个设备连上会被立刻断开。Arduino ESP32 内核默认是 3。
#define MAX_CONNECTIONS 3

// ===================== UART（接 F407） =====================
#define UART_TX_PIN 17
#define UART_RX_PIN 18
#define UART_BAUD   115200

// ===================== 板载/外接 =====================
#define STATUS_LED_PIN 2
#define STATUS_LED_ACTIVE_HIGH 1

#define TEST_BUTTON_PIN 0
#define TEST_BUTTON_ACTIVE_LOW 1

// ===================== 桥接行为 =====================
#define BLE_UART_QUEUE_LEN 4096       // BLE -> UART 的字节队列
#define UART_RX_CHUNK 256             // UART -> BLE 每次读取上限

#define LINK_LOSS_STOP_BYTE 'X'       // 旧 F407 固件认的裸令牌，保留做兜底
#define LINK_LOSS_STOP_REPEAT 3

// ===================== 网关心跳 =====================
// F407 的链路失联窗口是 500 ms，靠"收到任何一帧"刷新。
// 手机不在地场上时没人发心跳，所以必须由网关自己发，否则语音链路
// 会被永久判失联。2 Hz 会正好压在 500 ms 死线上每周期抖一次，必须 5 Hz。
#define GATEWAY_SRC 2
#define GATEWAY_HEARTBEAT_MS 200

// 语音手持端声明自己的来源。这个身份不再"首占先得不可变"：
// B 重启后新连接可以接管旧连接占着的 SRC=1（见 observeSrc）。
#define SRC_VOICE 1

// F407 协议常量（只用到这几个）
#define FRAME_HDR0        0xAA
#define FRAME_HDR1_V1     0x55
#define FRAME_HDR1_V2     0x56
#define CMD_STOP          0x30
#define CMD_HEARTBEAT     0x7F

// A -> B 私有 v1 控制帧：AA 55 01 <seq> 7E 01 <CRC8>
// 手机连上时由网关发给 SRC=1 那条连接，B 收到只播报，不进 F407。
#define CMD_PHONE_EVENT   0x7E

// 新连接多久之后才可能被当成手机：等它先发一帧声明 SRC（B 连上立刻探针）。
#define PHONE_EVENT_GRACE_MS 1500U

// ===================== GATT 服务开关 =====================
#define ENABLE_NUS    1
#define ENABLE_FFE0   1
#define ENABLE_CUSTOM 1

// 自定义服务；App 若要求固定 UUID，改这里
#define CUSTOM_SERVICE_UUID "12345678-1234-1234-1234-1234567890AB"
#define CUSTOM_RX_UUID      "12345678-1234-1234-1234-1234567890AC"
#define CUSTOM_TX_UUID      "12345678-1234-1234-1234-1234567890AD"

// ===================== 调试 =====================
#define DEBUG_BAUD 115200
#define LOOPBACK_DEFAULT false