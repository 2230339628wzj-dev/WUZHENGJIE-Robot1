/*
 * ICAN-ESP32 BLE <-> UART 网关（A 侧，装在车上）
 *
 * 角色：BLE 从机，同时接受手机 App 和手持语音端（ESP32-B）的连接；
 *       把两边的字节原样转给 F407（对面是 USART1），再把 F407 回来的
 *       字节转回 BLE。
 *
 * 硬件：
 *   ESP32-S3-N16R8
 *   COM 口：USB-UART，烧录/调试（Serial0）
 *   UART1：GPIO17=TX -> F407 RX，GPIO18=RX <- F407 TX
 *
 * GATT：NUS / FFE0(FFE1) / 自定义，三个都可写可通知
 *
 * 协议：**字节透传**。网关不构造、不改写应用帧，唯一的例外是本地生成的
 *       两种帧——5 Hz 网关心跳（SRC=2）和断线 STOP。
 *
 * 下行为什么按内容分流：
 *   F407 在同一个串口上同时发 ASCII 文本和 AA55/AA56 二进制帧，而两个客户端
 *   要的东西不一样——手机 App 是纯文本显示，语音端只解析 ACK。所以网关只做
 *   最轻量的拆帧：v1 帧只发给声明过 SRC 的连接（语音端/台架），文本只发给
 *   未声明 SRC 的连接（手机），v2 遥测不上 BLE。这样手机不会满屏乱码，
 *   语音端也不被 5 Hz 遥测刷屏（射频/功耗都省）。
 *
 * 为什么上行只有一个字节流：
 *   F407 那边看到的就是一个串口，两条连接的命令交织在一起，靠帧内的
 *   SRC 字段区分来源。
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include "config.h"

#if ARDUINO_USB_CDC_ON_BOOT
  #define DBG Serial
#else
  #define DBG Serial0
#endif

// SRC 的合法范围（F407 侧：0 手机 / 1 语音 / 2 网关 / 3 台架）
#define SRC_MAX 4

// ---------------- UUID ----------------
static const NimBLEUUID NUS_SERVICE_UUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
static const NimBLEUUID NUS_RX_UUID("6E400002-B5A3-F393-E0A9-E50E24DCCA9E");
static const NimBLEUUID NUS_TX_UUID("6E400003-B5A3-F393-E0A9-E50E24DCCA9E");

static const NimBLEUUID FFE0_SERVICE_UUID((uint16_t)0xFFE0);
static const NimBLEUUID FFE1_CHAR_UUID((uint16_t)0xFFE1);

#if ENABLE_CUSTOM
static const NimBLEUUID CUSTOM_SERVICE_UUID_OBJ(CUSTOM_SERVICE_UUID);
static const NimBLEUUID CUSTOM_RX_UUID_OBJ(CUSTOM_RX_UUID);
static const NimBLEUUID CUSTOM_TX_UUID_OBJ(CUSTOM_TX_UUID);
#endif

// ---------------- 连接表 ----------------
// 按连接句柄索引，断连时立刻清槽，所以句柄复用是安全的。
enum { TXK_NUS = 0, TXK_FFE1 = 1, TXK_CUSTOM = 2, TXK_COUNT = 3 };

struct Peer {
    bool     used;
    uint16_t handle;
    uint8_t  src;      // 0xFF = 还没从它的帧里看出 SRC
    uint8_t  txKind;   // 它最近写到哪个特征，决定回哪个通知
    bool     demoted;  // 被新语音连接接管的旧 B：仍挂着，但不再是语音端/手机
    uint32_t bornMs;   // 连接建立时刻（手机在场判定的宽限用）
    uint32_t lastMs;
};

static Peer g_peers[MAX_CONNECTIONS];

static QueueHandle_t g_bleToUart = nullptr;
/* 上行队列的入队锁：BLE 宿主任务的 onWrite 和 loop 里的网关心跳会并发
 * 入队，没有锁时两者的字节会交错，F407 收到的是两个半帧拼成的 NAK。 */
static SemaphoreHandle_t g_uartQueueLock = nullptr;
static volatile bool g_loopback = LOOPBACK_DEFAULT;
static volatile uint32_t g_uartTxBytes = 0;
static volatile uint32_t g_bleRxBytes = 0;
static volatile uint32_t g_txtBytes = 0;
static volatile uint32_t g_binFrames = 0;
static volatile uint32_t g_v2Dropped = 0;
static uint8_t g_heartbeatSeq = 0;

/* 手机在场事件：手机连上（或手机先连、语音端后认领）时给 SRC=1 发一帧
 * v1 控制帧 0x7E，让手持端播报"蓝牙连接"。只在 BLE 内部走，不进 F407。 */
static volatile uint32_t s_voiceClaimSeq = 0;   // 每次 SRC=1 认领 +1
static uint32_t s_phoneEventClaimSeq = 0;
static bool     s_phonePresent = false;
static uint8_t  s_phoneEventSeq = 0;

static NimBLECharacteristic* g_nusTx = nullptr;
static NimBLECharacteristic* g_ffe1 = nullptr;
#if ENABLE_CUSTOM
static NimBLECharacteristic* g_customTx = nullptr;
#endif

static bool notifyPeer(Peer* p, const uint8_t* data, size_t len);
static void notifyText(const uint8_t* data, size_t len);
static void notifyBinary(const uint8_t* data, size_t len);

// ---------------- BLE 启动看门狗 ----------------
/* NimBLEDevice::init() 在控制器/主机同步失败时会无限等下去（库内 while(!m_synced)），
 * setup 永远不返回：灯灭、不广播，任何客户端都连不上，只能按 RST。冷上电电源未稳时偶发。
 * 守卫任务在 init 超过 BLE_INIT_GUARD_MS 未返回时整机重启；连续次数存在
 * RTC 内存里跨软件复位保留，断电或按 RST 视为人工干预、计数清零。
 * 注意：这段必须放在 struct Peer 之后——Arduino 会把函数原型插到首个函数定义前，
 * 放前面会让 Peer 的原型出现在结构体声明之前。 */
#define BOOT_GUARD_MAGIC 0x1CA9B007u
RTC_NOINIT_ATTR static uint32_t s_bgMagic;
RTC_NOINIT_ATTR static uint32_t s_bgRestarts;
static volatile bool s_bleInitDone = false;
static volatile bool s_bgGaveUp = false;

static void bootGuardTask(void*)
{
    uint32_t t0 = millis();

    while (!s_bleInitDone && (millis() - t0) < BLE_INIT_GUARD_MS) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (s_bleInitDone) {
        vTaskDelete(nullptr);
        return;
    }
    if (s_bgRestarts < BLE_BOOT_MAX_RESTARTS) {
        s_bgRestarts++;
        DBG.printf("[BOOT] BLE init hung, restart %u/%u\n",
                   (unsigned)s_bgRestarts, (unsigned)BLE_BOOT_MAX_RESTARTS);
        delay(50);
        esp_restart();
    }

    /* 连续 5 次都卡：不无限重启，100 ms 快闪提示检查供电。 */
    s_bgGaveUp = true;
    bool on = false;
    for (;;) {
        on = !on;
        digitalWrite(STATUS_LED_PIN, (on == (STATUS_LED_ACTIVE_HIGH != 0)) ? HIGH : LOW);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void bootGuardArm()
{
    esp_reset_reason_t rr = esp_reset_reason();
    if (rr != ESP_RST_SW || s_bgMagic != BOOT_GUARD_MAGIC) {
        s_bgRestarts = 0;
    }
    s_bgMagic = BOOT_GUARD_MAGIC;
    xTaskCreatePinnedToCore(bootGuardTask, "bleGuard", 3072, nullptr, 1, nullptr, 0);
}

// ---------------- 连接表操作 ----------------
static Peer* peerFind(uint16_t handle) {
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        if (g_peers[i].used && g_peers[i].handle == handle) return &g_peers[i];
    }
    return nullptr;
}

static Peer* peerAlloc(uint16_t handle) {
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        if (!g_peers[i].used) {
            g_peers[i].used = true;
            g_peers[i].handle = handle;
            g_peers[i].src = 0xFF;
            g_peers[i].txKind = TXK_NUS;
            g_peers[i].demoted = false;
            g_peers[i].bornMs = millis();
            g_peers[i].lastMs = millis();
            return &g_peers[i];
        }
    }
    return nullptr;
}

static void peerFree(uint16_t handle) {
    Peer* p = peerFind(handle);
    if (p) p->used = false;
}

static uint8_t peerCount() {
    uint8_t n = 0;
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        if (g_peers[i].used) n++;
    }
    return n;
}

/* 首占先得以外，语音身份（SRC=1）允许被新连接接管：B 重启后旧连接可能还挂在
 * 连接表里，若不接管，新 B 永远收不到 ACK（A 只把 v1 回给已声明 SRC 的连接）。 */
static Peer* peerFindBySrc(uint8_t src, uint16_t exceptHandle) {
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        Peer* p = &g_peers[i];
        if (p->used && p->handle != exceptHandle && p->src == src) return p;
    }
    return nullptr;
}

/* 只用来决定"断线时停不停机器"，不参与路由。 */
static void observeSrc(Peer* p, const uint8_t* d, size_t n) {
    if (p->src != 0xFF || p->demoted) return;
    for (size_t i = 0; i + 2 < n; i++) {
        if (d[i] == FRAME_HDR0 &&
            (d[i + 1] == FRAME_HDR1_V1 || d[i + 1] == FRAME_HDR1_V2)) {
            uint8_t s = d[i + 2];
            if (s >= SRC_MAX) return;
            Peer* holder = peerFindBySrc(s, p->handle);
            if (holder) {
                if (s != SRC_VOICE) return;
                /* 旧连接保留在表里但降为未声明：它超时断开时 src==0xFF，
                 * 不会把正在工作的新 B 一起 STOP 掉。标记 demoted 后它既不算
                 * 手机（不收回文本），也不再参与任何认领。 */
                holder->src = 0xFF;
                holder->demoted = true;
                DBG.printf("[BLE] SRC=1 takeover old=%u new=%u\n",
                           holder->handle, p->handle);
            }
            p->src = s;
            if (s == SRC_VOICE) s_voiceClaimSeq++;
            DBG.printf("[BLE] handle %u claims SRC=%u\n", p->handle, s);
            return;
        }
    }
}

// ---------------- CRC8（与 F407 的 Comm_Crc8 同参数） ----------------
static uint8_t crc8(const uint8_t* d, uint16_t n) {
    uint8_t crc = 0x00;
    for (uint16_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

// ---------------- 下行：UART -> BLE ----------------
static NimBLECharacteristic* txCharFor(uint8_t kind) {
    switch (kind) {
#if ENABLE_NUS
        case TXK_NUS:  return g_nusTx;
#endif
#if ENABLE_FFE0
        case TXK_FFE1: return g_ffe1;
#endif
#if ENABLE_CUSTOM
        case TXK_CUSTOM: return g_customTx;
#endif
        default: return nullptr;
    }
}

static NimBLECharacteristic* txCharWithFallback(uint8_t kind) {
    static const uint8_t order[TXK_COUNT] = { TXK_NUS, TXK_FFE1, TXK_CUSTOM };
    NimBLECharacteristic* c = txCharFor(kind);
    if (c) return c;
    for (uint8_t i = 0; i < TXK_COUNT; i++) {
        c = txCharFor(order[i]);
        if (c) return c;
    }
    return nullptr;
}

static bool notifyPeer(Peer* p, const uint8_t* data, size_t len) {
    if (!p || !p->used || len == 0) return false;

    NimBLECharacteristic* ch = txCharWithFallback(p->txKind);
    if (!ch) return false;

    // 一条通知的属性值不能超过 ATT MTU-3。手机 App 没主动协商 MTU 时
    // 默认就是 23，超长的值在手机侧会被拆坏（表现：文本行只显示前 20
    // 字节，后面全是乱码）。所以这里按对端 MTU 自己分片。
    uint16_t mtu = NimBLEDevice::getServer()->getPeerMTU(p->handle);
    size_t maxLen = (mtu > 3) ? (size_t)(mtu - 3) : 20;

    bool ok = true;
    for (size_t off = 0; off < len; off += maxLen) {
        size_t n = len - off;
        if (n > maxLen) n = maxLen;
        // 指定句柄 = 只发给这一条连接。无参 notify 会发给所有订阅者，
        // 那就是"同一份数据发好几遍"的根源。
        // 缓冲区被占满时 notify 返回 false，帧会被静默丢掉——调用方若在乎
        // （如 phone-on 事件）必须自己重试。
        if (!ch->notify(data + off, n, p->handle)) ok = false;
    }
    return ok;
}

/* 文本给手机这类"没声明过 SRC"的连接；声明过 SRC 的（语音端/台架）拿到会
 * 白白占射频，而且它们的解析器也不看文本。 */
static void notifyText(const uint8_t* data, size_t len) {
    if (len == 0) return;
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        Peer* p = &g_peers[i];
        if (p->used && !p->demoted && p->src == 0xFF) notifyPeer(p, data, len);
    }
}

/* v1 ACK 只给声明过 SRC 的连接：语音端按 SRC/SEQ 过滤，台架同理。 */
static void notifyBinary(const uint8_t* data, size_t len) {
    if (len == 0) return;
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        Peer* p = &g_peers[i];
        if (p->used && p->src != 0xFF) notifyPeer(p, data, len);
    }
}

// ---------------- 手机在场事件（A -> B，仅 BLE 内部） ----------------
/* 手机连着时不会声明 SRC（App 只发文本），所以"已连接、未声明、非接管残骸、
 * 且已过宽限期"的连接就当作手机。宽限期避免新 B 在发出第一帧前被误判成手机。 */
static Peer* phonePeer() {
    uint32_t now = millis();
    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        Peer* p = &g_peers[i];
        if (p->used && !p->demoted && p->src == 0xFF &&
            (uint32_t)(now - p->bornMs) >= PHONE_EVENT_GRACE_MS) {
            return p;
        }
    }
    return nullptr;
}

static bool sendPhoneEvent() {
    Peer* v = peerFindBySrc(SRC_VOICE, 0xFFFFU);
    if (!v) return false;

    uint8_t f[7];
    f[0] = FRAME_HDR0;
    f[1] = FRAME_HDR1_V1;
    f[2] = SRC_VOICE;
    f[3] = s_phoneEventSeq++;
    f[4] = CMD_PHONE_EVENT;
    f[5] = 1;                 // 1 = 手机已连接
    f[6] = crc8(&f[2], 4);
    bool ok = notifyPeer(v, f, sizeof(f));
    DBG.printf("[BLE] event phone-on -> voice%s\n", ok ? "" : " (notify busy)");
    return ok;
}

/* 两个触发条件：
 *   1) 手机在场 false→true（B 已认领的前提下）；
 *   2) 语音端刚认领（覆盖"手机先连、B 后连"，此时在场条件已经成立）。
 * 事件帧和 B 的探针 ACK 常在同一个循环里发出，NimBLE 缓冲区满时 notify
 * 会失败；这里保留 pending，隔 100 ms 重试（最多 ~3 s），否则 B 会漏播
 * 「蓝牙连接」。 */
static void servicePhoneEvent() {
    static bool s_eventPending = false;
    static uint32_t s_lastTryMs = 0;
    static uint8_t s_tries = 0;

    uint32_t now = millis();
    bool voice = peerFindBySrc(SRC_VOICE, 0xFFFFU) != nullptr;
    bool present = voice && (phonePeer() != nullptr);

    if (present && (!s_phonePresent || s_voiceClaimSeq != s_phoneEventClaimSeq)) {
        s_eventPending = true;
        s_tries = 0;
    }
    s_phonePresent = present;

    if (!present) {
        s_eventPending = false;
        return;
    }
    if (!s_eventPending) return;
    if (s_tries != 0 && (uint32_t)(now - s_lastTryMs) < 100U) return;

    s_lastTryMs = now;
    s_tries++;
    if (sendPhoneEvent()) {
        s_eventPending = false;
        s_phoneEventClaimSeq = s_voiceClaimSeq;
    } else if (s_tries >= 30U) {
        s_eventPending = false;
        DBG.println("[BLE] event phone-on give up");
    }
}

// ---------------- 上行：BLE -> UART ----------------
/* 调用方必须已持有 g_uartQueueLock。逐字节入队，满了丢最老的字节。 */
static void queueBytesLocked(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        if (xQueueSend(g_bleToUart, &data[i], 0) != pdTRUE) {
            uint8_t dropped;
            xQueueReceive(g_bleToUart, &dropped, 0);
            xQueueSend(g_bleToUart, &data[i], 0);
        }
    }
}

static void queueBytes(const uint8_t* data, size_t len) {
    if (len == 0) return;
    xSemaphoreTake(g_uartQueueLock, portMAX_DELAY);
    queueBytesLocked(data, len);
    xSemaphoreGive(g_uartQueueLock);
}

static void bleRxPush(const uint8_t* data, size_t len) {
    if (len == 0) return;

    xSemaphoreTake(g_uartQueueLock, portMAX_DELAY);
    // 急停优先：单字节 'X' 先清空旧队列，别让它排在几百毫秒的摇杆数据后面
    if (len == 1 && data[0] == LINK_LOSS_STOP_BYTE) {
        xQueueReset(g_bleToUart);
    }
    queueBytesLocked(data, len);
    xSemaphoreGive(g_uartQueueLock);
}

// ---------------- BLE 特性回调 ----------------
class RxCallbacks : public NimBLECharacteristicCallbacks {
public:
    explicit RxCallbacks(uint8_t kind) : m_kind(kind) {}

    void onWrite(NimBLECharacteristic* pCharacteristic,
                 NimBLEConnInfo& connInfo) override {
        NimBLEAttValue value = pCharacteristic->getValue();
        if (value.length() == 0) return;

        Peer* p = peerFind(connInfo.getConnHandle());
        if (p) {
            p->txKind = m_kind;
            p->lastMs = millis();
            observeSrc(p, value.data(), value.length());
        }

        g_bleRxBytes = g_bleRxBytes + value.length();
        bleRxPush(value.data(), value.length());

        if (g_loopback && p) {
            notifyPeer(p, value.data(), value.length());
        }

        DBG.printf("[BLE] RX %u bytes\n", (unsigned)value.length());
    }

private:
    uint8_t m_kind;
};

// ---------------- 断线停止 ----------------
static void uartSendLinkLoss(uint8_t src) {
    uint8_t f[7];
    f[0] = FRAME_HDR0;
    f[1] = FRAME_HDR1_V1;
    f[2] = src;
    f[3] = 0;
    f[4] = CMD_STOP;
    f[5] = 0;
    f[6] = crc8(&f[2], 4);
    /* 一帧真 STOP + 3 个裸令牌必须连续入队：中间插进一个心跳帧会破坏 STOP 帧的
     * CRC，F407 就只能靠裸令牌兜底了。 */
    xSemaphoreTake(g_uartQueueLock, portMAX_DELAY);
    queueBytesLocked(f, sizeof(f));

    // 老固件只认裸 'X'，保留做兜底
    for (int i = 0; i < LINK_LOSS_STOP_REPEAT; i++) {
        uint8_t x = LINK_LOSS_STOP_BYTE;
        queueBytesLocked(&x, 1);
    }
    xSemaphoreGive(g_uartQueueLock);
    DBG.printf("[UART] link-loss stop (src=%u)\n", src);
}

// ---------------- 网关心跳 ----------------
static void serviceHeartbeat() {
    static uint32_t last = 0;
    static bool first = true;
    uint32_t now = millis();

    if (!first && (now - last) < GATEWAY_HEARTBEAT_MS) return;
    last = now;
    first = false;

    uint8_t f[7];
    xSemaphoreTake(g_uartQueueLock, portMAX_DELAY);
    if (uxQueueSpacesAvailable(g_bleToUart) < sizeof(f)) {  // 不写半帧
        xSemaphoreGive(g_uartQueueLock);
        return;
    }

    f[0] = FRAME_HDR0;
    f[1] = FRAME_HDR1_V1;
    f[2] = GATEWAY_SRC;
    f[3] = g_heartbeatSeq++;
    f[4] = CMD_HEARTBEAT;
    f[5] = 0;
    f[6] = crc8(&f[2], 4);
    queueBytesLocked(f, sizeof(f));
    xSemaphoreGive(g_uartQueueLock);
}

// ---------------- BLE 连接回调 ----------------
class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
        Peer* p = peerAlloc(connInfo.getConnHandle());
        if (!p) {
            DBG.println("[BLE] connect refused: peer table full");
            pServer->disconnect(connInfo.getConnHandle());
            return;
        }

        pServer->updateConnParams(connInfo.getConnHandle(),
                                  BLE_MIN_INTERVAL, BLE_MAX_INTERVAL,
                                  BLE_LATENCY, BLE_SUPERVISION_TIMEOUT);

        // 必须重新开广播，否则第二个设备扫不到
        NimBLEDevice::startAdvertising();

        DBG.printf("[BLE] connected handle=%u conns=%u\n",
                   connInfo.getConnHandle(), (unsigned)peerCount());
    }

    void onDisconnect(NimBLEServer* pServer,
                      NimBLEConnInfo& connInfo, int reason) override {
        Peer* p = peerFind(connInfo.getConnHandle());
        uint8_t src = p ? p->src : 0xFF;
        peerFree(connInfo.getConnHandle());

        // 只有"控制器走了"或"一个都不剩"才停机器。
        // 手机只是显示屏，它断开不该把正在服务中的语音端一起停掉。
        if (src == 1 || peerCount() == 0) {
            uartSendLinkLoss(src == 0xFF ? 0 : src);
        }

        NimBLEDevice::startAdvertising();

        DBG.printf("[BLE] disconnected handle=%u src=%u reason=%d conns=%u\n",
                   connInfo.getConnHandle(), (unsigned)src, reason,
                   (unsigned)peerCount());
    }
};

// ---------------- 创建服务 ----------------
static void createBleService(const NimBLEUUID& serviceUuid,
                             const NimBLEUUID& rxUuid,
                             const NimBLEUUID& txUuid,
                             uint8_t txKind,
                             NimBLECharacteristic** txOut) {
    NimBLEService* service = NimBLEDevice::getServer()->createService(serviceUuid);

    NimBLECharacteristic* rx = service->createCharacteristic(
        rxUuid,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    rx->setCallbacks(new RxCallbacks(txKind));

    NimBLECharacteristic* tx = service->createCharacteristic(
        txUuid,
        NIMBLE_PROPERTY::NOTIFY
    );
    // CCCD（0x2902）由 NimBLE 自动添加，不需要手动 createDescriptor
    // 服务在 server 启动时一起起，不需要单独 start()

    *txOut = tx;
}

// ---------------- UART 任务 ----------------
static void uartTxTask(void*) {
    esp_task_wdt_add(NULL);
    uint8_t b;
    for (;;) {
        /* 带超时接收：portMAX_DELAY 时一旦上行长时间没字节（客户端都断开、
         * 网关心跳又被队列满挡掉），任务就阻塞超过 TWDT 的 5 s 直接 panic。
         * 每轮无条件喂狗，把"有没有数据"和"任务还活着"解耦。 */
        if (xQueueReceive(g_bleToUart, &b, pdMS_TO_TICKS(50)) == pdTRUE) {
            Serial1.write(b);
            g_uartTxBytes = g_uartTxBytes + 1;
        }
        esp_task_wdt_reset();
    }
}

// ---------------- 下行拆帧：文本 / v1 帧 / v2 帧 ----------------
// v1（AA 55）：固定 7 字节；v2（AA 56）：第 6 字节是 len，总长 7+len
// （与 F407 的 Comm_BuildFrame/Comm_BuildFrameV2 一致）。ASCII 文本里不会
// 出现 0xAA，所以按"AA 开头就是二进制"判断足够，不需要校验 CRC。
#define TEXT_CHUNK 128
#define FRAME_BUF   40

static uint8_t s_text[TEXT_CHUNK];
static uint8_t s_textLen;
static uint8_t s_frame[FRAME_BUF];
static uint8_t s_frameLen;
static uint8_t s_frameNeed;

/* 诊断：文本通道里本该只有 ASCII。高位字节从哪来（拆帧失步/丢字节）要看样本。 */
static volatile uint32_t g_txtHiBytes = 0;
static volatile uint32_t g_txtLines = 0;

static void textFlush(void)
{
    if (s_textLen == 0) return;

    uint8_t hi = 0;
    for (uint8_t i = 0; i < s_textLen; i++) {
        if (s_text[i] >= 0x80) hi++;
        if (s_text[i] == '\n') g_txtLines++;
    }
    if (hi > 0) {
        g_txtHiBytes += hi;
        static uint32_t lastDump = 0;
        uint32_t now = millis();
        if (now - lastDump >= 1000) {
            lastDump = now;
            char hex[3 * 16 + 1];
            uint8_t n = s_textLen < 16 ? s_textLen : 16;
            for (uint8_t i = 0; i < n; i++) {
                snprintf(hex + i * 3, 4, "%02X ", s_text[i]);
            }
            hex[n * 3] = '\0';
            DBG.printf("[TXT] hi=%u len=%u %s\n", (unsigned)hi,
                       (unsigned)s_textLen, hex);
        }
    }

    notifyText(s_text, s_textLen);
    g_txtBytes += s_textLen;
    s_textLen = 0;
}

static void textPush(uint8_t b)
{
    if (s_textLen >= TEXT_CHUNK) textFlush();
    s_text[s_textLen++] = b;
}

static void routeFrame(const uint8_t* f, uint8_t n)
{
    textFlush();                     /* 帧之前的文本先发，保持字节顺序 */
    if (f[1] == FRAME_HDR1_V1) {
        g_binFrames++;
        notifyBinary(f, n);
    } else {
        g_v2Dropped++;               /* 遥测/查询回复：没人需要，不上 BLE */
    }
}

static void rxByte(uint8_t b)
{
    if (s_frameLen == 0) {
        if (b == FRAME_HDR0) { s_frame[0] = b; s_frameLen = 1; }
        else textPush(b);
        return;
    }
    if (s_frameLen == 1) {
        if (b == FRAME_HDR1_V1) {
            s_frame[1] = b; s_frameLen = 2; s_frameNeed = 7;
            return;
        }
        if (b == FRAME_HDR1_V2) {
            s_frame[1] = b; s_frameLen = 2;
            /* 长度字节要到第 6 字节才知道，这里先给个"至少 6"的值，
             * 否则 3 >= 0 会立刻判帧结束，后面的负载全部漏成文本。 */
            s_frameNeed = 6;
            return;
        }
        textPush(s_frame[0]);        /* 假帧头：AA 当文本，当前字节重新走 */
        s_frameLen = 0;
        rxByte(b);
        return;
    }
    s_frame[s_frameLen++] = b;
    if (s_frame[1] == FRAME_HDR1_V2 && s_frameLen == 6) {
        uint8_t plen = s_frame[5];
        if (plen > (FRAME_BUF - 7)) plen = FRAME_BUF - 7;
        s_frameNeed = (uint8_t)(7 + plen);
    }
    if (s_frameLen >= s_frameNeed) {
        routeFrame(s_frame, s_frameLen);
        s_frameLen = 0;
    }
}

static void uartRxTask(void*) {
    esp_task_wdt_add(NULL);
    uint8_t buf[UART_RX_CHUNK];
    for (;;) {
        int avail = Serial1.available();
        if (avail > 0) {
            int n = avail > UART_RX_CHUNK ? UART_RX_CHUNK : avail;
            int r = Serial1.read(buf, n);
            for (int i = 0; i < r; i++) {
                rxByte(buf[i]);
            }
            textFlush();
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        esp_task_wdt_reset();
    }
}

// ---------------- 状态灯 ----------------
/* 三种状态一眼可分：
 *   常亮          = 语音端（SRC=1）已认领，ACK 能路由回去
 *   1 s 周期双闪  = 有连接，但还没有语音端认领（手机已连 / B 还没开口）
 *   500 ms 慢闪   = 无连接，正在广播
 */
static void updateLed() {
    uint32_t now = millis();

    /* 守卫放弃重启后由 bootGuardTask 独占 LED（100 ms 快闪）。 */
    if (s_bgGaveUp) {
        return;
    }

    bool on;
    if (peerFindBySrc(SRC_VOICE, 0xFFFFU)) {
        on = true;
    } else if (peerCount() > 0) {
        uint32_t ph = now % 1000U;
        on = (ph < 100U) || (ph >= 200U && ph < 300U);
    } else {
        on = (now % 1000U) < 500U;
    }

    bool level = (on == (STATUS_LED_ACTIVE_HIGH != 0));
    digitalWrite(STATUS_LED_PIN, level ? HIGH : LOW);
}

// ---------------- 测试按键（BOOT） ----------------
static void updateButton() {
    static bool lastPressed = false;
    static uint32_t lastChange = 0;
    bool pressed = TEST_BUTTON_ACTIVE_LOW
                 ? (digitalRead(TEST_BUTTON_PIN) == LOW)
                 : (digitalRead(TEST_BUTTON_PIN) == HIGH);
    uint32_t now = millis();

    if (pressed != lastPressed && (now - lastChange) > 30) {
        lastChange = now;
        lastPressed = pressed;
        if (pressed) {
            g_loopback = !g_loopback;
            DBG.printf("[TEST] loopback=%d\n", (int)g_loopback);
        }
    }
}

// ---------------- setup ----------------
void setup() {
    DBG.begin(DEBUG_BAUD);
    delay(100);
    DBG.printf("\n%s %s\n", FW_NAME, FW_VERSION);

    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, STATUS_LED_ACTIVE_HIGH ? LOW : HIGH);

    pinMode(TEST_BUTTON_PIN, TEST_BUTTON_ACTIVE_LOW ? INPUT_PULLUP : INPUT);

    for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
        g_peers[i].used = false;
    }

    // 只用 BLE，关闭 Wi-Fi，避免 2.4G 共存抖动
    WiFi.mode(WIFI_OFF);
    esp_wifi_stop();

    // UART1 接 F407
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    DBG.printf("[UART] TX=%d RX=%d %d 8N1\n", UART_TX_PIN, UART_RX_PIN, UART_BAUD);

    /* TWDT 必须在 UART 任务创建之前初始化：任务里第一件事就是 esp_task_wdt_add，
     * 之前放在 setup 末尾，订阅全部失败。ESP_ERR_INVALID_STATE 表示内核已预初始化，
     * 属正常，不是错误。 */
    esp_task_wdt_config_t twdt_config = {
        .timeout_ms = 5000,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    esp_err_t twdt = esp_task_wdt_init(&twdt_config);
    if (twdt != ESP_OK && twdt != ESP_ERR_INVALID_STATE) {
        DBG.printf("[SYS] twdt init=%d\n", (int)twdt);
    }

    g_bleToUart = xQueueCreate(BLE_UART_QUEUE_LEN, sizeof(uint8_t));
    if (!g_bleToUart) {
        DBG.println("[FATAL] queue create failed");
        while (true) delay(1000);
    }
    g_uartQueueLock = xSemaphoreCreateMutex();
    if (!g_uartQueueLock) {
        DBG.println("[FATAL] queue lock create failed");
        while (true) delay(1000);
    }

    xTaskCreatePinnedToCore(uartTxTask, "uartTx", 4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(uartRxTask, "uartRx", 4096, nullptr, 2, nullptr, 1);

    // ---------------- BLE ----------------
    /* 先记复位原因、再等电源稳定、最后才武装守卫：守卫的 BLE_INIT_GUARD_MS
     * 预算只覆盖 init 本身，不被 settle 延时吃掉。 */
    esp_reset_reason_t resetReason = esp_reset_reason();
    delay(BLE_BOOT_SETTLE_MS);
    bootGuardArm();
    DBG.printf("[SYS] reset_reason=%d restarts=%u\n",
               (int)resetReason, (unsigned)s_bgRestarts);
#if BLE_GUARD_SELFTEST
    /* 只用于验证自恢复：正常固件必须保持 0。 */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
#endif

    NimBLEDevice::init(BLE_DEVICE_NAME);
    s_bleInitDone = true;
    NimBLEDevice::setMTU(BLE_MTU);

    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

#if ENABLE_NUS
    createBleService(NUS_SERVICE_UUID, NUS_RX_UUID, NUS_TX_UUID, TXK_NUS, &g_nusTx);
#endif

#if ENABLE_FFE0
    {
        NimBLEService* ffe0 = server->createService(FFE0_SERVICE_UUID);
        g_ffe1 = ffe0->createCharacteristic(
            FFE1_CHAR_UUID,
            NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::NOTIFY
        );
        g_ffe1->setCallbacks(new RxCallbacks(TXK_FFE1));
    }
#endif

#if ENABLE_CUSTOM
    createBleService(CUSTOM_SERVICE_UUID_OBJ, CUSTOM_RX_UUID_OBJ,
                     CUSTOM_TX_UUID_OBJ, TXK_CUSTOM, &g_customTx);
#endif

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    /* 传统广播包只有 31 字节：flags(3) + NUS(18) + FFE0(4) 已占 25，
     * 名字和自定义 UUID 放不进广播包。打开 scan response 后它们改放那里
     * （18+12=30），客户端必须 active scan 才能看到名字。 */
    adv->enableScanResponse(true);
    bool okName = adv->setName(BLE_DEVICE_NAME);
    bool okNus = true, okFfe0 = true, okCustom = true;
#if ENABLE_NUS
    okNus = adv->addServiceUUID(NUS_SERVICE_UUID);
#endif
#if ENABLE_FFE0
    okFfe0 = adv->addServiceUUID(FFE0_SERVICE_UUID);
#endif
#if ENABLE_CUSTOM
    okCustom = adv->addServiceUUID(CUSTOM_SERVICE_UUID_OBJ);
#endif
    bool okStart = adv->start();

    DBG.printf("[BLE] adv name=%d nus=%d ffe0=%d custom=%d start=%d\n",
               (int)okName, (int)okNus, (int)okFfe0, (int)okCustom, (int)okStart);
    if (!okStart) {
        DBG.println("[FATAL] advertising start failed");
    }

    DBG.printf("[BLE] advertising as \"%s\", max %u connections\n",
               BLE_DEVICE_NAME, (unsigned)MAX_CONNECTIONS);
    DBG.println("[BLE] 注意：NimBLE 内核的 MAX_CONNECTIONS 必须 >= 上面这个数");

    esp_task_wdt_add(NULL);
    DBG.println("[SYS] ready");
}

// ---------------- loop ----------------
void loop() {
    updateLed();
    updateButton();
    serviceHeartbeat();
    servicePhoneEvent();
    esp_task_wdt_reset();

    static uint32_t lastStats = 0;
    uint32_t now = millis();

    /* 广播自愈：init 成功但广播没起来/被内核停掉时，没有任何客户端能扫描到。
     * 有连接也要补——B 断线重连时，残留下的一条连接不应让广播一直停着。 */
    static uint32_t lastAdvCheck = 0;
    if (peerCount() < MAX_CONNECTIONS && now - lastAdvCheck >= BLE_ADV_RETRY_MS) {
        lastAdvCheck = now;
        NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
        if (adv && !adv->isAdvertising()) {
            bool ok = adv->start();
            DBG.printf("[BLE] adv restart=%d\n", (int)ok);
        }
    }

    if (now - lastStats >= 5000) {
        lastStats = now;
        NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
        DBG.printf("[STAT] conns=%u voice=%d phone=%d adv=%d loopback=%d ble_rx=%lu "
                   "uart_tx=%lu txt=%lu hi=%lu nl=%lu ack=%lu v2drop=%lu\n",
                   (unsigned)peerCount(),
                   (int)(peerFindBySrc(SRC_VOICE, 0xFFFFU) != nullptr),
                   (int)s_phonePresent,
                   (int)(adv && adv->isAdvertising()), (int)g_loopback,
                   (unsigned long)g_bleRxBytes, (unsigned long)g_uartTxBytes,
                   (unsigned long)g_txtBytes, (unsigned long)g_txtHiBytes,
                   (unsigned long)g_txtLines, (unsigned long)g_binFrames,
                   (unsigned long)g_v2Dropped);
        for (uint8_t i = 0; i < MAX_CONNECTIONS; i++) {
            if (g_peers[i].used) {
                DBG.printf("  handle=%u src=%u d=%d mtu=%u age=%lu\n",
                           g_peers[i].handle, (unsigned)g_peers[i].src,
                           (int)g_peers[i].demoted,
                           (unsigned)NimBLEDevice::getServer()->getPeerMTU(
                               g_peers[i].handle),
                           (unsigned long)(now - g_peers[i].lastMs));
            }
        }
    }

    delay(10);
}