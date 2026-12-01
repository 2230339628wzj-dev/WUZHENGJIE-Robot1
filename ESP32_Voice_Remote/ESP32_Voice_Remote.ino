/*
 * ICAN 语音手持端（B 侧）
 *
 * 角色：
 *   - BLE 主机，扫描并连接车上的网关 ESP32-A（设备名 ICAN-ESP32）
 *   - UART 接 CI1302 语音模块，把识别到的命令词包成 F407 的 v1/v2 帧发出去
 *   - 两个按键：PTT（按住才认语音）、确认键（提交语音发射请求）
 *   - 另一个按键：急停/停止，任何时候都能发
 *
 * 为什么发射要两步：
 *   语音只发 FIRE「请求」，F407 回 PENDING_CONFIRM 并开一个 3 秒窗口；
 *   只有物理确认键发出的 CONFIRM 才真正出球。这样一次误识别打不出球。
 *
 * 重发策略：
 *   200 ms 等不到 ACK 就重发，最多重发 2 次（一共 3 次）。重发用**同一个 SEQ**，
 *   F407 那边会去重但仍回 ACK，所以重发是安全的、不会打两枪。
 *
 * 注意：不要图省事把 CI1302 直接接到 F407 —— 两边帧头都是 AA 55，
 *       F407 会把 5 字节的语音帧当 7 字节 v1 帧去解析。必须先经过本机。
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_system.h>
#include <string.h>
#include "config.h"
#include "ican_frame.h"
#include "voice_frame.h"

#if ARDUINO_USB_CDC_ON_BOOT
  #define DBG Serial
#else
  #define DBG Serial0
#endif

// ---------------- BLE 启动看门狗 ----------------
/* NimBLEDevice::init() 在控制器/主机同步失败时会无限等下去（库内 while(!m_synced)），
 * setup 永远不返回：灯灭、不扫描，只能按 RST。冷上电电源未稳时偶发。
 * 守卫任务在 init 超过 BLE_INIT_GUARD_MS 未返回时整机重启；连续次数存在
 * RTC 内存里跨软件复位保留，断电或按 RST 视为人工干预、计数清零。 */
#define BOOT_GUARD_MAGIC 0x1CA9B007u
RTC_NOINIT_ATTR static uint32_t s_bgMagic;
RTC_NOINIT_ATTR static uint32_t s_bgRestarts;
/* 扫描连续起不来时的重启计数。和 BLE-init 守卫分开：两者的病因不同，
 * 共用一个预算会让 init 的 5 次被扫描失败提前吃掉、反之亦然。 */
RTC_NOINIT_ATTR static uint32_t s_scanRestarts;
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

    /* 连续 5 次都卡：不无限重启，100 ms 快闪提示检查供电/模块。 */
    s_bgGaveUp = true;
    bool on = false;
    for (;;) {
        on = !on;
        digitalWrite(STATUS_LED_PIN, (on == (LED_ACTIVE_HIGH != 0)) ? HIGH : LOW);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void bootGuardArm()
{
    esp_reset_reason_t rr = esp_reset_reason();
    if (rr != ESP_RST_SW || s_bgMagic != BOOT_GUARD_MAGIC) {
        s_bgRestarts = 0;
        s_scanRestarts = 0;   /* 断电 / 按 RST 视为人工干预，两个计数一起清零 */
    }
    s_bgMagic = BOOT_GUARD_MAGIC;
    xTaskCreatePinnedToCore(bootGuardTask, "bleGuard", 3072, nullptr, 1, nullptr, 0);
}

static const NimBLEUUID NUS_SERVICE_UUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
static const NimBLEUUID NUS_RX_UUID("6E400002-B5A3-F393-E0A9-E50E24DCCA9E");
static const NimBLEUUID NUS_TX_UUID("6E400003-B5A3-F393-E0A9-E50E24DCCA9E");

// ---------------- 链路状态 ----------------
static NimBLEClient* g_client = nullptr;
static NimBLERemoteCharacteristic* g_rx = nullptr;
static volatile bool g_connected = false;
static bool g_connecting = false;
static volatile bool g_found = false;
static volatile uint32_t g_scanResults = 0;
static NimBLEAddress g_target;
static uint32_t g_scanStartMs = 0;
static bool g_scanning = false;
static uint8_t g_scanFails = 0;

// ---------------- 协议状态 ----------------
static IcanAckParser_t g_ack;
static VoiceParser_t g_voice;
static uint8_t g_seq = 0U;

/* 同一时刻只有一帧在等 ACK。存下原帧，重发时原样再发（SEQ 不变）。
 * ★ g_waiting / g_waitSeq 会被 BLE 宿主任务的 onDisconnect 清掉，
 *   所以必须是 volatile，不能靠编译器缓存。 */
static volatile bool g_waiting = false;
static uint8_t g_waitFrame[ICAN_V2_MAX];
static uint8_t g_waitLen = 0U;
static volatile uint8_t g_waitSeq = 0U;
static uint8_t g_retries = 0U;
static uint32_t g_deadline = 0U;

static volatile bool g_ackEvent = false;
static volatile uint8_t g_ackCmd = 0U;
static volatile uint8_t g_ackSrc = 0U;
static volatile uint8_t g_ackSeq = 0U;
static volatile uint8_t g_ackStatus = 0U;
/* 手机在场事件单独一个槽：ACK 槽只有一个，紧跟着的探针 ACK 会把它覆盖掉。 */
static volatile bool g_phoneEventFlag = false;

/* 连接播报队列：最多两条（语音模块连接 → 蓝牙连接），间隔 VOICE_ANNOUNCE_GAP_MS。
 * g_voiceAnnounced 保证每条 BLE 连接只播一次"语音模块连接"；写失败造成的
 * verified 短暂抖动不会让它重播。 */
static bool g_annVoicePending = false;
static bool g_annPhonePending = false;
static bool g_voiceAnnounced = false;
static bool g_annSentAny = false;
static uint32_t g_annLastMs = 0U;

static bool g_awaitingConfirm = false;
static uint32_t g_confirmDeadline = 0U;
#if BENCH_AUTO_CONFIRM_MS > 0
static uint32_t g_autoConfirmAt = 0U;
#endif

static uint8_t g_lastCode = 0U;
static bool g_lastCodeValid = false;
static uint32_t g_lastCodeMs = 0U;

/* 链路验证：连上只代表 BLE 层通了；收到 A 转回的、由 F407 生成的 ACK
 * 才说明 SRC=1 已被认领、下行路由也通。探针用被跟踪的心跳（0x7F）。 */
static volatile bool g_linkVerified = false;
static volatile bool g_probePending = false;
static uint8_t g_probeSeq = 0U;
static uint8_t g_probeRetries = 0U;
static uint32_t g_probeDeadline = 0U;
static uint32_t g_probeNextMs = 0U;
static uint32_t g_lastAckMs = 0U;
static uint8_t g_probeFailStreak = 0U;
static uint32_t g_reconnectCount = 0U;

// ---------------- 蜂鸣器（非阻塞） ----------------
static uint16_t g_beepToggles = 0U;
static bool g_beepOn = false;
static uint32_t g_beepNextMs = 0U;

static void beep(uint8_t n)
{
    g_beepToggles = (uint16_t)(n * 2U);
}

static void serviceBeep()
{
    uint32_t now = millis();

    if (g_beepToggles == 0U) {
        if (g_beepOn) {
            ledcWriteTone(BUZZER_PIN, 0);
            g_beepOn = false;
        }
        return;
    }
    if ((int32_t)(now - g_beepNextMs) < 0) {
        return;
    }

    g_beepOn = !g_beepOn;
    ledcWriteTone(BUZZER_PIN, g_beepOn ? 2000 : 0);
    g_beepNextMs = now + 40U;
    if (!g_beepOn) {
        g_beepToggles--;
    }
}

// ---------------- 发送 ----------------
/* @return true = 帧确实写进了 BLE；false = 没链路或写失败（已记录）。 */
static bool sendRaw(const uint8_t* frame, uint8_t len, bool tracked)
{
    /* 本地快照：onDisconnect 在 BLE 宿主任务里会把 g_rx 置空，
     * 直接分两次读指针会在中间被清掉（空指针解引用）。 */
    NimBLERemoteCharacteristic* rx = g_rx;

    if (!g_connected || rx == nullptr) {
        /* 原来这里是静默 return：现场只听到三声错误音，串口没有证据。
         * 限频打日志，并且明确把链路标成未验证。 */
        static uint32_t lastDropLog = 0U;
        uint32_t now = millis();
        if ((uint32_t)(now - lastDropLog) >= 1000U) {
            lastDropLog = now;
            DBG.println("[BLE] drop: no link");
        }
        g_linkVerified = false;
        return false;
    }
    if (!rx->writeValue(frame, len, true)) {
        DBG.println("[BLE] write failed");
        g_linkVerified = false;
        return false;
    }

    if (tracked) {
        memcpy(g_waitFrame, frame, len);
        g_waitLen = len;
        g_waitSeq = frame[3];
        g_retries = 0U;
        g_waiting = true;
        g_deadline = millis() + ACK_TIMEOUT_MS;
    }
    return true;
}

/* 探针：一帧被跟踪的心跳。F407 对 0x7F 回 OK（app_main.c），
 * 收到 ACK 才证明 A 已把 SRC=1 绑到这条连接、且下行路由通。 */
static void sendProbe()
{
    uint8_t f[ICAN_V1_SIZE];

    if (!g_connected || g_rx == nullptr || g_waiting) {
        return;   /* 有命令在等 ACK 时让路，下一拍再发 */
    }

    g_seq++;
    Ican_BuildV1(ICAN_SRC_VOICE, g_seq, ICAN_CMD_HEARTBEAT, 0U, f);
    if (!sendRaw(f, ICAN_V1_SIZE, false)) {
        return;
    }
    g_probeSeq = g_seq;
    g_probePending = true;
    g_probeRetries = 0U;
    g_probeDeadline = millis() + VOICE_LINK_PROBE_TIMEOUT_MS;
}

static void resendProbe()
{
    uint8_t f[ICAN_V1_SIZE];

    Ican_BuildV1(ICAN_SRC_VOICE, g_probeSeq, ICAN_CMD_HEARTBEAT, 0U, f);
    if (!sendRaw(f, ICAN_V1_SIZE, false)) {
        g_probePending = false;
    } else {
        g_probeDeadline = millis() + VOICE_LINK_PROBE_TIMEOUT_MS;
    }
}

/* 探针连续失败/链路已静默：主动断开，让 serviceLink 重新扫描。
 * 断开会顺便触发 A 的 SRC=1 断线 STOP，这是期望的安全行为。 */
static void forceReconnect(const char* why)
{
    DBG.printf("[LINK] %s, reconnect\n", why);
    g_linkVerified = false;
    g_probePending = false;
    g_waiting = false;
    g_awaitingConfirm = false;
    g_found = false;
    /* 新连接重新播一次"语音模块连接"；未播出的手机事件也作废（重连后
     * 网关会在语音端认领时重发 0x7E）。 */
    g_voiceAnnounced = false;
    g_annVoicePending = false;
    g_annPhonePending = false;
    g_annSentAny = false;

    if (g_client) {
        g_client->disconnect();
    }
    g_connected = false;
    g_rx = nullptr;
}

static void sendV1(uint8_t cmd, uint8_t arg, bool tracked)
{
    uint8_t f[ICAN_V1_SIZE];

    g_seq++;
    Ican_BuildV1(ICAN_SRC_VOICE, g_seq, cmd, arg, f);
    sendRaw(f, ICAN_V1_SIZE, tracked);
}

static void sendV2(uint8_t cmd, const uint8_t* pl, uint8_t len, bool tracked)
{
    uint8_t f[ICAN_V2_MAX];
    uint8_t n;

    g_seq++;
    n = Ican_BuildV2(ICAN_SRC_VOICE, g_seq, cmd, pl, len, f);
    sendRaw(f, n, tracked);
}

static void putI16(uint8_t* p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFU);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

/* 一句话 = 一次固定时长的点动，F407 到点自己刹车。 */
static void sendChassisJog(int16_t left_mmps, int16_t right_mmps,
                           uint8_t dur_100ms)
{
    uint8_t pl[5];

    putI16(&pl[0], left_mmps);
    putI16(&pl[2], right_mmps);
    pl[4] = dur_100ms;
    sendV2(ICAN_CMD_CHASSIS_JOG, pl, 5U, true);
}

static void sendGimbalPitch(int16_t pitch_cdeg)
{
    uint8_t pl[4];

    putI16(&pl[0], 0);          /* yaw 仍由 F407 的自动瞄准负责 */
    putI16(&pl[2], pitch_cdeg);
    sendV2(ICAN_CMD_GIMBAL_JOG, pl, 4U, true);
}

/* 快一点/慢一点：送球两路按同一百分比缩放，F407 负责累加与封顶。 */
static void sendFeedLevelNudge(int16_t delta_pct)
{
    uint8_t pl[2];

    putI16(&pl[0], delta_pct);
    sendV2(ICAN_CMD_FEED_LEVEL_NUDGE, pl, 2U, true);
}

/* 上压力/鸭梨山大：在雷达自动调速的基准上累加发射占空比偏移。 */
static void sendLaunchOffsetNudge(int16_t delta_permille)
{
    uint8_t pl[2];

    putI16(&pl[0], delta_permille);
    sendV2(ICAN_CMD_LAUNCH_DUTY_NUDGE, pl, 2U, true);
}

// ---------------- ACK ----------------
static void onNotify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool)
{
    for (size_t i = 0; i < len; i++) {
        if (IcanAck_Feed(&g_ack, data[i])) {
            if (g_ack.cmd == ICAN_CMD_PHONE_EVENT) {
                /* 网关专用事件帧：只入播报队列，不进 ACK 槽（会被后续探针 ACK 覆盖）。 */
                if (g_ack.src == ICAN_SRC_VOICE && g_ack.status == 1U) {
                    g_phoneEventFlag = true;
                }
                continue;
            }
            g_ackCmd = g_ack.cmd;
            g_ackSrc = g_ack.src;
            g_ackSeq = g_ack.seq;
            g_ackStatus = g_ack.status;
            g_ackEvent = true;
        }
    }
}

static void serviceAck()
{
    uint32_t now = millis();

    if (g_phoneEventFlag) {
        g_phoneEventFlag = false;
        g_annPhonePending = true;
        DBG.println("[BLE] event phone-on");
    }

    if (g_ackEvent) {
        /* 先快照再清标志：onNotify 在宿主任务里更新字段，先清后读可能读到
         * 下一个事件的字段，而下一个事件属于别的 SEQ。 */
        uint8_t ackCmd = g_ackCmd;
        uint8_t ackSrc = g_ackSrc;
        uint8_t ackSeq = g_ackSeq;
        uint8_t ackStatus = g_ackStatus;

        g_ackEvent = false;

        if (ackSrc == ICAN_SRC_VOICE) {
            /* 任何来自 SRC=1 的 ACK 都证明 A 已认领本连接、下行路由通；
             * 状态是 OK/REJECT 都算链路通。 */
            g_lastAckMs = now;
            g_probePending = false;
            g_probeFailStreak = 0;
            g_probeNextMs = now + VOICE_LINK_PROBE_MS;
            if (!g_linkVerified) {
                g_linkVerified = true;
                if (!g_voiceAnnounced) {
                    g_voiceAnnounced = true;
                    g_annVoicePending = true;
                }
                DBG.println("[LINK] verified");
            }
        }

        /* 网关会把遥测和别人的 ACK 一起广播过来，只认自己的。 */
        if (ackCmd == ICAN_CMD_ACK && ackSrc == ICAN_SRC_VOICE &&
            g_waiting && ackSeq == g_waitSeq) {
            g_waiting = false;

            if (ackStatus == ICAN_STATUS_PENDING_CONFIRM) {
                g_awaitingConfirm = true;
                /* 与 F407 的 ROBOT_VOICE_CONFIRM_MS 对齐（见 VOICE_CONFIRM_MS）：
                 * 两边各自计时，超时后都清，不会出现一边等一边不再认的情况。 */
                g_confirmDeadline = millis() + VOICE_CONFIRM_MS;
#if BENCH_AUTO_CONFIRM_MS > 0
                g_autoConfirmAt = millis() + BENCH_AUTO_CONFIRM_MS;
#endif
                beep(2);          /* 提示：按确认键 */
            } else if (ackStatus == ICAN_STATUS_OK) {
                g_awaitingConfirm = false;
                DBG.println("[ACK] ok");
                beep(1);
            } else {
                g_awaitingConfirm = false;
                /* 被拒绝就把去重窗口放掉，让用户马上能重说同一个词。
                 * 不放的话要等 CODE_DEBOUNCE_MS（3 s）才受理，现场表现
                 * 就是「发射要说好几遍」：前面几次都被预检拒了，重说又被
                 * 本地当成同 ID 重复直接丢掉，一声提示都没有。 */
                g_lastCodeValid = false;
                beep(3);          /* 被拒绝 */
                DBG.printf("[ACK] status=%u\n", (unsigned)ackStatus);
            }
        }
    }

    if (g_probePending && (int32_t)(now - g_probeDeadline) >= 0) {
        if (g_probeRetries < VOICE_LINK_PROBE_RETRIES) {
            g_probeRetries++;
            DBG.printf("[LINK] probe retry %u\n", (unsigned)g_probeRetries);
            resendProbe();
        } else {
            g_probePending = false;
            g_linkVerified = false;
            g_probeFailStreak++;
            DBG.printf("[LINK] probe timeout (%u/%u)\n",
                       (unsigned)g_probeFailStreak,
                       (unsigned)VOICE_LINK_FAIL_RECONNECT);
            if (g_probeFailStreak >= VOICE_LINK_FAIL_RECONNECT) {
                g_probeFailStreak = 0;
                forceReconnect("probe lost");
            } else {
                g_probeNextMs = now + 300U;   /* 快速再来一轮 */
            }
        }
    }

    if (g_waiting && (int32_t)(millis() - g_deadline) >= 0) {
        NimBLERemoteCharacteristic* rx = g_rx;

        if (rx == nullptr) {
            g_waiting = false;   /* 连接刚断，重发必然失败 */
        } else if (g_retries < ACK_MAX_RETRIES) {
            g_retries++;
            rx->writeValue(g_waitFrame, g_waitLen, true);   /* 同一个 SEQ */
            g_deadline = millis() + ACK_TIMEOUT_MS;
        } else {
            g_waiting = false;
            g_awaitingConfirm = false;
            /* 同样放掉去重窗口：链路没回话时命令命运未知，允许立刻重说，
             * 不要让用户再等 3 s。 */
            g_lastCodeValid = false;
            beep(3);
            DBG.println("[ACK] timeout");
        }
    }

    #if BENCH_AUTO_CONFIRM_MS > 0
    if (g_awaitingConfirm && (int32_t)(millis() - g_autoConfirmAt) >= 0) {
        g_awaitingConfirm = false;
        sendV1(ICAN_CMD_CONFIRM, 0U, true);
        DBG.println("[BTN] auto confirm");
    }
#endif

    if (g_awaitingConfirm && (int32_t)(millis() - g_confirmDeadline) >= 0) {
        g_awaitingConfirm = false;   /* 窗口过了，F407 那边也已经自己清掉了 */
    }
}

// ---------------- 连接播报 ----------------
/* 直接写 Serial1 触发模块播报（绕过 handleVoiceCode），不占用语音去重/
 * 播报限流状态。顺序固定：语音模块连接 → 蓝牙连接。 */
static void serviceAnnounce()
{
#if VOICE_REPLAY_ENABLE
    uint32_t now = millis();
    uint8_t id;
    uint8_t f[VOICE_SIZE];
    uint8_t n;

    if (g_annSentAny &&
        (uint32_t)(now - g_annLastMs) < VOICE_ANNOUNCE_GAP_MS) {
        return;
    }
    if (g_annVoicePending) {
        id = VOICE_ID_ANN_VOICE;
        g_annVoicePending = false;
    } else if (g_annPhonePending) {
        if (!g_linkVerified) {
            return;   /* 链路没通先挂起，verified 后先播语音连接再播这条 */
        }
        id = VOICE_ID_ANN_PHONE;
        g_annPhonePending = false;
    } else {
        return;
    }

    n = Voice_BuildReplay(id, f);
    Serial1.write(f, n);
    g_annLastMs = now;
    g_annSentAny = true;
    DBG.printf("[ANNOUNCE] %s\n",
               id == VOICE_ID_ANN_VOICE ? "voice" : "phone");
#else
    g_annVoicePending = false;
    g_annPhonePending = false;
#endif
}

// ---------------- 语音命令 ----------------
/* 词表 E 列是「被」：模块识别后只吐帧、不播报；由本机在受理后回一帧
 * 接收协议 AA 55 00 <id> FB，让模块播一次。回帧必须放在去重之后。
 * 限流分三档：同 ID 3 s 内不重复；彩蛋互播对 3 s 内不互播；其余不同 ID
 * 只隔 VOICE_REPLAY_GAP_MS。原来一刀切 3 s 会把正常第二句的播报吃掉。
 * ★ 去重窗口只记录“已受理”的命令：没按 PTT / 网关没连上被丢掉的那次
 *   不写 g_lastCode，否则接下来 3 s 内重说同一个词也会被当重复丢掉。 */
static bool is_easter_partner(uint8_t a, uint8_t b)
{
    return (a == VOICE_ID_EASTER_WJL && b == VOICE_ID_EASTER_DAOMAO) ||
           (a == VOICE_ID_EASTER_DAOMAO && b == VOICE_ID_EASTER_WJL) ||
           (a == VOICE_ID_EASTER_KONGZHI && b == VOICE_ID_EASTER_DIANSAI) ||
           (a == VOICE_ID_EASTER_DIANSAI && b == VOICE_ID_EASTER_KONGZHI);
}

static void handleVoiceCode(uint8_t id)
{
    uint32_t now = millis();
    /* 模块会以 2.7–3.5 s 的间隔把同一个词连续触发好几次。去重不能只看
     * “上次受理时刻”，还要记住“上次看到该 ID 的时刻”，并在丢弃重复帧时
     * 把该时刻往前推，否则每过 2 个重复帧就会有一帧落到窗口外被再次执行。 */
    static uint8_t  s_lastSeenId = 0U;
    static uint32_t s_lastSeenMs = 0U;
    static bool     s_seenValid = false;

    DBG.printf("[VOICE] id=0x%02X t=%lu\n", (unsigned)id, (unsigned long)now);

    /* 连接播报词：模块会把我们刚发出去的播报又听回来，直接丢掉，
     * 否则会触发命令或再播一次形成循环。 */
    if (id == VOICE_ID_ANN_VOICE || id == VOICE_ID_ANN_PHONE) {
        return;
    }

    if (s_seenValid && id == s_lastSeenId &&
        (now - s_lastSeenMs) < CODE_DEBOUNCE_MS) {
        uint32_t since = now - s_lastSeenMs;
        s_lastSeenMs = now;   /* 抑制窗口跟着重复列车一起后移 */
        DBG.printf("[VOICE] dup drop 0x%02X (%lu ms)\n",
                   (unsigned)id, (unsigned long)since);
        return;   /* 这类模块会连续重复触发同一个词条 */
    }
    /* 一句话可能吐出多个不同 ID（当前行 + 下一行），只认第一个。 */
    if (g_lastCodeValid && (now - g_lastCodeMs) < CODE_BURST_MS) {
        DBG.printf("[VOICE] burst drop 0x%02X (%lu ms)\n",
                   (unsigned)id, (unsigned long)(now - g_lastCodeMs));
        return;
    }

    /* 回帧只负责“让模块播这一句”，与命令是否被受理无关；被跳过的
     * 只是播报，命令照常执行。 */
#if VOICE_REPLAY_ENABLE
    {
        static uint32_t s_lastMs = 0U;
        static uint8_t s_lastId = 0U;
        static bool s_valid = false;
        uint32_t since = now - s_lastMs;
        bool allow = true;
        const char* why = "";

        if (s_valid) {
            if (id == s_lastId && since < VOICE_REPLAY_SAME_MS) {
                allow = false;
                why = "same";
            } else if (is_easter_partner(id, s_lastId) &&
                       since < VOICE_REPLAY_PARTNER_MS) {
                allow = false;
                why = "partner";
            } else if (since < VOICE_REPLAY_GAP_MS) {
                allow = false;
                why = "gap";
            }
        }

        if (allow) {
            uint8_t rf[VOICE_SIZE];
            uint8_t n = Voice_BuildReplay(id, rf);

            Serial1.write(rf, n);
            s_lastMs = now;
            s_lastId = id;
            s_valid = true;
            DBG.printf("[VOICE] replay 0x%02X\n", (unsigned)id);
        } else {
            DBG.printf("[VOICE] replay skip 0x%02X (%s %lu ms)\n",
                       (unsigned)id, why, (unsigned long)since);
        }
    }
#endif

    /* 彩蛋词只播报，机器人不做任何动作。播报已由上面的回帧触发；
     * 放在联网/PTT 检查之前返回，免得网关没连上时误响三声错误音。 */
    if (id == VOICE_ID_EASTER_WJL || id == VOICE_ID_EASTER_DAOMAO ||
        id == VOICE_ID_EASTER_KONGZHI || id == VOICE_ID_EASTER_DIANSAI ||
        id == VOICE_ID_EASTER_GCY) {
        return;
    }

    if (!g_connected) {
        /* 帧已经收到、播报也尝试过了，但发不出去。说清楚是哪一种失败。 */
        DBG.printf("[VOICE] drop no-link id=0x%02X\n", (unsigned)id);
        beep(3);
        return;
    }
    if (!g_linkVerified) {
        /* 仍发命令：F407 的 ACK 回来会顺手完成 SRC 认领。 */
        DBG.printf("[VOICE] send unverified id=0x%02X\n", (unsigned)id);
    }

#if VOICE_REQUIRE_PTT
    if (digitalRead(PTT_PIN) != LOW) {
        DBG.printf("[VOICE] need PTT 0x%02X\n", (unsigned)id);
        return;   /* 没按 PTT 不认，也不占用去重窗口 */
    }
#endif

    /* 只有真正受理的命令才占用去重窗口（见函数头注释）。 */
    g_lastCode = id;
    g_lastCodeMs = now;
    g_lastCodeValid = true;
    s_lastSeenId = id;
    s_lastSeenMs = now;
    s_seenValid = true;

    switch (id) {
    case VOICE_ID_TOP:    sendV1(ICAN_CMD_SET_SPIN, 1U, true); break;
    case VOICE_ID_BACK:   sendV1(ICAN_CMD_SET_SPIN, 2U, true); break;
    case VOICE_ID_LEFT:   sendV1(ICAN_CMD_SET_SPIN, 3U, true); break;
    case VOICE_ID_RIGHT:  sendV1(ICAN_CMD_SET_SPIN, 4U, true); break;
    case VOICE_ID_NONE:
        /* 默认模式：F407 只复位参数，不启停电机。 */
        sendV1(ICAN_CMD_RESET_DEFAULTS, 0U, true);
        break;

    case VOICE_ID_FIRE:
        if (g_awaitingConfirm) {
            return;   /* 已经在等确认，别把窗口刷新成无数次 */
        }
        sendV1(ICAN_CMD_FIRE, 0U, true);
        break;

    case VOICE_ID_STOP:
        g_awaitingConfirm = false;
        sendV1(ICAN_CMD_STOP, 0U, false);
        beep(1);
        break;

    case VOICE_ID_FASTER:
        sendFeedLevelNudge(FEED_LEVEL_STEP_PCT);
        break;

    case VOICE_ID_SLOWER:
        sendFeedLevelNudge(-FEED_LEVEL_STEP_PCT);
        break;

    case VOICE_ID_DUAL_ON:
        sendV1(ICAN_CMD_DUAL_MODE, 1U, true);
        break;

    case VOICE_ID_DUAL_OFF:
        sendV1(ICAN_CMD_DUAL_MODE, 0U, true);
        break;

    case VOICE_ID_SWITCH:
        /* 语义由 F407 按当前模式决定：单人＝重新捕获，双人＝切到另一个人。
         * 手持端不需要知道现在是哪种模式。 */
        sendV1(ICAN_CMD_SWITCH_TARGET, 0U, true);
        break;

    case VOICE_ID_FORWARD:
        sendChassisJog(JOG_FWD_MMPS, JOG_FWD_MMPS, JOG_LONG_100MS);
        break;

    case VOICE_ID_BACKWARD:
        sendChassisJog(-JOG_FWD_MMPS, -JOG_FWD_MMPS, JOG_LONG_100MS);
        break;

    case VOICE_ID_TURN_LEFT:
        sendChassisJog(-JOG_TURN_MMPS, JOG_TURN_MMPS, JOG_TURN_100MS);
        break;

    case VOICE_ID_TURN_RIGHT:
        sendChassisJog(JOG_TURN_MMPS, -JOG_TURN_MMPS, JOG_TURN_100MS);
        break;

    case VOICE_ID_NUDGE_LEFT:
        sendChassisJog(-JOG_TURN_MMPS, JOG_TURN_MMPS, JOG_SHORT_100MS);
        break;

    case VOICE_ID_NUDGE_RIGHT:
        sendChassisJog(JOG_TURN_MMPS, -JOG_TURN_MMPS, JOG_SHORT_100MS);
        break;

    case VOICE_ID_PRESSURE:
        /* 上压力：在雷达自动调速的基准上 +50‰，可累加。 */
        sendLaunchOffsetNudge(LAUNCH_OFFSET_STEP_PERMILLE);
        break;

    case VOICE_ID_PRESSURE_DOWN:
        /* 鸭梨山大：在雷达自动调速的基准上 -50‰，可累加。 */
        sendLaunchOffsetNudge(-LAUNCH_OFFSET_STEP_PERMILLE);
        break;

    case VOICE_ID_PITCH_UP:
        sendGimbalPitch(PITCH_NUDGE_CDEG);
        break;

    case VOICE_ID_PITCH_DOWN:
        sendGimbalPitch(-PITCH_NUDGE_CDEG);
        break;

    default:
        break;
    }
}

// ---------------- 按键 ----------------
static void handleButtons()
{
    static bool confirmPrev = false;
    static bool stopPrev = false;

    bool confirmNow = (digitalRead(CONFIRM_PIN) == LOW);
    bool stopNow = (digitalRead(STOP_PIN) == LOW);

    if (stopNow && !stopPrev) {
        g_awaitingConfirm = false;
        sendV1(ICAN_CMD_STOP, 0U, false);
        beep(1);
        DBG.println("[BTN] stop");
    }

    if (confirmNow && !confirmPrev && g_awaitingConfirm) {
        g_awaitingConfirm = false;
        sendV1(ICAN_CMD_CONFIRM, 0U, true);
        DBG.println("[BTN] confirm");
    }

    confirmPrev = confirmNow;
    stopPrev = stopNow;
}

// ---------------- BLE ----------------
class ScanCB : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* dev) override {
        g_scanResults++;
        /* 网关的广播包只有 31 字节，名字放在 scan response；
         * 再按 NUS 服务 UUID 兜底，名字丢失时也能连上。 */
        bool byName = dev->haveName() && dev->getName() == BLE_TARGET_NAME;
        bool bySvc  = dev->isAdvertisingService(NUS_SERVICE_UUID);
        if (!byName && !bySvc) {
            return;
        }
        g_target = dev->getAddress();
        g_found = true;
        DBG.printf("[BLE] found %s via %s rssi=%d conn=%d type=%u\n",
                   dev->getAddress().toString().c_str(),
                   byName ? "name" : "service",
                   (int)dev->getRSSI(), (int)dev->isConnectable(),
                   (unsigned)dev->getAddressType());
    }
};
/* 静态实例：旧代码每次重扫 new 一个 ScanCB，扫描周期 4 s，一晚上泄漏
 * 上千个小对象（BLE 栈的堆本来就不宽裕），最终表现为扫描/连接偶发失败。 */
static ScanCB s_scanCb;

class ClientCB : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient*) override {
        DBG.println("[BLE] link up");
    }
    void onDisconnect(NimBLEClient*, int reason) override {
        g_connected = false;
        g_rx = nullptr;
        g_waiting = false;
        g_awaitingConfirm = false;
        g_linkVerified = false;
        g_probePending = false;
        g_probeFailStreak = 0U;
        g_probeNextMs = 0U;
        g_found = false;
        g_voiceAnnounced = false;
        g_annVoicePending = false;
        g_annPhonePending = false;
        g_annSentAny = false;
        g_reconnectCount++;
        DBG.printf("[BLE] disconnected reason=%d reconnects=%lu\n",
                   reason, (unsigned long)g_reconnectCount);
    }
};

static void serviceLinkStats()
{
    static uint32_t last = 0U;
    uint32_t now = millis();

    if (now - last < 5000U) {
        return;
    }
    last = now;
    DBG.printf("[BLE] st conn=%d verified=%d scanning=%d found=%d seen=%lu "
               "reconnects=%lu ackAge=%lu\n",
               (int)g_connected, (int)g_linkVerified, (int)g_scanning,
               (int)g_found, (unsigned long)g_scanResults,
               (unsigned long)g_reconnectCount,
               g_lastAckMs ? (unsigned long)(now - g_lastAckMs) : 0xFFFFFFFFUL);
}

static void serviceLink()
{
    if (g_connected || g_connecting) {
        return;
    }

    if (g_found) {
        g_found = false;
        g_connecting = true;

        /* 扫描还在跑时发起连接，控制器可能回 busy（BLE_HS_EBUSY）。先停扫。 */
        NimBLEDevice::getScan()->stop();
        g_scanning = false;

        if (!g_client) {
            g_client = NimBLEDevice::createClient();
            g_client->setClientCallbacks(new ClientCB(), true);
            g_client->setConnectTimeout(BLE_CONNECT_TIMEOUT_MS);
            g_client->setConnectRetries(0);
        }

        if (g_client->connect(g_target)) {
            g_linkVerified = false;
            g_probePending = false;
            g_probeFailStreak = 0U;
            g_probeNextMs = 0U;

            NimBLERemoteService* svc = g_client->getService(NUS_SERVICE_UUID);
            if (svc) {
                NimBLERemoteCharacteristic* tx = svc->getCharacteristic(NUS_TX_UUID);
                g_rx = svc->getCharacteristic(NUS_RX_UUID);
                if (tx) {
                    if (!tx->subscribe(true, onNotify)) {
                        DBG.println("[BLE] subscribe failed");
                    }
                }
                g_connected = (g_rx != nullptr);
                if (g_connected) {
                    /* 立刻发一帧被跟踪的心跳：A 从这一帧认领 SRC=1，
                     * F407 的 ACK 回来才算链路已验证。 */
                    sendProbe();
                }
            }
            if (!g_connected) {
                if (g_client->isConnected()) {
                    g_client->disconnect();
                }
                NimBLEDevice::getScan()->clearResults();
            }
        } else {
            DBG.printf("[BLE] connect fail err=%d\n", g_client->getLastError());
            if (g_client->isConnected()) {
                g_client->disconnect();
            }
            NimBLEDevice::getScan()->clearResults();
        }
        g_connecting = false;
        return;
    }

    /* 没找到就连不上，重新扫。
     * ★ 正常情况扫描窗口一到 isScanning() 就变 false，这里立刻续上，不留空窗；
     *   "开始后 5 s 还在扫"只是兜底——万一 isScanning 卡在 true，也要能重启。 */
    {
        NimBLEScan* scan = NimBLEDevice::getScan();
        bool timedOut = (millis() - g_scanStartMs) > (BLE_SCAN_MS + 1000U);

        if (!g_scanning || !scan->isScanning() || timedOut) {
            g_scanning = true;
            g_scanStartMs = millis();
            scan->setScanCallbacks(&s_scanCb, false);
            scan->setActiveScan(true);
            /* 100% 扫描占空（160 × 0.625 ms = 100 ms），缩短发现窗口、
             * 减少 B 在 A 广播边缘漏扫的概率。连接前会先停扫。 */
            scan->setInterval(160);
            scan->setWindow(160);
            if (scan->start(BLE_SCAN_MS, false)) {
                g_scanFails = 0;
            } else {
                g_scanFails++;
                if (g_scanFails <= BLE_SCAN_FAIL_LIMIT) {
                    DBG.printf("[BLE] scan start fail=%u\n", (unsigned)g_scanFails);
                }
                /* 扫描连续起不来说明 BLE 主机已经坏了，扫描自愈无意义。
                 * 与 BLE_init 守卫分开计数，都封顶 BLE_BOOT_MAX_RESTARTS。 */
                if (g_scanFails >= BLE_SCAN_FAIL_LIMIT &&
                    s_scanRestarts < BLE_BOOT_MAX_RESTARTS) {
                    s_scanRestarts++;
                    DBG.printf("[BOOT] scan stuck, restart %u/%u\n",
                               (unsigned)s_scanRestarts,
                               (unsigned)BLE_BOOT_MAX_RESTARTS);
                    delay(50);
                    esp_restart();
                }
            }
        }
    }
}

// ---------------- 指示 ----------------
// ---------------- 电量状态（serviceLed 也要用，所以放前面） ----------------
static uint16_t g_battMv = 0xFFFFU;
static bool     g_battLow = false;

static void serviceLed()
{
    static uint32_t lastBlink = 0;
    static bool on = false;
    uint32_t now = millis();

    /* 守卫放弃重启后由 bootGuardTask 独占 LED（100 ms 快闪），这里不要抢。 */
    if (s_bgGaveUp) {
        return;
    }

    /* 低电是最要紧的状态：两颗灯交替快闪，压过"已连接常亮"。 */
    if (g_battLow) {
        if (now - lastBlink >= 120U) {
            lastBlink = now;
            on = !on;
            digitalWrite(STATUS_LED_PIN, (on == (LED_ACTIVE_HIGH != 0)) ? HIGH : LOW);
        }
        return;
    }

    /* 常亮只给“端到端已验证”：BLE 连上但 ACK 不通时快闪，
     * 操作员一眼就能区分“连上了”和“真的能用”。 */
    if (g_linkVerified) {
        digitalWrite(STATUS_LED_PIN, LED_ACTIVE_HIGH ? HIGH : LOW);
        return;
    }
    uint32_t period = g_connected ? 100U : 500U;
    if (now - lastBlink >= period) {
        lastBlink = now;
        on = !on;
        digitalWrite(STATUS_LED_PIN, (on == (LED_ACTIVE_HIGH != 0)) ? HIGH : LOW);
    }
}

/* 探针调度。探针本身在 serviceAck 里判超时/重发。 */
static void serviceLinkProbe()
{
    uint32_t now = millis();

    if (!g_connected) {
        g_probePending = false;
        g_linkVerified = false;
        return;
    }
    if (g_probePending || g_waiting) {
        return;
    }
    if ((int32_t)(now - g_probeNextMs) < 0) {
        return;
    }

    sendProbe();
    if (!g_probePending) {
        g_probeNextMs = now + 300U;   /* 写不出去，稍后再试 */
    }
}

// ---------------- 电量 ----------------
/* 一次性 5 s 采一次就够：电池不会在 5 s 内塌下去，而 ADC 读一次要几十微秒。
 * 悬空脚会读到几百 mV，按 BATTERY_ABSENT_RAW_MV 判"没接"，不参与低电报警。 */
static void serviceBattery()
{
#if BATTERY_PIN == 0xFF
    /* 编译期关闭：config.h 写 0xFF 表示不接电池。 */
#else
    static uint32_t last = 0;
    uint32_t now = millis();
    uint16_t raw_mv;
    uint16_t mv;

    if (now - last < 5000U) {
        return;
    }
    last = now;

    raw_mv = analogReadMilliVolts(BATTERY_PIN);
    if (raw_mv < BATTERY_ABSENT_RAW_MV) {
        if (g_battMv != 0U) {
            g_battMv = 0U;
            DBG.println("[BATT] absent");
        }
        g_battLow = false;
        return;
    }

    mv = (uint16_t)(raw_mv * BATTERY_DIVIDER);
    g_battMv = mv;

    if (!g_battLow && mv < BATTERY_LOW_MV) {
        g_battLow = true;
        beep(3);
        DBG.printf("[BATT] low: %u mV\n", (unsigned)mv);
    } else if (g_battLow && mv > (BATTERY_LOW_MV + 150U)) {
        g_battLow = false;                      /* 加了 150 mV 滞回，避免临界抖动 */
        DBG.printf("[BATT] recovered: %u mV\n", (unsigned)mv);
    }
#endif
}

// ---------------- setup / loop ----------------
void setup()
{
    DBG.begin(DEBUG_BAUD);
    delay(100);
    DBG.printf("\n%s %s\n", FW_NAME, FW_VERSION);

    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LED_ACTIVE_HIGH ? LOW : HIGH);

    pinMode(PTT_PIN, INPUT_PULLUP);
    pinMode(CONFIRM_PIN, INPUT_PULLUP);
    pinMode(STOP_PIN, INPUT_PULLUP);

    ledcAttach(BUZZER_PIN, 2000, 8);

    #if BATTERY_PIN != 0xFF
    /* 11 dB 衰减大约能读到 3.1 V；电池经 2:1 分压后最高约 2.1 V，够用。 */
    analogSetPinAttenuation(BATTERY_PIN, ADC_11db);
    (void)analogReadMilliVolts(BATTERY_PIN);   /* 第一次读丢弃：ADC 需要一次预热 */
#endif

    Serial1.begin(VOICE_BAUD, SERIAL_8N1, VOICE_UART_RX, VOICE_UART_TX);
    DBG.printf("[VOICE] TX=%d RX=%d %d 8N1\n",
               VOICE_UART_TX, VOICE_UART_RX, VOICE_BAUD);

    IcanAck_Init(&g_ack);
    Voice_Init(&g_voice);

    /* 先记复位原因、再等电源稳定、最后才武装守卫：守卫的 BLE_INIT_GUARD_MS
     * 预算只覆盖 init 本身，不被 settle 延时吃掉。 */
    esp_reset_reason_t resetReason = esp_reset_reason();
    delay(BLE_BOOT_SETTLE_MS);
    bootGuardArm();
    DBG.printf("[SYS] reset_reason=%d restarts=%u scan_restarts=%u\n",
               (int)resetReason, (unsigned)s_bgRestarts,
               (unsigned)s_scanRestarts);
#if BLE_GUARD_SELFTEST
    /* 只用于验证自恢复：正常固件必须保持 0。 */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
#endif

    NimBLEDevice::init("");
    s_bleInitDone = true;
    NimBLEDevice::setMTU(247);

    DBG.println("[BLE] scanning for " BLE_TARGET_NAME);
}

#if VOICE_RAW_DEBUG
/* 临时诊断：Serial1 收到的原始字节统计。查完把 config.h 的开关改回 0。 */
static uint32_t s_rawCount;
static uint32_t s_rawLastMs;
static uint8_t  s_rawFirst[8];
static uint8_t  s_rawFirstLen;
#endif

void loop()
{
    uint8_t type = 0U;
    uint8_t id = 0U;

    while (Serial1.available() > 0) {
        int b = Serial1.read();
        if (b < 0) {
            break;
        }
#if VOICE_RAW_DEBUG
        s_rawCount++;
        if (s_rawFirstLen < sizeof(s_rawFirst)) {
            s_rawFirst[s_rawFirstLen++] = (uint8_t)b;
        }
#endif
        if (Voice_Feed(&g_voice, (uint8_t)b, &type, &id)) {
            if (type == VOICE_TYPE_COMMAND) {
                handleVoiceCode(id);
            } else {
                /* 功能词/播报语帧：只记录，确认模块有没有发别的东西。
                 * 0x09/0x0A 是“开启/关闭播报”，现场没声时先看这两行。 */
                if (type == 0x09U) {
                    DBG.println("[VOICE] broadcast on (0x09)");
                } else if (type == 0x0AU) {
                    DBG.println("[VOICE] broadcast off (0x0A)");
                } else {
                    DBG.printf("[VOICE] type=0x%02X id=0x%02X\n",
                               (unsigned)type, (unsigned)id);
                }
            }
        }
    }

    handleButtons();
    serviceAck();
    serviceAnnounce();
    serviceLink();
    serviceLinkStats();
    serviceLinkProbe();
    serviceBeep();
    serviceBattery();
    serviceLed();

#if VOICE_RAW_DEBUG
    {
        uint32_t now = millis();

        if ((uint32_t)(now - s_rawLastMs) >= 2000U) {
            if (s_rawCount > 0U) {
                uint8_t i;

                DBG.printf("[UART] raw=%lu", (unsigned long)s_rawCount);
                for (i = 0U; i < s_rawFirstLen; ++i) {
                    DBG.printf(" %02X", (unsigned)s_rawFirst[i]);
                }
                DBG.println();
            }
            s_rawCount = 0U;
            s_rawFirstLen = 0U;
            s_rawLastMs = now;
        }
    }
#endif

    delay(5);
}