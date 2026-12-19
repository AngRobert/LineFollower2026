/*
 * Laptop-Side ESP32 DevKit USB Serial <-> ESP-NOW Telemetry Bridge
 *
 * Streams telemetry lines verbatim from Robot ESP32 to Arduino Serial Monitor
 * (115200 baud) and frames user commands as "$<cmd>*<CRC8>\n" with up to 3
 * ESP-NOW MAC-ACK retries.
 *
 * Local commands (handled on Laptop ESP32, not sent to MCXN947):
 *   ?mac   - print this ESP's STA MAC and configured ROBOT_MAC
 *   ?stats - print RX/TX/retry/sequence-drop counters
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "bridge_codec.h"

/* === EDIT THIS: Robot ESP32 STA MAC Address === */
static const uint8_t ROBOT_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* === Hardware & Radio Configuration === */
static constexpr uint8_t  BRIDGE_WIFI_CHANNEL = 1U;
static constexpr uint32_t USB_SERIAL_BAUD     = 115200UL;
static constexpr int      LED_PIN             = 2; /* ESP32 DevKit built-in LED */

static constexpr uint8_t  CMD_TX_MAX_RETRIES  = 3U;
static constexpr uint32_t CMD_TX_TIMEOUT_MS   = 15UL;
static constexpr uint32_t LED_BLINK_MS        = 25UL;
static constexpr UBaseType_t RX_QUEUE_DEPTH   = 32U;

static QueueHandle_t g_rxQueue = nullptr;
static uint8_t  g_txSeq = 0U;
static uint32_t g_ledOffAtMs = 0UL;

static volatile bool g_txDone = false;
static volatile bool g_txOk   = false;

/* Diagnostics counters */
static uint32_t g_rxPkts   = 0UL;
static uint32_t g_txCmds   = 0UL;
static uint32_t g_txFails  = 0UL;
static uint32_t g_seqDrops = 0UL;
static bool     g_hasRxSeq = false;
static uint8_t  g_lastRxSeq = 0U;

/* USB Serial line accumulator */
static char   g_lineBuf[BRIDGE_MAX_RAW_CMD + 2U];
static size_t g_lineLen = 0U;
static bool   g_lineOverflow = false;

static bool isBroadcastMac(const uint8_t mac[6]) {
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0xFFU) {
            return false;
        }
    }
    return true;
}

static void printMac(const uint8_t mac[6]) {
    char buf[18];
    snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    Serial.println(buf);
}

static void blinkLed(void) {
    digitalWrite(LED_PIN, HIGH);
    g_ledOffAtMs = millis() + LED_BLINK_MS;
}

static void updateLed(void) {
    if ((g_ledOffAtMs != 0UL) && (static_cast<int32_t>(millis() - g_ledOffAtMs) >= 0)) {
        digitalWrite(LED_PIN, LOW);
        g_ledOffAtMs = 0UL;
    }
}

/* Arduino-ESP32 core version-safe ESP-NOW callbacks */
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if ((info == nullptr) || (info->src_addr == nullptr) || (data == nullptr) || (len <= 0)) {
        return;
    }
    const uint8_t *src_mac = info->src_addr;
#else
static void onEspNowRecv(const uint8_t *src_mac, const uint8_t *data, int len) {
    if ((src_mac == nullptr) || (data == nullptr) || (len <= 0)) {
        return;
    }
#endif
    /* Strictly accept packets only from configured Robot ESP32 */
    if (memcmp(src_mac, ROBOT_MAC, 6U) != 0) {
        return;
    }

    BridgePacket pkt;
    if (!bridge_unpack_envelope(data, static_cast<size_t>(len), &pkt)) {
        return;
    }
    if (pkt.type != BRIDGE_TYPE_TELEM) {
        return;
    }
    if (g_rxQueue != nullptr) {
        (void)xQueueSend(g_rxQueue, &pkt, 0);
    }
}

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0))
static void onEspNowSend(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    g_txOk   = (status == ESP_NOW_SEND_SUCCESS);
    g_txDone = true;
}
#else
static void onEspNowSend(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
    g_txOk   = (status == ESP_NOW_SEND_SUCCESS);
    g_txDone = true;
}
#endif

static void drainRxQueue(void) {
    BridgePacket pkt;
    while ((g_rxQueue != nullptr) && (xQueueReceive(g_rxQueue, &pkt, 0) == pdTRUE)) {
        ++g_rxPkts;
        if (g_hasRxSeq) {
            const uint8_t expected = static_cast<uint8_t>(g_lastRxSeq + 1U);
            if (pkt.seq != expected) {
                g_seqDrops += static_cast<uint8_t>(pkt.seq - expected);
            }
        }
        g_lastRxSeq = pkt.seq;
        g_hasRxSeq  = true;

        Serial.write(pkt.payload, pkt.len);
        blinkLed();
    }
}

static bool sendCommandWithRetries(const uint8_t *wire, size_t wire_len) {
    for (uint8_t attempt = 0U; attempt < CMD_TX_MAX_RETRIES; ++attempt) {
        g_txDone = false;
        g_txOk   = false;

        if (esp_now_send(ROBOT_MAC, wire, wire_len) == ESP_OK) {
            const uint32_t startMs = millis();
            while (!g_txDone && ((millis() - startMs) < CMD_TX_TIMEOUT_MS)) {
                drainRxQueue();
                delay(1);
            }
            if (g_txDone && g_txOk) {
                return true;
            }
        }

        if ((attempt + 1U) < CMD_TX_MAX_RETRIES) {
            const uint32_t waitStart = millis();
            while ((millis() - waitStart) < CMD_TX_TIMEOUT_MS) {
                drainRxQueue();
                delay(1);
            }
        }
    }
    return false;
}

static void handleLocalOrRemoteLine(char *raw_line) {
    /* Trim leading/trailing whitespace */
    size_t start = 0U;
    while ((raw_line[start] != '\0') && bridge_is_trim_ws(raw_line[start])) {
        ++start;
    }
    size_t end = strlen(raw_line);
    while ((end > start) && bridge_is_trim_ws(raw_line[end - 1U])) {
        --end;
    }
    raw_line[end] = '\0';
    const char *trimmed = raw_line + start;

    if (trimmed[0] == '\0') {
        return;
    }

    /* Local bridge utility commands */
    if (strcmp(trimmed, "?mac") == 0) {
        Serial.print("[BRIDGE] Laptop STA MAC: ");
        Serial.println(WiFi.macAddress());
        Serial.print("[BRIDGE] Peer Robot MAC: ");
        printMac(ROBOT_MAC);
        return;
    }
    if (strcmp(trimmed, "?stats") == 0) {
        Serial.print("[BRIDGE] rx_pkts=");
        Serial.print(g_rxPkts);
        Serial.print(" tx_cmds=");
        Serial.print(g_txCmds);
        Serial.print(" tx_fails=");
        Serial.print(g_txFails);
        Serial.print(" seq_drops=");
        Serial.println(g_seqDrops);
        return;
    }

    char framed[BRIDGE_MAX_RAW_CMD + 8U];
    const size_t framed_len = bridge_frame_command(trimmed, framed, sizeof(framed));
    if (framed_len == 0U) {
        Serial.println("[BRIDGE] ERR: invalid or too-long command (max 64 chars)");
        return;
    }

    uint8_t wire[BRIDGE_MAX_WIRE];
    const size_t wire_len = bridge_pack_envelope(
        BRIDGE_TYPE_CMD,
        g_txSeq++,
        reinterpret_cast<const uint8_t *>(framed),
        framed_len,
        wire,
        sizeof(wire));
    if (wire_len == 0U) {
        return;
    }

    ++g_txCmds;
    if (!sendCommandWithRetries(wire, wire_len)) {
        ++g_txFails;
        Serial.print("[BRIDGE] TX_FAIL: ");
        Serial.println(trimmed);
    }
}

static void initEspNow(void) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_set_channel(BRIDGE_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.println();
    Serial.println("=== Laptop ESP-NOW Bridge ===");
    Serial.print("Laptop STA MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.print("Target Robot MAC: ");
    printMac(ROBOT_MAC);
    if (isBroadcastMac(ROBOT_MAC)) {
        Serial.println("[WARN] ROBOT_MAC is still FF:FF:FF:FF:FF:FF! Edit ROBOT_MAC and reflash.");
    }
    Serial.println("Type commands (ping, get, kp 25, kd 0.8, spd 80, start, stop) or ?mac / ?stats");

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERR] esp_now_init failed!");
        return;
    }

    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_register_send_cb(onEspNowSend);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, ROBOT_MAC, 6U);
    peer.channel = BRIDGE_WIFI_CHANNEL;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("[ERR] esp_now_add_peer failed!");
    }
}

void setup(void) {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    Serial.begin(USB_SERIAL_BAUD);
    delay(150);

    g_rxQueue = xQueueCreate(RX_QUEUE_DEPTH, sizeof(BridgePacket));
    initEspNow();
}

void loop(void) {
    drainRxQueue();

    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (ch < 0) {
            break;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            if (g_lineOverflow) {
                Serial.println("[BRIDGE] ERR: line too long (max 64 chars)");
                g_lineOverflow = false;
                g_lineLen = 0U;
            } else {
                g_lineBuf[g_lineLen] = '\0';
                handleLocalOrRemoteLine(g_lineBuf);
                g_lineLen = 0U;
            }
            continue;
        }
        if (g_lineLen < BRIDGE_MAX_RAW_CMD) {
            g_lineBuf[g_lineLen++] = static_cast<char>(ch);
        } else {
            g_lineOverflow = true;
        }
    }

    updateLed();
}
