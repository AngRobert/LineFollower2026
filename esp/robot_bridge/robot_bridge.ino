/*
 * Robot-Side ESP32 DevKit ESP-NOW <-> UART2 Telemetry Bridge
 *
 * Bridges FRDM-MCXN947 LPUART2 (Shield J9[5] TX / J9[9] RX @ 230400 8N1)
 * to Laptop ESP32 over MAC-paired ESP-NOW on fixed Wi-Fi channel 1.
 *
 * Flash ONCE for the entire hackathon: telemetry lines pass through
 * transparently so adding fields on MCXN947 requires zero ESP32 changes.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "bridge_codec.h"

/* === EDIT THIS: Laptop ESP32 STA MAC Address === */
static const uint8_t LAPTOP_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* === Hardware & Radio Configuration === */
static constexpr uint8_t  BRIDGE_WIFI_CHANNEL = 1U;
static constexpr uint32_t USB_SERIAL_BAUD     = 115200UL;
static constexpr uint32_t MCU_UART_BAUD       = 230400UL;
static constexpr int      MCU_RX_PIN          = 16; /* Connect to Shield J9[5] (PIO4_1 LPUART2_TXD) */
static constexpr int      MCU_TX_PIN          = 17; /* Connect to Shield J9[9] (PIO4_0 LPUART2_RXD) */
static constexpr int      LED_PIN             = 2;  /* ESP32 DevKit built-in LED */

static constexpr size_t   UART_COALESCE_LIMIT = 240U;
static constexpr size_t   UART_FORCE_FLUSH_SZ = 200U;
static constexpr uint32_t UART_FLUSH_MS       = 10UL;
static constexpr uint32_t LED_BLINK_MS        = 25UL;
static constexpr UBaseType_t RX_QUEUE_DEPTH   = 16U;

static QueueHandle_t g_rxQueue = nullptr;
static uint8_t g_txSeq = 0U;
static uint32_t g_ledOffAtMs = 0U;

static uint8_t  g_uartBuf[BRIDGE_MAX_PAYLOAD];
static size_t   g_uartLen = 0U;
static uint32_t g_uartFirstByteMs = 0U;

static bool isBroadcastMac(const uint8_t mac[6]) {
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0xFFU) {
            return false;
        }
    }
    return true;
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
    /* Strictly accept packets only from configured Laptop ESP32 */
    if (memcmp(src_mac, LAPTOP_MAC, 6U) != 0) {
        return;
    }

    BridgePacket pkt;
    if (!bridge_unpack_envelope(data, static_cast<size_t>(len), &pkt)) {
        return;
    }
    if (pkt.type != BRIDGE_TYPE_CMD) {
        return;
    }
    if (g_rxQueue != nullptr) {
        (void)xQueueSend(g_rxQueue, &pkt, 0);
    }
}

#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0))
static void onEspNowSend(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
    (void)tx_info;
    (void)status;
}
#else
static void onEspNowSend(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
    (void)status;
}
#endif

static void flushUartToEspNow(void) {
    if (g_uartLen == 0U) {
        return;
    }

    uint8_t wire[BRIDGE_MAX_WIRE];
    const size_t wire_len = bridge_pack_envelope(
        BRIDGE_TYPE_TELEM,
        g_txSeq++,
        g_uartBuf,
        g_uartLen,
        wire,
        sizeof(wire));
    if (wire_len > 0U) {
        (void)esp_now_send(LAPTOP_MAC, wire, wire_len);
    }

    g_uartLen = 0U;
    g_uartFirstByteMs = 0UL;
}

static void initEspNow(void) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_set_channel(BRIDGE_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.println();
    Serial.println("=== Robot ESP-NOW Bridge ===");
    Serial.print("Robot STA MAC: ");
    Serial.println(WiFi.macAddress());
    if (isBroadcastMac(LAPTOP_MAC)) {
        Serial.println("[WARN] LAPTOP_MAC is still FF:FF:FF:FF:FF:FF! Edit LAPTOP_MAC and reflash.");
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERR] esp_now_init failed!");
        return;
    }

    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_register_send_cb(onEspNowSend);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, LAPTOP_MAC, 6U);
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

    Serial2.setRxBufferSize(1024);
    Serial2.begin(MCU_UART_BAUD, SERIAL_8N1, MCU_RX_PIN, MCU_TX_PIN);

    g_rxQueue = xQueueCreate(RX_QUEUE_DEPTH, sizeof(BridgePacket));
    initEspNow();
}

void loop(void) {
    /* 1. Forward incoming commands from Laptop ESP32 -> MCXN947 Serial2 */
    BridgePacket pkt;
    while ((g_rxQueue != nullptr) && (xQueueReceive(g_rxQueue, &pkt, 0) == pdTRUE)) {
        Serial2.write(pkt.payload, pkt.len);
        blinkLed();
    }

    /* 2. Read MCXN947 telemetry/replies from Serial2 -> ESP-NOW */
    bool sawNewline = false;
    while (Serial2.available() > 0) {
        const int ch = Serial2.read();
        if (ch < 0) {
            break;
        }
        if (g_uartLen == 0U) {
            g_uartFirstByteMs = millis();
        }
        g_uartBuf[g_uartLen++] = static_cast<uint8_t>(ch);

        if (ch == '\n') {
            sawNewline = true;
            /* Coalesce queued complete lines up to UART_COALESCE_LIMIT */
            if ((g_uartLen >= UART_COALESCE_LIMIT) || (Serial2.available() == 0)) {
                flushUartToEspNow();
                sawNewline = false;
            }
        } else if (g_uartLen >= UART_FORCE_FLUSH_SZ) {
            flushUartToEspNow();
            sawNewline = false;
        }
    }

    if (sawNewline) {
        flushUartToEspNow();
    } else if ((g_uartLen > 0U) && ((millis() - g_uartFirstByteMs) >= UART_FLUSH_MS)) {
        flushUartToEspNow();
    }

    updateLed();
}
