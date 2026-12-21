#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <string.h>

#include "VoiceLinkProtocol.h"
#include "WifiAudio.h"
#include "ReadinessBeep.h"

using namespace VoiceLink;

constexpr int VoiceRx = 20;  // XIAO D7
constexpr int VoiceTx = 21;  // XIAO D6
constexpr unsigned long HelloIntervalMs = 2000;
constexpr unsigned long ReconnectIntervalMs = 12000;

static Reader reader;
static bool ramStorageReady = false;
static wifi_config_t activeConfig = {};
static bool provisioned = false;
static unsigned long profileStartMs = 0;
static unsigned long lastKeepMs = 0;
static unsigned long lastHelloMs = 0;
static unsigned long lastStatusMs = 0;
static unsigned long lastConnectMs = 0;
static uint8_t lastState = 0xFF;

static void clearWifi() {
    readinessBeepClear();
    if (ramStorageReady && provisioned) {
        esp_wifi_disconnect();
        wifi_config_t empty = {};
        if (esp_wifi_set_config(WIFI_IF_STA, &empty) != ESP_OK) {
            // Stop the station if the driver could not clear its settings.
            WiFi.mode(WIFI_OFF);
            ramStorageReady = WiFi.mode(WIFI_STA)
                && esp_wifi_set_storage(WIFI_STORAGE_RAM) == ESP_OK;
        }
    }
    memset(&activeConfig, 0, sizeof(activeConfig));
    provisioned = false;
    lastHelloMs = millis() - HelloIntervalMs;
}

static void startConnection(unsigned long now) {
    lastConnectMs = now;
    esp_wifi_disconnect();
    const esp_err_t powerSave = esp_wifi_set_ps(WIFI_PS_NONE);
    if (powerSave != ESP_OK) {
        Serial.printf("[C3] Could not disable Wi-Fi power saving: %d\n", int(powerSave));
    }
    const esp_err_t configured = esp_wifi_set_config(WIFI_IF_STA, &activeConfig);
    if (configured != ESP_OK) {
        Serial.printf("[C3] Wi-Fi configuration error: %d\n", int(configured));
        return;
    }
    const esp_err_t connected = esp_wifi_connect();
    if (connected != ESP_OK) {
        Serial.printf("[C3] Wi-Fi start error: %d\n", int(connected));
    }
}

static void handle(const VoiceLink::Frame &frame) {
    if (frame.type == MainReadiness) {
        if (provisioned) readinessBeepReceive(frame);
        return;
    }
    if (frame.type == Clear && frame.length == 0) {
        clearWifi();
        Serial.println("[C3] Wi-Fi cleared. Waiting for the main ESP32.");
        send(Serial1, Cleared);
        return;
    }
    if (frame.type == Keep && frame.length == 0 && provisioned) {
        lastKeepMs = millis();
        return;
    }
    if (frame.type != Credentials || !ramStorageReady || frame.length < 2) {
        return;
    }

    const uint8_t ssidLength = frame.payload[0];
    if (!ssidLength || ssidLength > MaxSsid || ssidLength > frame.length - 1) return;
    const uint8_t passwordLength = frame.length - 1 - ssidLength;
    if (passwordLength > MaxPassword) return;
    if (memchr(frame.payload + 1, '\0', frame.length - 1)) return;

    wifi_config_t incoming = {};
    memcpy(incoming.sta.ssid, frame.payload + 1, ssidLength);
    memcpy(incoming.sta.password, frame.payload + 1 + ssidLength, passwordLength);

    const unsigned long now = millis();
    lastKeepMs = now;
    const bool changed = !provisioned
        || memcmp(incoming.sta.ssid, activeConfig.sta.ssid, MaxSsid) != 0
        || memcmp(incoming.sta.password, activeConfig.sta.password, MaxPassword) != 0;
    if (changed) {
        readinessBeepClear();
        activeConfig = incoming;
        provisioned = true;
        profileStartMs = now;
        lastState = 0xFF;
        Serial.println("[C3] Wi-Fi settings received. Joining network.");
        startConnection(now);
    }
    memset(&incoming, 0, sizeof(incoming));
    send(Serial1, CredentialsAccepted);
}

static void sendStatus(unsigned long now) {
    IPAddress ip;
    State state = Waiting;
    if (!ramStorageReady) {
        state = WifiError;
    } else if (provisioned) {
        ip = WiFi.localIP();
        wifi_ap_record_t ap = {};
        if (WiFi.status() == WL_CONNECTED && ip != IPAddress(0, 0, 0, 0)
            && esp_wifi_sta_get_ap_info(&ap) == ESP_OK
            && strncmp(reinterpret_cast<const char *>(ap.ssid),
                       reinterpret_cast<const char *>(activeConfig.sta.ssid), MaxSsid) == 0) {
            state = Connected;
        } else {
            state = now - profileStartMs >= ReconnectIntervalMs ? WifiError : Connecting;
        }
    }

    readinessBeepUpdate(state == Connected);
    updateWifiAudio(state == Connected);

    if (state == lastState && now - lastStatusMs < StatusIntervalMs) return;
    uint8_t payload[] = {state, 0, 0, 0, 0};
    if (state == Connected) {
        for (unsigned i = 0; i < 4; ++i) payload[i + 1] = ip[i];
    }
    if (!send(Serial1, Status, payload, sizeof(payload))) return;
    lastStatusMs = now;
    if (state == Connected && lastState != Connected) {
        Serial.print("[C3] Online. IP: ");
        Serial.println(ip);
    }
    lastState = state;
}

void setup() {
    Serial.begin(115200);
    readinessBeepBegin();
    Serial1.setTxBufferSize(256);
    Serial1.begin(115200, SERIAL_8N1, VoiceRx, VoiceTx);

    WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
        Serial.printf("[C3] Wi-Fi disconnected. Reason: %u\n",
                      unsigned(info.wifi_sta_disconnected.reason));
    }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.persistent(false);
    ramStorageReady = WiFi.mode(WIFI_STA) && esp_wifi_set_storage(WIFI_STORAGE_RAM) == ESP_OK;
    // Retry below so an explicit reset cannot be undone by auto-reconnect.
    WiFi.setAutoReconnect(false);

    lastHelloMs = millis() - HelloIntervalMs;
    Serial.println(ramStorageReady ? "[C3] Waiting for the main ESP32."
                                   : "[C3] Could not enable RAM-only Wi-Fi storage.");
}

void loop() {
    for (unsigned i = 0; i < 128 && Serial1.available(); ++i) {
        const int byte = Serial1.read();
        if (byte >= 0 && reader.accept(static_cast<uint8_t>(byte), millis())) {
            handle(reader.frame);
            memset(reader.frame.payload, 0, sizeof(reader.frame.payload));
        }
    }

    const unsigned long now = millis();
    if (provisioned && now - lastKeepMs >= LeaseMs) {
        clearWifi();
        Serial.println("[C3] Main ESP32 link expired. Wi-Fi cleared.");
    }
    if (!provisioned && ramStorageReady && now - lastHelloMs >= HelloIntervalMs) {
        if (send(Serial1, Hello)) lastHelloMs = now;
    } else if (provisioned && WiFi.status() != WL_CONNECTED
               && now - lastConnectMs >= ReconnectIntervalMs) {
        startConnection(now);
    }
    sendStatus(now);
    delay(2);
}
