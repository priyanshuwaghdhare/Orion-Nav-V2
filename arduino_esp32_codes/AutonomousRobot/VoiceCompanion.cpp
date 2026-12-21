#include "VoiceCompanion.h"
#include "VoiceLinkProtocol.h"

#include <Arduino.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <string.h>

namespace {
using namespace VoiceLink;

constexpr int VoiceRx = 19;
constexpr int VoiceTx = 23;
constexpr unsigned long StatusTimeoutMs = 3500;
constexpr unsigned long CredentialRetryMs = 2000;

Reader reader;
bool provisioningEnabled = false;
bool credentialsPending = false;
unsigned long lastCredentialMs = 0;
bool heardStatus = false;
unsigned long lastStatusMs = 0;
uint8_t state = Waiting;
uint8_t address[4] = {};
uint64_t mainBootId = 0;
uint8_t readinessFlags = 0;
uint8_t lastReadinessFlags = 0xFF;
unsigned long lastReadinessMs = 0;

void sendReadiness(unsigned long now) {
    if (!provisioningEnabled) return;
    if (readinessFlags == lastReadinessFlags && now - lastReadinessMs < StatusIntervalMs) return;
    uint8_t payload[ReadinessPayloadBytes];
    for (unsigned i = 0; i < 8; ++i) payload[i] = uint8_t(mainBootId >> (8 * i));
    payload[8] = readinessFlags;
    if (send(Serial1, MainReadiness, payload, sizeof(payload))) {
        lastReadinessMs = now;
        lastReadinessFlags = readinessFlags;
    }
}

void sendCredentials() {
    wifi_config_t config = {};
    if (esp_wifi_get_config(WIFI_IF_STA, &config) != ESP_OK) return;

    const size_t ssidLength = strnlen(
        reinterpret_cast<const char *>(config.sta.ssid), sizeof(config.sta.ssid));
    const size_t passwordLength = strnlen(
        reinterpret_cast<const char *>(config.sta.password), sizeof(config.sta.password));
    if (!ssidLength) return;

    uint8_t payload[MaxPayload];
    payload[0] = static_cast<uint8_t>(ssidLength);
    memcpy(payload + 1, config.sta.ssid, ssidLength);
    memcpy(payload + 1 + ssidLength, config.sta.password, passwordLength);
    send(Serial1, Credentials, payload, 1 + ssidLength + passwordLength);
}

bool statusFresh() {
    return heardStatus && millis() - lastStatusMs < StatusTimeoutMs;
}

void handle(const Frame &frame) {
    if (frame.type == Hello && frame.length == 0 && provisioningEnabled) {
        if (!credentialsPending) {
            credentialsPending = true;
            lastCredentialMs = millis() - CredentialRetryMs;
        }
    } else if (frame.type == CredentialsAccepted && frame.length == 0 && provisioningEnabled) {
        credentialsPending = false;
    } else if (frame.type == Status && frame.length == 5 && frame.payload[0] <= WifiError) {
        state = frame.payload[0];
        memcpy(address, frame.payload + 1, sizeof(address));
        lastStatusMs = millis();
        heardStatus = true;
        if (provisioningEnabled) send(Serial1, Keep);
    } else if (frame.type == Cleared && frame.length == 0 && !provisioningEnabled) {
        state = Waiting;
        Serial.println("[VOICE] C3 Wi-Fi reset acknowledged.");
    }
}

}  // namespace

void voiceCompanionBegin() {
    readinessFlags = 0;
    lastReadinessFlags = 0xFF;
    Serial1.setTxBufferSize(256);
    Serial1.begin(115200, SERIAL_8N1, VoiceRx, VoiceTx);
}

void voiceCompanionEnableProvisioning() {
    // Wi-Fi is running here, providing entropy for a fresh boot/session ID.
    if (!mainBootId) {
        do {
            mainBootId = (uint64_t(esp_random()) << 32) | esp_random();
        } while (!mainBootId);
    }
    provisioningEnabled = true;
    credentialsPending = true;
    lastCredentialMs = millis() - CredentialRetryMs;
}

void voiceCompanionUpdate() {
    for (unsigned i = 0; i < 128 && Serial1.available(); ++i) {
        const int byte = Serial1.read();
        if (byte >= 0 && reader.accept(static_cast<uint8_t>(byte), millis())) {
            handle(reader.frame);
        }
    }

    const unsigned long now = millis();
    sendReadiness(now);
    if (credentialsPending && now - lastCredentialMs >= CredentialRetryMs) {
        lastCredentialMs = now;
        sendCredentials();
    }
}

void voiceCompanionReset() {
    provisioningEnabled = false;
    credentialsPending = false;
    heardStatus = false;
    readinessFlags = 0;
    lastReadinessFlags = 0xFF;
    send(Serial1, Clear);
}

const char *voiceCompanionStatus() {
    if (!statusFresh()) return "No UART";
    switch (state) {
        case Waiting: return "Waiting";
        case Connecting: return "Connecting";
        case Connected: return "Online";
        default: return "WiFi error";
    }
}

void voiceCompanionFormatIp(char *output, unsigned int size) {
    if (!statusFresh() || state != Connected) {
        snprintf(output, size, "--");
        return;
    }
    snprintf(output, size, "%u.%u.%u.%u",
             unsigned(address[0]), unsigned(address[1]),
             unsigned(address[2]), unsigned(address[3]));
}

void voiceCompanionSetReadiness(bool calibrationReady, bool wifiOnline) {
    readinessFlags = (calibrationReady ? CalibrationReady : 0)
        | (wifiOnline ? MainWifiReady : 0);
}
