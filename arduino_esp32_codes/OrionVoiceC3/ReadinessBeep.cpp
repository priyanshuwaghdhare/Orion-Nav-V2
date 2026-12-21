#include "ReadinessBeep.h"
#include "WifiAudio.h"
#include <Arduino.h>
#include <Preferences.h>

namespace {
Preferences preferences;
bool storageReady = false;
bool heardReadiness = false;
uint64_t lastAnnouncedBoot = 0;
uint64_t currentBoot = 0;
uint8_t currentFlags = 0;
unsigned long lastReadinessMs = 0;
unsigned long lastAttemptMs = 0;
constexpr unsigned long RetryMs = 1000;
}

void readinessBeepBegin() {
    storageReady = preferences.begin("orion-ready", false);
    if (storageReady) lastAnnouncedBoot = preferences.getULong64("boot", 0);
    else Serial.println("[READY] Cannot open readiness storage; beep disabled.");
    readinessBeepClear();
}

void readinessBeepClear() {
    heardReadiness = false;
    currentBoot = 0;
    currentFlags = 0;
    lastAttemptMs = millis() - RetryMs;
    cancelReadinessTone();
}

void readinessBeepReceive(const VoiceLink::Frame &frame) {
    if (frame.type != VoiceLink::MainReadiness
        || frame.length != VoiceLink::ReadinessPayloadBytes) return;
    const uint8_t flags = frame.payload[8];
    if (flags & ~(VoiceLink::CalibrationReady | VoiceLink::MainWifiReady)) return;
    uint64_t boot = 0;
    for (unsigned i = 0; i < 8; ++i) boot |= uint64_t(frame.payload[i]) << (8 * i);
    if (!boot) return;
    currentBoot = boot;
    currentFlags = flags;
    lastReadinessMs = millis();
    heardReadiness = true;
}

void readinessBeepUpdate(bool xiaoWifiOnline) {
    const unsigned long now = millis();
    const uint8_t required = VoiceLink::CalibrationReady | VoiceLink::MainWifiReady;
    if (!xiaoWifiOnline || !heardReadiness || now - lastReadinessMs >= VoiceLink::ReadinessFreshMs
        || currentFlags != required) {
        cancelReadinessTone();
        return;
    }
    if (!storageReady || currentBoot == lastAnnouncedBoot || now - lastAttemptMs < RetryMs) return;
    lastAttemptMs = now;
    // Wait for any laptop clip to finish; never interrupt speech for this tone.
    if (!startReadinessTone()) return;
    // Save before the first PCM write so rebooting only the XIAO cannot replay it.
    // No SSID or password is stored here: only the last announced main boot ID.
    if (preferences.putULong64("boot", currentBoot) != sizeof(currentBoot)) {
        cancelReadinessTone();
        Serial.println("[READY] Cannot save readiness marker; beep cancelled.");
        return;
    }
    lastAnnouncedBoot = currentBoot;
    Serial.println("[READY] Calibration complete and both boards online. Playing one speaker beep.");
}
