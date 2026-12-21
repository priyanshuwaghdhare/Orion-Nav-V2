#include "RobotDisplay.h"

#include "Communication.h"
#include "VoiceCompanion.h"
#include "RobotConfig.h"
#include "TouchControl.h"

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <U8g2lib.h>

// The OLED shares the existing MPU6050 Wire bus on GPIO21/22.
// Do not call Wire.begin() here: IMU.cpp already initializes it.
#if ORION_OLED_SH1106
static U8G2_SH1106_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
#else
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
#endif

static bool displayReady = false;
static unsigned long lastDrawMs = 0;
static int lastNetworkState = -1;

static bool i2cPresent(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

static void drawLines(const char *a, const char *b, const char *c,
                      const char *d, const char *e) {
    if (!displayReady) return;
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tr);
    constexpr uint8_t leftMargin = 4;
    display.drawStr(leftMargin, 10, a);
    display.drawStr(leftMargin, 21, b);
    display.drawStr(leftMargin, 34, c);
    display.drawStr(leftMargin, 45, d);
    display.drawStr(leftMargin, 60, e);
    display.sendBuffer();
}

void robotDisplayInit() {
    uint8_t address = 0;
    if (i2cPresent(0x3C)) address = 0x3C;
    else if (i2cPresent(0x3D)) address = 0x3D;

    if (address == 0) {
        Serial.println("[OLED] Not found; display disabled (navigation unaffected).");
        return;
    }

    display.setI2CAddress(address << 1);
    display.begin();
    displayReady = true;
    Serial.printf("[OLED] Initialized at 0x%02X on shared I2C bus.\n", address);
    drawLines("ORION-NAV V2", "Starting...", "", "", "");
}

void robotDisplayShowSetup() {
    drawLines("WiFi setup", "OrionNav-Setup", "192.168.4.1", "", "Motors off");
}

void robotDisplayShowReset() {
    drawLines("WiFi reset", "Clearing WiFi", "Main restarting", "", "Motors off");
}

void robotDisplayUpdate() {
    if (!displayReady) return;

    const unsigned long now = millis();
    const int networkState = isNetworkConnected() ? 1 : 0;
    const bool touching = touchIsPressed();
    const unsigned long interval = touching ? 500UL : 2000UL;
    if (networkState == lastNetworkState && now - lastDrawMs < interval) return;
    lastDrawMs = now;
    lastNetworkState = networkState;

    char mainIp[24];
    char c3Status[24];
    char c3Ip[24];
    char footer[24];

    if (networkState) {
        snprintf(mainIp, sizeof(mainIp), "%s", WiFi.localIP().toString().c_str());
    } else {
        snprintf(mainIp, sizeof(mainIp), "--");
    }

    snprintf(c3Status, sizeof(c3Status), "C3: %s", voiceCompanionStatus());
    voiceCompanionFormatIp(c3Ip, sizeof(c3Ip));
    if (touching) {
        snprintf(footer, sizeof(footer), "Reset: %lu/5s",
                 touchHoldSeconds() > 5 ? 5UL : touchHoldSeconds());
    } else {
        snprintf(footer, sizeof(footer), "Hold 5s: reset");
    }

    drawLines(networkState ? "Main: Online" : "Main: Offline",
              mainIp, c3Status, c3Ip, footer);
}
