#include "TouchControl.h"

#include "Communication.h"
#include "RobotConfig.h"
#include "SpeedController.h"
#include "WheelFeedback.h"

#include <Arduino.h>
#include <math.h>

// GPIO36 is input-only, which is appropriate for TTP223 OUT.
// TTP223 must be in momentary, active-HIGH mode and powered at 3.3 V.
static bool lastTouch = false;
static bool seenRelease = false;
static bool resetArmed = false;
static unsigned long touchStartMs = 0;
static unsigned long lastWarningMs = 0;

static bool robotStationary() {
    // A Wi-Fi reset must never interrupt active movement.
    return fabsf(getTargetLeftRPM()) < 1.0f &&
           fabsf(getTargetRightRPM()) < 1.0f &&
           fabsf(getLeftRPM()) < 3.0f &&
           fabsf(getRightRPM()) < 3.0f;
}

void touchControlInit() {
    pinMode(ORION_TOUCH_PIN, INPUT);
    lastTouch = digitalRead(ORION_TOUCH_PIN) == HIGH;
    seenRelease = !lastTouch;
    resetArmed = false;
    touchStartMs = millis();
    Serial.println("[TOUCH] TTP223 on GPIO36; hold 5s, then release to reset Wi-Fi.");
}

bool touchIsPressed() {
    return digitalRead(ORION_TOUCH_PIN) == HIGH;
}

unsigned long touchHoldSeconds() {
    if (!touchIsPressed() || !seenRelease) return 0;
    return (millis() - touchStartMs) / 1000UL;
}

void touchControlUpdate() {
    const bool pressed = touchIsPressed();
    const unsigned long now = millis();

    if (!pressed) {
        if (lastTouch) {
            if (resetArmed && robotStationary()) {
                Serial.println("[TOUCH] Confirmed 5-second hold; clearing Wi-Fi settings.");
                communicationResetWiFiCredentials(); // stops motors and reboots
            }
            resetArmed = false;
            Serial.println("[TOUCH] Released");
        }
        seenRelease = true;
        lastTouch = false;
        return;
    }

    if (!seenRelease) return; // Ignore stuck-HIGH pin at boot.

    if (!lastTouch) {
        touchStartMs = now;
        resetArmed = false;
        Serial.println("[TOUCH] Pressed");
    }
    lastTouch = true;

    if (now - touchStartMs < ORION_WIFI_RESET_HOLD_MS) return;

    if (robotStationary()) {
        if (!resetArmed) {
            resetArmed = true;
            Serial.println("[TOUCH] Wi-Fi reset armed. Release to confirm.");
        }
    } else {
        resetArmed = false;
        // Avoid flooding Serial while the robot is moving.
        if (now - lastWarningMs > 2000UL) {
            lastWarningMs = now;
            Serial.println("[TOUCH] Wi-Fi reset blocked: robot is moving.");
        }
    }
}
