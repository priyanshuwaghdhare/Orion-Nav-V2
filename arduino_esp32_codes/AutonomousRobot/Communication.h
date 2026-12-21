#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include "LiDAR.h"


// =====================================================
// COMMUNICATION INITIALIZATION
// =====================================================

void communicationInit();


// =====================================================
// COMMUNICATION UPDATE
// =====================================================

void communicationUpdate();


// =====================================================
// ROBOT TELEMETRY
// =====================================================

void sendTelemetry();


// =====================================================
// LIDAR TELEMETRY
// =====================================================

bool sendLidarTelemetry(
    const LidarPacket &packet
);


// =====================================================
// COMMAND VALUES
// =====================================================

float getCommandLinearVelocity();

float getCommandAngularVelocity();


// =====================================================
// DIFFERENTIAL DRIVE OUTPUT
// =====================================================

float getCommandLeftRPM();

float getCommandRightRPM();


// =====================================================
// BATTERY VOLTAGE
// =====================================================

float getBatteryVoltage();


// =====================================================
// NETWORK STATUS
// =====================================================

bool isNetworkConnected();


// Erase saved ESP32 Wi-Fi credentials; reboot into setup AP.
// Called only after a validated stationary touch-reset gesture.
void communicationResetWiFiCredentials();

#endif
