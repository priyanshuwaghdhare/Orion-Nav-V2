#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <Arduino.h>


// =====================================================
// MOTOR DRIVER PINS
// =====================================================

// Motor driver standby
#define STBY 13


// -----------------------------------------------------
// LEFT MOTOR
// -----------------------------------------------------

#define LEFT_MOTOR_IN1 26
#define LEFT_MOTOR_IN2 27
#define LEFT_MOTOR_PWM 25


// -----------------------------------------------------
// RIGHT MOTOR
// -----------------------------------------------------

#define RIGHT_MOTOR_IN1 16
#define RIGHT_MOTOR_IN2 17
#define RIGHT_MOTOR_PWM 14


// =====================================================
// ENCODER PINS
// =====================================================

// -----------------------------------------------------
// LEFT ENCODER
// -----------------------------------------------------

#define LEFT_ENCODER_A 32
#define LEFT_ENCODER_B 33


// -----------------------------------------------------
// RIGHT ENCODER
// -----------------------------------------------------

#define RIGHT_ENCODER_A 34
#define RIGHT_ENCODER_B 35


// =====================================================
// MOTOR PWM CONFIGURATION
// =====================================================

#define MOTOR_PWM_FREQUENCY 1000

#define MOTOR_PWM_RESOLUTION 8

#define MOTOR_PWM_MAX 255


// =====================================================
// ENCODER CONFIGURATION
// =====================================================

// Calibrated values from our previous testing.

#define LEFT_COUNTS_PER_REV 1053.0f

#define RIGHT_COUNTS_PER_REV 1054.0f


// =====================================================
// MOTOR CONFIGURATION
// =====================================================

#define MOTOR_GEAR_RATIO 150.0f

#define MOTOR_RATED_RPM 200.0f

// =====================================================
// ROBOT GEOMETRY
// =====================================================


#define WHEEL_DIAMETER_MM 34.0f

#define WHEEL_TRACK_MM 123.0f


// =====================================================
// BATTERY VOLTAGE MONITOR
// =====================================================

// Battery divider output: GPIO39 (verify physical wiring)
#define BATTERY_ADC_PIN 39

// Voltage divider:
// Battery+ ---- R1 ---- GPIO39 ---- R2 ---- GND

#define BATTERY_R1 30000.0f
#define BATTERY_R2 10000.0f

// (R1 + R2) / R2 = 4.0
#define BATTERY_DIVIDER_RATIO \
    ((BATTERY_R1 + BATTERY_R2) / BATTERY_R2)

// Calibration multiplier.
// Start with 1.000.
// We can tune this against a multimeter later.
#define BATTERY_CALIBRATION_FACTOR 1.000f


// =====================================================
// OLED / TTP223 EXPANSION
// =====================================================
// OLED shares MPU6050 I2C GPIO21 (SDA) and GPIO22 (SCL).
// Set to 1 for an SH1106 128x64 OLED (default: SSD1306).
#define ORION_OLED_SH1106 0

// TTP223 powered at 3V3, output active HIGH in momentary mode.
#define ORION_TOUCH_PIN 36
#define ORION_WIFI_RESET_HOLD_MS 5000UL

#endif
