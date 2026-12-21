#ifndef WHEEL_FEEDBACK_H
#define WHEEL_FEEDBACK_H

#include <Arduino.h>


// =====================================================
// INITIALIZATION
// =====================================================

void wheelFeedbackInit();


// =====================================================
// ENCODER TICKS
// =====================================================

long getLeftTicks();

long getRightTicks();


// =====================================================
// ENCODER DIRECTION
// =====================================================

// Returns:
//   +1 = forward
//   -1 = reverse
//    0 = stopped / no movement

int getLeftDirection();

int getRightDirection();


// =====================================================
// RESET
// =====================================================

void resetEncoders();


// =====================================================
// SPEED UPDATE
// =====================================================

void wheelFeedbackUpdate();


// =====================================================
// RPM
// =====================================================

float getLeftRPM();

float getRightRPM();


// =====================================================
// COUNTS PER SECOND
// =====================================================

float getLeftCountsPerSecond();

float getRightCountsPerSecond();


// =====================================================
// NEW MEASUREMENT FLAG
// =====================================================

bool isNewSpeedMeasurement();


// =====================================================
// CLEAR MEASUREMENT FLAG
// =====================================================

void clearSpeedMeasurementFlag();


#endif