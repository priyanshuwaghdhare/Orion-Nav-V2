#ifndef PID_CONFIG_H
#define PID_CONFIG_H

#include <Arduino.h>


// =====================================================
// PID GAINS
// =====================================================

// Starting values from our previous testing.

#define PID_KP 0.8f
#define PID_KI 0.0f
#define PID_KD 0.0f


// =====================================================
// PID OUTPUT LIMIT
// =====================================================
//
// PID only provides a correction around the
// feed-forward PWM.
//
// Example:
//
// Feed-forward = 160
// PID correction = +5
// Final PWM = 165
//
// -----------------------------------------------------

#define PID_OUTPUT_MIN -60.0f
#define PID_OUTPUT_MAX  60.0f


// =====================================================
// INTEGRAL LIMIT
// =====================================================

#define PID_INTEGRAL_MIN -100.0f
#define PID_INTEGRAL_MAX  100.0f


#endif