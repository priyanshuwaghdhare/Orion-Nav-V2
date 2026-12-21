#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

#include <Arduino.h>


// =====================================================
// INITIALIZATION
// =====================================================

void speedControllerInit();


// =====================================================
// TARGET RPM
// =====================================================
//
// Signed RPM:
//
// +RPM = forward
// -RPM = backward
//  0   = stop
//

void setTargetRPM(
    float leftRPM,
    float rightRPM
);


// =====================================================
// CONTROLLER UPDATE
// =====================================================

void speedControllerUpdate();


// =====================================================
// TARGET GETTERS
// =====================================================

float getTargetLeftRPM();

float getTargetRightRPM();


// =====================================================
// COMMANDED RPM GETTERS
// =====================================================

float getCommandedLeftRPM();

float getCommandedRightRPM();


// =====================================================
// PWM GETTERS
// =====================================================

float getLeftControlPWM();

float getRightControlPWM();


#endif