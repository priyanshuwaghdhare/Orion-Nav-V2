#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>


// =====================================================
// INITIALIZATION
// =====================================================

void motorInit();


// =====================================================
// BASIC MOTOR CONTROL
// =====================================================

// Set individual motor PWM.
//
// Positive PWM = forward
// Negative PWM = reverse
// Zero          = stop

void setLeftMotor(int pwm);

void setRightMotor(int pwm);


// =====================================================
// DIFFERENTIAL DRIVE
// =====================================================

// Set both motors at once.
//
// leftPWM  = left motor command
// rightPWM = right motor command

void setMotors(
    int leftPWM,
    int rightPWM
);


// =====================================================
// STOP
// =====================================================

void stopMotors();


// =====================================================
// SIMPLE MOVEMENT COMMANDS
// =====================================================

void moveForward(int pwm);

void moveBackward(int pwm);

void turnLeft(int pwm);

void turnRight(int pwm);


#endif