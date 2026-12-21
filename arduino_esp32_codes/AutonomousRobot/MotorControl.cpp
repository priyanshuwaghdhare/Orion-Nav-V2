#include "MotorControl.h"
#include "RobotConfig.h"


// =====================================================
// INITIALIZATION
// =====================================================

void motorInit() {

    // -------------------------------------------------
    // Motor driver standby
    // -------------------------------------------------

    pinMode(STBY, OUTPUT);

    digitalWrite(STBY, HIGH);


    // -------------------------------------------------
    // Left motor direction pins
    // -------------------------------------------------

    pinMode(
        LEFT_MOTOR_IN1,
        OUTPUT
    );

    pinMode(
        LEFT_MOTOR_IN2,
        OUTPUT
    );


    // -------------------------------------------------
    // Right motor direction pins
    // -------------------------------------------------

    pinMode(
        RIGHT_MOTOR_IN1,
        OUTPUT
    );

    pinMode(
        RIGHT_MOTOR_IN2,
        OUTPUT
    );


    // -------------------------------------------------
    // PWM
    // -------------------------------------------------

    ledcAttach(
        LEFT_MOTOR_PWM,
        MOTOR_PWM_FREQUENCY,
        MOTOR_PWM_RESOLUTION
    );

    ledcAttach(
        RIGHT_MOTOR_PWM,
        MOTOR_PWM_FREQUENCY,
        MOTOR_PWM_RESOLUTION
    );


    // -------------------------------------------------
    // Start stopped
    // -------------------------------------------------

    stopMotors();
}


// =====================================================
// LEFT MOTOR
// =====================================================

void setLeftMotor(int pwm) {

    // -------------------------------------------------
    // Limit PWM
    // -------------------------------------------------

    pwm =
        constrain(
            pwm,
            -MOTOR_PWM_MAX,
            MOTOR_PWM_MAX
        );


    // -------------------------------------------------
    // STOP
    // -------------------------------------------------

    if (pwm == 0) {

        digitalWrite(
            LEFT_MOTOR_IN1,
            LOW
        );

        digitalWrite(
            LEFT_MOTOR_IN2,
            LOW
        );

        ledcWrite(
            LEFT_MOTOR_PWM,
            0
        );

        return;
    }


    // -------------------------------------------------
    // FORWARD
    // -------------------------------------------------

    if (pwm > 0) {

        digitalWrite(
            LEFT_MOTOR_IN1,
            HIGH
        );

        digitalWrite(
            LEFT_MOTOR_IN2,
            LOW
        );

        ledcWrite(
            LEFT_MOTOR_PWM,
            pwm
        );
    }


    // -------------------------------------------------
    // REVERSE
    // -------------------------------------------------

    else {

        digitalWrite(
            LEFT_MOTOR_IN1,
            LOW
        );

        digitalWrite(
            LEFT_MOTOR_IN2,
            HIGH
        );

        ledcWrite(
            LEFT_MOTOR_PWM,
            -pwm
        );
    }
}


// =====================================================
// RIGHT MOTOR
// =====================================================
//
// IMPORTANT:
// The right motor is physically mounted in the
// opposite orientation, so its electrical direction
// is reversed relative to the left motor.
//
// Therefore:
//   positive PWM = robot forward
//   negative PWM = robot backward
//

void setRightMotor(int pwm) {

    pwm =
        constrain(
            pwm,
            -MOTOR_PWM_MAX,
            MOTOR_PWM_MAX
        );


    // -------------------------------------------------
    // STOP
    // -------------------------------------------------

    if (pwm == 0) {

        digitalWrite(
            RIGHT_MOTOR_IN1,
            LOW
        );

        digitalWrite(
            RIGHT_MOTOR_IN2,
            LOW
        );

        ledcWrite(
            RIGHT_MOTOR_PWM,
            0
        );

        return;
    }


    // -------------------------------------------------
    // ROBOT FORWARD
    // -------------------------------------------------

    if (pwm > 0) {

        digitalWrite(
            RIGHT_MOTOR_IN1,
            LOW
        );

        digitalWrite(
            RIGHT_MOTOR_IN2,
            HIGH
        );

        ledcWrite(
            RIGHT_MOTOR_PWM,
            pwm
        );
    }


    // -------------------------------------------------
    // ROBOT REVERSE
    // -------------------------------------------------

    else {

        digitalWrite(
            RIGHT_MOTOR_IN1,
            HIGH
        );

        digitalWrite(
            RIGHT_MOTOR_IN2,
            LOW
        );

        ledcWrite(
            RIGHT_MOTOR_PWM,
            -pwm
        );
    }
}


// =====================================================
// BOTH MOTORS
// =====================================================

void setMotors(
    int leftPWM,
    int rightPWM
) {

    setLeftMotor(leftPWM);

    setRightMotor(rightPWM);
}


// =====================================================
// STOP
// =====================================================

void stopMotors() {

    setLeftMotor(0);

    setRightMotor(0);
}


// =====================================================
// FORWARD
// =====================================================

void moveForward(int pwm) {

    setLeftMotor(pwm);

    setRightMotor(pwm);
}


// =====================================================
// BACKWARD
// =====================================================

void moveBackward(int pwm) {

    setLeftMotor(-pwm);

    setRightMotor(-pwm);
}


// =====================================================
// TURN LEFT
// =====================================================
//
// Left wheel  = reverse
// Right wheel = forward
//

void turnLeft(int pwm) {

    setLeftMotor(-pwm);

    setRightMotor(pwm);
}


// =====================================================
// TURN RIGHT
// =====================================================
//
// Left wheel  = forward
// Right wheel = reverse
//

void turnRight(int pwm) {

    setLeftMotor(pwm);

    setRightMotor(-pwm);
}