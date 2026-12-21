#include "SpeedController.h"

#include "RobotConfig.h"
#include "PIDConfig.h"
#include "WheelFeedback.h"
#include "MotorControl.h"


// =====================================================
// CONTROLLER UPDATE INTERVAL
// =====================================================

#define CONTROLLER_INTERVAL_MS 200


// =====================================================
// ACCELERATION / DECELERATION
// =====================================================

#define ACCELERATION_RPM_PER_SEC 60.0f

#define DECELERATION_RPM_PER_SEC 80.0f


// =====================================================
// TARGET LIMIT
// =====================================================

#define MAX_TARGET_RPM 150.0f


// =====================================================
// TARGET RPM
// =====================================================
//
// Signed:
//
// + = forward
// - = backward
//

float targetLeftRPM = 0.0f;

float targetRightRPM = 0.0f;


// =====================================================
// COMMANDED RPM
// =====================================================
//
// This is the ramped signed RPM.
//

float commandedLeftRPM = 0.0f;

float commandedRightRPM = 0.0f;


// =====================================================
// CURRENT PWM OUTPUT
// =====================================================
//
// PWM magnitude is always positive here.
//
// Direction is applied later.
//

float leftControlPWM = 0.0f;

float rightControlPWM = 0.0f;


// =====================================================
// PID STATE
// =====================================================

float leftIntegral = 0.0f;

float rightIntegral = 0.0f;

float leftPreviousError = 0.0f;

float rightPreviousError = 0.0f;


// =====================================================
// FEED-FORWARD CHARACTERIZATION
// =====================================================

const int FF_POINTS = 20;


// =====================================================
// LEFT MOTOR
// =====================================================

const float leftFF_RPM[FF_POINTS] = {

    21.57f,
    29.12f,
    37.01f,
    44.33f,
    52.36f,
    60.09f,
    66.47f,
    75.93f,
    83.85f,
    91.71f,
    99.63f,
    108.40f,
    114.99f,
    126.10f,
    133.85f,
    139.03f,
    147.61f,
    153.48f,
    159.60f,
    169.63f
};


const float leftFF_PWM[FF_POINTS] = {

    30.0f,
    40.0f,
    50.0f,
    60.0f,
    70.0f,
    80.0f,
    90.0f,
    100.0f,
    110.0f,
    120.0f,
    130.0f,
    140.0f,
    150.0f,
    160.0f,
    170.0f,
    180.0f,
    190.0f,
    200.0f,
    210.0f,
    220.0f
};


// =====================================================
// RIGHT MOTOR
// =====================================================

const float rightFF_RPM[FF_POINTS] = {

    21.52f,
    28.98f,
    36.80f,
    44.29f,
    52.14f,
    59.83f,
    66.40f,
    76.00f,
    85.50f,
    93.44f,
    101.07f,
    108.19f,
    117.01f,
    125.07f,
    130.67f,
    142.43f,
    151.00f,
    161.61f,
    163.83f,
    178.98f
};


const float rightFF_PWM[FF_POINTS] = {

    30.0f,
    40.0f,
    50.0f,
    60.0f,
    70.0f,
    80.0f,
    90.0f,
    100.0f,
    110.0f,
    120.0f,
    130.0f,
    140.0f,
    150.0f,
    160.0f,
    170.0f,
    180.0f,
    190.0f,
    200.0f,
    210.0f,
    220.0f
};


// =====================================================
// FEED-FORWARD INTERPOLATION
// =====================================================

float interpolateFeedForward(
    float targetRPM,
    const float rpmTable[],
    const float pwmTable[]
) {

    if (targetRPM <= 0.0f) {

        return 0.0f;
    }


    if (targetRPM < rpmTable[0]) {

        return pwmTable[0];
    }


    for (int i = 0; i < FF_POINTS - 1; i++) {

        if (
            targetRPM >= rpmTable[i] &&
            targetRPM <= rpmTable[i + 1]
        ) {

            float rpm1 = rpmTable[i];

            float rpm2 = rpmTable[i + 1];

            float pwm1 = pwmTable[i];

            float pwm2 = pwmTable[i + 1];


            float fraction =
                (targetRPM - rpm1)
                /
                (rpm2 - rpm1);


            return
                pwm1
                +
                fraction * (pwm2 - pwm1);
        }
    }


    return pwmTable[FF_POINTS - 1];
}


// =====================================================
// LEFT RPM → PWM
// =====================================================

float leftRPMToPWM(float rpm) {

    return interpolateFeedForward(
        rpm,
        leftFF_RPM,
        leftFF_PWM
    );
}


// =====================================================
// RIGHT RPM → PWM
// =====================================================

float rightRPMToPWM(float rpm) {

    return interpolateFeedForward(
        rpm,
        rightFF_RPM,
        rightFF_PWM
    );
}


// =====================================================
// RPM RAMP
// =====================================================
//
// Handles signed RPM safely.
//
// Example:
//
// +100 → 0 → -100
//
// Direction cannot instantly reverse.
//

float updateRPMLimit(
    float commandedRPM,
    float targetRPM
) {

    float dt =
        CONTROLLER_INTERVAL_MS / 1000.0f;


    // -------------------------------------------------
    // Same direction or starting from zero
    // -------------------------------------------------

    if (
        commandedRPM == 0.0f ||
        (
            (commandedRPM > 0.0f && targetRPM >= 0.0f) ||
            (commandedRPM < 0.0f && targetRPM <= 0.0f)
        )
    ) {

        float deltaRPM =
            targetRPM - commandedRPM;


        if (fabs(deltaRPM) < 0.01f) {

            return targetRPM;
        }


        float rate;

        if (fabs(targetRPM) > fabs(commandedRPM)) {

            rate =
                ACCELERATION_RPM_PER_SEC;

        }
        else {

            rate =
                DECELERATION_RPM_PER_SEC;
        }


        float maxChange =
            rate * dt;


        if (deltaRPM > maxChange) {

            commandedRPM += maxChange;
        }

        else if (deltaRPM < -maxChange) {

            commandedRPM -= maxChange;
        }

        else {

            commandedRPM = targetRPM;
        }


        return commandedRPM;
    }


    // -------------------------------------------------
    // TARGET IS OPPOSITE DIRECTION
    // -------------------------------------------------
    //
    // First decelerate to zero.
    //

    float maxChange =
        DECELERATION_RPM_PER_SEC * dt;


    if (commandedRPM > 0.0f) {

        commandedRPM -= maxChange;


        if (commandedRPM < 0.0f) {

            commandedRPM = 0.0f;
        }
    }

    else {

        commandedRPM += maxChange;


        if (commandedRPM > 0.0f) {

            commandedRPM = 0.0f;
        }
    }


    return commandedRPM;
}


// =====================================================
// PID CALCULATION
// =====================================================

float calculatePID(
    float target,
    float actual,
    float &integral,
    float &previousError
) {

    float error =
        target - actual;


    float dt =
        CONTROLLER_INTERVAL_MS / 1000.0f;


    integral +=
        error * dt;


    integral =
        constrain(
            integral,
            PID_INTEGRAL_MIN,
            PID_INTEGRAL_MAX
        );


    float derivative =
        (
            error - previousError
        )
        /
        dt;


    float output =
        (PID_KP * error)
        +
        (PID_KI * integral)
        +
        (PID_KD * derivative);


    output =
        constrain(
            output,
            PID_OUTPUT_MIN,
            PID_OUTPUT_MAX
        );


    previousError =
        error;


    return output;
}


// =====================================================
// INITIALIZATION
// =====================================================

void speedControllerInit() {

    targetLeftRPM = 0.0f;

    targetRightRPM = 0.0f;


    commandedLeftRPM = 0.0f;

    commandedRightRPM = 0.0f;


    leftControlPWM = 0.0f;

    rightControlPWM = 0.0f;


    leftIntegral = 0.0f;

    rightIntegral = 0.0f;


    leftPreviousError = 0.0f;

    rightPreviousError = 0.0f;
}


// =====================================================
// SET TARGET RPM
// =====================================================
//
// Signed RPM.
//
// +150 = maximum forward
// -150 = maximum reverse
//

void setTargetRPM(
    float leftRPM,
    float rightRPM
) {

    targetLeftRPM =
        constrain(
            leftRPM,
            -MAX_TARGET_RPM,
            MAX_TARGET_RPM
        );


    targetRightRPM =
        constrain(
            rightRPM,
            -MAX_TARGET_RPM,
            MAX_TARGET_RPM
        );


    // -------------------------------------------------
    // Reset integral when target is stopped.
    // -------------------------------------------------

    if (targetLeftRPM == 0.0f) {

        leftIntegral = 0.0f;

        leftPreviousError = 0.0f;
    }


    if (targetRightRPM == 0.0f) {

        rightIntegral = 0.0f;

        rightPreviousError = 0.0f;
    }
}


// =====================================================
// SPEED CONTROLLER UPDATE
// =====================================================

void speedControllerUpdate() {

    // -------------------------------------------------
    // Only run on fresh wheel measurement
    // -------------------------------------------------

    if (!isNewSpeedMeasurement()) {

        return;
    }


    // =================================================
    // UPDATE RPM RAMP
    // =================================================

    commandedLeftRPM =
        updateRPMLimit(
            commandedLeftRPM,
            targetLeftRPM
        );


    commandedRightRPM =
        updateRPMLimit(
            commandedRightRPM,
            targetRightRPM
        );


    // =================================================
    // READ ACTUAL RPM
    // =================================================

    float actualLeftRPM =
        getLeftRPM();

    float actualRightRPM =
        getRightRPM();


    // =================================================
    // LEFT MOTOR
    // =================================================

    if (fabs(commandedLeftRPM) < 0.01f) {

        leftControlPWM = 0.0f;

        leftIntegral = 0.0f;

        leftPreviousError = 0.0f;
    }

    else {

        float commandedMagnitude =
            fabs(commandedLeftRPM);


        float actualMagnitude =
            fabs(actualLeftRPM);


        float leftFF =
            leftRPMToPWM(
                commandedMagnitude
            );


        float leftPID =
            calculatePID(
                commandedMagnitude,
                actualMagnitude,
                leftIntegral,
                leftPreviousError
            );


        leftControlPWM =
            leftFF + leftPID;


        leftControlPWM =
            constrain(
                leftControlPWM,
                0.0f,
                (float)MOTOR_PWM_MAX
            );
    }


    // =================================================
    // RIGHT MOTOR
    // =================================================

    if (fabs(commandedRightRPM) < 0.01f) {

        rightControlPWM = 0.0f;

        rightIntegral = 0.0f;

        rightPreviousError = 0.0f;
    }

    else {

        float commandedMagnitude =
            fabs(commandedRightRPM);


        float actualMagnitude =
            fabs(actualRightRPM);


        float rightFF =
            rightRPMToPWM(
                commandedMagnitude
            );


        float rightPID =
            calculatePID(
                commandedMagnitude,
                actualMagnitude,
                rightIntegral,
                rightPreviousError
            );


        rightControlPWM =
            rightFF + rightPID;


        rightControlPWM =
            constrain(
                rightControlPWM,
                0.0f,
                (float)MOTOR_PWM_MAX
            );
    }


    // =================================================
    // APPLY DIRECTION
    // =================================================

    int leftDirection = 0;

    int rightDirection = 0;


    if (commandedLeftRPM > 0.0f) {

        leftDirection = 1;
    }

    else if (commandedLeftRPM < 0.0f) {

        leftDirection = -1;
    }


    if (commandedRightRPM > 0.0f) {

        rightDirection = 1;
    }

    else if (commandedRightRPM < 0.0f) {

        rightDirection = -1;
    }


    int leftPWM =
        (int)leftControlPWM
        *
        leftDirection;


    int rightPWM =
        (int)rightControlPWM
        *
        rightDirection;


    // =================================================
    // SEND TO MOTOR DRIVER
    // =================================================

    setMotors(
        leftPWM,
        rightPWM
    );
}


// =====================================================
// GETTERS
// =====================================================

float getTargetLeftRPM() {

    return targetLeftRPM;
}


float getTargetRightRPM() {

    return targetRightRPM;
}


float getCommandedLeftRPM() {

    return commandedLeftRPM;
}


float getCommandedRightRPM() {

    return commandedRightRPM;
}


float getLeftControlPWM() {

    return leftControlPWM;
}


float getRightControlPWM() {

    return rightControlPWM;
}