#include "WheelFeedback.h"
#include "RobotConfig.h"


// =====================================================
// SPEED MEASUREMENT
// =====================================================

#define SPEED_UPDATE_INTERVAL_MS 200


// =====================================================
// ENCODER TICK COUNTERS
// =====================================================

volatile long leftTicks = 0;

volatile long rightTicks = 0;


// =====================================================
// DIRECTION
// =====================================================

volatile int leftDirection = 0;

volatile int rightDirection = 0;


// =====================================================
// SPEED VALUES
// =====================================================

float leftRPM = 0.0f;

float rightRPM = 0.0f;


float leftCountsPerSecond = 0.0f;

float rightCountsPerSecond = 0.0f;


// =====================================================
// NEW MEASUREMENT FLAG
// =====================================================

bool newSpeedMeasurement = false;


// =====================================================
// PREVIOUS MEASUREMENT
// =====================================================

long previousLeftTicks = 0;

long previousRightTicks = 0;

unsigned long previousTime = 0;


// =====================================================
// LEFT ENCODER INTERRUPT
// =====================================================
//
// Channel A = interrupt
// Channel B = direction
//
// This preserves the encoder polarity that we
// previously calibrated.
//

void IRAM_ATTR leftEncoderISR() {

    if (
        digitalRead(LEFT_ENCODER_A)
        ==
        digitalRead(LEFT_ENCODER_B)
    ) {

        leftTicks--;

        leftDirection = -1;

    }
    else {

        leftTicks++;

        leftDirection = 1;
    }
}


// =====================================================
// RIGHT ENCODER INTERRUPT
// =====================================================
//
// Right encoder is physically reversed compared with
// the left encoder.
//
// Therefore its direction logic is intentionally
// opposite.
//

void IRAM_ATTR rightEncoderISR() {

    if (
        digitalRead(RIGHT_ENCODER_A)
        ==
        digitalRead(RIGHT_ENCODER_B)
    ) {

        rightTicks++;

        rightDirection = 1;

    }
    else {

        rightTicks--;

        rightDirection = -1;
    }
}


// =====================================================
// INITIALIZATION
// =====================================================

void wheelFeedbackInit() {

    // -------------------------------------------------
    // Encoder pins
    // -------------------------------------------------

    pinMode(
        LEFT_ENCODER_A,
        INPUT
    );

    pinMode(
        LEFT_ENCODER_B,
        INPUT
    );

    pinMode(
        RIGHT_ENCODER_A,
        INPUT
    );

    pinMode(
        RIGHT_ENCODER_B,
        INPUT
    );


    // -------------------------------------------------
    // Attach interrupts
    // -------------------------------------------------

    attachInterrupt(
        digitalPinToInterrupt(LEFT_ENCODER_A),
        leftEncoderISR,
        RISING
    );

    attachInterrupt(
        digitalPinToInterrupt(RIGHT_ENCODER_A),
        rightEncoderISR,
        RISING
    );


    // -------------------------------------------------
    // Reset measurement state
    // -------------------------------------------------

    previousLeftTicks = 0;

    previousRightTicks = 0;

    previousTime = millis();


    leftRPM = 0.0f;

    rightRPM = 0.0f;

    leftCountsPerSecond = 0.0f;

    rightCountsPerSecond = 0.0f;

    newSpeedMeasurement = false;
}


// =====================================================
// GET LEFT TICKS
// =====================================================

long getLeftTicks() {

    noInterrupts();

    long value = leftTicks;

    interrupts();

    return value;
}


// =====================================================
// GET RIGHT TICKS
// =====================================================

long getRightTicks() {

    noInterrupts();

    long value = rightTicks;

    interrupts();

    return value;
}


// =====================================================
// GET LEFT DIRECTION
// =====================================================

int getLeftDirection() {

    noInterrupts();

    int value = leftDirection;

    interrupts();

    return value;
}


// =====================================================
// GET RIGHT DIRECTION
// =====================================================

int getRightDirection() {

    noInterrupts();

    int value = rightDirection;

    interrupts();

    return value;
}


// =====================================================
// RESET ENCODERS
// =====================================================

void resetEncoders() {

    noInterrupts();

    leftTicks = 0;

    rightTicks = 0;

    leftDirection = 0;

    rightDirection = 0;

    interrupts();


    // Also reset speed measurement reference

    previousLeftTicks = 0;

    previousRightTicks = 0;

    previousTime = millis();


    leftRPM = 0.0f;

    rightRPM = 0.0f;

    leftCountsPerSecond = 0.0f;

    rightCountsPerSecond = 0.0f;

    newSpeedMeasurement = false;
}


// =====================================================
// UPDATE SPEED
// =====================================================

void wheelFeedbackUpdate() {

    // -------------------------------------------------
    // A measurement is consumed by the controller only
    // after this function produces a new one.
    // -------------------------------------------------

    newSpeedMeasurement = false;


    unsigned long currentTime =
        millis();


    unsigned long elapsedTime =
        currentTime - previousTime;


    // -------------------------------------------------
    // Wait for 200 ms measurement period
    // -------------------------------------------------

    if (
        elapsedTime
        <
        SPEED_UPDATE_INTERVAL_MS
    ) {

        return;
    }


    // -------------------------------------------------
    // Read encoder counts
    // -------------------------------------------------

    long currentLeftTicks =
        getLeftTicks();

    long currentRightTicks =
        getRightTicks();


    // -------------------------------------------------
    // Calculate tick difference
    // -------------------------------------------------

    long leftDelta =
        currentLeftTicks
        -
        previousLeftTicks;

    long rightDelta =
        currentRightTicks
        -
        previousRightTicks;


    // -------------------------------------------------
    // Counts per second
    // -------------------------------------------------

    leftCountsPerSecond =
        (
            (float)leftDelta
            *
            1000.0f
        )
        /
        (float)elapsedTime;


    rightCountsPerSecond =
        (
            (float)rightDelta
            *
            1000.0f
        )
        /
        (float)elapsedTime;


    // -------------------------------------------------
    // Counts/sec → RPM
    // -------------------------------------------------

    leftRPM =
        (
            leftCountsPerSecond
            *
            60.0f
        )
        /
        LEFT_COUNTS_PER_REV;


    rightRPM =
        (
            rightCountsPerSecond
            *
            60.0f
        )
        /
        RIGHT_COUNTS_PER_REV;


    // -------------------------------------------------
    // New measurement available
    // -------------------------------------------------

    newSpeedMeasurement = true;


    // -------------------------------------------------
    // Save reference values
    // -------------------------------------------------

    previousLeftTicks =
        currentLeftTicks;

    previousRightTicks =
        currentRightTicks;

    previousTime =
        currentTime;
}


// =====================================================
// GET LEFT RPM
// =====================================================

float getLeftRPM() {

    return leftRPM;
}


// =====================================================
// GET RIGHT RPM
// =====================================================

float getRightRPM() {

    return rightRPM;
}


// =====================================================
// GET LEFT COUNTS/SECOND
// =====================================================

float getLeftCountsPerSecond() {

    return leftCountsPerSecond;
}


// =====================================================
// GET RIGHT COUNTS/SECOND
// =====================================================

float getRightCountsPerSecond() {

    return rightCountsPerSecond;
}


// =====================================================
// CHECK NEW MEASUREMENT
// =====================================================

bool isNewSpeedMeasurement() {

    return newSpeedMeasurement;
}


// =====================================================
// CLEAR NEW MEASUREMENT FLAG
// =====================================================

void clearSpeedMeasurementFlag() {

    newSpeedMeasurement = false;
}