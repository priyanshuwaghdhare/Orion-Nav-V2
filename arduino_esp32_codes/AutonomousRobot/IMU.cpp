#include "IMU.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>


// =====================================================
// MPU6050 CONFIGURATION
// =====================================================

#define IMU_ADDRESS 0x68

#define IMU_SDA_PIN 21
#define IMU_SCL_PIN 22


// =====================================================
// MPU6050 REGISTERS
// =====================================================

#define REG_SMPLRT_DIV       0x19
#define REG_CONFIG           0x1A
#define REG_GYRO_CONFIG      0x1B
#define REG_ACCEL_CONFIG     0x1C

#define REG_ACCEL_XOUT_H     0x3B

#define REG_PWR_MGMT_1       0x6B

#define REG_WHO_AM_I         0x75


// =====================================================
// SENSOR VALUES
// =====================================================

// Filtered accelerometer values [g]

float accelX = 0.0f;
float accelY = 0.0f;
float accelZ = 0.0f;


// Filtered gyro values [deg/s]

float gyroX = 0.0f;
float gyroY = 0.0f;
float gyroZ = 0.0f;


// =====================================================
// GYRO BIAS
// =====================================================

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;


// =====================================================
// CONNECTION STATUS
// =====================================================

bool imuConnected = false;


// =====================================================
// ORIENTATION
// =====================================================

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;


// =====================================================
// YAW REFERENCE
// =====================================================

float yawReference = 0.0f;


// =====================================================
// FILTER SETTINGS
// =====================================================

// Accelerometer low-pass coefficient.
//
// Higher value = smoother/slower.
//
// 0.85 is a good starting point.

float accelFilterAlpha = 0.85f;


// Gyro low-pass coefficient.
//
// 0.80 is a good starting point.

float gyroFilterAlpha = 0.80f;


// Complementary filter.
//
// Close to 1.0 = trust gyro more.
//
// 0.98 is a common starting point.

float complementaryAlpha = 0.98f;


// =====================================================
// TIMING
// =====================================================

unsigned long lastUpdateTime = 0;

// =====================================================
// HEADING CONTROLLER
// =====================================================

float targetHeading = 0.0f;

float headingError = 0.0f;

float headingCorrection = 0.0f;

float headingKp = 0.5f;

float headingCorrectionLimit = 8.0f;

// -----------------------------------------------------
// Heading hold state
//
// headingHoldEnabled:
//     User/system wants heading hold available.
//
// headingHoldActive:
//     Heading controller is currently applying
//     correction.
//
// These are intentionally separate.
// -----------------------------------------------------

bool headingHoldEnabled = false;

bool headingHoldActive = false;

// =====================================================
// WRITE REGISTER
// =====================================================

void writeRegister(
    uint8_t reg,
    uint8_t value
) {

    Wire.beginTransmission(
        IMU_ADDRESS
    );

    Wire.write(reg);

    Wire.write(value);

    Wire.endTransmission();
}


// =====================================================
// READ REGISTER
// =====================================================

uint8_t readRegister(
    uint8_t reg
) {

    Wire.beginTransmission(
        IMU_ADDRESS
    );

    Wire.write(reg);

    Wire.endTransmission(false);


    Wire.requestFrom(
        IMU_ADDRESS,
        (uint8_t)1
    );


    if (
        Wire.available()
    ) {

        return Wire.read();
    }


    return 0;
}


// =====================================================
// READ RAW SENSOR DATA
// =====================================================

bool readRawSensorData(
    int16_t &rawAX,
    int16_t &rawAY,
    int16_t &rawAZ,
    int16_t &rawGX,
    int16_t &rawGY,
    int16_t &rawGZ
) {

    Wire.beginTransmission(
        IMU_ADDRESS
    );

    Wire.write(
        REG_ACCEL_XOUT_H
    );


    if (
        Wire.endTransmission(false)
        != 0
    ) {

        return false;
    }


    uint8_t count =
        Wire.requestFrom(
            IMU_ADDRESS,
            (uint8_t)14
        );


    if (
        count != 14
    ) {

        return false;
    }


    // -------------------------------------------------
    // Accelerometer X
    // -------------------------------------------------

    rawAX =
        (
            (int16_t)Wire.read()
            << 8
        )
        |
        Wire.read();


    // -------------------------------------------------
    // Accelerometer Y
    // -------------------------------------------------

    rawAY =
        (
            (int16_t)Wire.read()
            << 8
        )
        |
        Wire.read();


    // -------------------------------------------------
    // Accelerometer Z
    // -------------------------------------------------

    rawAZ =
        (
            (int16_t)Wire.read()
            << 8
        )
        |
        Wire.read();


    // -------------------------------------------------
    // Temperature
    // -------------------------------------------------

    Wire.read();
    Wire.read();


    // -------------------------------------------------
    // Gyroscope X
    // -------------------------------------------------

    rawGX =
        (
            (int16_t)Wire.read()
            << 8
        )
        |
        Wire.read();


    // -------------------------------------------------
    // Gyroscope Y
    // -------------------------------------------------

    rawGY =
        (
            (int16_t)Wire.read()
            << 8
        )
        |
        Wire.read();


    // -------------------------------------------------
    // Gyroscope Z
    // -------------------------------------------------

    rawGZ =
        (
            (int16_t)Wire.read()
            << 8
        )
        |
        Wire.read();


    return true;
}


// =====================================================
// INITIALIZATION
// =====================================================

void imuInit() {

    Serial.println();

    Serial.println(
        "================================"
    );

    Serial.println(
        "IMU INITIALIZATION"
    );

    Serial.println(
        "================================"
    );


    // -------------------------------------------------
    // Start I2C
    // -------------------------------------------------

    Wire.begin(
        IMU_SDA_PIN,
        IMU_SCL_PIN
    );


    Wire.setClock(
        400000
    );


    delay(100);


    // -------------------------------------------------
    // Retry WHO_AM_I
    // -------------------------------------------------

    uint8_t whoAmI = 0;

    bool detected = false;


    for (
        int attempt = 0;
        attempt < 5;
        attempt++
    ) {

        whoAmI =
            readRegister(
                REG_WHO_AM_I
            );


        Serial.print(
            "WHO_AM_I attempt "
        );

        Serial.print(
            attempt + 1
        );

        Serial.print(
            ": 0x"
        );

        Serial.println(
            whoAmI,
            HEX
        );


        if (
            whoAmI == 0x68
            ||
            whoAmI == 0x70
        ) {

            detected = true;

            break;
        }


        delay(100);
    }


    // -------------------------------------------------
    // Check device
    // -------------------------------------------------

    if (
        !detected
    ) {

        imuConnected = false;

        Serial.println(
            "ERROR: MPU6050/MPU6500 not detected."
        );

        return;
    }


    imuConnected = true;


    Serial.println(
        "MPU6050/MPU6500 detected."
    );


    // -------------------------------------------------
    // Wake sensor
    // -------------------------------------------------

    writeRegister(
        REG_PWR_MGMT_1,
        0x00
    );


    delay(100);


    // -------------------------------------------------
    // Sample rate
    // -------------------------------------------------
    //
    // 1 kHz / (1 + 4)
    //
    // = 200 Hz
    //
    // -------------------------------------------------

    writeRegister(
        REG_SMPLRT_DIV,
        4
    );


    // -------------------------------------------------
    // Digital low-pass filter
    // -------------------------------------------------

    writeRegister(
        REG_CONFIG,
        0x03
    );


    // -------------------------------------------------
    // Gyroscope
    //
    // ±250 deg/s
    //
    // 131 LSB/(deg/s)
    //
    // -------------------------------------------------

    writeRegister(
        REG_GYRO_CONFIG,
        0x00
    );


    // -------------------------------------------------
    // Accelerometer
    //
    // ±2g
    //
    // 16384 LSB/g
    //
    // -------------------------------------------------

    writeRegister(
        REG_ACCEL_CONFIG,
        0x00
    );


    // -------------------------------------------------
    // Initialize timing
    // -------------------------------------------------

    lastUpdateTime =
        micros();

    headingHoldActive = true;

    targetHeading = 0.0f;

    headingError = 0.0f;

    headingCorrection = 0.0f;


    Serial.println(
        "IMU configured."
    );

    Serial.println(
        "Accelerometer: ±2g"
    );

    Serial.println(
        "Gyroscope: ±250 deg/s"
    );

    Serial.println(
        "Output rate: 200 Hz"
    );

    Serial.println(
        "Accelerometer LPF enabled."
    );

    Serial.println(
        "Gyroscope LPF enabled."
    );

    Serial.println(
        "Complementary filter enabled."
    );

    Serial.println();
}


// =====================================================
// SENSOR UPDATE
// =====================================================

void imuUpdate() {

    if (
        !imuConnected
    ) {

        return;
    }


    // -------------------------------------------------
    // Read raw sensor
    // -------------------------------------------------

    int16_t rawAX;
    int16_t rawAY;
    int16_t rawAZ;

    int16_t rawGX;
    int16_t rawGY;
    int16_t rawGZ;


    if (
        !readRawSensorData(
            rawAX,
            rawAY,
            rawAZ,
            rawGX,
            rawGY,
            rawGZ
        )
    ) {

        return;
    }


    // -------------------------------------------------
    // Convert accelerometer
    // -------------------------------------------------

    float newAccelX =
        rawAX / 16384.0f;

    float newAccelY =
        rawAY / 16384.0f;

    float newAccelZ =
        rawAZ / 16384.0f;


    // -------------------------------------------------
    // Convert gyro
    // -------------------------------------------------

    float newGyroX =
        (rawGX / 131.0f)
        -
        gyroBiasX;


    float newGyroY =
        (rawGY / 131.0f)
        -
        gyroBiasY;


    float newGyroZ =
        (rawGZ / 131.0f)
        -
        gyroBiasZ;


    // =================================================
    // LOW-PASS FILTER
    // =================================================

    accelX =
        accelFilterAlpha * accelX
        +
        (
            1.0f - accelFilterAlpha
        )
        *
        newAccelX;


    accelY =
        accelFilterAlpha * accelY
        +
        (
            1.0f - accelFilterAlpha
        )
        *
        newAccelY;


    accelZ =
        accelFilterAlpha * accelZ
        +
        (
            1.0f - accelFilterAlpha
        )
        *
        newAccelZ;


    // -------------------------------------------------
    // Gyro filtering
    // -------------------------------------------------

    gyroX =
        gyroFilterAlpha * gyroX
        +
        (
            1.0f - gyroFilterAlpha
        )
        *
        newGyroX;


    gyroY =
        gyroFilterAlpha * gyroY
        +
        (
            1.0f - gyroFilterAlpha
        )
        *
        newGyroY;


    gyroZ =
        gyroFilterAlpha * gyroZ
        +
        (
            1.0f - gyroFilterAlpha
        )
        *
        newGyroZ;


    // =================================================
    // CALCULATE DT
    // =================================================

    unsigned long now =
        micros();


    float dt =
        (
            now -
            lastUpdateTime
        )
        /
        1000000.0f;


    lastUpdateTime =
        now;


    // -------------------------------------------------
    // Reject unreasonable time step
    // -------------------------------------------------

    if (
        dt <= 0.0f
        ||
        dt > 0.1f
    ) {

        dt =
            0.005f;
    }


    // =================================================
    // ACCELEROMETER ANGLES
    // =================================================

    float accelRoll =
        atan2f(
            accelY,
            accelZ
        )
        *
        180.0f
        /
        PI;


    float accelPitch =
        atan2f(
            -accelX,
            sqrtf(
                accelY * accelY
                +
                accelZ * accelZ
            )
        )
        *
        180.0f
        /
        PI;


    // =================================================
    // COMPLEMENTARY FILTER
    // =================================================

    roll =
        complementaryAlpha
        *
        (
            roll
            +
            gyroX * dt
        )
        +
        (
            1.0f
            -
            complementaryAlpha
        )
        *
        accelRoll;


    pitch =
        complementaryAlpha
        *
        (
            pitch
            +
            gyroY * dt
        )
        +
        (
            1.0f
            -
            complementaryAlpha
        )
        *
        accelPitch;


    // =================================================
    // YAW
    // =================================================
    //
    // Accelerometer cannot correct yaw.
    //
    // Therefore yaw is obtained by integrating
    // the calibrated gyro Z axis.
    //
    // =================================================

    yaw +=
        gyroZ * dt;


    // -------------------------------------------------
    // Keep yaw in -180 to +180
    // -------------------------------------------------

    while (
        yaw > 180.0f
    ) {

        yaw -= 360.0f;
    }


    while (
        yaw < -180.0f
    ) {

        yaw += 360.0f;
    }
}


// =====================================================
// GYRO CALIBRATION
// =====================================================

bool imuCalibrateGyro(
    int samples
) {

    if (
        !imuConnected
    ) {

        Serial.println(
            "ERROR: IMU not connected."
        );

        return false;
    }


    if (
        samples <= 0
    ) {

        return false;
    }


    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumZ = 0.0f;


    int validSamples = 0;


    Serial.println(
        "Collecting gyro samples..."
    );


    for (
        int i = 0;
        i < samples;
        i++
    ) {

        int16_t rawAX;
        int16_t rawAY;
        int16_t rawAZ;

        int16_t rawGX;
        int16_t rawGY;
        int16_t rawGZ;


        if (
            readRawSensorData(
                rawAX,
                rawAY,
                rawAZ,
                rawGX,
                rawGY,
                rawGZ
            )
        ) {

            sumX +=
                rawGX / 131.0f;

            sumY +=
                rawGY / 131.0f;

            sumZ +=
                rawGZ / 131.0f;


            validSamples++;
        }


        delay(2);
    }


    if (
        validSamples == 0
    ) {

        Serial.println(
            "ERROR: No valid gyro samples."
        );

        return false;
    }


    gyroBiasX =
        sumX / validSamples;


    gyroBiasY =
        sumY / validSamples;


    gyroBiasZ =
        sumZ / validSamples;


    Serial.println(
        "Gyro calibration finished."
    );


    Serial.print(
        "Valid samples: "
    );

    Serial.println(
        validSamples
    );


    Serial.print(
        "Gyro X bias = "
    );

    Serial.println(
        gyroBiasX,
        6
    );


    Serial.print(
        "Gyro Y bias = "
    );

    Serial.println(
        gyroBiasY,
        6
    );


    Serial.print(
        "Gyro Z bias = "
    );

    Serial.println(
        gyroBiasZ,
        6
    );
    return true;
}


// =====================================================
// ACCELEROMETER GETTERS
// =====================================================

float getAccelX() {

    return accelX;
}


float getAccelY() {

    return accelY;
}


float getAccelZ() {

    return accelZ;
}


// =====================================================
// GYROSCOPE GETTERS
// =====================================================

float getGyroX() {

    return gyroX;
}


float getGyroY() {

    return gyroY;
}


float getGyroZ() {

    return gyroZ;
}


// =====================================================
// GYRO BIAS GETTERS
// =====================================================

float getGyroBiasX() {

    return gyroBiasX;
}


float getGyroBiasY() {

    return gyroBiasY;
}


float getGyroBiasZ() {

    return gyroBiasZ;
}


// =====================================================
// CONNECTION STATUS
// =====================================================

bool isIMUConnected() {

    return imuConnected;
}


// =====================================================
// COMPLEMENTARY FILTER CONFIGURATION
// =====================================================

void setComplementaryAlpha(
    float alpha
) {

    if (
        alpha < 0.0f
    ) {

        alpha = 0.0f;
    }


    if (
        alpha > 1.0f
    ) {

        alpha = 1.0f;
    }


    complementaryAlpha =
        alpha;
}


float getComplementaryAlpha() {

    return complementaryAlpha;
}


// =====================================================
// RESET YAW
// =====================================================

void resetYaw() {

    yaw = 0.0f;

    yawReference = 0.0f;
}


// =====================================================
// SET YAW REFERENCE
// =====================================================

void setYawReference() {

    yawReference =
        yaw;
}


// =====================================================
// GET HEADING
// =====================================================

float getHeading() {

    float heading =
        yaw
        -
        yawReference;


    while (
        heading > 180.0f
    ) {

        heading -= 360.0f;
    }


    while (
        heading < -180.0f
    ) {

        heading += 360.0f;
    }


    return heading;
}

// =====================================================
// FILTERED ORIENTATION GETTERS
// =====================================================

float getRoll() {

    return roll;
}


float getPitch() {

    return pitch;
}


float getYaw() {

    return yaw;
}

float normalizeAngle(
    float angle
) {

    while (angle > 180.0f) {
        angle -= 360.0f;
    }

    while (angle < -180.0f) {
        angle += 360.0f;
    }

    return angle;
}

// =====================================================
// HEADING HOLD UPDATE
// =====================================================

void headingHoldUpdate(
    float commandedLinearVelocity,
    float commandedAngularVelocity
) {

    // -------------------------------------------------
    // HEADING HOLD DISABLED BY USER
    // -------------------------------------------------

    if (!headingHoldEnabled) {

        headingHoldActive = false;

        headingCorrection = 0.0f;

        headingError = 0.0f;

        return;
    }


    // -------------------------------------------------
    // INTENTIONAL TURN
    //
    // Do not apply heading correction while the user
    // is deliberately commanding a rotation.
    // -------------------------------------------------

    if (
        fabsf(commandedAngularVelocity)
        >
        0.02f
    ) {

        headingHoldActive = false;

        headingCorrection = 0.0f;

        headingError = 0.0f;

        return;
    }


    // -------------------------------------------------
    // ROBOT STOPPED
    //
    // Heading hold remains ENABLED, but correction
    // is temporarily inactive.
    // -------------------------------------------------

    if (
        fabsf(commandedLinearVelocity)
        <
        0.005f
    ) {

        headingHoldActive = false;

        headingCorrection = 0.0f;

        headingError = 0.0f;

        return;
    }


    // -------------------------------------------------
    // START / RESUME STRAIGHT MOTION
    //
    // If heading hold was enabled but was temporarily
    // inactive, establish the current heading as the
    // new target.
    // -------------------------------------------------

    if (!headingHoldActive) {

        targetHeading =
            getHeading();

        headingError = 0.0f;

        headingCorrection = 0.0f;

        headingHoldActive = true;

        return;
    }


    // -------------------------------------------------
    // CALCULATE HEADING ERROR
    // -------------------------------------------------

    headingError =
        normalizeAngle(
            targetHeading
            -
            getHeading()
        );


    // -------------------------------------------------
    // P CONTROLLER
    // -------------------------------------------------

    headingCorrection =
        headingKp
        *
        headingError;


    // -------------------------------------------------
    // LIMIT CORRECTION
    // -------------------------------------------------

    if (
        headingCorrection
        >
        headingCorrectionLimit
    ) {

        headingCorrection =
            headingCorrectionLimit;
    }


    if (
        headingCorrection
        <
        -headingCorrectionLimit
    ) {

        headingCorrection =
            -headingCorrectionLimit;
    }
}

float getTargetHeading() {

    return targetHeading;
}

float getHeadingError() {

    return headingError;
}

float getHeadingCorrection() {

    return headingCorrection;
}

bool isHeadingHoldActive() {

    return headingHoldActive;
}

bool isHeadingHoldEnabled() {

    return headingHoldEnabled;
}

// =====================================================
// MANUAL HEADING HOLD CONTROL
// =====================================================

void setHeadingHoldEnabled(
    bool enabled
) {

    // -------------------------------------------------
    // USER DISABLED HEADING HOLD
    // -------------------------------------------------

    if (!enabled) {

        headingHoldEnabled = false;

        headingHoldActive = false;

        headingCorrection = 0.0f;

        headingError = 0.0f;

        return;
    }


    // -------------------------------------------------
    // USER ENABLED HEADING HOLD
    // -------------------------------------------------

    headingHoldEnabled = true;

    // -------------------------------------------------
    // Capture the current heading as the target.
    //
    // This prevents a sudden correction when ON is
    // pressed.
    // -------------------------------------------------

    targetHeading =
        getHeading();

    headingError = 0.0f;

    headingCorrection = 0.0f;

    // -------------------------------------------------
    // We allow the controller to become active on
    // the next straight-motion update.
    // -------------------------------------------------

    headingHoldActive = false;
}

void setHeadingKp(
    float kp
) {

    headingKp = kp;
}

float getHeadingKp() {

    return headingKp;
}

void resetHeadingTarget() {

    targetHeading =
        getHeading();

    headingError =
        0.0f;

    headingCorrection =
        0.0f;

    headingHoldActive =
        false;
}