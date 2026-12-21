#ifndef IMU_H
#define IMU_H


// =====================================================
// IMU INITIALIZATION
// =====================================================

void imuInit();


// =====================================================
// IMU UPDATE
// =====================================================

void imuUpdate();


// =====================================================
// CONNECTION STATUS
// =====================================================

bool isIMUConnected();


// =====================================================
// ORIENTATION
// =====================================================

float getRoll();

float getPitch();

float getYaw();

float getHeading();

void resetYaw();

// =====================================================
// GYROSCOPE
// =====================================================

float getGyroX();

float getGyroY();

float getGyroZ();


// =====================================================
// GYRO CALIBRATION
// =====================================================

bool imuCalibrateGyro(
    int samples
);


// =====================================================
// HEADING HOLD
// =====================================================

void headingHoldUpdate(
    float commandedLinearVelocity,
    float commandedAngularVelocity
);


// =====================================================
// HEADING VALUES
// =====================================================

float getTargetHeading();

float getHeadingError();

float getHeadingCorrection();


// =====================================================
// HEADING HOLD STATUS
// =====================================================

bool isHeadingHoldActive();
bool isHeadingHoldEnabled();
void setHeadingHoldEnabled(
    bool enabled
);

// =====================================================
// HEADING CONTROL PARAMETERS
// =====================================================

void setHeadingKp(
    float kp
);

float getHeadingKp();


// =====================================================
// RESET HEADING
// =====================================================

void resetHeadingTarget();


#endif