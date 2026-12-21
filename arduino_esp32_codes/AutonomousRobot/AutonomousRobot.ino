#include <Arduino.h>
#include "MotorControl.h"
#include "WheelFeedback.h"
#include "SpeedController.h"
#include "Communication.h"
#include "IMU.h"
#include "RobotConfig.h"
#include "LiDAR.h"
#include "RobotDisplay.h"
#include "TouchControl.h"
#include "VoiceCompanion.h"

// =====================================================
// STATUS PRINT INTERVAL
// =====================================================

#define STATUS_PRINT_INTERVAL_MS 500


// =====================================================
// TIMING
// =====================================================

unsigned long lastStatusPrint = 0;

unsigned long lastLoopTime = 0;

unsigned long loopCount = 0;;

// Set only by successful completion of the existing gyro calibration.
static bool startupCalibrationComplete = false;

// =====================================================
// SETUP
// =====================================================

void setup() {

    Serial.begin(115200);

    delay(1000);


    Serial.println();
    Serial.println("========================================");
    Serial.println("          AUTONOMOUS ROBOT");
    Serial.println("          MOTION CONTROLLER");
    Serial.println("========================================");
    Serial.println();


    // -------------------------------------------------
    // MOTOR
    // -------------------------------------------------

    motorInit();


    // -------------------------------------------------
    // ENCODERS
    // -------------------------------------------------

    wheelFeedbackInit();


    // -------------------------------------------------
    // SPEED CONTROLLER
    // -------------------------------------------------

    speedControllerInit();


    // -------------------------------------------------
    // IMU
    // -------------------------------------------------

    imuInit();

    // -------------------------------------------------
    // GYRO CALIBRATION
    // -------------------------------------------------

    if (isIMUConnected()) {

        Serial.println();
        Serial.println("========================================");
        Serial.println("           GYRO CALIBRATION");
        Serial.println("========================================");
        Serial.println();

        Serial.println(
            "Keep robot completely still."
        );

        delay(2000);

        startupCalibrationComplete = imuCalibrateGyro(1000);
        if (!startupCalibrationComplete) {
            Serial.println("[READY] Gyro calibration failed; speaker readiness beep disabled.");
        }

        resetYaw();

        // -------------------------------------------------
        // Start with heading hold enabled
        // -------------------------------------------------

        setHeadingHoldEnabled(true);

        delay(100);
    }

    // -------------------------------------------------
    // OLED AND TOUCH - separate from the existing IMU.
    // -------------------------------------------------

    robotDisplayInit();
    touchControlInit();

    // -------------------------------------------------
    // WIRELESS COMMUNICATION
    // -------------------------------------------------
    // Provision Wi-Fi before starting the LiDAR UART.
    // The setup portal may wait for a user to configure Wi-Fi.

    communicationInit();

    // -------------------------------------------------
    // LIDAR
    // -------------------------------------------------
    // Starting the LiDAR UART afterward avoids accumulating stale
    // serial bytes during the Wi-Fi setup portal.

    lidarInit();

    Serial.println(
        "LiDAR UART initialized."
    );

    // -------------------------------------------------
    // LOOP TIMING
    // -------------------------------------------------

    lastLoopTime =
        micros();

    loopCount =
        0;

    // -------------------------------------------------
    // INITIAL STOP
    // -------------------------------------------------

    setTargetRPM(
        0.0f,
        0.0f
    );

    setMotors(
        0,
        0
    );


    Serial.println();
    Serial.println("========================================");
    Serial.println("          MAIN SETUP COMPLETE");
    Serial.println("========================================");
    Serial.println();
}


// =====================================================
// LOOP
// =====================================================

void loop() {

    // =================================================
    // LOOP TIMING
    // =================================================

    unsigned long loopStart =
        micros();

    unsigned long loopGap =
        loopStart - lastLoopTime;

    lastLoopTime =
        loopStart;


    // =================================================
    // 1. UPDATE ENCODER FEEDBACK
    // =================================================

    wheelFeedbackUpdate();


    // =================================================
    // 2. UPDATE IMU
    // =================================================

    imuUpdate();

    lidarUpdate();

    // =================================================
    // 3. RECEIVE COMMAND
    // =================================================

    communicationUpdate();


    // =================================================
    // 4. GET DIFFERENTIAL DRIVE TARGETS
    // =================================================

    float leftRPM =
        getCommandLeftRPM();

    float rightRPM =
        getCommandRightRPM();


    // =================================================
    // 5. HEADING CONTROLLER
    // =================================================

    headingHoldUpdate(
        getCommandLinearVelocity(),
        getCommandAngularVelocity()
    );


    // =================================================
    // 6. APPLY HEADING CORRECTION
    // =================================================

    float correction =
        getHeadingCorrection();

    leftRPM -= correction;

    rightRPM += correction;

    // =================================================
    // 7. SEND FINAL TARGET TO SPEED CONTROLLER
    // =================================================

    setTargetRPM(
        leftRPM,
        rightRPM
    );


    // =================================================
    // 8. RUN WHEEL PI CONTROLLERS
    // =================================================

    if (isNetworkConnected()) {
        speedControllerUpdate();
    } else {
        // A lost connection must not leave the last PWM output active.
        stopMotors();
    }

    // Low-rate status display and touch input; no navigation changes.
    touchControlUpdate();
    robotDisplayUpdate();
    voiceCompanionSetReadiness(startupCalibrationComplete && isIMUConnected(),
                               isNetworkConnected());

    // =================================================
    // 9. SERIAL TELEMETRY
    // =================================================

    if (false) {

        lastStatusPrint = millis();


        Serial.println();
        Serial.println("========================================");
        Serial.println("              ROBOT STATUS");
        Serial.println("========================================");


        // =================================================
        // COMMAND
        // =================================================

        Serial.println();
        Serial.println("[ COMMAND ]");

        Serial.print("Linear Velocity  : ");
        Serial.print(
            getCommandLinearVelocity(),
            3
        );

        Serial.println(" m/s");


        Serial.print("Angular Velocity : ");
        Serial.print(
            getCommandAngularVelocity(),
            3
        );

        Serial.println(" rad/s");


        // =================================================
        // WHEEL TARGETS
        // =================================================

        Serial.println();
        Serial.println("[ WHEEL TARGETS ]");

        Serial.print("Differential L    : ");
        Serial.print(
            getCommandLeftRPM(),
            1
        );

        Serial.println(" RPM");


        Serial.print("Differential R    : ");
        Serial.print(
            getCommandRightRPM(),
            1
        );

        Serial.println(" RPM");


        Serial.print("Final Target L    : ");
        Serial.print(
            getTargetLeftRPM(),
            1
        );

        Serial.println(" RPM");


        Serial.print("Final Target R    : ");
        Serial.print(
            getTargetRightRPM(),
            1
        );

        Serial.println(" RPM");


        // =================================================
        // WHEEL PI CONTROLLER
        // =================================================

        Serial.println();
        Serial.println("[ WHEEL FEEDBACK ]");

        Serial.print("Commanded L       : ");
        Serial.print(
            getCommandedLeftRPM(),
            1
        );

        Serial.println(" RPM");


        Serial.print("Commanded R       : ");
        Serial.print(
            getCommandedRightRPM(),
            1
        );

        Serial.println(" RPM");


        Serial.print("Actual L          : ");
        Serial.print(
            getLeftRPM(),
            1
        );

        Serial.println(" RPM");


        Serial.print("Actual R          : ");
        Serial.print(
            getRightRPM(),
            1
        );

        Serial.println(" RPM");


        // =================================================
        // PWM
        // =================================================

        Serial.println();
        Serial.println("[ MOTOR PWM ]");

        Serial.print("PWM Left          : ");
        Serial.println(
            getLeftControlPWM(),
            1
        );


        Serial.print("PWM Right         : ");
        Serial.println(
            getRightControlPWM(),
            1
        );


        // =================================================
        // IMU / HEADING
        // =================================================

        Serial.println();
        Serial.println("[ IMU / HEADING ]");

        Serial.print("Current Heading   : ");
        Serial.print(
            getHeading(),
            2
        );

        Serial.println(" deg");


        Serial.print("Target Heading    : ");
        Serial.print(
            getTargetHeading(),
            2
        );

        Serial.println(" deg");


        Serial.print("Heading Error     : ");
        Serial.print(
            getHeadingError(),
            2
        );

        Serial.println(" deg");


        Serial.print("Gyro Z            : ");
        Serial.print(
            getGyroZ(),
            2
        );

        Serial.println(" deg/s");


        Serial.print("Heading Correction: ");
        Serial.print(
            getHeadingCorrection(),
            2
        );

        Serial.println(" RPM");


        Serial.print("Heading Hold      : ");

        if (isHeadingHoldActive()) {

            Serial.println("ON");
        }

        else {

            Serial.println("OFF");
        }


        // =================================================
        // END
        // =================================================

         Serial.println();
        Serial.println("========================================");
    }


    // =================================================
    // LOOP TIMING DIAGNOSTIC
    // =================================================

    loopCount++;

}