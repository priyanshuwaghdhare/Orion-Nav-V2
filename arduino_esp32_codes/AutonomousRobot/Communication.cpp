#include "Communication.h"
#include "RobotConfig.h"
#include "SpeedController.h"
#include "WheelFeedback.h"
#include "IMU.h"
#include "LiDAR.h"
#include "MotorControl.h"
#include "RobotDisplay.h"
#include "VoiceCompanion.h"

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WiFiManager.h>


// =====================================================
// BATTERY VOLTAGE
// =====================================================

float batteryVoltage = 0.0f;


// =====================================================
// NON-BLOCKING BATTERY SAMPLER
// =====================================================

const uint8_t BATTERY_SAMPLE_COUNT = 20;

const unsigned long BATTERY_SAMPLE_INTERVAL_MS = 50;

uint32_t batterySampleTotalMilliVolts = 0;

uint8_t batterySampleCount = 0;

unsigned long lastBatterySampleTime = 0;


// =====================================================
// UPDATE BATTERY VOLTAGE
// =====================================================

void updateBatteryVoltage()
{
    unsigned long now =
        millis();


    // -------------------------------------------------
    // Take only one sample every 50 ms.
    // This keeps the main loop non-blocking.
    // -------------------------------------------------

    if (
        now - lastBatterySampleTime
        <
        BATTERY_SAMPLE_INTERVAL_MS
    )
    {
        return;
    }


    lastBatterySampleTime =
        now;


    // -------------------------------------------------
    // Take ONE ADC sample.
    // -------------------------------------------------

    batterySampleTotalMilliVolts +=
        analogReadMilliVolts(
            BATTERY_ADC_PIN
        );


    batterySampleCount++;


    // -------------------------------------------------
    // Once 20 samples are collected,
    // calculate the average voltage.
    // -------------------------------------------------

    if (
        batterySampleCount
        >=
        BATTERY_SAMPLE_COUNT
    )
    {
        float pinVoltage =
            (
                batterySampleTotalMilliVolts
                /
                (float)BATTERY_SAMPLE_COUNT
            )
            /
            1000.0f;


        batteryVoltage =
            pinVoltage
            *
            BATTERY_DIVIDER_RATIO
            *
            BATTERY_CALIBRATION_FACTOR;


        // -------------------------------------------------
        // Reset accumulator for next 20 samples.
        // -------------------------------------------------

        batterySampleTotalMilliVolts =
            0;


        batterySampleCount =
            0;
    }
}

// =====================================================
// WIFI SETUP - captive portal, no hardcoded home password
// =====================================================

// IMPORTANT: Change this setup-AP password before deploying the robot.
// The configuration AP is only used when saved Wi-Fi cannot connect.
static const char *SETUP_AP_SSID = "OrionNav-Setup";
static const char *SETUP_AP_PASSWORD = "Orion123";
static bool udpReady = false;
static unsigned long lastReconnectAttemptMs = 0;

static void onWiFiSetupPortal(WiFiManager *manager) {
    (void)manager;
    // This callback is invoked while autoConnect() is waiting for setup.
    // The main robot loop is not running; motors must remain stopped.
    stopMotors();
    robotDisplayShowSetup();
    Serial.println("[WIFI] Connect phone to OrionNav-Setup.");
    Serial.println("[WIFI] Open http://192.168.4.1 if the portal does not open.");
}


// =====================================================
// UDP
// =====================================================

WiFiUDP udp;

const unsigned int UDP_PORT =
    5000;


// =====================================================
// PYTHON CLIENT
// =====================================================

IPAddress pythonIP;

uint16_t pythonPort = 0;

bool pythonClientConnected =
    false;


// =====================================================
// COMMAND VALUES
// =====================================================

float commandLinearVelocity =
    0.0f;

float commandAngularVelocity =
    0.0f;


// =====================================================
// DIFFERENTIAL DRIVE
// =====================================================

float commandLeftRPM =
    0.0f;

float commandRightRPM =
    0.0f;


// =====================================================
// COMMAND WATCHDOG
// =====================================================

const unsigned long COMMAND_TIMEOUT_MS =
    300;

unsigned long lastCommandTime =
    0;


// =====================================================
// TELEMETRY TIMING
// =====================================================

const unsigned long TELEMETRY_INTERVAL_MS =
    20;

unsigned long lastTelemetryTime =
    0;


// =====================================================
// LIDAR DIAGNOSTICS
// =====================================================

const unsigned long LIDAR_DIAGNOSTIC_INTERVAL_MS =
    1000;

unsigned long lastLidarDiagnosticTime =
    0;


uint32_t lastLidarValidPackets =
    0;

uint32_t lastLidarCRCErrors =
    0;

uint32_t lastLidarHeaderErrors =
    0;

uint32_t lastLidarOverflowPackets =
    0;

uint32_t lastLidarUDPSentPackets =
    0;


// =====================================================
// LIDAR TELEMETRY
// =====================================================

uint32_t lidarTelemetryPacketId =
    0;

uint32_t lidarUDPSentPackets =
    0;


// =====================================================
// NUMBER OF LIDAR PACKETS TO SEND PER UPDATE
// =====================================================
//
// LiDAR input is around 360 packets/s.
//
// We allow several buffered packets to be sent
// during every communicationUpdate() call.
//

const uint8_t MAX_LIDAR_PACKETS_PER_UPDATE =
    6;


// =====================================================
// UDP RECEIVE BUFFER
// =====================================================

char packetBuffer[128];


// =====================================================
// INITIALIZATION
// =====================================================

void communicationInit()
{
    // -------------------------------------------------
    // Battery ADC
    // -------------------------------------------------

    pinMode(
        BATTERY_ADC_PIN,
        INPUT
    );


    analogReadResolution(12);


    analogSetAttenuation(
        ADC_11db
    );


    batteryVoltage =
    0.0f;

    batterySampleTotalMilliVolts =
        0;

    batterySampleCount =
        0;

    lastBatterySampleTime =
        millis();


    Serial.println();

    Serial.println(
        "Starting Wi-Fi..."
    );


    // -------------------------------------------------
    // Wi-Fi Manager. Runs during setup only. The robot's
    // motors were already stopped by motorInit().
    // -------------------------------------------------

    stopMotors();
    setTargetRPM(0.0f, 0.0f);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);

    voiceCompanionBegin();
    WiFiManager wifiManager;
    wifiManager.setConnectTimeout(20);
    wifiManager.setAPCallback(onWiFiSetupPortal);
    // With no valid stored credentials, remain in protected AP setup
    // rather than allowing autonomous operation without a connection.
    const bool connected = wifiManager.autoConnect(
        SETUP_AP_SSID, SETUP_AP_PASSWORD
    );

    if (!connected || WiFi.status() != WL_CONNECTED) {
        Serial.println("[WIFI] No connection; UDP disabled and motors stopped.");
        stopMotors();
        return;
    }

    voiceCompanionEnableProvisioning();
    Serial.println("[WIFI] Connected.");
    Serial.print("[WIFI] ESP32 IP: ");
    Serial.println(WiFi.localIP());
    Serial.printf("[WIFI] Signal: %d dBm\n", WiFi.RSSI());

    udpReady = udp.begin(UDP_PORT);
    if (!udpReady) {
        Serial.println("[WIFI] ERROR: Failed to bind UDP server port 5000.");
    } else {
        Serial.println("[WIFI] UDP port 5000 is listening.");
    }
    pythonClientConnected = false;

    // -------------------------------------------------
    // Initial command state
    // -------------------------------------------------

    commandLinearVelocity =
        0.0f;

    commandAngularVelocity =
        0.0f;

    commandLeftRPM =
        0.0f;

    commandRightRPM =
        0.0f;


    lastCommandTime =
        millis();

    lastTelemetryTime =
        millis();

    lastLidarDiagnosticTime =
        millis();


    // -------------------------------------------------
    // Initial LiDAR diagnostic counters
    // -------------------------------------------------

    lastLidarValidPackets =
        getLidarValidPackets();

    lastLidarCRCErrors =
        getLidarCRCErrorCount();

    lastLidarHeaderErrors =
        getLidarHeaderErrorCount();

    lastLidarOverflowPackets =
        getLidarBufferOverflowCount();

    lastLidarUDPSentPackets =
        lidarUDPSentPackets;


    Serial.println();

    Serial.println(
        "Waiting for Python UDP client..."
    );

    Serial.println();
}


// =====================================================
// DIFFERENTIAL DRIVE CALCULATION
// =====================================================

void calculateWheelRPM()
{
    const float wheelDiameter =
        WHEEL_DIAMETER_MM
        /
        1000.0f;


    const float wheelTrack =
        WHEEL_TRACK_MM
        /
        1000.0f;


    float leftVelocity =
        commandLinearVelocity
        -
        (
            commandAngularVelocity
            *
            wheelTrack
            /
            2.0f
        );


    float rightVelocity =
        commandLinearVelocity
        +
        (
            commandAngularVelocity
            *
            wheelTrack
            /
            2.0f
        );


    commandLeftRPM =
        (
            leftVelocity
            *
            60.0f
        )
        /
        (
            PI
            *
            wheelDiameter
        );


    commandRightRPM =
        (
            rightVelocity
            *
            60.0f
        )
        /
        (
            PI
            *
            wheelDiameter
        );
}


// =====================================================
// COMMAND PROCESSOR
// =====================================================

void processCommand(
    String command
)
{
    command.trim();


    // -------------------------------------------------
    // VELOCITY
    // -------------------------------------------------

    if (
        command.startsWith("V ")
        ||
        command.startsWith("V\t")
    )
    {
        float linearVelocity =
            0.0f;

        float angularVelocity =
            0.0f;


        int result =
            sscanf(
                command.c_str(),
                "V %f %f",
                &linearVelocity,
                &angularVelocity
            );


        if (
            result == 2
        )
        {
            commandLinearVelocity =
                linearVelocity;

            commandAngularVelocity =
                angularVelocity;


            calculateWheelRPM();


            lastCommandTime =
                millis();
        }
        else
        {
            Serial.println(
                "ERROR: Invalid V command"
            );
        }
    }


    // -------------------------------------------------
    // HEADING HOLD ON
    // -------------------------------------------------

    else if (
        command == "HH 1"
    )
    {
        setHeadingHoldEnabled(
            true
        );

        Serial.println(
            "HEADING HOLD: ON"
        );
    }


    // -------------------------------------------------
    // HEADING HOLD OFF
    // -------------------------------------------------

    else if (
        command == "HH 0"
    )
    {
        setHeadingHoldEnabled(
            false
        );

        Serial.println(
            "HEADING HOLD: OFF"
        );
    }


    // -------------------------------------------------
    // STOP
    // -------------------------------------------------

    else if (
        command == "STOP"
    )
    {
        commandLinearVelocity =
            0.0f;

        commandAngularVelocity =
            0.0f;

        commandLeftRPM =
            0.0f;

        commandRightRPM =
            0.0f;


        lastCommandTime =
            millis();


        Serial.println(
            "UDP STOP"
        );
    }


    // -------------------------------------------------
    // UNKNOWN
    // -------------------------------------------------

    else
    {
        Serial.print(
            "Unknown UDP command: "
        );

        Serial.println(
            command
        );
    }
}


// =====================================================
// SEND ONE LIDAR PACKET
// =====================================================

bool sendLidarTelemetry(
    const LidarPacket &packet
)
{
    // -------------------------------------------------
    // Python must be known first
    // -------------------------------------------------

    if (
        !pythonClientConnected
    )
    {
        return false;
    }


    // -------------------------------------------------
    // Increment transmitted packet ID
    // -------------------------------------------------

    lidarTelemetryPacketId++;


    // -------------------------------------------------
    // Build packet
    // -------------------------------------------------

    char telemetry[700];

    int length = 0;


    length += snprintf(
    telemetry + length,
    sizeof(telemetry) - length,

    "L,%lu,%u,%lu,%u,%.2f,%.2f",

    (unsigned long)packet.esp32ReceiveTimeMs,

    packet.timestamp,

    (unsigned long)lidarTelemetryPacketId,

    packet.speed,

    packet.startAngle
        /
        100.0f,

    packet.endAngle
        /
        100.0f
    );


    // -------------------------------------------------
    // Add 12 points
    // -------------------------------------------------

    for (
        uint8_t i = 0;
        i < LIDAR_POINTS_PER_PACKET;
        i++
    )
    {
        int written =
            snprintf(
                telemetry + length,
                sizeof(telemetry) - length,

                ",%.2f,%u,%u",

                packet.points[i].angle,

                packet.points[i].distance,

                packet.points[i].intensity
            );


        if (
            written <= 0
        )
        {
            return false;
        }


        length += written;


        if (
            length
            >=
            sizeof(telemetry)
        )
        {
            return false;
        }
    }


    // -------------------------------------------------
    // UDP SEND
    // -------------------------------------------------

    udp.beginPacket(
        pythonIP,
        pythonPort
    );


    udp.write(
        (
            const uint8_t*
        )
        telemetry,

        length
    );


    int result =
        udp.endPacket();


    if (
        result == 1
    )
    {
        lidarUDPSentPackets++;

        return true;
    }


    return false;
}


// =====================================================
// SEND ROBOT TELEMETRY
// =====================================================

void sendTelemetry()
{
    if (
        !pythonClientConnected
    )
    {
        return;
    }

    uint32_t telemetryTimeMs =
    millis();

    long leftTicks =
        getLeftTicks();


    long rightTicks =
        getRightTicks();


    String telemetry =
    "T,"
    +
    String(
        telemetryTimeMs
    )
    +
    ",";


    // =================================================
    // COMMAND
    // =================================================

    telemetry += String(
        commandLinearVelocity,
        3
    );

    telemetry += ",";

    telemetry += String(
        commandAngularVelocity,
        3
    );


    // =================================================
    // TARGET RPM
    // =================================================

    telemetry += ",";

    telemetry += String(
        getTargetLeftRPM(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getTargetRightRPM(),
        2
    );


    // =================================================
    // COMMANDED RPM
    // =================================================

    telemetry += ",";

    telemetry += String(
        getCommandedLeftRPM(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getCommandedRightRPM(),
        2
    );


    // =================================================
    // ACTUAL RPM
    // =================================================

    telemetry += ",";

    telemetry += String(
        getLeftRPM(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getRightRPM(),
        2
    );


    // =================================================
    // PWM
    // =================================================

    telemetry += ",";

    telemetry += String(
        getLeftControlPWM(),
        1
    );

    telemetry += ",";

    telemetry += String(
        getRightControlPWM(),
        1
    );


    // =================================================
    // ENCODERS
    // =================================================

    telemetry += ",";

    telemetry += String(
        leftTicks
    );

    telemetry += ",";

    telemetry += String(
        rightTicks
    );


    // =================================================
    // HEADING
    // =================================================

    telemetry += ",";

    telemetry += String(
        getHeading(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getTargetHeading(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getHeadingError(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getGyroZ(),
        2
    );

    telemetry += ",";

    telemetry += String(
        getHeadingCorrection(),
        2
    );


    // =================================================
    // HEADING HOLD
    // =================================================

    telemetry += ",";

    if (
        isHeadingHoldActive()
    )
    {
        telemetry += "1";
    }
    else
    {
        telemetry += "0";
    }


    // =================================================
    // BATTERY
    // =================================================

    telemetry += ",";

    telemetry += String(
        batteryVoltage,
        2
    );


    // =================================================
    // SEND
    // =================================================

    udp.beginPacket(
        pythonIP,
        pythonPort
    );


    udp.print(
        telemetry
    );


    udp.endPacket();
}


// =====================================================
// COMMUNICATION UPDATE
// =====================================================

void communicationUpdate()
{
    // =================================================
    // BATTERY
    // =================================================

    updateBatteryVoltage();
    voiceCompanionUpdate();


    // =================================================
    // WIFI LINK MANAGEMENT
    // =================================================
    // Immediate zero-velocity command on link loss, and rebind UDP
    // on recovery. Retains the existing 300 ms command watchdog.

    if (WiFi.status() != WL_CONNECTED) {
        if (udpReady) {
            udp.stop();
            udpReady = false;
            pythonClientConnected = false;
            speedControllerInit(); // also clear internal RPM ramps and PID state
            Serial.println("[WIFI] Link lost; command state cleared.");
        }
        commandLinearVelocity = 0.0f;
        commandAngularVelocity = 0.0f;
        commandLeftRPM = 0.0f;
        commandRightRPM = 0.0f;
        setTargetRPM(0.0f, 0.0f);
        stopMotors();
        if (millis() - lastReconnectAttemptMs >= 5000UL) {
            lastReconnectAttemptMs = millis();
            WiFi.reconnect();
        }
        return;
    }

    if (!udpReady) {
        udpReady = udp.begin(UDP_PORT);
        if (udpReady) {
            pythonClientConnected = false;
            lastCommandTime = millis();
            Serial.print("[WIFI] UDP reconnected at ");
            Serial.println(WiFi.localIP());
        } else {
            return;
        }
    }

    // =================================================
    // RECEIVE UDP COMMAND
    // =================================================

    int packetSize =
        udp.parsePacket();


    if (
        packetSize > 0
    )
    {
        // -------------------------------------------------
        // Remember Python client
        // -------------------------------------------------

        pythonIP =
            udp.remoteIP();

        pythonPort =
            udp.remotePort();

        pythonClientConnected =
            true;


        // -------------------------------------------------
        // Prevent buffer overflow
        // -------------------------------------------------

        if (
            packetSize
            >=
            sizeof(packetBuffer)
        )
        {
            packetSize =
                sizeof(packetBuffer) - 1;
        }


        // -------------------------------------------------
        // Read
        // -------------------------------------------------

        int length =
            udp.read(
                packetBuffer,
                packetSize
            );


        if (
            length > 0
        )
        {
            packetBuffer[length] =
                '\0';


            String command =
                String(
                    packetBuffer
                );


            processCommand(
                command
            );
        }
    }


    // =================================================
    // COMMAND WATCHDOG
    // =================================================

    if (
        millis() - lastCommandTime
        >
        COMMAND_TIMEOUT_MS
    )
    {
        if (
            commandLinearVelocity
            !=
            0.0f
            ||
            commandAngularVelocity
            !=
            0.0f
            ||
            commandLeftRPM
            !=
            0.0f
            ||
            commandRightRPM
            !=
            0.0f
        )
        {
            Serial.println(
                "UDP COMMAND TIMEOUT - STOPPING ROBOT"
            );
        }


        commandLinearVelocity =
            0.0f;

        commandAngularVelocity =
            0.0f;

        commandLeftRPM =
            0.0f;

        commandRightRPM =
            0.0f;
    }


    // =================================================
    // ROBOT TELEMETRY
    // =================================================

    if (
        millis() - lastTelemetryTime
        >=
        TELEMETRY_INTERVAL_MS
    )
    {
        lastTelemetryTime =
            millis();


        sendTelemetry();
    }


    // =================================================
    // LIDAR TELEMETRY
    // =================================================
    //
    // Drain several packets from FIFO each update.
    //

    LidarPacket lidarPacket;

    uint8_t packetsSent =
        0;


    while (
        packetsSent
        <
        MAX_LIDAR_PACKETS_PER_UPDATE
    )
    {
        // -------------------------------------------------
        // Get oldest packet
        // -------------------------------------------------

        if (
            !getNextLidarPacket(
                lidarPacket
            )
        )
        {
            break;
        }


        // -------------------------------------------------
        // Send
        // -------------------------------------------------

        if (
            sendLidarTelemetry(
                lidarPacket
            )
        )
        {
            packetsSent++;
        }
        else
        {
            break;
        }
    }


    // =================================================
    // LIDAR DIAGNOSTICS
    // =================================================

    if (false)
    {
        lastLidarDiagnosticTime =
            millis();


        uint32_t currentValid =
            getLidarValidPackets();


        uint32_t currentCRC =
            getLidarCRCErrorCount();


        uint32_t currentHeader =
            getLidarHeaderErrorCount();


        uint32_t currentOverflow =
            getLidarBufferOverflowCount();


        uint32_t validRate =
            currentValid
            -
            lastLidarValidPackets;


        uint32_t crcRate =
            currentCRC
            -
            lastLidarCRCErrors;


        uint32_t headerRate =
            currentHeader
            -
            lastLidarHeaderErrors;


        uint32_t overflowRate =
            currentOverflow
            -
            lastLidarOverflowPackets;


        uint32_t udpRate =
            lidarUDPSentPackets
            -
            lastLidarUDPSentPackets;


        Serial.println();

        Serial.println(
            "========================================"
        );

        Serial.println(
            "           LIDAR DIAGNOSTICS"
        );

        Serial.println(
            "========================================"
        );


        Serial.print(
            "Valid packets    : "
        );

        Serial.print(
            validRate
        );

        Serial.println(
            " /s"
        );


        Serial.print(
            "CRC errors       : "
        );

        Serial.print(
            crcRate
        );

        Serial.println(
            " /s"
        );


        Serial.print(
            "Header errors    : "
        );

        Serial.print(
            headerRate
        );

        Serial.println(
            " /s"
        );


        Serial.print(
            "Buffer overflow  : "
        );

        Serial.print(
            overflowRate
        );

        Serial.println(
            " /s"
        );


        Serial.print(
            "UDP LiDAR sent   : "
        );

        Serial.print(
            udpRate
        );

        Serial.println(
            " /s"
        );


        Serial.print(
            "Buffered packets : "
        );

        Serial.println(
            getLidarBufferedPacketCount()
        );


        Serial.println(
            "========================================"
        );


        lastLidarValidPackets =
            currentValid;


        lastLidarCRCErrors =
            currentCRC;


        lastLidarHeaderErrors =
            currentHeader;


        lastLidarOverflowPackets =
            currentOverflow;


        lastLidarUDPSentPackets =
            lidarUDPSentPackets;
    }
}


// =====================================================
// GET LINEAR VELOCITY
// =====================================================

float getCommandLinearVelocity()
{
    return commandLinearVelocity;
}


// =====================================================
// GET ANGULAR VELOCITY
// =====================================================

float getCommandAngularVelocity()
{
    return commandAngularVelocity;
}


// =====================================================
// GET LEFT RPM
// =====================================================

float getCommandLeftRPM()
{
    return commandLeftRPM;
}


// =====================================================
// GET RIGHT RPM
// =====================================================

float getCommandRightRPM()
{
    return commandRightRPM;
}


// =====================================================
// GET BATTERY
// =====================================================

float getBatteryVoltage()
{
    return batteryVoltage;
}


// =====================================================
// NETWORK STATUS
// =====================================================

bool isNetworkConnected()
{
    return (
        WiFi.status()
        ==
        WL_CONNECTED
    );
}
// =====================================================
// TOUCH-REQUESTED WIFI CREDENTIAL RESET
// =====================================================

void communicationResetWiFiCredentials() {
    // Only TouchControl calls this, after a confirmed five-second
    // stationary hold and release. Do not reset map or robot settings.
    commandLinearVelocity = 0.0f;
    commandAngularVelocity = 0.0f;
    commandLeftRPM = 0.0f;
    commandRightRPM = 0.0f;
    setTargetRPM(0.0f, 0.0f);
    stopMotors();

    voiceCompanionReset();
    robotDisplayShowReset();
    Serial.println("[WIFI] Erasing Wi-Fi credentials and restarting...");
    if (udpReady) udp.stop();
    WiFiManager wifiManager;
    wifiManager.resetSettings();
    // Use the existing restart delay to read the C3 acknowledgment.
    const unsigned long resetStart = millis();
    while (millis() - resetStart < 300UL) {
        voiceCompanionUpdate();
        delay(1);
    }
    ESP.restart();
}
