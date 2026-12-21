#include "LiDAR.h"


// =====================================================
// UART CONFIGURATION
// =====================================================

#define LIDAR_RX_PIN 18
#define LIDAR_TX_PIN -1

#define LIDAR_BAUD 230400

#define LIDAR_PACKET_SIZE 47


HardwareSerial LidarSerial(2);


// =====================================================
// CRC TABLE
// =====================================================

static const uint8_t crcTable[256] =
{
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae,
    0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07,
    0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1,
    0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18,
    0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90,
    0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39,
    0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f,
    0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26,
    0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2,
    0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b,
    0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd,
    0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64,
    0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec,
    0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45,
    0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3,
    0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a,
    0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8
};


// =====================================================
// RAW PACKET BUFFER
// =====================================================

uint8_t packet[
    LIDAR_PACKET_SIZE
];


// =====================================================
// PARSER STATE
// =====================================================

uint8_t parserState = 0;

uint8_t packetIndex = 0;


// =====================================================
// LIDAR STATUS
// =====================================================

bool lidarConnected = false;

uint32_t validPackets = 0;

uint32_t crcErrors = 0;

uint32_t headerErrors = 0;

uint16_t lidarSpeed = 0;

unsigned long lastPacketTime = 0;


// =====================================================
// FIFO BUFFER
// =====================================================

LidarPacket lidarBuffer[
    LIDAR_BUFFER_SIZE
];

volatile uint8_t bufferWriteIndex = 0;

volatile uint8_t bufferReadIndex = 0;

volatile uint8_t bufferCount = 0;


// =====================================================
// FIFO STATISTICS
// =====================================================

// Number of times a packet was discarded because
// the FIFO was full.

uint32_t overwrittenPackets = 0;

uint32_t bufferOverflowPackets = 0;


// =====================================================
// READ UINT16 LITTLE-ENDIAN
// =====================================================

uint16_t readUInt16LE(
    const uint8_t *buffer,
    uint8_t index
)
{
    return
        (
            (uint16_t)buffer[index + 1]
            << 8
        )
        |
        buffer[index];
}


// =====================================================
// CRC CALCULATION
// =====================================================

uint8_t calculateCRC(
    const uint8_t *data,
    uint8_t length
)
{
    uint8_t crc = 0x00;


    for (
        uint8_t i = 0;
        i < length;
        i++
    )
    {
        crc =
            crcTable[
                (crc ^ data[i])
                &
                0xFF
            ];
    }


    return crc;
}


// =====================================================
// INITIALIZATION
// =====================================================

void lidarInit()
{
    LidarSerial.begin(
        LIDAR_BAUD,
        SERIAL_8N1,
        LIDAR_RX_PIN,
        LIDAR_TX_PIN
    );


    parserState = 0;

    packetIndex = 0;

    validPackets = 0;

    crcErrors = 0;

    headerErrors = 0;

    lidarSpeed = 0;

    lidarConnected = false;

    bufferWriteIndex = 0;

    bufferReadIndex = 0;

    bufferCount = 0;

    overwrittenPackets = 0;

    bufferOverflowPackets = 0;

    lastPacketTime = 0;
}


// =====================================================
// PROCESS VALID LIDAR PACKET
// =====================================================

void processLidarPacket()
{
    // -------------------------------------------------
    // CHECK CRC
    // -------------------------------------------------

    uint8_t receivedCRC =
        packet[46];


    uint8_t calculatedCRC =
        calculateCRC(
            packet,
            46
        );


    if (
        receivedCRC
        !=
        calculatedCRC
    )
    {
        crcErrors++;

        return;
    }


    // -------------------------------------------------
    // VALID PACKET
    // -------------------------------------------------

    validPackets++;

    lidarConnected = true;

    lastPacketTime = millis();


    // =================================================
    // CHECK FIFO SPACE
    // =================================================

    if (
        bufferCount
        >=
        LIDAR_BUFFER_SIZE
    )
    {
        // FIFO is full.
        //
        // Drop the oldest packet.

        bufferReadIndex =
            (
                bufferReadIndex + 1
            )
            %
            LIDAR_BUFFER_SIZE;


        bufferCount--;

        overwrittenPackets++;

        bufferOverflowPackets++;
    }


    // =================================================
    // SELECT WRITE SLOT
    // =================================================

    uint8_t writeIndex =
        bufferWriteIndex;


    // =================================================
    // SPEED
    // =================================================

    lidarSpeed =
        readUInt16LE(
            packet,
            2
        );


    lidarBuffer[
        writeIndex
    ].speed =
        lidarSpeed;


    // =================================================
    // START ANGLE
    // =================================================

    uint16_t startAngleRaw =
        readUInt16LE(
            packet,
            4
        );


    lidarBuffer[
        writeIndex
    ].startAngle =
        startAngleRaw;


    // =================================================
    // END ANGLE
    // =================================================

    uint16_t endAngleRaw =
        readUInt16LE(
            packet,
            42
        );


    lidarBuffer[
        writeIndex
    ].endAngle =
        endAngleRaw;


    // =================================================
    // DEVICE TIMESTAMP
    // =================================================

    uint16_t timestamp =
        readUInt16LE(
            packet,
            44
        );


    lidarBuffer[
        writeIndex
    ].timestamp =
        timestamp;

    lidarBuffer[
        writeIndex
    ].esp32ReceiveTimeMs =
        millis();


    // =================================================
    // CONVERT ANGLES TO DEGREES
    // =================================================

    float startAngle =
        startAngleRaw
        /
        100.0f;


    float endAngle =
        endAngleRaw
        /
        100.0f;


    // =================================================
    // ANGLE STEP
    //
    // 12 points = 11 intervals
    // =================================================

    float angleStep;


    if (
        endAngleRaw
        >=
        startAngleRaw
    )
    {
        angleStep =
            (
                endAngle
                -
                startAngle
            )
            /
            11.0f;
    }
    else
    {
        // 360 degree wrap-around

        angleStep =
            (
                (
                    360.0f
                    -
                    startAngle
                )
                +
                endAngle
            )
            /
            11.0f;
    }


    // =================================================
    // EXTRACT 12 POINTS
    // =================================================

    for (
        uint8_t i = 0;
        i < LIDAR_POINTS_PER_PACKET;
        i++
    )
    {
        // ------------------------------------------------
        // Point structure:
        //
        // distance low
        // distance high
        // intensity
        // ------------------------------------------------

        uint8_t index =
            6
            +
            (
                i
                *
                3
            );


        uint16_t distance =
            readUInt16LE(
                packet,
                index
            );


        uint8_t intensity =
            packet[
                index + 2
            ];


        // ------------------------------------------------
        // Calculate angle
        // ------------------------------------------------

        float angle =
            startAngle
            +
            (
                angleStep
                *
                i
            );


        // ------------------------------------------------
        // Normalize 0–360°
        // ------------------------------------------------

        while (
            angle
            >=
            360.0f
        )
        {
            angle -= 360.0f;
        }


        while (
            angle
            <
            0.0f
        )
        {
            angle += 360.0f;
        }


        // ------------------------------------------------
        // Store point
        // ------------------------------------------------

        lidarBuffer[
            writeIndex
        ].points[i].angle =
            angle;


        lidarBuffer[
            writeIndex
        ].points[i].distance =
            distance;


        lidarBuffer[
            writeIndex
        ].points[i].intensity =
            intensity;
    }


    // =================================================
    // COMMIT PACKET TO FIFO
    // =================================================

    bufferWriteIndex =
        (
            bufferWriteIndex + 1
        )
        %
        LIDAR_BUFFER_SIZE;


    bufferCount++;
}


// =====================================================
// NON-BLOCKING LIDAR UPDATE
// =====================================================

void lidarUpdate()
{
    while (
        LidarSerial.available()
    )
    {
        uint8_t b =
            LidarSerial.read();


        // =================================================
        // STATE 0
        // SEARCH FOR 0x54
        // =================================================

        if (
            parserState == 0
        )
        {
            if (
                b == 0x54
            )
            {
                packet[0] = b;

                parserState = 1;
            }

            continue;
        }


        // =================================================
        // STATE 1
        // EXPECT 0x2C
        // =================================================

        if (
            parserState == 1
        )
        {
            if (
                b == 0x2C
            )
            {
                packet[1] = b;

                packetIndex = 2;

                parserState = 2;
            }
            else
            {
                headerErrors++;

                parserState = 0;
            }

            continue;
        }


        // =================================================
        // STATE 2
        // RECEIVE REST OF PACKET
        // =================================================

        packet[
            packetIndex
        ] = b;


        packetIndex++;


        // =================================================
        // COMPLETE PACKET
        // =================================================

        if (
            packetIndex
            >=
            LIDAR_PACKET_SIZE
        )
        {
            parserState = 0;

            processLidarPacket();
        }
    }


    // =================================================
    // CONNECTION TIMEOUT
    // =================================================

    if (
        lastPacketTime != 0
        &&
        (
            millis()
            -
            lastPacketTime
        )
        >
        1000
    )
    {
        lidarConnected = false;
    }
}


// =====================================================
// STATUS GETTERS
// =====================================================

bool isLidarConnected()
{
    return lidarConnected;
}


uint32_t getLidarValidPackets()
{
    return validPackets;
}


uint32_t getLidarCRCErrorCount()
{
    return crcErrors;
}


uint32_t getLidarHeaderErrorCount()
{
    return headerErrors;
}


uint32_t getLidarOverwrittenPacketCount()
{
    return overwrittenPackets;
}


uint32_t getLidarBufferOverflowCount()
{
    return bufferOverflowPackets;
}


uint16_t getLidarSpeed()
{
    return lidarSpeed;
}


unsigned long getLidarLastPacketTime()
{
    return lastPacketTime;
}


// =====================================================
// GET NEXT FIFO PACKET
// =====================================================

bool getNextLidarPacket(
    LidarPacket &output
)
{
    if (
        bufferCount == 0
    )
    {
        return false;
    }


    uint8_t readIndex =
        bufferReadIndex;


    // -------------------------------------------------
    // Copy complete packet
    // -------------------------------------------------

    output =
        lidarBuffer[
            readIndex
        ];


    // -------------------------------------------------
    // Advance read index
    // -------------------------------------------------

    bufferReadIndex =
        (
            bufferReadIndex + 1
        )
        %
        LIDAR_BUFFER_SIZE;


    bufferCount--;


    return true;
}


// =====================================================
// FIFO STATUS
// =====================================================

uint8_t getLidarBufferedPacketCount()
{
    return bufferCount;
}


// =====================================================
// LEGACY METADATA GETTERS
// =====================================================
//
// These are kept only so other existing code does not
// break. The actual transmitted LiDAR packet now gets
// its metadata directly from LidarPacket.
//

uint16_t getLidarStartAngle()
{
    if (bufferCount == 0)
    {
        return 0;
    }

    return lidarBuffer[
        bufferReadIndex
    ].startAngle;
}


uint16_t getLidarEndAngle()
{
    if (bufferCount == 0)
    {
        return 0;
    }

    return lidarBuffer[
        bufferReadIndex
    ].endAngle;
}


uint16_t getLidarTimestamp()
{
    if (bufferCount == 0)
    {
        return 0;
    }

    return lidarBuffer[
        bufferReadIndex
    ].timestamp;
}