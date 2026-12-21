#pragma once

#include <stddef.h>
#include <stdint.h>

namespace VoiceLink {

constexpr uint8_t Sync = 0xA7;
constexpr uint8_t MaxSsid = 32;
constexpr uint8_t MaxPassword = 64;
constexpr uint8_t MaxPayload = 1 + MaxSsid + MaxPassword;
constexpr unsigned long StatusIntervalMs = 1000;
constexpr unsigned long LeaseMs = 8000;

enum Message : uint8_t { Hello = 1, Credentials, Status, Keep, Clear, Cleared, CredentialsAccepted, MainReadiness };
constexpr uint8_t ReadinessPayloadBytes = 9;  // 64-bit main boot ID, then readiness flags.
constexpr unsigned long ReadinessFreshMs = 3500;
enum ReadinessFlags : uint8_t { CalibrationReady = 1, MainWifiReady = 2 };

enum State : uint8_t { Waiting = 0, Connecting, Connected, WifiError };

inline uint8_t updateCrc(uint8_t crc, uint8_t byte) {
    crc ^= byte;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1;
    }
    return crc;
}

struct Frame {
    uint8_t type = 0;
    uint8_t length = 0;
    uint8_t payload[MaxPayload] = {};
};

// The caller feeds bytes and handles each complete frame immediately.
class Reader {
public:
    Frame frame;

    bool accept(uint8_t byte, unsigned long now) {
        if (position && now - lastByte > 100) position = 0;
        lastByte = now;

        if (position == 0) {
            if (byte == Sync) position = 1;
            return false;
        }
        if (position == 1) {
            frame.type = byte;
            crc = updateCrc(0, byte);
            position = 2;
            return false;
        }
        if (position == 2) {
            frame.length = byte;
            position = byte <= MaxPayload ? 3 : 0;
            crc = updateCrc(crc, byte);
            return false;
        }
        if (position - 3 < frame.length) {
            frame.payload[position++ - 3] = byte;
            crc = updateCrc(crc, byte);
            return false;
        }
        position = 0;
        return crc == byte;
    }

private:
    uint8_t position = 0;
    uint8_t crc = 0;
    unsigned long lastByte = 0;
};

template<class Port>
bool send(Port &port, Message type, const uint8_t *payload = nullptr, uint8_t length = 0) {
    if (length > MaxPayload || (length && !payload)) return false;
    const size_t size = length + 4;
    if (port.availableForWrite() < static_cast<int>(size)) return false;
    uint8_t bytes[MaxPayload + 4] = {Sync, type, length};
    uint8_t crc = updateCrc(updateCrc(0, type), length);
    for (uint8_t i = 0; i < length; ++i) {
        bytes[i + 3] = payload[i];
        crc = updateCrc(crc, payload[i]);
    }
    bytes[length + 3] = crc;
    return port.write(bytes, size) == size;
}

}  // namespace VoiceLink
