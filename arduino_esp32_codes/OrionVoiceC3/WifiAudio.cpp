#include "WifiAudio.h"
#include "ReadySoundData.h"

#include <Arduino.h>
#include <WiFi.h>
#include <driver/i2s_std.h>
#include <string.h>
#include <sys/socket.h>

namespace {
constexpr gpio_num_t AudioBclk = GPIO_NUM_4;  // XIAO D2
constexpr gpio_num_t AudioWs = GPIO_NUM_5;    // XIAO D3
constexpr gpio_num_t AudioDout = GPIO_NUM_6;  // XIAO D4
constexpr size_t FramesPerWrite = 128;

i2s_chan_handle_t audioTx = nullptr;
void finishAudio(const char *message) {
    i2s_channel_disable(audioTx);
    i2s_del_channel(audioTx);
    audioTx = nullptr;
    Serial.println(message);
}

bool openAudio(uint32_t sampleRate) {
    i2s_chan_config_t channelConfig = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    channelConfig.dma_desc_num = 4;
    channelConfig.dma_frame_num = FramesPerWrite;
    channelConfig.auto_clear = true;
    esp_err_t error = i2s_new_channel(&channelConfig, &audioTx, nullptr);
    if (error != ESP_OK) {
        audioTx = nullptr;
        Serial.printf("[AUDIO] Could not allocate I2S: %d\n", int(error));
        return false;
    }

    i2s_std_config_t config = {};
    config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sampleRate);
    config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_STEREO);
    config.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    config.gpio_cfg.bclk = AudioBclk;
    config.gpio_cfg.ws = AudioWs;
    config.gpio_cfg.dout = AudioDout;
    config.gpio_cfg.din = I2S_GPIO_UNUSED;

    error = i2s_channel_init_std_mode(audioTx, &config);
    if (error == ESP_OK) error = i2s_channel_enable(audioTx);
    if (error != ESP_OK) {
        Serial.printf("[AUDIO] Could not start I2S: %d\n", int(error));
        i2s_del_channel(audioTx);
        audioTx = nullptr;
        return false;
    }
    return true;
}

}  // namespace

namespace {
constexpr uint16_t WifiAudioPort = 8765;
constexpr uint32_t WifiSampleRate = 22050;  // Existing ORI1 PCM wire format; unchanged.
constexpr size_t MaxWifiBytes = 30 * WifiSampleRate * sizeof(int16_t);
constexpr size_t DrainFrames = 5 * FramesPerWrite;  // Four DMA buffers plus one.
constexpr unsigned long WifiIdleMs = 3000;
constexpr unsigned long WifiLimitMs = 45000;

WiFiServer server(WifiAudioPort, 1);
WiFiClient client;
bool receiving = false;
bool playing = false;
uint8_t header[8];  // ASCII ORI1, then little-endian PCM byte count.
size_t headerRead = 0;
size_t bytesRemaining = 0;
int16_t mono[2048];
size_t blockBytes = 0;
size_t blockRead = 0;
size_t blockPlayed = 0;
size_t drainRemaining = 0;
unsigned long sessionStart = 0;
unsigned long lastWifiProgress = 0;

static_assert(WifiSampleRate == ReadySoundData::SampleRate, "Startup PCM rate must match I2S");
constexpr size_t PauseFrames = 2 * WifiSampleRate;  // Exactly two seconds between clips.
constexpr size_t ToneFrames = ReadySoundData::FirstFrames + PauseFrames + ReadySoundData::SecondFrames;
constexpr unsigned StartupVolumePercent = 100;  // 0..100; clips already peak-normalized.
static_assert(StartupVolumePercent <= 100, "Keep startup volume within 0..100");
bool tonePlaying = false;
size_t tonePosition = 0;
unsigned long toneProgressMs = 0;

void updateReadinessTone(unsigned long now) {
    if (!tonePlaying) return;
    const size_t total = ToneFrames + DrainFrames;
    const size_t count = (total - tonePosition < FramesPerWrite)
        ? total - tonePosition : FramesPerWrite;
    int16_t stereo[2 * FramesPerWrite];
    for (size_t i = 0; i < count; ++i) {
        const size_t frame = tonePosition + i;
        int16_t sample = 0;
        if (frame < ReadySoundData::FirstFrames) {
            sample = ReadySoundData::FirstPcm[frame];
        } else if (frame >= ReadySoundData::FirstFrames + PauseFrames && frame < ToneFrames) {
            sample = ReadySoundData::SecondPcm[frame - ReadySoundData::FirstFrames - PauseFrames];
        }
        sample = int16_t(int32_t(sample) * int32_t(StartupVolumePercent) / 100);
        stereo[2 * i] = stereo[2 * i + 1] = sample;
    }
    size_t written = 0;
    const esp_err_t error = i2s_channel_write(audioTx, stereo, count * 4, &written, 0);
    if (written % 4 || (error != ESP_OK && error != ESP_ERR_TIMEOUT)) {
        tonePlaying = false;
        finishAudio("[READY] Startup sound sequence write failed.");
        return;
    }
    tonePosition += written / 4;
    if (written) toneProgressMs = now;
    if (tonePosition == total || now - toneProgressMs >= 500) {
        tonePlaying = false;
        finishAudio(tonePosition == total ? "[READY] Startup sound sequence complete."
                                         : "[READY] Startup sound sequence timed out.");
    }
}

void endWifiAudio(const char *result) {
    if (playing) finishAudio("[AUDIO] Wi-Fi audio closed.");
    // The small reply must never hold up the provisioning loop.
    if (client.fd() >= 0) {
        ::send(client.fd(), result, strlen(result), MSG_DONTWAIT);
    }
    client.stop();
    Serial.printf("[AUDIO] Wi-Fi result: %s", result);
    receiving = false;
    playing = false;
}

size_t readAvailable(uint8_t *dest, size_t wanted, unsigned long now) {
    const int available = client.available();
    if (available <= 0) return 0;
    if (wanted > size_t(available)) wanted = size_t(available);
    const int received = client.read(dest, wanted);
    if (received <= 0) return 0;
    lastWifiProgress = now;
    return size_t(received);
}

bool writeWifiFrames(const int16_t *samples, size_t &remaining, unsigned long now) {
    const size_t count = remaining < FramesPerWrite ? remaining : FramesPerWrite;
    int16_t stereo[2 * FramesPerWrite];
    for (size_t i = 0; i < count; ++i) {
        const int16_t sample = samples ? samples[i] : 0;
        stereo[2 * i] = stereo[2 * i + 1] = sample;
    }
    size_t written = 0;
    const esp_err_t error = i2s_channel_write(audioTx, stereo, count * 4, &written, 0);
    if (written % 4 || (error != ESP_OK && error != ESP_ERR_TIMEOUT)) {
        endWifiAudio("ERR i2s-write\n");
        return false;
    }
    if (written) lastWifiProgress = now;
    remaining -= written / 4;
    return true;
}
}  // namespace

void updateWifiAudio(bool wifiOnline) {
    if (!wifiOnline) {
        cancelReadinessTone();
        if (receiving) endWifiAudio("ERR wifi-offline\n");
        if (server) server.end();
        return;
    }
    if (!server) {
        server.begin();
        if (!server) return;
        Serial.println("[AUDIO] Wi-Fi playback ready on TCP port 8765.");
    }
    if (tonePlaying) {
        updateReadinessTone(millis());
        return;
    }

    const unsigned long now = millis();
    if (!receiving) {
        client = server.accept();
        if (!client) return;
        receiving = true;
        headerRead = 0;
        bytesRemaining = 0;
        blockBytes = 0;
        drainRemaining = DrainFrames;
        sessionStart = lastWifiProgress = now;
    }
    if (now - sessionStart >= WifiLimitMs || now - lastWifiProgress >= WifiIdleMs) {
        endWifiAudio("ERR timeout\n");
        return;
    }
    if (!client.connected() && !client.available()) {
        endWifiAudio("ERR disconnected\n");
        return;
    }
    if (headerRead < sizeof(header)) {
        headerRead += readAvailable(header + headerRead, sizeof(header) - headerRead, now);
        if (headerRead < sizeof(header)) return;
        bytesRemaining = uint32_t(header[4]) | (uint32_t(header[5]) << 8)
            | (uint32_t(header[6]) << 16) | (uint32_t(header[7]) << 24);
        if (memcmp(header, "ORI1", 4) != 0 || !bytesRemaining
            || bytesRemaining % sizeof(int16_t) || bytesRemaining > MaxWifiBytes) {
            endWifiAudio("ERR header\n");
            return;
        }
        Serial.printf("[AUDIO] Receiving %u PCM bytes.\n", unsigned(bytesRemaining));
    }

    if (!blockBytes && bytesRemaining) {
        blockBytes = bytesRemaining < sizeof(mono) ? bytesRemaining : sizeof(mono);
        blockRead = blockPlayed = 0;
        bytesRemaining -= blockBytes;
    }
    if (blockBytes) {
        if (blockRead < blockBytes) {
            auto *bytes = reinterpret_cast<uint8_t *>(mono);
            blockRead += readAvailable(bytes + blockRead, blockBytes - blockRead, now);
            if (blockRead < blockBytes) return;
        }
        if (!playing) {
            if (!openAudio(WifiSampleRate)) {
                endWifiAudio("ERR i2s-start\n");
                return;
            }
            playing = true;
        }
        const size_t frames = blockBytes / sizeof(int16_t);
        size_t remaining = frames - blockPlayed;
        if (!writeWifiFrames(mono + blockPlayed, remaining, now)) return;
        blockPlayed = frames - remaining;
        if (!remaining) blockBytes = 0;
        return;
    }
    if (writeWifiFrames(nullptr, drainRemaining, now) && !drainRemaining) {
        endWifiAudio("OK\n");
    }
}

bool startReadinessTone() {
    if (receiving || audioTx) return false;
    if (!openAudio(WifiSampleRate)) return false;
    tonePosition = 0;
    toneProgressMs = millis();
    tonePlaying = true;
    return true;
}

void cancelReadinessTone() {
    if (!tonePlaying) return;
    tonePlaying = false;
    finishAudio("[READY] Startup sound sequence cancelled.");
}
