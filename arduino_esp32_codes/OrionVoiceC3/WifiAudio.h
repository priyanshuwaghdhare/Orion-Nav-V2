#pragma once

// Existing laptop PCM playback; no embedded or automatic startup/offline clips.
void updateWifiAudio(bool wifiOnline);

// Tone uses the same I2S speaker and never interrupts a laptop clip.
bool startReadinessTone();
void cancelReadinessTone();
