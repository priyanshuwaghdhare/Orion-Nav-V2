"""Send a Piper WAV clip to the standalone Orion XIAO audio receiver."""

import argparse
import ipaddress
import socket
import struct
import wave
from pathlib import Path

PORT = 8765
SAMPLE_RATE = 22050
MAX_SECONDS = 30


def load_pcm(path: Path) -> tuple[bytes, float]:
    with wave.open(str(path), "rb") as wav:
        if (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) != (1, 2, SAMPLE_RATE):
            raise ValueError("Expected mono, 16-bit PCM at 22,050 Hz. Use the Ryan Piper WAV.")
        frames = wav.getnframes()
        if not 0 < frames <= MAX_SECONDS * SAMPLE_RATE:
            raise ValueError(f"The WAV must contain audio and be at most {MAX_SECONDS} seconds.")
        samples = wav.readframes(frames)
        if len(samples) != frames * 2:
            raise ValueError("The WAV ends before all of its samples could be read.")
    return samples, frames / SAMPLE_RATE


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xiao_ip", type=ipaddress.IPv4Address, help="XIAO IP from the OLED or Serial Monitor")
    parser.add_argument("wav", type=Path, help="Path to the Piper WAV")
    args = parser.parse_args()

    try:
        pcm, duration = load_pcm(args.wav)
        print(f"Sending {args.wav.name} ({duration:.1f} s) to {args.xiao_ip}:{PORT}...")
        with socket.create_connection((str(args.xiao_ip), PORT), timeout=5) as client:
            client.settimeout(MAX_SECONDS + 10)
            client.sendall(struct.pack("<4sI", b"ORI1", len(pcm)))
            client.sendall(pcm)
            with client.makefile("rb") as reply:
                result = reply.readline(128).decode("ascii", errors="replace").strip()
        if result != "OK":
            raise ValueError(f"XIAO playback did not complete: {result or 'no reply'}.")
    except (OSError, EOFError, ValueError, wave.Error) as error:
        parser.exit(1, f"Error: {error}\n")

    print("OK - XIAO reported playback complete.")


if __name__ == "__main__":
    main()
