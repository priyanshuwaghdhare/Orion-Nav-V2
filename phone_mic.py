"""Local transcription for paired phone recordings."""

import io
import json
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

PORT = 8766
MAX_AUDIO_BYTES = 4 * 1024 * 1024
MODEL_START_TIMEOUT = 30
TRANSCRIPTION_TIMEOUT = 15


def transcriber(models_folder):
    from faster_whisper import WhisperModel

    model = WhisperModel("base.en", device="cpu", compute_type="int8", cpu_threads=2,
                         download_root=str(models_folder), local_files_only=True)

    def transcribe(audio):
        segments, _ = model.transcribe(io.BytesIO(audio), language="en", beam_size=1,
                                       vad_filter=True, condition_on_previous_text=False)
        return " ".join(" ".join(segment.text for segment in segments).split())[:1000]

    return transcribe


def _run_worker(models_folder):
    # Keep model and native-library output out of the JSON response stream.
    replies = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    requests = queue.Queue(maxsize=1)

    def read_requests():
        try:
            for line in sys.stdin.buffer:
                requests.put_nowait(json.loads(line))
        finally:
            os._exit(0)  # The station closed its pipe, including after an abrupt exit.

    def respond(**response):
        replies.write(json.dumps(response).encode("ascii") + b"\n")
        replies.flush()

    try:
        speech = transcriber(models_folder)
    except Exception as error:
        respond(error=f"{type(error).__name__}: {error}")
        return
    threading.Thread(target=read_requests, daemon=True).start()
    respond(ready=True)
    while True:
        path = Path(requests.get())
        try:
            respond(text=speech(path.read_bytes()))
        except Exception as error:
            respond(error=f"{type(error).__name__}: {error}")


class PhoneTranscriber:
    """Own a replaceable Whisper subprocess with private request and reply pipes."""

    def __init__(self, models_folder):
        self.models_folder = models_folder
        self.process = None

    def start(self):
        process = subprocess.Popen(
            [sys.executable, "-u", str(Path(__file__).resolve()), str(self.models_folder)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
        )
        responses = queue.Queue(maxsize=2)

        def read_responses():
            try:
                for line in process.stdout:
                    responses.put_nowait(json.loads(line))
            except (OSError, ValueError, queue.Full):
                pass
            finally:
                try:
                    responses.put_nowait(None)
                except queue.Full:
                    pass

        self.process = process
        self.responses = responses
        self.reader = threading.Thread(target=read_responses, daemon=True)
        self.reader.start()
        self.started_at = time.monotonic()
        self.ready = False

    def close(self):
        if self.process is None:
            return
        process = self.process
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
        if process.poll() is None:
            process.kill()
        process.wait(timeout=1)
        self.reader.join(timeout=1)
        if not self.reader.is_alive():
            process.stdout.close()
        self.process = None

    def _receive(self, timeout, stage):
        try:
            response = self.responses.get(timeout=timeout)
        except queue.Empty:
            raise TimeoutError(f"Whisper timed out while {stage}.") from None
        if response is None:
            try:
                code = self.process.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                raise RuntimeError(f"Whisper stopped responding while {stage}.") from None
            raise RuntimeError(f"Whisper process exited while {stage} (code 0x{code & 0xffffffff:08X}).")
        return response

    def transcribe(self, audio):
        if self.process is not None and self.process.poll() is not None:
            self.close()
        if self.process is None:
            self.start()
        if not self.ready:
            try:
                remaining = MODEL_START_TIMEOUT - (time.monotonic() - self.started_at)
                response = self._receive(max(0, remaining), "loading the English model")
                if not response.get("ready"):
                    raise RuntimeError(f"Whisper model load failed · {response['error']}")
            except (OSError, RuntimeError):
                self.close()
                raise
            self.ready = True
        with tempfile.TemporaryDirectory(prefix="orion-mic-") as folder:
            path = Path(folder) / "recording.m4a"
            path.write_bytes(audio)
            try:
                self.process.stdin.write(json.dumps(str(path)).encode("ascii") + b"\n")
                self.process.stdin.flush()
                response = self._receive(TRANSCRIPTION_TIMEOUT, "transcribing the recording")
            except (OSError, RuntimeError):
                self.close()
                raise
        if "error" in response:
            raise RuntimeError(f"Whisper transcription failed · {response['error']}")
        return response["text"]


if __name__ == "__main__":
    _run_worker(Path(sys.argv[1]))
