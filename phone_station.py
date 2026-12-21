"""Serve the Orion-nav mobile APK and relay transcribed prompts to Orion Chat."""

import argparse
import hashlib
import hmac
import ipaddress
import json
import os
import queue
import secrets
import ssl
import sys
import threading
import time
from datetime import datetime, timedelta, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from phone_mic import MAX_AUDIO_BYTES, PORT, PhoneTranscriber

VOICE_REPLY_TIMEOUT = 65


def write_private_file(path, contents):
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as file:
        file.write(contents)


def station_identity(folder, address):
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
    from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

    folder.mkdir(parents=True, exist_ok=True)
    key_path = folder / "server-key.pem"
    token_path = folder / "phone-token"
    encoding = serialization.Encoding.PEM
    if not key_path.exists():
        key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        write_private_file(key_path, key.private_bytes(
            encoding, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()
        ))
    key = serialization.load_pem_private_key(key_path.read_bytes(), password=None)
    if not token_path.exists():
        write_private_file(token_path, secrets.token_urlsafe(32).encode("ascii"))
    token = token_path.read_text(encoding="ascii").strip()

    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "Orion-Nav Ground Station")])
    now = datetime.now(timezone.utc)
    cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name)
            .public_key(key.public_key()).serial_number(x509.random_serial_number())
            .not_valid_before(now - timedelta(days=1)).not_valid_after(now + timedelta(days=180))
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
            .add_extension(x509.SubjectAlternativeName([x509.IPAddress(address)]), critical=False)
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
            .sign(key, hashes.SHA256()))
    cert_path = folder / "server.pem"
    cert_path.write_bytes(cert.public_bytes(encoding))
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(cert_path, key_path)
    public_key = key.public_key().public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo
    )
    fingerprint = hashlib.sha256(public_key).hexdigest()
    return context, token, f"ORION1.{fingerprint}.{token}"


def emit(**fields):
    print(json.dumps(fields), flush=True)


def wait_for_reply(responses, job, timeout=95):
    end = time.monotonic() + timeout
    while True:
        remaining = end - time.monotonic()
        if remaining <= 0:
            break
        try:
            response = responses.get(timeout=remaining)
        except queue.Empty:
            break
        if response.get("job") == job:
            return response
    return {"error": "Orion Chat did not reply in time. Try again.", "status": 504}


def serve(identity_folder, address, models_folder):
    context, token, pairing_code = station_identity(identity_folder, address)
    responses = queue.Queue(maxsize=8)
    map_responses = queue.Queue(maxsize=8)
    stop_responses = queue.Queue(maxsize=8)
    drive_responses = queue.Queue(maxsize=2)
    release_responses = queue.Queue(maxsize=2)
    voice_slot = threading.Lock()
    map_slot = threading.Lock()
    stop_slot = threading.Lock()
    drive_slot = threading.Lock()
    release_slot = threading.Lock()
    authorization = ("Bearer " + token).encode("ascii")

    speech = PhoneTranscriber(models_folder)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def send_json(self, status, **fields):
            body = json.dumps(fields).encode("utf-8")
            try:
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            except OSError:
                pass  # The phone may have closed the request.

        def authenticated(self):
            header = self.headers.get("Authorization", "").encode("latin-1")
            if hmac.compare_digest(header, authorization):
                return True
            self.send_json(401, error="Pair the app with this ground station.")
            return False

        def do_GET(self):
            if not self.authenticated():
                return
            route = urlsplit(self.path)
            if route.path == "/api/v1/status":
                self.send_json(200, protocol=1, ready=True)
            elif route.path == "/api/v1/map":
                query = parse_qs(route.query)
                self.map_request("snapshot", map_id=query.get("map_id", [""])[0],
                                 revision=query.get("revision", [""])[0],
                                 sensors=[layer for layer in ("lidar", "inflation")
                                          if layer in query.get("layer", [])])
            elif route.path == "/api/v1/maps":
                self.map_request("catalog")
            else:
                self.send_json(404, error="Unknown Orion-Nav endpoint.")

        def map_request(self, action, **fields):
            operation = fields.get("command", {}).get("op")
            joystick = action == "drive"
            if operation == "stop":
                slot, replies, channel = stop_slot, stop_responses, "stop"
            elif operation == "manual_release":
                slot, replies, channel = release_slot, release_responses, "release"
            elif joystick:
                slot, replies, channel = drive_slot, drive_responses, "drive"
            else:
                slot, replies, channel = map_slot, map_responses, "map"
            request_lifetime = 0.20 if joystick else 5
            reply_timeout = 0.35 if joystick else 6
            if not slot.acquire(blocking=False):
                self.send_json(409, error="Another map request is in progress. Try again.")
                return
            try:
                job = secrets.token_hex(12)
                emit(job=job, map_action=action, channel=channel,
                     expires_at=time.monotonic() + request_lifetime, **fields)
                reply = wait_for_reply(replies, job, timeout=reply_timeout)
                if "error" in reply:
                    self.send_json(reply.get("status", 502), error=reply["error"])
                else:
                    self.send_json(200, **reply["result"])
            finally:
                slot.release()

        def do_POST(self):
            if not self.authenticated():
                return
            if self.path == "/api/v1/maps/action":
                self.map_control()
                return
            if self.path == "/api/v1/maps/open":
                self.open_saved_map()
                return
            if self.path != "/api/v1/voice":
                self.send_json(404, error="Unknown Orion-Nav endpoint.")
                return
            if self.headers.get_content_type() != "audio/mp4":
                self.send_json(415, error="Expected a phone microphone recording.")
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                size = 0
            if not 0 < size <= MAX_AUDIO_BYTES:
                self.send_json(400, error="Send a short recording and try again.")
                return
            if not voice_slot.acquire(blocking=False):
                self.send_json(409, error="Orion is handling another voice message. Try again.")
                return
            try:
                received_at = time.monotonic()
                try:
                    audio = self.rfile.read(size)
                except TimeoutError:
                    emit(voice_status="Phone recording upload timed out before transcription.")
                    self.send_json(408, error="The recording upload timed out.")
                    return
                except OSError as error:
                    emit(voice_status=f"Phone recording upload interrupted · {error}")
                    return
                if len(audio) != size:
                    emit(voice_status="Phone recording upload ended before the full file arrived.")
                    self.send_json(400, error="The recording was incomplete.")
                    return
                emit(voice_status="Phone audio received · transcribing with Whisper…")
                try:
                    text = speech.transcribe(audio)
                except TimeoutError as error:
                    emit(voice_status=str(error))
                    self.send_json(504, error=f"{error} Check Orion Chat and try again.")
                    return
                except Exception as error:
                    emit(voice_status=f"Whisper failed · {type(error).__name__}: {error}")
                    self.send_json(422, error="Whisper could not transcribe. See Orion Chat on the laptop for details.")
                    return
                if not text:
                    emit(voice_status="Whisper did not detect clear speech.")
                    self.send_json(422, error="No clear speech detected. Try again.")
                    return
                job = secrets.token_hex(12)
                emit(job=job, transcript=text, received_at=received_at)
                reply = wait_for_reply(responses, job, timeout=VOICE_REPLY_TIMEOUT)
                if reply.get("status") == 504:
                    emit(voice_status="Transcript received · Orion Chat timed out.")
                if "error" in reply:
                    self.send_json(reply.get("status", 502), error=reply["error"])
                else:
                    self.send_json(200, transcript=text, reply=reply["reply"],
                                   speech_status=reply["speech_status"])
            finally:
                voice_slot.release()

        def open_saved_map(self):
            if self.headers.get_content_type() != "application/json":
                self.send_json(415, error="Expected a saved-map selection.")
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 2048:
                    raise ValueError("Invalid selection size")
                name = json.loads(self.rfile.read(size))["id"]
                if not isinstance(name, str):
                    raise ValueError("Invalid map ID")
            except (ValueError, TimeoutError, KeyError, TypeError):
                self.send_json(400, error="Select a saved Orion-Nav map.")
                return
            self.map_request("open", name=name)

        def map_control(self):
            if self.headers.get_content_type() != "application/json":
                self.send_json(415, error="Expected a map action.")
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 65536:
                    raise ValueError("Invalid action size")
                command = json.loads(self.rfile.read(size))
                if not isinstance(command, dict) or not isinstance(command.get("op"), str):
                    raise ValueError("Invalid action")
            except (ValueError, TimeoutError):
                self.send_json(400, error="Invalid map action.")
                return
            action = ("drive" if command["op"] in ("manual_begin", "manual_drive", "manual_release")
                      else "control")
            self.map_request(action, command=command)

    class Server(ThreadingHTTPServer):
        request_queue_size = 8
        slots = threading.BoundedSemaphore(8)

        def get_request(self):
            connection, peer = super().get_request()
            connection.settimeout(10)
            try:
                secured = context.wrap_socket(connection, server_side=True, do_handshake_on_connect=False)
            except OSError:
                connection.close()
                raise
            return secured, peer

        def process_request(self, request, peer):
            if not self.slots.acquire(blocking=False):
                self.shutdown_request(request)
                return
            try:
                super().process_request(request, peer)
            except Exception:
                self.slots.release()
                raise

        def process_request_thread(self, request, peer):
            try:
                super().process_request_thread(request, peer)
            finally:
                self.slots.release()

    with Server((str(address), PORT), Handler) as server:
        def read_desktop_replies():
            try:
                for line in sys.stdin:
                    try:
                        message = json.loads(line)
                        if isinstance(message, dict):
                            target = {"map": map_responses, "stop": stop_responses,
                                      "drive": drive_responses, "release": release_responses}.get(
                                message.get("channel"), responses
                            )
                            target.put_nowait(message)
                    except (ValueError, queue.Full):
                        continue
            finally:
                server.shutdown()

        emit(ip=str(address), pairing_code=pairing_code)
        threading.Thread(target=read_desktop_replies, daemon=True).start()
        server.serve_forever(poll_interval=0.25)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("identity_folder", type=Path)
    parser.add_argument("models_folder", type=Path)
    parser.add_argument("address", type=ipaddress.IPv4Address)
    args = parser.parse_args()
    try:
        serve(args.identity_folder, args.address, args.models_folder)
    except ImportError as error:
        print(f"Install requirements-voice.txt in Orion-Nav's .venv. Missing dependency: {error.name}",
              file=sys.stderr)
        return 1
    except Exception as error:
        print(f"Phone station: {error}", file=sys.stderr)
        return 1
    print("Phone station lost its link to the desktop application (stdin closed).",
          file=sys.stderr, flush=True)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
