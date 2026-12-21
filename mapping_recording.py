"""Bounded, opt-in sensor recording; never sends robot commands."""
import json
import queue
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4


class MappingRecorder:
    def __init__(self, directory, metadata=None, capacity=8192):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        name = datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid4().hex[:8]
        self.path = directory / (name + '.jsonl')
        self._file = self.path.open('x', encoding='utf-8')
        self._queue = queue.Queue(maxsize=capacity)
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self.error = None
        self.dropped = 0
        self.written = 0
        self._header = dict(type='header', version=1,
                            created_utc=datetime.now(timezone.utc).isoformat(),
                            metadata=metadata or {})
        self._thread = threading.Thread(target=self._write, daemon=True,
                                        name='MappingRecorder')
        self._thread.start()

    @property
    def alive(self):
        return self._thread.is_alive()

    def record(self, event_type, **fields):
        # No disk access or JSON encoding in the caller's control/receive thread.
        with self._lock:
            if self._closed.is_set() or self.error is not None:
                return False
            try:
                self._queue.put_nowait(dict(type=event_type, at=time.monotonic(), **fields))
                return True
            except queue.Full:
                self.dropped += 1
                return False

    def close(self, wait=False):
        with self._lock:
            self._closed.set()
        if wait:
            self._thread.join(timeout=3.0)
        return not self.alive

    def _line(self, value):
        self._file.write(json.dumps(value, allow_nan=False, separators=(',', ':')) + '\n')

    def _write(self):
        try:
            self._line(self._header)
            last_flush = time.monotonic()
            while not self._closed.is_set() or not self._queue.empty():
                try:
                    value = self._queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                self._line(value)
                self.written += 1
                if time.monotonic() - last_flush >= 1.0:
                    self._file.flush()
                    last_flush = time.monotonic()
            self._line(dict(type='footer', written=self.written, dropped=self.dropped))
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
            self._closed.set()
        finally:
            try:
                self._file.close()
            except OSError as exc:
                self.error = str(exc)
