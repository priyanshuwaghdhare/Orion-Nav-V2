"""Start and retire mapping return processes without waiting in Qt callbacks."""

from copy import copy
from threading import Event, Thread
import time


def planning_snapshot(grid):
    """Copy the three mutable grid containers while on the map owner's thread."""
    snapshot = copy(grid)
    snapshot._cells = grid._cells.copy()
    snapshot._free_cells = grid._free_cells.copy()
    snapshot._occupied_cells = grid._occupied_cells.copy()
    return snapshot


class MappingPlannerProcess:
    """Own the child and its queues until background startup has finished."""

    def __init__(self, process, *channels):
        self.process = process
        self.channels = channels
        self.started = Event()
        self.closed = Event()
        self.finished = Event()
        self.error = None
        self.start_ms = None
        Thread(target=self._run, daemon=True).start()

    def _run(self):
        started_at = time.monotonic()
        try:
            try:
                self.process.start()
            except Exception as error:
                self.error = str(error)
            finally:
                self.start_ms = (time.monotonic() - started_at) * 1000.0
                self.started.set()
            self.closed.wait()
        finally:
            try:
                if self.process.pid is not None:
                    if self.process.is_alive():
                        self.process.terminate()
                    self.process.join(timeout=.5)
            finally:
                try:
                    for channel in self.channels:
                        channel.cancel_join_thread()
                        channel.close()
                finally:
                    self.finished.set()

    def is_alive(self):
        return (self.started.is_set() and not self.closed.is_set()
                and self.error is None and self.process.is_alive())

    @property
    def exitcode(self):
        if self.started.is_set():
            return -1 if self.error is not None else self.process.exitcode
        return None

    def close(self):
        self.closed.set()
