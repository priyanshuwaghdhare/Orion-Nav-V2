"""Waypoint mission sequencing with optional repetition. No Qt dependencies."""

from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class MissionStep:
    waypoint_id: int
    priority: int
    dwell_seconds: int
    x: float
    y: float
    heading_deg: float


class MissionManager:
    """Owns mission order, waypoint dwell timers and deferred return to Home."""

    def __init__(self, clock=None):
        self.clock = clock or time.monotonic
        self.cancel()

    def cancel(self):
        self.steps = ()
        self.index = -1
        self.state = 'IDLE'
        self.wait_until = None
        self.low_battery_pending = False
        self.loop_enabled = False
        self.completed_cycles = 0
        self.repeat_count = 1
        self.voice_started = False

    def start(self, steps, loop=False, *, repeat_count=1):
        if type(repeat_count) is not int or repeat_count < 1:
            raise ValueError("Mission cycles must be a positive whole number.")
        if self.state in ('NAVIGATING', 'WAITING', 'RETURNING_HOME'):
            raise ValueError('Stop the current mission before starting another.')
        steps = tuple(sorted(steps, key=lambda step: step.priority))
        if len(steps) < 2 or len({step.priority for step in steps}) != len(steps):
            raise ValueError('At least two waypoints with unique priorities are required.')
        if len({step.waypoint_id for step in steps}) != len(steps):
            raise ValueError('Each waypoint can only appear once in a mission.')
        if any(step.dwell_seconds < 0 or not all(math.isfinite(v) for v in
                   (step.x, step.y, step.heading_deg)) for step in steps):
            raise ValueError('Mission contains an invalid waypoint or stop duration.')
        self.cancel()
        self.steps = steps
        self.loop_enabled = bool(loop)
        self.repeat_count = repeat_count
        self.index = 0
        self.state = 'NAVIGATING'
        return ('waypoint', self.steps[0])

    @property
    def active(self):
        return self.state in ('NAVIGATING', 'WAITING', 'RETURNING_HOME')

    def request_home_after_current(self):
        if not self.active or self.low_battery_pending:
            return False
        self.low_battery_pending = True
        if self.state == 'WAITING':
            self.state = 'RETURNING_HOME'
            self.wait_until = None
        return True

    def reached(self):
        if self.state == 'RETURNING_HOME':
            self.state = 'FINISHED'
            return ('finished_home', None)
        if self.state != 'NAVIGATING':
            return None
        if self.low_battery_pending:
            self.state = 'RETURNING_HOME'
            return ('home', None)
        self.wait_until = self.clock() + self.steps[self.index].dwell_seconds
        self.state = 'WAITING'
        return ('waiting', self.steps[self.index].dwell_seconds)

    def tick(self):
        if self.state == 'RETURNING_HOME' and self.low_battery_pending and self.wait_until is None:
            # The UI only calls this after a dwell was interrupted. On ordinary
            # Home navigation no additional command is generated.
            return None
        if self.state != 'WAITING' or self.clock() < self.wait_until:
            return None
        if self.low_battery_pending:
            self.state = 'RETURNING_HOME'
            return ('home', None)
        self.index += 1
        if self.index >= len(self.steps):
            self.completed_cycles += 1
            if self.loop_enabled or self.completed_cycles < self.repeat_count:
                self.index = 0
            else:
                self.state = 'FINISHED'
                return ('finished', None)
        self.state = 'NAVIGATING'
        return ('waypoint', self.steps[self.index])

    def finish_waiting_for_home(self):
        """Return a single dispatch when a low-battery event interrupts dwell."""
        if self.state == 'RETURNING_HOME' and self.low_battery_pending:
            return ('home', None)
        return None
