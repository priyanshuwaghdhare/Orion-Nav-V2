"""Short-lived joystick ownership on the ground station's Qt thread."""

from collections import deque
import math
import time

from PySide6.QtWidgets import QApplication

from config import MANUAL_LINEAR_VELOCITY, MAX_ANGULAR_VELOCITY


class PhoneManualDrive:
    LEASE_SECONDS = 0.35

    def __init__(self, window):
        self.window = window
        self.gesture = None
        self.retired = deque(maxlen=32)
        self.deadline = 0.0
        self.rearm_at = 0.0
        self.sequence = 0
        self.velocity = (0.0, 0.0)

    def _available(self):
        window = self.window
        manual = window.manual_controller
        return (window.current_mode == "MANUAL" and manual is not None
                and manual.enabled and not manual.emergency_stopped
                and window.communication is not None and window.communication.is_connected()
                and not window.planning_active and not window.mission_manager.active
                and not window.localization_process_active and not window.map_manager.mapping_active
                and not any((manual.forward_pressed, manual.reverse_pressed,
                             manual.left_pressed, manual.right_pressed))
                and QApplication.activeModalWidget() is None)

    def cancel(self, *, inhibit=False):
        if inhibit:
            self.rearm_at = time.monotonic() + 2 * self.LEASE_SECONDS
        if self.gesture is None:
            return
        self.retired.append(self.gesture)
        self.gesture = None
        self.velocity = (0.0, 0.0)
        manual = self.window.manual_controller
        if manual is not None and self.window.current_mode == "MANUAL":
            manual.current_linear_velocity = 0.0
            manual.current_angular_velocity = 0.0
            manual._send_velocity(0.0, 0.0, force=True)

    def _expire(self, now):
        if self.gesture is not None and (now >= self.deadline or not self._available()):
            self.cancel()

    @staticmethod
    def _axis(value):
        if type(value) not in (int, float) or not -1 <= value <= 1:
            raise ValueError("Invalid joystick axis.")
        return float(value)

    def command(self, command):
        now = time.monotonic()
        operation = command["op"]
        gesture = command.get("gesture")
        if (not isinstance(gesture, str) or len(gesture) != 32
                or any(char not in "0123456789abcdef" for char in gesture)):
            raise ValueError("Invalid joystick gesture.")
        self._expire(now)
        if operation == "manual_release":
            if self.gesture == gesture:
                self.cancel()
            elif gesture not in self.retired:
                self.retired.append(gesture)
            return {"released": True}

        if operation == "manual_begin":
            if gesture in self.retired:
                raise PermissionError("Joystick stopped. Release and hold again.")
            if now < self.rearm_at or not self._available():
                raise PermissionError("Use Manual mode on the laptop with the robot connected and idle.")
            if self.gesture is not None:
                raise PermissionError("Another joystick is active. Release and try again.")
            self.gesture = gesture
            self.sequence = 0
            self.deadline = now + self.LEASE_SECONDS
            return {"active": True}

        if operation != "manual_drive":
            raise ValueError("Unknown joystick action.")
        if self.gesture != gesture:
            raise PermissionError("Joystick stopped. Release and hold again.")
        sequence = command.get("sequence")
        if type(sequence) is not int or not self.sequence < sequence <= 2**31 - 1:
            raise ValueError("Invalid joystick sequence.")
        forward = self._axis(command.get("forward"))
        turn = self._axis(command.get("turn"))
        scale = max(1.0, math.hypot(forward, turn))
        self.velocity = (MANUAL_LINEAR_VELOCITY * forward / scale,
                         MAX_ANGULAR_VELOCITY * turn / scale)
        self.sequence = sequence
        self.deadline = now + self.LEASE_SECONDS
        return {"active": True}

    def tick(self):
        """Return the phone command when it owns this manual-control tick."""
        self._expire(time.monotonic())
        if self.gesture is None:
            return None
        linear, angular = self.velocity
        manual = self.window.manual_controller
        was_moving = manual.current_linear_velocity != 0.0 or manual.current_angular_velocity != 0.0
        force = was_moving and self.velocity == (0.0, 0.0)
        manual.current_linear_velocity = linear
        manual.current_angular_velocity = angular
        manual._send_velocity(linear, angular, force=force)
        return self.velocity
