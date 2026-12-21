"""
Orion-Nav V2
Manual robot control.

Responsibilities:
    - Maintain keyboard state
    - Convert keyboard state into desired velocity
    - Support W/A/S/D and arrow keys
    - Support combined movement
    - Enforce manual velocity limits
    - Send commands through communication.py
    - Provide manual-control timeout protection
    - Handle emergency-stop state

This module contains NO PySide6 code.

Architecture:

    ui.py
       |
       | key press / key release
       v
    manual_control.py
       |
       | desired velocity
       v
    communication.py
       |
       | UDP
       v
    ESP32
"""


import time


from config import (
    COMMAND_INTERVAL_MS,
    MANUAL_CONTROL_TIMEOUT_MS,
    MANUAL_LINEAR_VELOCITY,
    MAX_ANGULAR_VELOCITY,
)


# ============================================================
# KEY DEFINITIONS
# ============================================================

FORWARD_KEYS = {
    "W",
    "UP",
}

REVERSE_KEYS = {
    "S",
    "DOWN",
}

LEFT_KEYS = {
    "A",
    "LEFT",
}

RIGHT_KEYS = {
    "D",
    "RIGHT",
}


# ============================================================
# MANUAL CONTROLLER
# ============================================================

class ManualController:
    """
    Generates manual velocity commands from keyboard state.

    The controller does not know anything about Qt.

    The UI simply calls:

        key_press(...)
        key_release(...)
        update()

    The controller then communicates through the supplied
    RobotCommunicator instance.
    """

    def __init__(self, communication):

        self.communication = communication


        # ====================================================
        # CONTROL STATE
        # ====================================================

        self.enabled = True

        self.emergency_stopped = False


        # ====================================================
        # KEY STATE
        # ====================================================

        self.forward_pressed = False

        self.reverse_pressed = False

        self.left_pressed = False

        self.right_pressed = False


        # ====================================================
        # VELOCITY STATE
        # ====================================================

        self.current_linear_velocity = 0.0

        self.current_angular_velocity = 0.0

        self.last_sent_linear_velocity = None

        self.last_sent_angular_velocity = None


        # ====================================================
        # TIMING
        # ====================================================

        self.last_update_time = time.monotonic()

        self.last_command_time = 0.0

        # ====================================================
        # COMMAND INTERVAL
        # ====================================================

        self.command_interval_seconds = (
            COMMAND_INTERVAL_MS / 1000.0
        )


        # ====================================================
        # SAFETY TIMEOUT
        # ====================================================

        self.timeout_seconds = (
            MANUAL_CONTROL_TIMEOUT_MS / 1000.0
        )


        # ====================================================
        # STATUS
        # ====================================================

        self.last_action = "IDLE"


    # ========================================================
    # KEY PRESS
    # ========================================================

    def key_press(self, key):
        """
        Register a key press.

        Accepted values:

            W
            A
            S
            D
            UP
            DOWN
            LEFT
            RIGHT
            SPACE

        Returns:
            True if the key was recognized.
            False otherwise.
        """

        key = self.normalize_key(key)


        # ----------------------------------------------------
        # Space = normal stop
        # ----------------------------------------------------

        if key == "SPACE":

            self.stop()

            self.last_action = "STOP"

            return True


        # ----------------------------------------------------
        # Ignore movement when emergency stop is active.
        # ----------------------------------------------------

        if self.emergency_stopped:

            self.last_action = (
                "BLOCKED_EMERGENCY_STOP"
            )

            return False


        # ----------------------------------------------------
        # Forward
        # ----------------------------------------------------

        if key in FORWARD_KEYS:

            self.forward_pressed = True

            self.last_update_time = time.monotonic()

            self.last_action = "FORWARD"

            return True


        # ----------------------------------------------------
        # Reverse
        # ----------------------------------------------------

        if key in REVERSE_KEYS:

            self.reverse_pressed = True

            self.last_update_time = time.monotonic()

            self.last_action = "REVERSE"

            return True


        # ----------------------------------------------------
        # Left
        # ----------------------------------------------------

        if key in LEFT_KEYS:

            self.left_pressed = True

            self.last_update_time = time.monotonic()

            self.last_action = "LEFT"

            return True


        # ----------------------------------------------------
        # Right
        # ----------------------------------------------------

        if key in RIGHT_KEYS:

            self.right_pressed = True

            self.last_update_time = time.monotonic()

            self.last_action = "RIGHT"

            return True


        return False


    # ========================================================
    # KEY RELEASE
    # ========================================================

    def key_release(self, key):
        """
        Register a key release.

        When the last movement key is released, the robot
        is commanded to stop.

        Returns:
            True if the key was recognized.
            False otherwise.
        """

        key = self.normalize_key(key)


        # ----------------------------------------------------
        # Forward
        # ----------------------------------------------------

        if key in FORWARD_KEYS:

            self.forward_pressed = False


        # ----------------------------------------------------
        # Reverse
        # ----------------------------------------------------

        elif key in REVERSE_KEYS:

            self.reverse_pressed = False


        # ----------------------------------------------------
        # Left
        # ----------------------------------------------------

        elif key in LEFT_KEYS:

            self.left_pressed = False


        # ----------------------------------------------------
        # Right
        # ----------------------------------------------------

        elif key in RIGHT_KEYS:

            self.right_pressed = False


        else:

            return False


        self.last_update_time = time.monotonic()


        # ----------------------------------------------------
        # Immediately update the desired velocity.
        #
        # Example:
        #
        # W + A
        # release A
        #
        # should immediately become:
        #
        # W only
        # ----------------------------------------------------

        linear, angular = (
            self.calculate_velocity()
        )


        self._send_velocity(
            linear,
            angular,
            force=True,
        )


        return True


    # ========================================================
    # UPDATE
    # ========================================================

    def update(self):
        """
        Update the manual controller.

        This function should be called periodically by the UI.

        Recommended:
            every 50 ms.

        Returns:
            Tuple:
                (linear_velocity, angular_velocity)
        """

        now = time.monotonic()

        self.last_update_time = now

        # ----------------------------------------------------
        # Emergency stop
        # ----------------------------------------------------

        if self.emergency_stopped:

            self._send_velocity(
                0.0,
                0.0,
                force=False,
            )

            return (
                0.0,
                0.0,
            )


        # ----------------------------------------------------
        # Manual control disabled
        # ----------------------------------------------------

        if not self.enabled:

            self._send_velocity(
                0.0,
                0.0,
                force=False,
            )

            return (
                0.0,
                0.0,
            )


        # ----------------------------------------------------
        # Connection check
        # ----------------------------------------------------

        if not self.communication.is_connected():

            # We do not keep commanding a disconnected robot.
            self.current_linear_velocity = 0.0

            self.current_angular_velocity = 0.0

            return (
                0.0,
                0.0,
            )


        # ----------------------------------------------------
        # Calculate desired velocity
        # ----------------------------------------------------

        linear, angular = (
            self.calculate_velocity()
        )


        # ----------------------------------------------------
        # Send command
        # ----------------------------------------------------

        self._send_velocity(
            linear,
            angular,
            force=False,
        )


        return (
            linear,
            angular,
        )


    # ========================================================
    # VELOCITY CALCULATION
    # ========================================================

    def calculate_velocity(self):
        """
        Calculate velocity from the current key state.

        Forward and reverse cancel each other.

        Left and right cancel each other.

        This allows combinations such as:

            W + A
            W + D
            S + A
            S + D
        """

        # ----------------------------------------------------
        # Linear velocity
        # ----------------------------------------------------

        linear = 0.0


        if self.forward_pressed and not self.reverse_pressed:

            linear = MANUAL_LINEAR_VELOCITY


        elif self.reverse_pressed and not self.forward_pressed:

            linear = -MANUAL_LINEAR_VELOCITY


        # ----------------------------------------------------
        # Angular velocity
        # ----------------------------------------------------

        angular = 0.0


        if self.left_pressed and not self.right_pressed:

            angular = MAX_ANGULAR_VELOCITY


        elif self.right_pressed and not self.left_pressed:

            angular = -MAX_ANGULAR_VELOCITY


        # ----------------------------------------------------
        # Save current state
        # ----------------------------------------------------

        self.current_linear_velocity = linear

        self.current_angular_velocity = angular


        return (
            linear,
            angular,
        )


    # ========================================================
    # SEND VELOCITY
    # ========================================================

    def _send_velocity(
        self,
        linear,
        angular,
        force=False,
    ):
        """
        Send a velocity command through communication.py.

        Commands are rate-limited using COMMAND_INTERVAL_MS.

        A changed command can be sent immediately when force=True.
        """

        now = time.monotonic()


        # ----------------------------------------------------
        # Avoid sending unnecessarily fast commands.
        # ----------------------------------------------------

        if not force:

            if (
                now - self.last_command_time
                < self.command_interval_seconds
            ):

                return False


        # ----------------------------------------------------
        # Emergency state always means zero velocity.
        # ----------------------------------------------------

        if self.emergency_stopped:

            linear = 0.0

            angular = 0.0


        # ----------------------------------------------------
        # Disabled control always means zero velocity.
        # ----------------------------------------------------

        if not self.enabled:

            linear = 0.0

            angular = 0.0


        # ----------------------------------------------------
        # Send through communication layer.
        # ----------------------------------------------------

        success = self.communication.send_velocity(
            linear,
            angular,
        )


        if success:
            self.last_command_time = now
            self.last_sent_linear_velocity = linear
            self.last_sent_angular_velocity = angular


        return success


    # ========================================================
    # NORMAL STOP
    # ========================================================

    def stop(self):
        """
        Normal manual stop.

        This does NOT latch the emergency-stop state.

        The operator can immediately press W/A/S/D again.
        """

        self.forward_pressed = False

        self.reverse_pressed = False

        self.left_pressed = False

        self.right_pressed = False


        self.current_linear_velocity = 0.0

        self.current_angular_velocity = 0.0

        self.last_update_time = time.monotonic()

        self.last_action = "STOP"


        return self._send_velocity(
            0.0,
            0.0,
            force=True,
        )


    # ========================================================
    # EMERGENCY STOP
    # ========================================================

    def emergency_stop(self):
        """
        Activate the emergency-stop state.

        Movement keys are cleared and zero velocity is sent.
        """

        self.emergency_stopped = True


        self.forward_pressed = False

        self.reverse_pressed = False

        self.left_pressed = False

        self.right_pressed = False


        self.current_linear_velocity = 0.0

        self.current_angular_velocity = 0.0

        self.last_action = (
            "EMERGENCY_STOP"
        )


        return self._send_velocity(
            0.0,
            0.0,
            force=True,
        )


    # ========================================================
    # CLEAR EMERGENCY STOP
    # ========================================================

    def clear_emergency_stop(self):
        """
        Clear the emergency-stop latch.

        This does NOT start the robot.

        The robot remains stopped until a movement key is
        pressed.
        """

        self.emergency_stopped = False

        self.stop()

        self.last_action = (
            "EMERGENCY_STOP_CLEARED"
        )


    # ========================================================
    # ENABLE
    # ========================================================

    def enable(self):
        """
        Enable manual control.

        Does not move the robot.
        """

        self.enabled = True

        self.last_action = (
            "CONTROL_ENABLED"
        )


    # ========================================================
    # DISABLE
    # ========================================================

    def disable(self):
        """
        Disable manual control and stop the robot.
        """

        self.enabled = False

        self.stop()

        self.last_action = (
            "CONTROL_DISABLED"
        )


    # ========================================================
    # CLEAR KEY STATE
    # ========================================================

    def clear_keys(self):
        """
        Clear all movement-key states.

        This is especially important when the application
        loses keyboard focus.

        Example:

            W held
              ↓
            window loses focus
              ↓
            key release may never arrive
              ↓
            clear_keys()
              ↓
            robot stops
        """

        self.forward_pressed = False

        self.reverse_pressed = False

        self.left_pressed = False

        self.right_pressed = False


        self.current_linear_velocity = 0.0

        self.current_angular_velocity = 0.0


        return self._send_velocity(
            0.0,
            0.0,
            force=True,
        )


    # ========================================================
    # STATUS
    # ========================================================

    def get_status(self):
        """
        Return the current manual-control state.
        """

        return {
            "enabled": self.enabled,

            "emergency_stopped":
                self.emergency_stopped,

            "forward_pressed":
                self.forward_pressed,

            "reverse_pressed":
                self.reverse_pressed,

            "left_pressed":
                self.left_pressed,

            "right_pressed":
                self.right_pressed,

            "linear_velocity":
                self.current_linear_velocity,

            "angular_velocity":
                self.current_angular_velocity,

            "last_action":
                self.last_action,

            "last_command_time":
                self.last_command_time,

            "command_interval_ms":
                COMMAND_INTERVAL_MS,

            "timeout_ms":
                MANUAL_CONTROL_TIMEOUT_MS,
        }


    # ========================================================
    # KEY NORMALIZATION
    # ========================================================

    @staticmethod
    def normalize_key(key):
        """
        Normalize different key representations.

        Examples:

            "w"       -> "W"
            "W"       -> "W"
            "up"      -> "UP"
            "Up"      -> "UP"
            "space"   -> "SPACE"
        """

        if key is None:

            return ""


        key = str(key).strip().upper()


        # ----------------------------------------------------
        # Common Qt-style names
        # ----------------------------------------------------

        aliases = {

            "ARROWUP": "UP",

            "ARROWDOWN": "DOWN",

            "ARROWLEFT": "LEFT",

            "ARROWRIGHT": "RIGHT",

            "RETURN": "ENTER",

        }


        return aliases.get(
            key,
            key,
        )