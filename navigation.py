"""
Orion-Nav V2
Navigation / odometry layer.

Responsibilities:
    - Convert cumulative wheel encoder counts into distance.
    - Maintain robot odometry pose X, Y, heading.
    - Use the ESP32 IMU heading for orientation.
    - Keep a short timestamped pose history for future LiDAR
      motion compensation.
    - Provide a clean robotics API to the UI and future
      localization/mapping modules.

Coordinate convention:
    +X = robot forward at heading 0°
    +Y = robot left
    +theta = counter-clockwise

This module contains NO UI code.
This module does NOT perform SLAM or localization.
"""

import math
from bisect import bisect_right
import time
from dataclasses import dataclass
from typing import Optional

from config import (
    WHEEL_DIAMETER_M,
    TRACK_WIDTH_M,
    LEFT_COUNTS_PER_REV,
    RIGHT_COUNTS_PER_REV,
)


# ============================================================
# ROBOT POSE
# ============================================================

@dataclass(frozen=True)
class RobotPose:
    """Robot pose. x/y are meters; theta is radians."""

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0


# ============================================================
# TIMESTAMPED POSE
# ============================================================

@dataclass(frozen=True)
class TimedPose:
    """Pose associated with a time.monotonic() timestamp."""

    timestamp: float
    pose: RobotPose


# ============================================================
# NAVIGATION
# ============================================================

class Navigation:
    """
    Differential-drive odometry.

    Encoders determine translation.
    IMU yaw determines orientation.

    The first telemetry sample establishes the encoder and
    IMU references and therefore produces zero movement.
    """

    def __init__(self) -> None:

        # ----------------------------------------------------
        # Hardware parameters
        # ----------------------------------------------------

        self.wheel_diameter_m = float(
            WHEEL_DIAMETER_M
        )

        self.track_width_m = float(
            TRACK_WIDTH_M
        )

        self.left_counts_per_rev = float(
            LEFT_COUNTS_PER_REV
        )

        self.right_counts_per_rev = float(
            RIGHT_COUNTS_PER_REV
        )

        # ----------------------------------------------------
        # Derived wheel calibration
        # ----------------------------------------------------

        self.wheel_circumference_m = (
            math.pi
            * self.wheel_diameter_m
        )

        self.left_meters_per_tick = (
            self.wheel_circumference_m
            / self.left_counts_per_rev
        )

        self.right_meters_per_tick = (
            self.wheel_circumference_m
            / self.right_counts_per_rev
        )

        # ----------------------------------------------------
        # ODOMETRY POSE
        #
        # Produced only from encoder + IMU motion.
        # This pose is allowed to drift.
        # ----------------------------------------------------

        self.odom_pose = RobotPose()

        # ----------------------------------------------------
        # MAP POSE
        #
        # Authoritative global pose. LiDAR localization
        # establishes/corrects this through MAP -> ODOM.
        # ----------------------------------------------------

        self.map_pose = RobotPose()

        # ----------------------------------------------------
        # MAP -> ODOM TRANSFORM
        # ----------------------------------------------------

        self.map_to_odom_x = 0.0
        self.map_to_odom_y = 0.0
        self.map_to_odom_theta = 0.0

        # ----------------------------------------------------
        # Sensor reference state
        # ----------------------------------------------------

        self._previous_left_ticks: Optional[int] = None
        self._previous_right_ticks: Optional[int] = None

        self._imu_reference_deg: Optional[float] = None
        self._previous_heading_rad = 0.0

        # ----------------------------------------------------
        # Latest sensor values
        # ----------------------------------------------------

        self.last_left_ticks = 0
        self.last_right_ticks = 0

        self.last_raw_imu_yaw_deg = 0.0
        self.last_heading_deg = 0.0

        # ----------------------------------------------------
        # Latest motion
        # ----------------------------------------------------

        self.last_delta_left_m = 0.0
        self.last_delta_right_m = 0.0
        self.last_delta_distance_m = 0.0
        self.last_delta_heading_rad = 0.0

        # ----------------------------------------------------
        # Distance statistics
        # ----------------------------------------------------

        self.total_left_distance_m = 0.0
        self.total_right_distance_m = 0.0
        self.total_distance_m = 0.0

        self.update_count = 0

        # ----------------------------------------------------
        # Timestamped pose history
        #
        # LiDAR and navigation both use time.monotonic().
        # ----------------------------------------------------

        self.pose_history: list[TimedPose] = []

        self.pose_history_duration_s = 5.0
        self.pose_history_max_entries = 500

        # ----------------------------------------------------
        # Latest navigation timestamp
        #
        # This is the synchronized monotonic timestamp of
        # the most recently processed telemetry sample.
        # ----------------------------------------------------

        self.last_update_timestamp: Optional[float] = None

        self.initialized = False

    # ========================================================
    # RESET
    # ========================================================

    def reset(
        self,
        x_m: float = 0.0,
        y_m: float = 0.0,
        heading_deg: float = 0.0,
    ) -> None:
        """
        Reset the navigation coordinate frame.

        The next telemetry sample establishes the current
        encoder counts and IMU heading as the new sensor
        reference.
        """

        heading_rad = math.radians(
            self.normalize_angle_degrees(
                float(heading_deg)
            )
        )

        self.odom_pose = RobotPose()

        self.map_pose = RobotPose(
            x=float(x_m),
            y=float(y_m),
            theta=heading_rad,
        )

        self.map_to_odom_x = float(x_m)
        self.map_to_odom_y = float(y_m)
        self.map_to_odom_theta = heading_rad

        self._previous_left_ticks = None
        self._previous_right_ticks = None
        self._imu_reference_deg = None

        self._previous_heading_rad = 0.0

        self.last_left_ticks = 0
        self.last_right_ticks = 0
        self.last_raw_imu_yaw_deg = 0.0
        self.last_heading_deg = float(heading_deg)

        self.last_delta_left_m = 0.0
        self.last_delta_right_m = 0.0
        self.last_delta_distance_m = 0.0
        self.last_delta_heading_rad = 0.0

        self.total_left_distance_m = 0.0
        self.total_right_distance_m = 0.0
        self.total_distance_m = 0.0

        self.update_count = 0
        self.pose_history.clear()

        self.last_update_timestamp = None

        self.initialized = False

    # ========================================================
    # UPDATE
    # ========================================================

    def update(
        self,
        left_ticks: int,
        right_ticks: int,
        imu_yaw_deg: float,
        timestamp: Optional[float] = None,
    ) -> RobotPose:
        """
        Process one telemetry sample.

        Parameters:
            left_ticks:
                Cumulative left encoder count.

            right_ticks:
                Cumulative right encoder count.

            imu_yaw_deg:
                ESP32 heading in degrees.

            timestamp:
                Optional time.monotonic() timestamp.

        Returns:
            Current RobotPose snapshot.
        """

        left_ticks = int(left_ticks)
        right_ticks = int(right_ticks)
        imu_yaw_deg = float(imu_yaw_deg)

        if timestamp is None:
            timestamp = time.monotonic()
        else:
            timestamp = float(timestamp)

        self.last_update_timestamp = timestamp

        # ----------------------------------------------------
        # First sample establishes references.
        # ----------------------------------------------------

        if (
            self._previous_left_ticks is None
            or self._previous_right_ticks is None
            or self._imu_reference_deg is None
        ):

            self._previous_left_ticks = left_ticks
            self._previous_right_ticks = right_ticks
            self._imu_reference_deg = imu_yaw_deg

            self.last_left_ticks = left_ticks
            self.last_right_ticks = right_ticks
            self.last_raw_imu_yaw_deg = imu_yaw_deg

            self.last_heading_deg = (
                math.degrees(self.map_pose.theta)
            )

            self._previous_heading_rad = self.odom_pose.theta
            self.initialized = True

            self._record_pose(timestamp)

            return self.get_pose()

        # ----------------------------------------------------
        # Encoder deltas
        # ----------------------------------------------------

        delta_left_ticks = (
            left_ticks
            -
            self._previous_left_ticks
        )

        delta_right_ticks = (
            right_ticks
            -
            self._previous_right_ticks
        )

        self._previous_left_ticks = left_ticks
        self._previous_right_ticks = right_ticks

        # ----------------------------------------------------
        # Tick -> meter conversion
        # ----------------------------------------------------

        delta_left_m = (
            delta_left_ticks
            * self.left_meters_per_tick
        )

        delta_right_m = (
            delta_right_ticks
            * self.right_meters_per_tick
        )

        # ----------------------------------------------------
        # Center displacement
        # ----------------------------------------------------

        delta_distance_m = (
            delta_left_m
            +
            delta_right_m
        ) / 2.0

        # ----------------------------------------------------
        # IMU heading relative to navigation start
        # ----------------------------------------------------

        relative_heading_deg = (
            imu_yaw_deg
            -
            self._imu_reference_deg
        )

        relative_heading_deg = (
            self.normalize_angle_degrees(
                relative_heading_deg
            )
        )

        current_heading_rad = math.radians(
            relative_heading_deg
        )

        # ----------------------------------------------------
        # Heading change
        # ----------------------------------------------------

        delta_heading_rad = self.normalize_angle(
            current_heading_rad
            -
            self._previous_heading_rad
        )

        # ----------------------------------------------------
        # Midpoint heading
        #
        # This improves curved-motion integration.
        # ----------------------------------------------------

        midpoint_heading_rad = (
            self._previous_heading_rad
            +
            0.5 * delta_heading_rad
        )

        # ----------------------------------------------------
        # Position update
        #
        # +X = forward
        # +Y = left
        # ----------------------------------------------------

        self.odom_pose = RobotPose(
            x=(
                self.odom_pose.x
                +
                delta_distance_m
                * math.cos(midpoint_heading_rad)
            ),
            y=(
                self.odom_pose.y
                +
                delta_distance_m
                * math.sin(midpoint_heading_rad)
            ),
            theta=self.normalize_angle(
                current_heading_rad
            ),
        )

        self._update_map_pose_from_odom()

        # ----------------------------------------------------
        # Save state
        # ----------------------------------------------------

        self._previous_heading_rad = current_heading_rad

        self.last_left_ticks = left_ticks
        self.last_right_ticks = right_ticks
        self.last_raw_imu_yaw_deg = imu_yaw_deg
        self.last_heading_deg = relative_heading_deg

        self.last_delta_left_m = delta_left_m
        self.last_delta_right_m = delta_right_m
        self.last_delta_distance_m = delta_distance_m
        self.last_delta_heading_rad = delta_heading_rad

        self.total_left_distance_m += abs(delta_left_m)
        self.total_right_distance_m += abs(delta_right_m)
        self.total_distance_m += abs(delta_distance_m)

        self.update_count += 1

        self._record_pose(timestamp)

        return self.get_pose()

    # ========================================================
    # RECORD POSE
    # ========================================================

    def _record_pose(
        self,
        timestamp: float,
    ) -> None:

        self.pose_history.append(
            TimedPose(
                timestamp=float(timestamp),
                pose=self.get_odom_pose(),
            )
        )

        cutoff = (
            float(timestamp)
            -
            self.pose_history_duration_s
        )

        while (
            len(self.pose_history) > 1
            and
            self.pose_history[0].timestamp < cutoff
        ):

            self.pose_history.pop(0)

        if (
            len(self.pose_history)
            >
            self.pose_history_max_entries
        ):

            excess = (
                len(self.pose_history)
                -
                self.pose_history_max_entries
            )

            del self.pose_history[:excess]

    # ========================================================
    # GET POSE
    # ========================================================

    def get_pose(self) -> RobotPose:
        """Return the authoritative global MAP pose."""

        return RobotPose(
            x=self.map_pose.x,
            y=self.map_pose.y,
            theta=self.map_pose.theta,
        )

    # ========================================================
    # GET ODOMETRY POSE
    # ========================================================

    def get_odom_pose(self) -> RobotPose:
        """Return the current local odometry pose."""

        return RobotPose(
            x=self.odom_pose.x,
            y=self.odom_pose.y,
            theta=self.odom_pose.theta,
        )

    # ========================================================
    # GET MAP POSE
    # ========================================================

    def get_map_pose(self) -> RobotPose:
        """Return the authoritative global MAP pose."""

        return RobotPose(
            x=self.map_pose.x,
            y=self.map_pose.y,
            theta=self.map_pose.theta,
        )

    # ========================================================
    # UPDATE MAP POSE FROM ODOM
    # ========================================================

    def _update_map_pose_from_odom(self) -> None:
        """Convert the current ODOM pose into MAP coordinates."""

        cos_theta = math.cos(self.map_to_odom_theta)
        sin_theta = math.sin(self.map_to_odom_theta)

        self.map_pose = RobotPose(
            x=(
                self.map_to_odom_x
                + cos_theta * self.odom_pose.x
                - sin_theta * self.odom_pose.y
            ),
            y=(
                self.map_to_odom_y
                + sin_theta * self.odom_pose.x
                + cos_theta * self.odom_pose.y
            ),
            theta=self.normalize_angle(
                self.map_to_odom_theta
                + self.odom_pose.theta
            ),
        )

    # ========================================================
    # SET GLOBAL MAP POSE
    # ========================================================

    def set_map_pose(
        self,
        x_m: float,
        y_m: float,
        heading_deg: float,
    ) -> None:
        """
        Anchor the current ODOM pose to a global LiDAR pose.
        """

        target_x = float(x_m)
        target_y = float(y_m)

        target_theta = math.radians(
            self.normalize_angle_degrees(
                float(heading_deg)
            )
        )

        odom_x = self.odom_pose.x
        odom_y = self.odom_pose.y
        odom_theta = self.odom_pose.theta

        self.map_to_odom_theta = self.normalize_angle(
            target_theta - odom_theta
        )

        cos_theta = math.cos(self.map_to_odom_theta)
        sin_theta = math.sin(self.map_to_odom_theta)

        self.map_to_odom_x = (
            target_x
            - (
                cos_theta * odom_x
                - sin_theta * odom_y
            )
        )

        self.map_to_odom_y = (
            target_y
            - (
                sin_theta * odom_x
                + cos_theta * odom_y
            )
        )

        self._update_map_pose_from_odom()

    # ========================================================
    # SET MAP POSE AT HISTORICAL ODOM POSE
    # ========================================================

    def set_map_pose_at_odom_pose(
        self,
        x_m: float,
        y_m: float,
        heading_deg: float,
        odom_pose: RobotPose,
    ) -> None:
        """
        Anchor a historical ODOM pose to a global LiDAR pose.

        Unlike set_map_pose(), this function does NOT use the
        current odom_pose.

        This is required for delayed LiDAR localization results,
        because a LiDAR scan represents the robot at the scan
        timestamp, not when the worker finishes processing it.
        """

        target_x = float(x_m)
        target_y = float(y_m)

        target_theta = math.radians(
            self.normalize_angle_degrees(
                float(heading_deg)
            )
        )

        odom_x = float(odom_pose.x)
        odom_y = float(odom_pose.y)
        odom_theta = float(odom_pose.theta)

        # ----------------------------------------------------
        # Calculate MAP -> ODOM rotation.
        # ----------------------------------------------------

        self.map_to_odom_theta = self.normalize_angle(
            target_theta - odom_theta
        )

        cos_theta = math.cos(
            self.map_to_odom_theta
        )

        sin_theta = math.sin(
            self.map_to_odom_theta
        )

        # ----------------------------------------------------
        # Calculate MAP -> ODOM translation.
        #
        # We want:
        #
        #     historical ODOM pose
        #             ↓
        #     target LiDAR MAP pose
        #
        # ----------------------------------------------------

        self.map_to_odom_x = (
            target_x
            - (
                cos_theta * odom_x
                - sin_theta * odom_y
            )
        )

        self.map_to_odom_y = (
            target_y
            - (
                sin_theta * odom_x
                + cos_theta * odom_y
            )
        )

        # ----------------------------------------------------
        # Recalculate CURRENT MAP pose using CURRENT ODOM.
        # ----------------------------------------------------

        self._update_map_pose_from_odom()

    # ========================================================
    # APPLY LiDAR CORRECTION AT HISTORICAL TIMESTAMP
    # ========================================================

    def apply_map_correction_at_time(
        self,
        lidar_x_m: float,
        lidar_y_m: float,
        lidar_heading_deg: float,
        timestamp: float,
        position_gain: float = 0.10,
        heading_gain: float = 0.0,
    ) -> None:
        """
        Apply a LiDAR global localization correction using
        the ODOM pose that existed when the LiDAR scan was taken.

        IMPORTANT:

            LiDAR localization is delayed because it runs in
            a background process.

            Therefore we must NOT compare the LiDAR result
            against the current ODOM pose.

            Instead:

                1. Recover ODOM at scan timestamp.
                2. Calculate the MAP->ODOM transform that would
                   place that historical ODOM pose at the LiDAR
                   global pose.
                3. Blend the current MAP->ODOM transform toward
                   that desired transform.
                4. Recalculate the CURRENT MAP pose from CURRENT
                   ODOM.

        This keeps MAP pose continuous while allowing LiDAR
        to slowly correct accumulated ODOM drift.
        """

        position_gain = max(
            0.0,
            min(
                1.0,
                float(position_gain),
            ),
        )

        heading_gain = max(
            0.0,
            min(
                1.0,
                float(heading_gain),
            ),
        )

        # ====================================================
        # GET ODOM POSE AT THE LiDAR SCAN TIMESTAMP
        # ====================================================

        odom_at_scan = (
            self.get_pose_at_time(
                timestamp
            )
        )

        # ====================================================
        # TARGET LiDAR GLOBAL POSE
        # ====================================================

        target_x = float(
            lidar_x_m
        )

        target_y = float(
            lidar_y_m
        )

        target_theta = math.radians(
            self.normalize_angle_degrees(
                float(lidar_heading_deg)
            )
        )

        # ====================================================
        # CALCULATE DESIRED MAP -> ODOM TRANSFORM
        # ====================================================

        desired_theta = self.normalize_angle(
            target_theta
            -
            odom_at_scan.theta
        )

        cos_theta = math.cos(
            desired_theta
        )

        sin_theta = math.sin(
            desired_theta
        )

        desired_x = (
            target_x
            -
            (
                cos_theta * odom_at_scan.x
                -
                sin_theta * odom_at_scan.y
            )
        )

        desired_y = (
            target_y
            -
            (
                sin_theta * odom_at_scan.x
                +
                cos_theta * odom_at_scan.y
            )
        )

        # ====================================================
        # BLEND MAP -> ODOM TRANSFORM
        # ====================================================

        self.map_to_odom_x += (
            desired_x
            -
            self.map_to_odom_x
        ) * position_gain

        self.map_to_odom_y += (
            desired_y
            -
            self.map_to_odom_y
        ) * position_gain

        theta_error = self.normalize_angle(
            desired_theta
            -
            self.map_to_odom_theta
        )

        self.map_to_odom_theta = (
            self.normalize_angle(
                self.map_to_odom_theta
                +
                theta_error * heading_gain
            )
        )

        # ====================================================
        # UPDATE CURRENT MAP POSE
        # ====================================================

        self._update_map_pose_from_odom()

    # ========================================================
    # APPLY MAP CORRECTION
    # ========================================================

    def apply_map_correction(
        self,
        correction_x_m: float,
        correction_y_m: float,
        correction_heading_deg: float,
        position_gain: float = 0.25,
        heading_gain: float = 0.0,
    ) -> None:
        """
        Apply a controlled LiDAR correction to the
        MAP/WORLD pose by updating MAP -> ODOM.

        The correction is expressed in MAP/WORLD coordinates.

        ODOM remains continuous.

        The MAP -> ODOM transform absorbs the
        localization correction.
        """

        position_gain = max(
            0.0,
            min(
                1.0,
                float(position_gain),
            ),
        )

        heading_gain = max(
            0.0,
            min(
                1.0,
                float(heading_gain),
            ),
        )

        # --------------------------------------------------------
        # Current authoritative MAP pose
        # --------------------------------------------------------

        current_pose = self.get_map_pose()

        # --------------------------------------------------------
        # Apply only a fraction of the LiDAR correction.
        #
        # IMPORTANT:
        #
        # The correction is already expressed in MAP coordinates.
        # Do NOT rotate correction_x/y by map_to_odom_theta.
        # --------------------------------------------------------

        corrected_x = (
            current_pose.x
            +
            float(correction_x_m)
            *
            position_gain
        )

        corrected_y = (
            current_pose.y
            +
            float(correction_y_m)
            *
            position_gain
        )

        correction_theta = math.radians(
            float(correction_heading_deg)
        )

        corrected_theta = self.normalize_angle(
            current_pose.theta
            +
            correction_theta
            *
            heading_gain
        )

        # --------------------------------------------------------
        # Re-anchor MAP -> ODOM so that the current ODOM pose
        # corresponds to the corrected MAP pose.
        # --------------------------------------------------------

        self.set_map_pose(
            corrected_x,
            corrected_y,
            math.degrees(corrected_theta),
        )

    # ========================================================
    # GET HEADING
    # ========================================================

    def get_heading_degrees(self) -> float:

        return math.degrees(
            self.map_pose.theta
        )

    # ========================================================
    # GET POSE AT TIME
    # ========================================================

    def get_pose_at_time(
        self,
        timestamp: float,
    ) -> RobotPose:
        """
        Interpolate the pose at a monotonic timestamp.

        This is intentionally included now because the next
        mapping stage will use LiDAR measurement timestamps.
        """

        if not self.pose_history:
            return self.get_pose()

        timestamp = float(timestamp)

        if (
            timestamp
            <=
            self.pose_history[0].timestamp
        ):

            return self.pose_history[0].pose

        if (
            timestamp
            >=
            self.pose_history[-1].timestamp
        ):

            return self.pose_history[-1].pose

        # UI telemetry ingestion keeps history chronological. Binary search
        # avoids scanning hundreds of poses for every point in a LiDAR scan.
        index = bisect_right(self.pose_history, timestamp,
                             key=lambda sample: sample.timestamp) - 1
        sample_a = self.pose_history[index]
        sample_b = self.pose_history[index + 1]

        duration = (
            sample_b.timestamp
            -
            sample_a.timestamp
        )

        if duration <= 0.0:
            return sample_a.pose

        ratio = (
            timestamp
            -
            sample_a.timestamp
        ) / duration

        x = (
            sample_a.pose.x
            +
            (
                sample_b.pose.x
                -
                sample_a.pose.x
            )
            * ratio
        )

        y = (
            sample_a.pose.y
            +
            (
                sample_b.pose.y
                -
                sample_a.pose.y
            )
            * ratio
        )

        theta_delta = self.normalize_angle(
            sample_b.pose.theta
            -
            sample_a.pose.theta
        )

        theta = self.normalize_angle(
            sample_a.pose.theta
            +
            theta_delta * ratio
        )

        return RobotPose(
            x=x,
            y=y,
            theta=theta,
        )

    def get_map_pose_at_time(
        self,
        timestamp: float,
    ) -> RobotPose:
        """
        Return the MAP/WORLD pose corresponding to
        a historical odometry timestamp.

        The stored MAP -> ODOM transform is applied
        to the historical ODOM pose.
        """

        odom_pose = self.get_pose_at_time(
            timestamp
        )

        cos_theta = math.cos(
            self.map_to_odom_theta
        )

        sin_theta = math.sin(
            self.map_to_odom_theta
        )

        map_x = (
            self.map_to_odom_x
            +
            cos_theta * odom_pose.x
            -
            sin_theta * odom_pose.y
        )

        map_y = (
            self.map_to_odom_y
            +
            sin_theta * odom_pose.x
            +
            cos_theta * odom_pose.y
        )

        map_theta = self.normalize_angle(
            self.map_to_odom_theta
            +
            odom_pose.theta
        )

        return RobotPose(
            x=map_x,
            y=map_y,
            theta=map_theta,
        )

    # ========================================================
    # REBASE SENSOR REFERENCES
    # ========================================================

    def rebase_sensors(
        self,
        left_ticks: int,
        right_ticks: int,
        imu_yaw_deg: float,
    ) -> None:
        """
        Reset sensor deltas without changing X/Y/theta.

        Useful if the ESP32 encoder counters are reset while
        the navigation coordinate frame should remain intact.
        """

        self._previous_left_ticks = int(left_ticks)
        self._previous_right_ticks = int(right_ticks)

        self._imu_reference_deg = float(imu_yaw_deg)
        self._previous_heading_rad = self.odom_pose.theta

        self.last_left_ticks = int(left_ticks)
        self.last_right_ticks = int(right_ticks)

        self.last_raw_imu_yaw_deg = float(imu_yaw_deg)
        self.last_heading_deg = self.get_heading_degrees()

        self.last_delta_left_m = 0.0
        self.last_delta_right_m = 0.0
        self.last_delta_distance_m = 0.0
        self.last_delta_heading_rad = 0.0

        self.initialized = True

    # ========================================================
    # DIAGNOSTICS
    # ========================================================

    def get_odometry_info(self) -> dict:

        return {
            "initialized": self.initialized,
            "last_update_timestamp": self.last_update_timestamp,
            "x_m": self.map_pose.x,
            "y_m": self.map_pose.y,
            "heading_deg": self.get_heading_degrees(),

            "odom_x_m": self.odom_pose.x,
            "odom_y_m": self.odom_pose.y,
            "odom_heading_deg": math.degrees(self.odom_pose.theta),

            "map_x_m": self.map_pose.x,
            "map_y_m": self.map_pose.y,
            "map_heading_deg": math.degrees(self.map_pose.theta),

            "map_to_odom_x_m": self.map_to_odom_x,
            "map_to_odom_y_m": self.map_to_odom_y,
            "map_to_odom_heading_deg": math.degrees(
                self.map_to_odom_theta
            ),
            "raw_imu_yaw_deg": self.last_raw_imu_yaw_deg,
            "imu_reference_deg": self._imu_reference_deg,
            "left_ticks": self.last_left_ticks,
            "right_ticks": self.last_right_ticks,
            "last_delta_left_m": self.last_delta_left_m,
            "last_delta_right_m": self.last_delta_right_m,
            "last_delta_distance_m": self.last_delta_distance_m,
            "last_delta_heading_deg": math.degrees(
                self.last_delta_heading_rad
            ),
            "total_left_distance_m": self.total_left_distance_m,
            "total_right_distance_m": self.total_right_distance_m,
            "total_distance_m": self.total_distance_m,
            "left_meters_per_tick": self.left_meters_per_tick,
            "right_meters_per_tick": self.right_meters_per_tick,
            "wheel_diameter_m": self.wheel_diameter_m,
            "track_width_m": self.track_width_m,
            "update_count": self.update_count,
        }

    # ========================================================
    # ANGLE UTILITIES
    # ========================================================

    @staticmethod
    def normalize_angle(
        angle: float,
    ) -> float:
        """Normalize radians to [-pi, +pi)."""

        return (
            angle + math.pi
        ) % (
            2.0 * math.pi
        ) - math.pi

    @staticmethod
    def normalize_angle_degrees(
        angle: float,
    ) -> float:
        """Normalize degrees to [-180, +180)."""

        return (
            angle + 180.0
        ) % 360.0 - 180.0


# ============================================================
# OFFLINE SELF-TEST
# ============================================================

def run_self_test() -> None:
    """
    Mathematical test that does not require Qt, UDP, or the
    physical robot.

    It requires config.py because Navigation intentionally
    reads the real configured wheel parameters.
    """

    print("=" * 60)
    print("ORION-NAV V2 ODOMETRY SELF TEST")
    print("=" * 60)

    nav = Navigation()

    # First sample.
    pose = nav.update(
        0,
        0,
        0.0,
        timestamp=0.0,
    )

    assert abs(pose.x) < 1e-12
    assert abs(pose.y) < 1e-12
    assert abs(pose.theta) < 1e-12

    print("TEST 1  Initial sample              PASS")

    # Equal wheel movement = straight forward.
    ticks = 100

    expected = (
        ticks
        * (
            nav.left_meters_per_tick
            +
            nav.right_meters_per_tick
        )
        / 2.0
    )

    pose = nav.update(
        ticks,
        ticks,
        0.0,
        timestamp=0.1,
    )

    assert abs(pose.x - expected) < 1e-9
    assert abs(pose.y) < 1e-9

    print(
        "TEST 2  Straight forward             "
        f"PASS  X={pose.x:.6f} m"
    )

    # Rotate heading to +90 without wheel travel.
    pose = nav.update(
        ticks,
        ticks,
        90.0,
        timestamp=0.2,
    )

    assert abs(
        math.degrees(pose.theta) - 90.0
    ) < 1e-9

    assert abs(pose.x - expected) < 1e-9

    print("TEST 3  Heading +90°                  PASS")

    # Equal wheel movement while facing +Y.
    pose = nav.update(
        ticks * 2,
        ticks * 2,
        90.0,
        timestamp=0.3,
    )

    assert abs(pose.x - expected) < 1e-9
    assert abs(pose.y - expected) < 1e-9

    print(
        "TEST 4  Forward after turn            "
        f"PASS  Y={pose.y:.6f} m"
    )

    # Global MAP anchoring.
    nav.set_map_pose(
        10.0,
        20.0,
        90.0,
    )

    pose = nav.get_map_pose()

    assert abs(pose.x - 10.0) < 1e-9
    assert abs(pose.y - 20.0) < 1e-9
    assert abs(math.degrees(pose.theta) - 90.0) < 1e-9

    print("TEST 5  Global MAP anchoring          PASS")

    # ODOM movement must move MAP pose through MAP -> ODOM.
    pose = nav.update(
        ticks * 3,
        ticks * 3,
        90.0,
        timestamp=0.4,
    )

    assert abs(pose.x - 10.0) < 1e-9
    assert abs(pose.y - (20.0 + expected)) < 1e-9

    print(
        "TEST 6  MAP follows ODOM              "
        f"PASS  X={pose.x:.6f} Y={pose.y:.6f}"
    )

    # History interpolation.
    historical = nav.get_pose_at_time(0.2)

    assert abs(historical.x - expected) < 1e-9
    assert abs(historical.y) < 1e-9

    print("TEST 7  Timestamp interpolation       PASS")

    # Heading wrap: +179 -> -179 is +2 degrees.
    nav.reset()

    nav.update(
        0,
        0,
        179.0,
        timestamp=1.0,
    )

    nav.update(
        0,
        0,
        -179.0,
        timestamp=1.1,
    )

    assert abs(
        math.degrees(
            nav.last_delta_heading_rad
        )
        -
        2.0
    ) < 1e-9

    print("TEST 8  Heading wrap                  PASS")

    print("=" * 60)
    print("ODOMETRY SELF TEST COMPLETE")
    print("=" * 60)


if __name__ == "__main__":
    run_self_test()




