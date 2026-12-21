"""
Orion-Nav V2
Coordinate Transformations

This module converts points between the robot coordinate frame
and the fixed map/world coordinate frame.

Coordinate convention
---------------------
MAP / WORLD frame:
    +X = forward in the initial robot heading
    +Y = left
    theta = counter-clockwise, radians

ROBOT frame:
    +X = forward
    +Y = left
    theta = counter-clockwise, radians

Robot pose:
    x, y   -> robot position in MAP frame, meters
    theta  -> robot heading in MAP frame, radians
"""

from __future__ import annotations

from dataclasses import dataclass
import math


# ---------------------------------------------------------------------------
# Basic 2D point
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Point2D:
    """A 2D point expressed in meters."""

    x: float
    y: float


# ---------------------------------------------------------------------------
# Robot pose
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Pose2D:
    """
    Robot pose in the MAP / WORLD frame.

    x:
        Robot X position in meters.

    y:
        Robot Y position in meters.

    theta:
        Robot heading in radians.
    """

    x: float
    y: float
    theta: float


# ---------------------------------------------------------------------------
# Angle helpers
# ---------------------------------------------------------------------------

def normalize_angle(angle: float) -> float:
    """
    Normalize an angle to the range [-pi, +pi).
    """

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


# ---------------------------------------------------------------------------
# Robot frame -> Map frame
# ---------------------------------------------------------------------------

def robot_to_map(
    point: Point2D,
    robot_pose: Pose2D,
) -> Point2D:
    """
    Transform a point from ROBOT frame into MAP / WORLD frame.

    Robot frame:

        +X
        ↑
        |
        |      point
        |     •
        |
        🐢 --------→ +X

    The robot may be translated and rotated relative to the map.

    Transformation:

        x_map = x_robot*cos(theta)
                - y_robot*sin(theta)
                + robot_x

        y_map = x_robot*sin(theta)
                + y_robot*cos(theta)
                + robot_y
    """

    cos_theta = math.cos(robot_pose.theta)
    sin_theta = math.sin(robot_pose.theta)

    x_map = (
        point.x * cos_theta
        - point.y * sin_theta
        + robot_pose.x
    )

    y_map = (
        point.x * sin_theta
        + point.y * cos_theta
        + robot_pose.y
    )

    return Point2D(x_map, y_map)


# ---------------------------------------------------------------------------
# Map frame -> Robot frame
# ---------------------------------------------------------------------------

def map_to_robot(
    point: Point2D,
    robot_pose: Pose2D,
) -> Point2D:
    """
    Transform a point from MAP / WORLD frame into ROBOT frame.

    This is the inverse of robot_to_map().
    """

    dx = point.x - robot_pose.x
    dy = point.y - robot_pose.y

    cos_theta = math.cos(robot_pose.theta)
    sin_theta = math.sin(robot_pose.theta)

    x_robot = (
        dx * cos_theta
        + dy * sin_theta
    )

    y_robot = (
        -dx * sin_theta
        + dy * cos_theta
    )

    return Point2D(x_robot, y_robot)


# ---------------------------------------------------------------------------
# Batch transformation
# ---------------------------------------------------------------------------

def robot_points_to_map(
    points: list[Point2D],
    robot_pose: Pose2D,
) -> list[Point2D]:
    """
    Transform multiple ROBOT-frame points into MAP-frame points.
    """

    return [
        robot_to_map(point, robot_pose)
        for point in points
    ]


# ---------------------------------------------------------------------------
# Self-test
# ---------------------------------------------------------------------------

def run_self_test() -> None:
    """
    Verify the coordinate transformations.
    """

    print("=" * 40)
    print("ORION-NAV V2 TRANSFORMS SELF TEST")
    print("=" * 40)

    tolerance = 1e-9

    def check(name: str, actual: Point2D, expected: Point2D) -> None:
        passed = (
            abs(actual.x - expected.x) < tolerance
            and abs(actual.y - expected.y) < tolerance
        )

        status = "PASS" if passed else "FAIL"

        print(
            f"{name:<30} {status} "
            f"X={actual.x:+.6f} "
            f"Y={actual.y:+.6f}"
        )

        if not passed:
            raise AssertionError(
                f"{name}: expected {expected}, got {actual}"
            )

    # ---------------------------------------------------------------
    # Test 1: No movement, no rotation
    # ---------------------------------------------------------------

    point = Point2D(1.0, 0.0)
    pose = Pose2D(0.0, 0.0, 0.0)

    result = robot_to_map(point, pose)

    check(
        "Forward, zero pose",
        result,
        Point2D(1.0, 0.0),
    )

    # ---------------------------------------------------------------
    # Test 2: Robot translated
    # ---------------------------------------------------------------

    pose = Pose2D(2.0, 3.0, 0.0)

    result = robot_to_map(
        Point2D(1.0, 0.0),
        pose,
    )

    check(
        "Translated robot",
        result,
        Point2D(3.0, 3.0),
    )

    # ---------------------------------------------------------------
    # Test 3: Robot rotated +90 degrees
    # ---------------------------------------------------------------

    pose = Pose2D(
        0.0,
        0.0,
        math.radians(90.0),
    )

    result = robot_to_map(
        Point2D(1.0, 0.0),
        pose,
    )

    check(
        "Robot rotated +90 deg",
        result,
        Point2D(0.0, 1.0),
    )

    # ---------------------------------------------------------------
    # Test 4: Rotation + translation
    # ---------------------------------------------------------------

    pose = Pose2D(
        2.0,
        3.0,
        math.radians(90.0),
    )

    result = robot_to_map(
        Point2D(1.0, 0.0),
        pose,
    )

    check(
        "Rotation + translation",
        result,
        Point2D(2.0, 4.0),
    )

    # ---------------------------------------------------------------
    # Test 5: Inverse transformation
    # ---------------------------------------------------------------

    pose = Pose2D(
        2.0,
        3.0,
        math.radians(45.0),
    )

    original = Point2D(1.2, -0.4)

    map_point = robot_to_map(original, pose)
    recovered = map_to_robot(map_point, pose)

    check(
        "Inverse transformation",
        recovered,
        original,
    )

    # ---------------------------------------------------------------
    # Test 6: Batch transformation
    # ---------------------------------------------------------------

    pose = Pose2D(1.0, 2.0, 0.0)

    points = [
        Point2D(1.0, 0.0),
        Point2D(0.0, 1.0),
        Point2D(-1.0, 0.0),
    ]

    results = robot_points_to_map(points, pose)

    expected = [
        Point2D(2.0, 2.0),
        Point2D(1.0, 3.0),
        Point2D(0.0, 2.0),
    ]

    for index, (actual, expected_point) in enumerate(
        zip(results, expected),
        start=1,
    ):
        check(
            f"Batch point {index}",
            actual,
            expected_point,
        )

    print("-" * 40)
    print("TRANSFORMS SELF TEST COMPLETE")
    print("=" * 40)


if __name__ == "__main__":
    run_self_test()