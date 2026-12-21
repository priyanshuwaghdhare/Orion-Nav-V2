"""
Orion-Nav V2
Collision-Safe Global Path Smoother

Pipeline:

    A* raw path
        ↓
    collision-safe shortcutting
        ↓
    simplified world-coordinate path

This module does NOT:
    - control the robot
    - communicate with ESP32
    - modify localization
    - modify mapping
    - modify the occupancy grid

The smoother works on the SAME occupancy grid used by
the global planner.

Robot:
    diameter = 15 cm

Safety margin:
    5 cm

Effective planning radius:
    12.5 cm
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from config import (
    MAP_FREE, ROBOT_BODY_DIAMETER_M, GLOBAL_PLANNER_SAFETY_MARGIN_M,
)


# ---------------------------------------------------------------------------
# Physical robot configuration
# ---------------------------------------------------------------------------

# Physical robot diameter.
ROBOT_DIAMETER_M = ROBOT_BODY_DIAMETER_M

# Additional safety margin around the robot.
SAFETY_MARGIN_M = GLOBAL_PLANNER_SAFETY_MARGIN_M

# Total radius that must remain clear around the robot center.
ROBOT_RADIUS_M = (
    ROBOT_DIAMETER_M * 0.5
    +
    SAFETY_MARGIN_M
)

# Additional safety margin around temporary LiDAR obstacles.
DYNAMIC_SAFETY_MARGIN_M = 0.03

# Effective clearance required from a dynamic obstacle.
DYNAMIC_CLEARANCE_M = (
    ROBOT_DIAMETER_M * 0.5
    +
    DYNAMIC_SAFETY_MARGIN_M
)

@dataclass
class RoundedGlobalPath:
    points: list[tuple[float, float]]
    stop_indices: tuple[int, ...]

# ---------------------------------------------------------------------------
# Path Smoother
# ---------------------------------------------------------------------------

class PathSmoother:
    """
    Simplifies an A* path using collision-safe line-of-sight checks.

    Input:
        A* world-coordinate path

    Output:
        Shorter world-coordinate path

    Example:

        Raw A*:

            A - B - C - D - E - F

        Smoothed:

            A ----------- D -------- F

    Only unnecessary points are removed.

    A shortcut is accepted ONLY when the complete robot footprint
    remains inside known FREE space.
    """

    def __init__(
        self,
        occupancy_grid,
        dynamic_obstacle_points=None,
    ) -> None:

        self.grid = occupancy_grid

        self.dynamic_obstacle_points = (
            dynamic_obstacle_points
            or []
        )

        self.resolution = float(
            self.grid.resolution
        )

        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("Map resolution must be finite and positive")
        self.dynamic_obstacle_points = [tuple(map(float, p)) for p in self.dynamic_obstacle_points]
        if any(len(p) != 2 or not all(math.isfinite(v) for v in p)
               for p in self.dynamic_obstacle_points):
            raise ValueError("Temporary obstacle points must be finite x/y pairs")

        # Convert the physical robot radius into cells.

        self.inflation_cells = max(
            1,
            int(
                math.ceil(
                    ROBOT_RADIUS_M
                    /
                    self.resolution
                )
            ),
        )

    # -----------------------------------------------------------------------
    # Safe cell check
    # -----------------------------------------------------------------------

    def _is_safe_cell(
        self,
        grid_x: int,
        grid_y: int,
    ) -> bool:
        """
        Check whether the robot center can safely occupy a grid cell.

        A circular footprint is checked around the center.

        Every cell covered by the footprint must be known FREE.

        UNKNOWN and OCCUPIED are therefore both treated as blocked.
        """

        radius = self.inflation_cells

        for offset_y in range(
            -radius,
            radius + 1,
        ):

            for offset_x in range(
                -radius,
                radius + 1,
            ):

                # Circular footprint.

                if (
                    offset_x * offset_x
                    +
                    offset_y * offset_y
                    >
                    radius * radius
                ):
                    continue

                check_x = (
                    grid_x
                    +
                    offset_x
                )

                check_y = (
                    grid_y
                    +
                    offset_y
                )

                # Outside the map is unsafe.

                if not self.grid.is_inside_grid(
                    check_x,
                    check_y,
                ):
                    return False

                # Only known FREE cells are safe.

                if (
                    self.grid.get_cell(
                        check_x,
                        check_y,
                    )
                    != MAP_FREE
                ):
                    return False

        return True

    # -----------------------------------------------------------------------
    # World -> safe grid cell
    # -----------------------------------------------------------------------

    def _world_to_grid(
        self,
        world_x: float,
        world_y: float,
    ) -> tuple[int, int] | None:
        """
        Convert WORLD coordinates using the occupancy grid's
        own coordinate-conversion function.
        """

        return self.grid.world_to_grid(
            world_x,
            world_y,
        )

    # -----------------------------------------------------------------------
    # Dynamic obstacle check
    # -----------------------------------------------------------------------

    def _is_safe_dynamic_obstacle(
        self,
        world_x: float,
        world_y: float,
    ) -> bool:
        """
        Check whether the robot center is sufficiently far
        from every temporary dynamic obstacle.

        Dynamic obstacles are supplied in WORLD/MAP coordinates.

        Returns:
            True  -> safe
            False -> too close to a dynamic obstacle
        """

        if not self.dynamic_obstacle_points:
            return True

        minimum_distance = (
            DYNAMIC_CLEARANCE_M
        )

        for obstacle_x, obstacle_y in (
            self.dynamic_obstacle_points
        ):

            distance = math.hypot(
                world_x - obstacle_x,
                world_y - obstacle_y,
            )

            if distance < minimum_distance:
                return False

        return True

    # -----------------------------------------------------------------------
    # Collision-safe line of sight
    # -----------------------------------------------------------------------

    def _line_is_safe(self, x0, y0, x1, y1, *, extra_clearance=0.0) -> bool:
        """Conservative continuous segment/footprint check.

        Sample spacing is at most half a cell. Expand the checked radius
        by half the actual spacing so that the disks cover the entire
        segment capsule. Check distance to occupied cell rectangles,
        not just their centers. Unknown space and map edges are blocked.
        """
        if not all(math.isfinite(v) for v in (x0, y0, x1, y1)):
            return False
        length = math.hypot(x1-x0, y1-y0)
        steps = max(1, math.ceil(length / (self.resolution * 0.5)))
        sampling_margin = length / steps * 0.5
        radius = ROBOT_RADIUS_M + sampling_margin + extra_clearance
        dynamic_radius = DYNAMIC_CLEARANCE_M + sampling_margin + extra_clearance
        r = self.resolution
        for i in range(steps + 1):
            x = x0 + (x1-x0)*i/steps
            y = y0 + (y1-y0)*i/steps
            if any(math.hypot(x-ox, y-oy) <= dynamic_radius
                   for ox, oy in self.dynamic_obstacle_points):
                return False
            lo = self.grid.world_to_grid(x-radius, y-radius)
            hi = self.grid.world_to_grid(x+radius, y+radius)
            if lo is None or hi is None:
                return False
            for gy in range(lo[1], hi[1]+1):
                for gx in range(lo[0], hi[0]+1):
                    if self.grid.get_cell(gx, gy) == MAP_FREE:
                        continue
                    cx, cy = self.grid.grid_to_world(gx, gy)
                    ex = max(abs(x-cx)-r*0.5, 0.0)
                    ey = max(abs(y-cy)-r*0.5, 0.0)
                    if ex*ex + ey*ey <= radius*radius:
                        return False
        return True

    # -----------------------------------------------------------------------
    # Path smoothing
    # -----------------------------------------------------------------------

    def _segment_clearance(self, a, b, clearance):
        steps = max(1, math.ceil(math.dist(a, b) / (self.resolution * .5)))
        minimum = math.inf
        for i in range(steps + 1):
            t = i / steps
            cell = self.grid.world_to_grid(
                a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]),
            )
            if cell is None:
                return -math.inf
            gx, gy = cell
            minimum = min(minimum, clearance[gy, gx])
        return minimum

    def round_corners(self, path, clearance):
        """Round roomy vertices with tangent arcs, preserving hard stops elsewhere."""
        if len(path) < 3:
            return path
        points = [path[0]]
        stops = []
        rounded = 0
        for index, (before, corner, after) in enumerate(zip(path, path[1:], path[2:])):
            arc = self._corner_arc(before, corner, after) if index < 64 else []
            if arc:
                segments = list(zip(arc, arc[1:]))
                reference = min(self._segment_clearance(arc[0], corner, clearance),
                                self._segment_clearance(corner, arc[-1], clearance))
                # Allow a small dip in preferred clearance, with a separate
                # hard footprint buffer for tracking error through the arc.
                if all(self._segment_clearance(a, b, clearance) >= reference - .015
                       and self._line_is_safe(*a, *b, extra_clearance=.035)
                       for a, b in segments):
                    points.extend(arc)
                    rounded += 1
                    continue
            stops.append(len(points))
            points.append(corner)
        points.append(path[-1])
        return RoundedGlobalPath(points, tuple(stops)) if rounded else path

    @staticmethod
    def _corner_arc(before, corner, after):
        incoming = math.atan2(corner[1] - before[1], corner[0] - before[0])
        outgoing = math.atan2(after[1] - corner[1], after[0] - corner[0])
        angle = math.remainder(outgoing - incoming, 2 * math.pi)
        if not .06 <= abs(angle) <= math.radians(110):
            return []
        trim = min(.34, .44 * math.dist(before, corner), .44 * math.dist(corner, after))
        radius = min(1., trim / math.tan(abs(angle) / 2))
        if radius < .25:
            return []
        trim = radius * math.tan(abs(angle) / 2)
        entry = (corner[0] - trim * math.cos(incoming), corner[1] - trim * math.sin(incoming))
        side = math.copysign(1., angle)
        cx = entry[0] - side * radius * math.sin(incoming)
        cy = entry[1] + side * radius * math.cos(incoming)
        first = incoming - side * math.pi / 2
        steps = max(2, math.ceil(radius * abs(angle) / .035))
        return [(cx + radius * math.cos(first + angle * i / steps),
                 cy + radius * math.sin(first + angle * i / steps))
                for i in range(steps + 1)]

    def smooth(
        self,
        path,
        *,
        clearance=None,
    ) -> list[tuple[float, float]]:
        """
        Simplify a WORLD-coordinate A* path.

        The algorithm keeps the current point and searches as far
        forward as possible for another point that can be reached
        directly.

        This removes unnecessary grid-induced turns.

        Example:

            A -> B -> C -> D -> E

        If A -> D is safe:

            A -> D -> E

        If A -> E is also safe:

            A -> E

        The resulting path is therefore shorter and cleaner.
        """

        if path is None:
            raise ValueError("Path cannot be None")
        try:
            path = [tuple(map(float, p)) for p in path]
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("Path vertices must be finite x/y pairs") from exc
        if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in path):
            raise ValueError("Path vertices must be finite x/y pairs")
        if not path:
            return []

        # Single-point and two-point paths must also
        # pass collision validation.
        if len(path) <= 2:

            checked_path = list(path)

            if len(checked_path) == 1:

                x, y = checked_path[0]

                safe = self._line_is_safe(
                    x, y, x, y
                )

            else:

                x0, y0 = checked_path[0]
                x1, y1 = checked_path[1]

                safe = self._line_is_safe(
                    x0, y0, x1, y1
                )

            if not safe:
                raise ValueError(
                    "Path smoother rejected an unsafe short path."
                )

            return checked_path

        # Each shortcut must preserve the clearance of the portion it
        # replaces. The clearance field is capped at the preferred distance,
        # so roomier areas can still be smoothed into straight lines.
        segment_clearances = (
            [self._segment_clearance(a, b, clearance) for a, b in zip(path, path[1:])]
            if clearance is not None else None
        )
        simplified = []

        current_index = 0

        simplified.append(
            path[current_index]
        )

        while (
            current_index
            <
            len(path) - 1
        ):

            # Advance only when a collision-free
            # segment has actually been verified.

            best_index = None

            current_x, current_y = (
                path[current_index]
            )

            # Try the furthest point first.
            reference_clearance = None
            if segment_clearances is not None:
                reference_clearance = [math.inf] * len(path)
                for i in range(current_index + 1, len(path)):
                    reference_clearance[i] = min(reference_clearance[i-1], segment_clearances[i-1])

            for candidate_index in range(
                len(path) - 1,
                current_index,
                -1,
            ):

                candidate_x, candidate_y = (
                    path[candidate_index]
                )

                if reference_clearance is not None:
                    shortcut = self._segment_clearance(
                        (current_x, current_y), (candidate_x, candidate_y), clearance,
                    )
                    if shortcut + self.resolution * .25 < reference_clearance[candidate_index]:
                        continue

                if self._line_is_safe(current_x, current_y, candidate_x, candidate_y):
                    best_index = candidate_index
                    break

            # Every accepted segment must pass
            # the line-of-sight collision check.
            if best_index is None:

                raise ValueError(
                    "Path smoother could not find a collision-free "
                    f"next segment from index {current_index}."
                )

            current_index = best_index

            simplified.append(
                path[current_index]
            )

        return simplified

if __name__ == "__main__":
    print("=" * 60)
    print("ORION-NAV PATH SMOOTHER")
    print("=" * 60)

    print(
        f"Robot diameter : {ROBOT_DIAMETER_M:.2f} m"
    )

    print(
        f"Safety margin  : {SAFETY_MARGIN_M:.2f} m"
    )

    print(
        f"Planning radius: {ROBOT_RADIUS_M:.3f} m"
    )

    print("=" * 60)
    print("Path smoother module loaded successfully.")
