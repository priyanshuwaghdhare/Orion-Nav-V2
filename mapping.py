"""
Orion-Nav V2
Occupancy Grid Mapping

This module maintains a persistent 2D occupancy grid in the fixed
MAP / WORLD coordinate frame.

Map convention
--------------
    +X = forward from the initial robot heading
    +Y = left from the initial robot heading

Grid convention
---------------
    1 cell = 2 cm x 2 cm

    UNKNOWN  = -1
    FREE     = 0
    OCCUPIED = 100

The robot starts at world coordinate:

    X = 0.0 m
    Y = 0.0 m

The map is centered around this coordinate.
"""


from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

from config import (
    MAP_RESOLUTION_M,
    MAP_WIDTH_CELLS,
    MAP_HEIGHT_CELLS,
    MAP_UNKNOWN,
    MAP_FREE,
    MAP_OCCUPIED,
)


# ---------------------------------------------------------------------------
# Basic map cell
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class MapCell:
    """A single occupancy-grid cell."""

    x: int
    y: int
    value: int


# ---------------------------------------------------------------------------
# Occupancy Grid
# ---------------------------------------------------------------------------

class OccupancyGrid:
    """
    Persistent 2D occupancy grid.

    The grid is expressed in the fixed MAP / WORLD frame.

    Example:

        Robot detects a wall at world coordinate:

            X = 1.20 m
            Y = 0.80 m

        That wall is stored in the grid at that world position.

        If the robot later rotates or moves, the existing wall
        remains in the same map cells.
    """

    def __init__(
        self,
        resolution: float = MAP_RESOLUTION_M,
        width_cells: int = MAP_WIDTH_CELLS,
        height_cells: int = MAP_HEIGHT_CELLS,
    ) -> None:

        if resolution <= 0.0:
            raise ValueError("Map resolution must be greater than zero.")

        if width_cells <= 0 or height_cells <= 0:
            raise ValueError("Map dimensions must be greater than zero.")

        self.resolution = float(resolution)
        self.width_cells = int(width_cells)
        self.height_cells = int(height_cells)

        # Total physical dimensions.
        self.width_m = self.width_cells * self.resolution
        self.height_m = self.height_cells * self.resolution

        # World origin is at the center of the grid.
        self.origin_x = -self.width_m / 2.0
        self.origin_y = -self.height_m / 2.0

        self._cells = [
            MAP_UNKNOWN
            for _ in range(
                self.width_cells
                *
                self.height_cells
            )
        ]

        # ------------------------------------------------------------
        # Fast visualization caches.
        #
        # These store GRID coordinates:
        #
        #     (grid_x, grid_y)
        #
        # They are maintained whenever a cell changes so that
        # visualization code does not need to scan all 360,000 cells.
        # ------------------------------------------------------------

        self._occupied_cells: set[
            tuple[int, int]
        ] = set()

        self._free_cells: set[
            tuple[int, int]
        ] = set()

        self.update_count = 0

    # -----------------------------------------------------------------------
    # Internal indexing
    # -----------------------------------------------------------------------

    def _index(self, grid_x: int, grid_y: int) -> int:
        """Convert grid coordinates into the flat-array index."""

        return grid_y * self.width_cells + grid_x

    # -----------------------------------------------------------------------
    # World -> Grid
    # -----------------------------------------------------------------------

    def world_to_grid(
        self,
        world_x: float,
        world_y: float,
    ) -> tuple[int, int] | None:
        """
        Convert MAP/WORLD coordinates into grid coordinates.

        Returns:
            (grid_x, grid_y)

        or:

            None

        if the world coordinate is outside the map.
        """

        grid_x = math.floor(
            (world_x - self.origin_x) / self.resolution
        )

        grid_y = math.floor(
            (world_y - self.origin_y) / self.resolution
        )

        if not self.is_inside_grid(grid_x, grid_y):
            return None

        return grid_x, grid_y

    # -----------------------------------------------------------------------
    # Grid -> World
    # -----------------------------------------------------------------------

    def grid_to_world(
        self,
        grid_x: int,
        grid_y: int,
    ) -> tuple[float, float] | None:
        """
        Convert grid coordinates into the world coordinate of
        the cell center.
        """

        if not self.is_inside_grid(grid_x, grid_y):
            return None

        world_x = (
            self.origin_x
            + (grid_x + 0.5) * self.resolution
        )

        world_y = (
            self.origin_y
            + (grid_y + 0.5) * self.resolution
        )

        return world_x, world_y

    # -----------------------------------------------------------------------
    # Bounds
    # -----------------------------------------------------------------------

    def is_inside_grid(
        self,
        grid_x: int,
        grid_y: int,
    ) -> bool:
        """Return True if the grid coordinate is valid."""

        return (
            0 <= grid_x < self.width_cells
            and 0 <= grid_y < self.height_cells
        )

    def is_inside_world(
        self,
        world_x: float,
        world_y: float,
    ) -> bool:
        """Return True if a world coordinate lies inside the map."""

        return self.world_to_grid(world_x, world_y) is not None

    # -----------------------------------------------------------------------
    # Cell access
    # -----------------------------------------------------------------------

    def get_cell(
        self,
        grid_x: int,
        grid_y: int,
    ) -> int:
        """Return occupancy value for a grid cell."""

        if not self.is_inside_grid(grid_x, grid_y):
            return MAP_UNKNOWN

        return self._cells[self._index(grid_x, grid_y)]

    def set_cell(
        self,
        grid_x: int,
        grid_y: int,
        value: int,
    ) -> None:
        """
        Set occupancy value for a grid cell.

        The flat _cells array remains the authoritative map.

        _free_cells and _occupied_cells are maintained as
        visualization/read-performance caches.
        """

        if not self.is_inside_grid(
            grid_x,
            grid_y,
        ):
            return

        index = self._index(
            grid_x,
            grid_y,
        )

        old_value = self._cells[
            index
        ]

        # --------------------------------------------------------
        # Nothing changed.
        # --------------------------------------------------------

        if old_value == value:
            return

        # --------------------------------------------------------
        # Update the authoritative occupancy grid.
        # --------------------------------------------------------

        self._cells[
            index
        ] = value

        cell = (
            grid_x,
            grid_y,
        )

        # --------------------------------------------------------
        # Remove the cell from the cache representing its OLD
        # state.
        # --------------------------------------------------------

        if old_value == MAP_FREE:

            self._free_cells.discard(
                cell
            )

        elif old_value == MAP_OCCUPIED:

            self._occupied_cells.discard(
                cell
            )

        # --------------------------------------------------------
        # Add the cell to the cache representing its NEW state.
        # --------------------------------------------------------

        if value == MAP_FREE:

            self._free_cells.add(
                cell
            )

        elif value == MAP_OCCUPIED:

            self._occupied_cells.add(
                cell
            )

    # -----------------------------------------------------------------------
    # World-cell access
    # -----------------------------------------------------------------------

    def set_world_cell(
        self,
        world_x: float,
        world_y: float,
        value: int,
    ) -> None:
        """Set a cell using MAP/WORLD coordinates."""

        grid = self.world_to_grid(world_x, world_y)

        if grid is None:
            return

        self.set_cell(grid[0], grid[1], value)

    def get_world_cell(
        self,
        world_x: float,
        world_y: float,
    ) -> int:
        """Get a cell using MAP/WORLD coordinates."""

        grid = self.world_to_grid(world_x, world_y)

        if grid is None:
            return MAP_UNKNOWN

        return self.get_cell(grid[0], grid[1])

    # -----------------------------------------------------------------------
    # Ray tracing
    # -----------------------------------------------------------------------

    @staticmethod
    def _bresenham_line(
        x0: int,
        y0: int,
        x1: int,
        y1: int,
    ):
        """
        Generate integer grid cells along a line.

        Used to determine which cells a LiDAR ray passes through.
        """

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)

        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        error = dx - dy

        x = x0
        y = y0

        while True:
            yield x, y

            if x == x1 and y == y1:
                break

            double_error = 2 * error

            if double_error > -dy:
                error -= dy
                x += sx

            if double_error < dx:
                error += dx
                y += sy

    # -----------------------------------------------------------------------
    # Insert LiDAR ray
    # -----------------------------------------------------------------------

    def insert_ray(
        self,
        robot_x: float,
        robot_y: float,
        obstacle_x: float,
        obstacle_y: float,
    ) -> None:
        """
        Insert one LiDAR measurement into the occupancy grid.

        The robot position and obstacle position MUST both be in
        MAP/WORLD coordinates.

        Cells between the robot and obstacle:
            FREE

        Endpoint:
            OCCUPIED
        """

        robot_grid = self.world_to_grid(
            robot_x,
            robot_y,
        )

        obstacle_grid = self.world_to_grid(
            obstacle_x,
            obstacle_y,
        )

        if robot_grid is None or obstacle_grid is None:
            return

        line = list(
            self._bresenham_line(
                robot_grid[0],
                robot_grid[1],
                obstacle_grid[0],
                obstacle_grid[1],
            )
        )

        if not line:
            return

        # Every cell before the endpoint is free.
        cells = self._cells
        width = self.width_cells
        for grid_x, grid_y in line[:-1]:
            # Most ray interiors are already free. Avoid repeated bounds,
            # index and cache work for these unchanged cells.
            if cells[grid_y * width + grid_x] != MAP_FREE:
                self.set_cell(grid_x, grid_y, MAP_FREE)

        # LiDAR endpoint represents an obstacle.
        endpoint_x, endpoint_y = line[-1]

        self.set_cell(
            endpoint_x,
            endpoint_y,
            MAP_OCCUPIED,
        )

    # -----------------------------------------------------------------------
    # Insert world-frame LiDAR scan
    # -----------------------------------------------------------------------

    def insert_rays(self, rays):
        """Batch the existing integer Bresenham operation without changing order.

        Each tuple is (robot_x, robot_y, obstacle_x, obstacle_y). Last writes
        win just as in insert_ray: later free rays can clear earlier endpoints.
        """
        segments = []
        for x0, y0, x1, y1 in rays:
            start = self.world_to_grid(x0, y0)
            end = self.world_to_grid(x1, y1)
            if start is not None and end is not None:
                segments.append((*start, *end))
        # Bound temporary arrays even if a caller supplies an unusually large scan.
        for offset in range(0, len(segments), 512):
            lines = np.asarray(segments[offset:offset + 512], dtype=np.int64)
            x0, y0, x1, y1 = lines.T
            dx, dy = abs(x1-x0), abs(y1-y0)
            major = np.maximum(dx, dy)
            step = np.arange(int(major.max()) + 1)[None, :]
            major2 = np.maximum(major, 1)[:, None]
            # Strict inequalities in _bresenham_line round exact ties downward.
            minor = (2 * step * np.minimum(dx, dy)[:, None] + major2 - 1) // (2 * major2)
            xx = x0[:, None] + np.where(x0 < x1, 1, -1)[:, None] * np.where((dx >= dy)[:, None], step, minor)
            yy = y0[:, None] + np.where(y0 < y1, 1, -1)[:, None] * np.where((dx >= dy)[:, None], minor, step)
            valid = step <= major[:, None]
            indices = (yy * self.width_cells + xx)[valid]
            endpoints = np.broadcast_to(step == major[:, None], valid.shape)[valid]
            unique, reverse_first = np.unique(indices[::-1], return_index=True)
            values = np.where(endpoints[len(indices)-1-reverse_first], MAP_OCCUPIED, MAP_FREE)
            cells = self._cells
            for index, value in zip(unique.tolist(), values.tolist()):
                if cells[index] != value:
                    self.set_cell(index % self.width_cells, index // self.width_cells, value)

    def insert_scan(
        self,
        robot_x: float,
        robot_y: float,
        world_points: list[tuple[float, float]],
    ) -> None:
        """
        Insert a LiDAR scan into the persistent occupancy grid.

        Parameters
        ----------
        robot_x:
            Robot X position in MAP/WORLD frame.

        robot_y:
            Robot Y position in MAP/WORLD frame.

        world_points:
            LiDAR points already transformed into MAP/WORLD coordinates.

        Example:

            world_points = [
                (1.20, 0.40),
                (1.22, 0.42),
                (1.24, 0.44),
            ]

        This method deliberately expects WORLD-frame points.

        Coordinate transformation belongs to transforms.py.
        """

        for world_x, world_y in world_points:
            self.insert_ray(
                robot_x,
                robot_y,
                world_x,
                world_y,
            )

        self.update_count += 1

    # -----------------------------------------------------------------------
    # Map clearing
    # -----------------------------------------------------------------------

    def clear(
        self,
    ) -> None:
        """
        Reset the entire map to UNKNOWN.
        """

        self._cells = [
            MAP_UNKNOWN
            for _ in range(
                self.width_cells
                *
                self.height_cells
            )
        ]

        self._occupied_cells.clear()

        self._free_cells.clear()

        self.update_count = 0

    # -----------------------------------------------------------------------
    # Statistics
    # -----------------------------------------------------------------------

    def count_cells(
        self,
        value: int,
    ) -> int:
        """Count cells having a specific occupancy value."""

        return sum(
            1
            for cell in self._cells
            if cell == value
        )

    def get_statistics(self) -> dict[str, int | float]:
        """Return basic occupancy-grid statistics."""

        total = self.width_cells * self.height_cells

        # These caches are maintained by set_cell(), clear() and map loading.
        # Avoid three full-grid Python scans on every live LiDAR frame.
        free = len(self._free_cells)
        occupied = len(self._occupied_cells)
        unknown = total - free - occupied

        return {
            "width_cells": self.width_cells,
            "height_cells": self.height_cells,
            "resolution_m": self.resolution,
            "width_m": self.width_m,
            "height_m": self.height_m,
            "total_cells": total,
            "unknown_cells": unknown,
            "free_cells": free,
            "occupied_cells": occupied,
            "updates": self.update_count,
        }

    # -----------------------------------------------------------------------
    # Data access for visualization
    # -----------------------------------------------------------------------

    def get_occupied_world_points(
        self,
    ) -> list[tuple[float, float]]:
        """
        Return the centers of all occupied cells in WORLD
        coordinates.

        Uses the maintained occupied-cell cache instead of
        scanning the complete occupancy grid.
        """

        points = []

        for grid_x, grid_y in (
            self._occupied_cells
        ):

            world = self.grid_to_world(
                grid_x,
                grid_y,
            )

            if world is not None:

                points.append(
                    world
                )

        return points

    def get_free_world_points(
        self,
    ) -> list[tuple[float, float]]:
        """
        Return the centers of all known FREE cells in WORLD
        coordinates.

        Uses the maintained free-cell cache instead of scanning
        the complete occupancy grid.
        """

        points = []

        for grid_x, grid_y in (
            self._free_cells
        ):

            world = self.grid_to_world(
                grid_x,
                grid_y,
            )

            if world is not None:

                points.append(
                    world
                )

        return points

    def get_grid_copy(self) -> list[int]:
        """
        Return a copy of the complete grid.

        The copy prevents outside code from directly modifying
        the internal map.
        """

        return self._cells.copy()


# ---------------------------------------------------------------------------
# Self-test
# ---------------------------------------------------------------------------

def run_self_test() -> None:
    """Run basic occupancy-grid tests."""

    print("=" * 48)
    print("ORION-NAV V2 OCCUPANCY GRID SELF TEST")
    print("=" * 48)

    # -----------------------------------------------------------------------
    # Create a 2 cm grid
    # -----------------------------------------------------------------------

    grid = OccupancyGrid()

    print(
        f"Resolution: {grid.resolution * 100:.1f} cm/cell"
    )

    print(
        f"Map size: "
        f"{grid.width_m:.2f} m x {grid.height_m:.2f} m"
    )

    assert abs(grid.resolution - 0.02) < 1e-9

    print("TEST 1  Resolution 2 cm          PASS")

    # -----------------------------------------------------------------------
    # Test map dimensions
    # -----------------------------------------------------------------------

    assert grid.width_cells == 600
    assert grid.height_cells == 600

    assert abs(grid.width_m - 12.0) < 1e-9
    assert abs(grid.height_m - 12.0) < 1e-9

    print("TEST 2  Map dimensions 12x12 m   PASS")

    # -----------------------------------------------------------------------
    # Test origin
    # -----------------------------------------------------------------------

    center = grid.world_to_grid(0.0, 0.0)

    assert center is not None

    print(
        f"TEST 3  World origin             PASS "
        f"GRID=({center[0]}, {center[1]})"
    )

    # -----------------------------------------------------------------------
    # Test world -> grid -> world
    # -----------------------------------------------------------------------

    original_x = 1.235
    original_y = -0.735

    grid_position = grid.world_to_grid(
        original_x,
        original_y,
    )

    assert grid_position is not None

    recovered = grid.grid_to_world(
        grid_position[0],
        grid_position[1],
    )

    assert recovered is not None

    # The result should be within half a cell of the original point.
    assert abs(recovered[0] - original_x) <= 0.01
    assert abs(recovered[1] - original_y) <= 0.01

    print("TEST 4  World/grid conversion     PASS")

    # -----------------------------------------------------------------------
    # Test initial unknown state
    # -----------------------------------------------------------------------

    unknown_count = grid.count_cells(MAP_UNKNOWN)

    assert unknown_count == 600 * 600

    print(
        f"TEST 5  Initial UNKNOWN cells     PASS "
        f"COUNT={unknown_count}"
    )

    # -----------------------------------------------------------------------
    # Test one LiDAR ray
    #
    # Robot:
    #     (0, 0)
    #
    # Obstacle:
    #     (1, 0)
    #
    # At 2 cm resolution this is approximately 50 cells.
    # -----------------------------------------------------------------------

    grid.insert_ray(
        robot_x=0.0,
        robot_y=0.0,
        obstacle_x=1.0,
        obstacle_y=0.0,
    )

    obstacle_cell = grid.world_to_grid(
        1.0,
        0.0,
    )

    assert obstacle_cell is not None

    assert (
        grid.get_cell(
            obstacle_cell[0],
            obstacle_cell[1],
        )
        == MAP_OCCUPIED
    )

    print("TEST 6  Occupied endpoint         PASS")

    # -----------------------------------------------------------------------
    # Test free space along ray
    # -----------------------------------------------------------------------

    free_cell = grid.world_to_grid(
        0.5,
        0.0,
    )

    assert free_cell is not None

    assert (
        grid.get_cell(
            free_cell[0],
            free_cell[1],
        )
        == MAP_FREE
    )

    print("TEST 7  Free ray cells            PASS")

    # -----------------------------------------------------------------------
    # Test persistent map
    # -----------------------------------------------------------------------

    first_occupied = grid.get_occupied_world_points()

    assert len(first_occupied) >= 1

    # Add another obstacle without clearing.
    grid.insert_ray(
        robot_x=0.0,
        robot_y=0.0,
        obstacle_x=0.0,
        obstacle_y=1.0,
    )

    second_occupied = grid.get_occupied_world_points()

    assert len(second_occupied) > len(first_occupied)

    print("TEST 8  Persistent map            PASS")

    # -----------------------------------------------------------------------
    # Test statistics
    # -----------------------------------------------------------------------

    stats = grid.get_statistics()

    assert stats["occupied_cells"] > 0
    assert stats["free_cells"] > 0
    assert stats["unknown_cells"] > 0

    print("TEST 9  Map statistics             PASS")

    # -----------------------------------------------------------------------
    # Test clear
    # -----------------------------------------------------------------------

    grid.clear()

    assert grid.count_cells(MAP_UNKNOWN) == 600 * 600
    assert grid.count_cells(MAP_FREE) == 0
    assert grid.count_cells(MAP_OCCUPIED) == 0

    print("TEST 10 Map clear                  PASS")

    print("-" * 48)
    print("OCCUPANCY GRID SELF TEST COMPLETE")
    print("=" * 48)


# ---------------------------------------------------------------------------
# Standalone execution
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    run_self_test()