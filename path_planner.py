"""
Orion-Nav V2
Grid Based Path Planner

Responsibilities
----------------
- Plan a collision-free path through the saved occupancy grid.
- Use A* search.
- Inflate obstacles by the robot footprint + safety margin.
- Treat UNKNOWN cells as non-traversable.
- Convert the resulting grid path into MAP/WORLD coordinates.
"""

from __future__ import annotations

import heapq
import math
import time

import numpy as np
from scipy.ndimage import distance_transform_edt

from mapping import (
    MAP_FREE,
)
from config import (
    ROBOT_BODY_RADIUS_M,
    GLOBAL_PLANNER_SAFETY_MARGIN_M,
    DYNAMIC_OBSTACLE_MARGIN_M,
)


# ============================================================
# PLANNER CONFIGURATION
# ============================================================

# Global A* uses the physical robot radius plus the configured
# global planning safety margin.
#
# This preserves the existing A* footprint behavior.
ROBOT_RADIUS_M = (
    ROBOT_BODY_RADIUS_M
    +
    GLOBAL_PLANNER_SAFETY_MARGIN_M
)

# 8-connected movement.
NEIGHBOURS = (
    (-1, -1),
    (-1,  0),
    (-1,  1),

    ( 0, -1),
    ( 0,  1),

    ( 1, -1),
    ( 1,  0),
    ( 1,  1),
)

# Preferred centre-to-obstacle clearance. This only affects the route cost.
PREFERRED_CLEARANCE_M = 0.22
CLEARANCE_COST_WEIGHT = 2.0

DEBUG_ASTAR = False

# ============================================================
# PATH PLANNER
# ============================================================

class AStarPlanner:

    def __init__(
        self,
        occupancy_grid,
        dynamic_obstacle_points=None,
        *,
        prefer_clearance=True,
    ):
        self.grid = occupancy_grid

        # Temporary dynamic obstacles for this planning request.
        #
        # These points are NOT inserted into the persistent
        # occupancy grid. They exist only for this A* run.
        self.dynamic_obstacle_points = (
            dynamic_obstacle_points
            or []
        )

        self.resolution = (
            self.grid.resolution
        )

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

        self.blocked_cells = set()

        inflation_start = time.perf_counter()

        self._build_inflated_obstacles()

        self._apply_dynamic_obstacles()
        self.clearance = None
        self._clearance_penalty = None
        if prefer_clearance:
            free = np.asarray(self.grid._cells).reshape(
                self.grid.height_cells, self.grid.width_cells
            ) == MAP_FREE
            # Pad with blocked cells so the map boundary also has a cost.
            clearance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]
            clearance = clearance * self.resolution - self.resolution / math.sqrt(2)
            self.clearance = np.minimum(clearance, PREFERRED_CLEARANCE_M)
            shortage = (PREFERRED_CLEARANCE_M - self.clearance) / (
                PREFERRED_CLEARANCE_M - ROBOT_RADIUS_M
            )
            self._clearance_penalty = CLEARANCE_COST_WEIGHT * np.clip(shortage, 0, 1) ** 2

        inflation_time = (
            time.perf_counter()
            -
            inflation_start
        )

        if DEBUG_ASTAR:

            print(
                f"[A* DEBUG] OBSTACLE INFLATION = "
                f"{inflation_time:.3f}s | "
                f"BLOCKED CELLS = "
                f"{len(self.blocked_cells):,} | "
                f"INFLATION RADIUS = "
                f"{self.inflation_cells} cells"
            )


    # ========================================================
    # OBSTACLE INFLATION
    # ========================================================

    def _build_inflated_obstacles(self):

        grid = self.grid

        radius = self.inflation_cells

        # ----------------------------------------------------
        # UNKNOWN and OCCUPIED cells are intrinsically blocked.
        #
        # We preserve the existing planner rule:
        #
        # UNKNOWN  = blocked
        # OCCUPIED = blocked
        # FREE     = traversable unless inflated.
        # ----------------------------------------------------

        blocked = set(
            grid._occupied_cells
        )

        total_cells = (
            grid.width_cells
            *
            grid.height_cells
        )

        # ----------------------------------------------------
        # Build UNKNOWN cells.
        #
        # Every cell that is not known FREE is blocked.
        #
        # This preserves the existing behavior exactly.
        # ----------------------------------------------------

        if (
            len(grid._free_cells)
            +
            len(grid._occupied_cells)
            <
            total_cells
        ):

            for grid_y in range(
                grid.height_cells
            ):

                for grid_x in range(
                    grid.width_cells
                ):

                    cell = (
                        grid_x,
                        grid_y,
                    )

                    if cell not in grid._free_cells:

                        blocked.add(
                            cell
                        )

        # ----------------------------------------------------
        # Precompute the circular inflation offsets.
        #
        # These are the cells covered by the robot footprint.
        # ----------------------------------------------------

        inflation_offsets = []

        radius_squared = (
            radius * radius
        )

        for dy in range(
            -radius,
            radius + 1,
        ):

            for dx in range(
                -radius,
                radius + 1,
            ):

                if (
                    dx * dx
                    +
                    dy * dy
                    <=
                    radius_squared
                ):

                    inflation_offsets.append(
                        (
                            dx,
                            dy,
                        )
                    )

        # ----------------------------------------------------
        # INFLATE OCCUPIED CELLS ONLY
        #
        # UNKNOWN cells are already blocked and must NOT be
        # used as inflation sources.
        #
        # OCCUPIED cells require inflation because the robot
        # has a physical footprint.
        # ----------------------------------------------------

        occupied = grid._occupied_cells

        # ----------------------------------------------------
        # If there are no occupied cells, there is nothing
        # to inflate.
        # ----------------------------------------------------

        if occupied:

            # ------------------------------------------------
            # IMPORTANT:
            #
            # Only iterate through the ORIGINAL occupied set.
            #
            # Do not iterate through "blocked" because blocked
            # also contains UNKNOWN cells.
            # ------------------------------------------------

            inflated_cells = set()

            for cell_x, cell_y in occupied:

                for dx, dy in inflation_offsets:

                    nx = (
                        cell_x
                        +
                        dx
                    )

                    ny = (
                        cell_y
                        +
                        dy
                    )

                    # ----------------------------------------
                    # Ignore cells outside the map.
                    # ----------------------------------------

                    if (
                        nx < 0
                        or
                        nx >= grid.width_cells
                        or
                        ny < 0
                        or
                        ny >= grid.height_cells
                    ):

                        continue

                    inflated_cells.add(
                        (
                            nx,
                            ny,
                        )
                    )

            # ------------------------------------------------
            # Add the inflated OCCUPIED region to the already
            # blocked UNKNOWN + OCCUPIED cells.
            # ------------------------------------------------

            blocked.update(
                inflated_cells
            )

        # ----------------------------------------------------
        # Final planner collision set.
        # ----------------------------------------------------

        self.blocked_cells = blocked

    # ========================================================
    # APPLY DYNAMIC OBSTACLES
    # ========================================================

    def _apply_dynamic_obstacles(self):
        """
        Add temporary dynamic obstacle cells to the planner's
        collision set.

        The persistent occupancy grid is never modified.
        """

        dynamic_cells = (
            self._build_dynamic_obstacle_cells()
        )

        if dynamic_cells:

            self.blocked_cells.update(
                dynamic_cells
            )

    # ========================================================
    # DYNAMIC OBSTACLE INFLATION
    # ========================================================

    def _build_dynamic_obstacle_cells(self):
        """
        Convert temporary WORLD-frame dynamic obstacle points
        into inflated GRID cells.

        These cells exist only for the current planning request.
        The persistent occupancy grid is never modified.
        """

        if not self.dynamic_obstacle_points:
            return set()

        dynamic_cells = set()

        dynamic_radius_m = (
            ROBOT_BODY_RADIUS_M
            +
            DYNAMIC_OBSTACLE_MARGIN_M
        )

        radius = max(
            1,
            int(
                math.ceil(
                    dynamic_radius_m
                    /
                    self.resolution
                )
            ),
        )

        # ----------------------------------------------------
        # Precompute circular inflation offsets.
        # ----------------------------------------------------

        radius_squared = (
            radius * radius
        )

        inflation_offsets = []

        for dy in range(
            -radius,
            radius + 1,
        ):

            for dx in range(
                -radius,
                radius + 1,
            ):

                if (
                    dx * dx
                    +
                    dy * dy
                    <=
                    radius_squared
                ):

                    inflation_offsets.append(
                        (
                            dx,
                            dy,
                        )
                    )

        # ----------------------------------------------------
        # Convert every dynamic obstacle WORLD point into
        # a GRID cell and inflate it.
        # ----------------------------------------------------

        for world_x, world_y in (
            self.dynamic_obstacle_points
        ):

            grid_cell = (
                self.grid.world_to_grid(
                    world_x,
                    world_y,
                )
            )

            print(
                f"[A* DYNAMIC] "
                f"WORLD=({world_x:+.3f},{world_y:+.3f}) | "
                f"GRID={grid_cell} | "
                f"RADIUS={radius} cells"
            )

            if grid_cell is None:
                continue

            cell_x, cell_y = grid_cell

            for dx, dy in inflation_offsets:

                nx = (
                    cell_x
                    +
                    dx
                )

                ny = (
                    cell_y
                    +
                    dy
                )

                if (
                    nx < 0
                    or
                    nx >= self.grid.width_cells
                    or
                    ny < 0
                    or
                    ny >= self.grid.height_cells
                ):

                    continue

                dynamic_cells.add(
                    (
                        nx,
                        ny,
                    )
                )

        return dynamic_cells
    
    # ========================================================
    # CELL VALIDATION
    # ========================================================

    def _is_free(
        self,
        cell,
    ):

        return cell not in (
            self.blocked_cells
        )


    # ========================================================
    # HEURISTIC
    # ========================================================

    @staticmethod
    def _heuristic(
        a,
        b,
    ):

        dx = (
            a[0] - b[0]
        )

        dy = (
            a[1] - b[1]
        )

        return math.sqrt(
            dx * dx
            +
            dy * dy
        )


    # ========================================================
    # A*
    # ========================================================

    def plan_grid_path(
        self,
        start_cell,
        goal_cell,
    ):

        print(
            f"[A* DEBUG] GRID SIZE = "
            f"{self.grid.width_cells} x {self.grid.height_cells}"
        )

        print(
            f"[A* DEBUG] TOTAL CELLS = "
            f"{self.grid.width_cells * self.grid.height_cells:,}"
        )

        if not self._is_free(start_cell):

            # --------------------------------------------------------
            # The start cell may be blocked by a temporary dynamic
            # obstacle detected by LiDAR.
            #
            # The robot is already physically located here, so allow
            # A* to start from this cell and find a safe path away
            # from the dynamic obstacle.
            #
            # Static OCCUPIED / UNKNOWN cells are still rejected.
            # --------------------------------------------------------

            start_is_static_blocked = (
                start_cell not in self.grid._free_cells
            )

            print(
                "[A* START DEBUG] "
                f"START_CELL={start_cell} | "
                f"BLOCKED={start_cell in self.blocked_cells} | "
                f"FREE={start_cell in self.grid._free_cells} | "
                f"OCCUPIED={start_cell in self.grid._occupied_cells} | "
                f"STATIC_BLOCKED={start_is_static_blocked}"
            )

            if start_is_static_blocked:

                raise ValueError(
                    "Start position is inside "
                    "an occupied/unknown area."
                )

            # --------------------------------------------------------
            # Start cell is free in the persistent map but temporarily
            # blocked by a dynamic obstacle.
            #
            # Remove ONLY this start cell from the temporary planner
            # collision set.
            # --------------------------------------------------------

            self.blocked_cells.discard(
                start_cell
            )

        if not self._is_free(
            goal_cell
        ):

            raise ValueError(
                "Goal position is inside "
                "an occupied/unknown area."
            )

        astar_start = time.perf_counter()
        expanded_cells = 0

        open_heap = []

        heapq.heappush(
            open_heap,
            (
                0.0,
                start_cell,
            ),
        )

        came_from = {}

        cost_so_far = {
            start_cell: 0.0
        }

        while open_heap:

            _, current = (
                heapq.heappop(
                    open_heap
                )
            )

            expanded_cells += 1

            if current == goal_cell:

                astar_time = (
                    time.perf_counter()
                    -
                    astar_start
                )

                print(
                    f"[A* DEBUG] SEARCH SUCCESS | "
                    f"TIME={astar_time:.3f}s | "
                    f"EXPANDED={expanded_cells:,} | "
                    f"PATH CELLS={len(came_from):,}"
                )

                return self._reconstruct_path(
                    came_from,
                    current,
                )

            for dx, dy in NEIGHBOURS:

                neighbour = (
                    current[0] + dx,
                    current[1] + dy,
                )

                # ------------------------------------------------
                # Bounds.
                # ------------------------------------------------

                if (
                    neighbour[0] < 0
                    or
                    neighbour[0]
                    >= self.grid.width_cells
                    or
                    neighbour[1] < 0
                    or
                    neighbour[1]
                    >= self.grid.height_cells
                ):

                    continue

                # ------------------------------------------------
                # Collision.
                # ------------------------------------------------

                if not self._is_free(
                    neighbour
                ):

                    continue

                # ------------------------------------------------
                # DIAGONAL CORNER-CUTTING PROTECTION
                # ------------------------------------------------

                if dx != 0 and dy != 0:

                    side_x = (
                        current[0] + dx,
                        current[1],
                    )

                    side_y = (
                        current[0],
                        current[1] + dy,
                    )

                    # Both side-adjacent cells must be free.
                    # This prevents crossing blocked corners.

                    if (
                        not self._is_free(side_x)
                        or not self._is_free(side_y)
                    ):

                        continue

                # ------------------------------------------------
                # Diagonal movement costs √2.
                # ------------------------------------------------

                if (
                    dx != 0
                    and
                    dy != 0
                ):

                    movement_cost = math.sqrt(
                        2.0
                    )

                else:

                    movement_cost = 1.0

                if self._clearance_penalty is not None:
                    movement_cost *= 1.0 + self._clearance_penalty[neighbour[1], neighbour[0]]
                new_cost = (
                    cost_so_far[current]
                    +
                    movement_cost
                )

                if (
                    neighbour not in cost_so_far
                    or
                    new_cost
                    <
                    cost_so_far[neighbour]
                ):

                    cost_so_far[
                        neighbour
                    ] = new_cost

                    priority = (
                        new_cost
                        +
                        self._heuristic(
                            neighbour,
                            goal_cell,
                        )
                    )

                    heapq.heappush(
                        open_heap,
                        (
                            priority,
                            neighbour,
                        ),
                    )

                    came_from[
                        neighbour
                    ] = current

        astar_time = (
            time.perf_counter()
            -
            astar_start
        )

        print(
            f"[A* DEBUG] SEARCH FAILED | "
            f"TIME={astar_time:.3f}s | "
            f"EXPANDED={expanded_cells:,}"
        )

        return None


    # ========================================================
    # RECONSTRUCT
    # ========================================================

    @staticmethod
    def _reconstruct_path(
        came_from,
        current,
    ):

        path = [
            current
        ]

        while current in came_from:

            current = (
                came_from[current]
            )

            path.append(
                current
            )

        path.reverse()

        return path


    # ========================================================
    # WORLD PATH
    # ========================================================

    def plan_world_path(
        self,
        start_x,
        start_y,
        goal_x,
        goal_y,
    ):

        start_cell = (
            self.grid.world_to_grid(
                start_x,
                start_y,
            )
        )

        goal_cell = (
            self.grid.world_to_grid(
                goal_x,
                goal_y,
            )
        )

        if start_cell is None:

            raise ValueError(
                "Start position is outside "
                "the occupancy map."
            )

        if goal_cell is None:

            raise ValueError(
                "Goal position is outside "
                "the occupancy map."
            )

        grid_path = (
            self.plan_grid_path(
                start_cell,
                goal_cell,
            )
        )

        if grid_path is None:

            return None

        world_path = []

        for grid_x, grid_y in grid_path:

            world_point = (
                self.grid.grid_to_world(
                    grid_x,
                    grid_y,
                )
            )

            if world_point is None:

                continue

            world_path.append(
                world_point
            )

        return world_path

# ============================================================
# BACKGROUND PROCESS WORKER
# ============================================================

def run_astar_process(
    result_queue,
    request_id,
    occupancy_grid,
    start_x,
    start_y,
    goal_x,
    goal_y,
    dynamic_obstacle_points=None,
    *,
    smooth=False,
    round_corners=False,
):
    """
    Run A* inside a completely separate Python process.

    IMPORTANT:
        This function must not access the GUI.

    It receives:
        - a copy of the occupancy grid
        - start position
        - goal position

    It returns:
        request_id
        world_path
        error
    """

    try:

        worker_start = time.perf_counter()

        print(
            f"[AUTO-PROCESS] Worker started | "
            f"Request #{request_id}"
        )

        # ========================================================
        # PLANNER CONSTRUCTION
        # ========================================================

        planner_start = time.perf_counter()

        planner = AStarPlanner(
            occupancy_grid,
            dynamic_obstacle_points,
        )

        planner_time = (
            time.perf_counter()
            -
            planner_start
        )

        print(
            f"[AUTO-PERF] PLANNER CONSTRUCTION | "
            f"{planner_time * 1000.0:.2f} ms"
        )

        # ========================================================
        # A* WORLD PATH
        # ========================================================

        astar_start = time.perf_counter()

        world_path = (
            planner.plan_world_path(
                start_x,
                start_y,
                goal_x,
                goal_y,
            )
        )

        if smooth and world_path:
            from path_smoother import PathSmoother

            # Preserve clearance through smoothing and validate the exact
            # endpoints inside this worker before motion.
            path = [(start_x, start_y), *world_path, (goal_x, goal_y)]
            smoother = PathSmoother(occupancy_grid, dynamic_obstacle_points)
            world_path = smoother.smooth(path, clearance=planner.clearance)
            if round_corners:
                world_path = smoother.round_corners(world_path, planner.clearance)

        astar_world_time = (
            time.perf_counter()
            -
            astar_start
        )

        print(
            f"[AUTO-PERF] PLAN WORLD PATH | "
            f"{astar_world_time * 1000.0:.2f} ms"
        )

        # ========================================================
        # TOTAL PROCESS WORK
        # ========================================================

        worker_time = (
            time.perf_counter()
            -
            worker_start
        )

        print(
            f"[AUTO-PERF] ASTAR WORKER TOTAL | "
            f"{worker_time * 1000.0:.2f} ms"
        )

        print(
            f"[AUTO-PROCESS] Worker finished | "
            f"Request #{request_id}"
        )

        result_queue.put(
            (
                request_id,
                world_path,
                None,
            )
        )

    except Exception as exc:

        print(
            f"[AUTO-PROCESS] Worker error | "
            f"Request #{request_id} | "
            f"{exc}"
        )

        result_queue.put(
            (
                request_id,
                None,
                str(exc),
            )
        )
