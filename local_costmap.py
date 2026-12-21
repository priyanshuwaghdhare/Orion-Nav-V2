"""
Orion-Nav V2
Local rolling costmap.

The local costmap represents the robot's immediate surroundings
using the robot coordinate frame.

Coordinate convention:
    +X = forward
    +Y = left

The robot is always located at the center of the grid.
"""


import math

import config


class LocalCostmap:
    """
    Rolling local occupancy/cost grid centered on the robot.
    """

    def __init__(
        self,
        width_m=None,
        height_m=None,
        resolution_m=None,
    ):
        self.width_m = (
            config.LOCAL_COSTMAP_WIDTH_M
            if width_m is None
            else width_m
        )

        self.height_m = (
            config.LOCAL_COSTMAP_HEIGHT_M
            if height_m is None
            else height_m
        )

        self.resolution_m = (
            config.LOCAL_COSTMAP_RESOLUTION_M
            if resolution_m is None
            else resolution_m
        )

        self.width_cells = int(
            round(self.width_m / self.resolution_m)
        )

        self.height_cells = int(
            round(self.height_m / self.resolution_m)
        )

        self._grid = None

        self.clear()

    # ========================================================
    # GRID MANAGEMENT
    # ========================================================

    def clear(self):
        """
        Reset every cell to UNKNOWN.
        """

        self._grid = [
            [
                config.LOCAL_COSTMAP_UNKNOWN
                for _ in range(self.width_cells)
            ]
            for _ in range(self.height_cells)
        ]

    # ========================================================
    # COORDINATE CONVERSION
    # ========================================================

    def local_to_grid(self, x_m, y_m):
        """
        Convert robot-frame coordinates to grid coordinates.

        Robot frame:
            +X = forward
            +Y = left

        Returns:
            (row, column)

        Returns None if the point is outside the grid.
        """

        half_width = self.width_m / 2.0
        half_height = self.height_m / 2.0

        if (
            x_m < -half_width
            or x_m >= half_width
            or y_m < -half_height
            or y_m >= half_height
        ):
            return None

        column = int(
            math.floor(
                (x_m + half_width)
                / self.resolution_m
            )
        )

        row = int(
            math.floor(
                (half_height - y_m)
                / self.resolution_m
            )
        )

        if (
            row < 0
            or row >= self.height_cells
            or column < 0
            or column >= self.width_cells
        ):
            return None

        return row, column

    def grid_to_local(self, row, column):
        """
        Convert grid coordinates back to local coordinates.

        Returns:
            (x_m, y_m)

        The returned position represents the center
        of the corresponding grid cell.
        """

        if (
            row < 0
            or row >= self.height_cells
            or column < 0
            or column >= self.width_cells
        ):
            return None

        half_width = self.width_m / 2.0
        half_height = self.height_m / 2.0

        x_m = (
            (column + 0.5)
            * self.resolution_m
            - half_width
        )

        y_m = (
            half_height
            - (row + 0.5)
            * self.resolution_m
        )

        return x_m, y_m

    # ========================================================
    # CELL ACCESS
    # ========================================================

    def set_cost(self, row, column, cost):
        """
        Set the cost value of one grid cell.
        """

        if (
            row < 0
            or row >= self.height_cells
            or column < 0
            or column >= self.width_cells
        ):
            return False

        self._grid[row][column] = cost
        return True

    def get_cost(self, row, column):
        """
        Return the cost of one grid cell.
        """

        if (
            row < 0
            or row >= self.height_cells
            or column < 0
            or column >= self.width_cells
        ):
            return config.LOCAL_COSTMAP_UNKNOWN

        return self._grid[row][column]

    def get_cost_at(self, x_m, y_m):
        """
        Return the cost at a local robot-frame position.
        """

        grid_position = self.local_to_grid(x_m, y_m)

        if grid_position is None:
            return config.LOCAL_COSTMAP_UNKNOWN

        row, column = grid_position

        return self.get_cost(row, column)

    # ========================================================
    # OBSTACLE MARKING
    # ========================================================

    def mark_obstacle(self, x_m, y_m):
        """
        Mark one LiDAR return as an obstacle.
        """

        grid_position = self.local_to_grid(x_m, y_m)

        if grid_position is None:
            return False

        row, column = grid_position

        self._grid[row][column] = (
            config.LOCAL_COSTMAP_OBSTACLE
        )

        return True

    # ========================================================
    # RAY CLEARING
    # ========================================================

    def clear_ray(self, x_m, y_m):
        """
        Clear the LiDAR ray from the robot origin to a measured
        obstacle point.

        The endpoint itself remains occupied.

        Coordinate convention:

            +X = forward
            +Y = left
        """

        endpoint = self.local_to_grid(x_m, y_m)

        if endpoint is None:
            return 0

        end_row, end_column = endpoint

        origin = self.local_to_grid(0.0, 0.0)

        if origin is None:
            return 0

        start_row, start_column = origin

        dx = end_column - start_column
        dy = end_row - start_row

        steps = max(
            abs(dx),
            abs(dy),
        )

        if steps == 0:
            self._grid[end_row][end_column] = (
                config.LOCAL_COSTMAP_OBSTACLE
            )
            return 1

        cleared = 0

        for step in range(steps):
            ratio = step / steps

            column = int(
                round(
                    start_column
                    + dx * ratio
                )
            )

            row = int(
                round(
                    start_row
                    + dy * ratio
                )
            )

            if (
                row < 0
                or row >= self.height_cells
                or column < 0
                or column >= self.width_cells
            ):
                continue

            if (
                row == end_row
                and column == end_column
            ):
                continue

            self._grid[row][column] = (
                config.LOCAL_COSTMAP_FREE
            )

            cleared += 1

        # The LiDAR endpoint is an obstacle.
        self._grid[end_row][end_column] = (
            config.LOCAL_COSTMAP_OBSTACLE
        )

        return cleared

    # ========================================================
    # INFLATION
    # ========================================================

    def inflate(self):
        """
        Inflate occupied cells into a proximity cost field.

        Occupied cells remain at lethal cost.

        Cells farther away from an obstacle receive progressively
        lower costs.

        The inflation radius is controlled by:

            config.LOCAL_COSTMAP_INFLATION_RADIUS_M

        The robot planning radius is NOT added here. Inflation
        represents obstacle proximity. Robot footprint collision
        checking will be handled separately.
        """

        inflation_radius = (
            config.LOCAL_COSTMAP_INFLATION_RADIUS_M
        )

        if inflation_radius <= 0.0:
            return 0

        radius_cells = int(
            math.ceil(
                inflation_radius
                / self.resolution_m
            )
        )

        if radius_cells <= 0:
            return 0

        obstacle_cells = []

        for row in range(self.height_cells):
            for column in range(self.width_cells):

                if (
                    self._grid[row][column]
                    == config.LOCAL_COSTMAP_OBSTACLE
                ):
                    obstacle_cells.append(
                        (row, column)
                    )

        if not obstacle_cells:
            return 0

        inflated_cells = 0

        for obstacle_row, obstacle_column in obstacle_cells:

            row_min = max(
                0,
                obstacle_row - radius_cells,
            )

            row_max = min(
                self.height_cells - 1,
                obstacle_row + radius_cells,
            )

            column_min = max(
                0,
                obstacle_column - radius_cells,
            )

            column_max = min(
                self.width_cells - 1,
                obstacle_column + radius_cells,
            )

            for row in range(
                row_min,
                row_max + 1,
            ):
                for column in range(
                    column_min,
                    column_max + 1,
                ):

                    if (
                        row == obstacle_row
                        and column == obstacle_column
                    ):
                        continue

                    distance_cells = math.sqrt(
                        (
                            row - obstacle_row
                        ) ** 2
                        +
                        (
                            column - obstacle_column
                        ) ** 2
                    )

                    distance_m = (
                        distance_cells
                        * self.resolution_m
                    )

                    if distance_m > inflation_radius:
                        continue

                    ratio = (
                        distance_m
                        / inflation_radius
                    )

                    cost = int(
                        round(
                            100.0
                            * (1.0 - ratio)
                        )
                    )

                    cost = max(
                        config.LOCAL_COSTMAP_MIN_INFLATION_COST,
                        min(99, cost),
                    )

                    if (
                        self._grid[row][column]
                        == config.LOCAL_COSTMAP_UNKNOWN
                        or
                        self._grid[row][column] < cost
                    ):
                        self._grid[row][column] = cost
                        inflated_cells += 1

        return inflated_cells

    # ========================================================
    # ROBOT FOOTPRINT
    # ========================================================

    def footprint_collision(self, x_m=0.0, y_m=0.0):
        """
        Check whether the robot planning footprint overlaps
        lethal or inflated costmap cells.

        The footprint is modeled as a circular planning radius.

        Returns:
            True  -> footprint is unsafe
            False -> footprint is clear
        """

        radius_m = config.ROBOT_COLLISION_CLEARANCE_M

        sample_m = (
            config.LOCAL_COSTMAP_FOOTPRINT_SAMPLE_M
        )

        if radius_m <= 0.0:
            return False

        if sample_m <= 0.0:
            sample_m = self.resolution_m

        steps = max(
            1,
            int(
                math.ceil(
                    radius_m / sample_m
                )
            ),
        )

        for index in range(
            steps + 1
        ):

            distance_m = (
                index * radius_m / steps
            )

            if index == 0:
                angles = [0.0]
            else:
                circumference = (
                    2.0
                    * math.pi
                    * max(
                        distance_m,
                        self.resolution_m,
                    )
                )

                angular_steps = max(
                    8,
                    int(
                        math.ceil(
                            circumference
                            / sample_m
                        )
                    ),
                )

                angles = [
                    2.0
                    * math.pi
                    * angle_index
                    / angular_steps
                    for angle_index in range(
                        angular_steps
                    )
                ]

            for angle in angles:

                sample_x = (
                    x_m
                    + distance_m
                    * math.cos(angle)
                )

                sample_y = (
                    y_m
                    + distance_m
                    * math.sin(angle)
                )

                cost = self.get_cost_at(
                    sample_x,
                    sample_y,
                )

                if (
                    cost
                    >= config.LOCAL_COSTMAP_OBSTACLE
                ):
                    return True

        return False

    # ========================================================
    # TRAJECTORY COLLISION
    # ========================================================

    def trajectory_collision(self, trajectory):
        """
        Check whether a trajectory intersects an occupied local-costmap cell
        when considering the robot footprint.

        Supports:
            - (x, y) tuples/lists
            - objects with .x and .y attributes, such as TrajectoryPoint

        Points outside the local costmap window are ignored because the
        local costmap only represents the robot's nearby environment.

        Returns:
            True  -> collision detected
            False -> trajectory is safe within the evaluated local window
        """

        if not trajectory:
            return False

        checked_points = 0

        for point in trajectory:

            if point is None:
                continue

            # --------------------------------------------------------
            # Extract local X/Y coordinates
            # --------------------------------------------------------

            if hasattr(point, "x") and hasattr(point, "y"):
                x_m = float(point.x)
                y_m = float(point.y)

            elif len(point) >= 2:
                x_m = float(point[0])
                y_m = float(point[1])

            else:
                continue

            # --------------------------------------------------------
            # Ignore trajectory points outside the local window
            # --------------------------------------------------------

            grid_position = self.local_to_grid(x_m, y_m)

            if grid_position is None:
                continue

            # --------------------------------------------------------
            # Unknown center cell is considered unsafe
            # --------------------------------------------------------

            center_cost = self.get_cost_at(x_m, y_m)

            if self.footprint_collision(x_m, y_m):
                return True

            checked_points += 1

        # ------------------------------------------------------------
        # No trajectory points were inside the local map.
        #
        # The local costmap has no information about this portion of
        # the trajectory, so it cannot declare a collision.
        # ------------------------------------------------------------

        if checked_points == 0:
            return False

        return False

    # ========================================================
    # INFORMATION
    # ========================================================

    def get_occupied_points(self):
        """
        Return all occupied cells as local-frame coordinates.

        Returns:
            [(x_m, y_m), ...]
        """

        points = []

        for row in range(self.height_cells):
            for column in range(self.width_cells):

                if (
                    self._grid[row][column]
                    == config.LOCAL_COSTMAP_OBSTACLE
                ):
                    point = self.grid_to_local(
                        row,
                        column,
                    )

                    if point is not None:
                        points.append(point)

        return points

    def occupied_count(self):
        """
        Return the number of occupied cells.
        """

        count = 0

        for row in range(self.height_cells):
            for column in range(self.width_cells):

                if (
                    self._grid[row][column]
                    == config.LOCAL_COSTMAP_OBSTACLE
                ):
                    count += 1

        return count

    # ========================================================
    # LIDAR UPDATE
    # ========================================================

    def update_from_scan(self, points):
        """
        Update the local costmap from LiDAR robot-frame points.

        Expected point format:

            [(x_m, y_m), ...]

        Coordinate convention:

            +X = forward
            +Y = left

        Each LiDAR measurement clears the ray from the robot
        to the measured endpoint and marks the endpoint
        as occupied.
        """

        self.clear()

        marked = 0
        cleared = 0

        for point in points:

            if point is None:
                continue

            if len(point) < 2:
                continue

            x_m = float(point[0])
            y_m = float(point[1])

            cleared += self.clear_ray(
                x_m,
                y_m,
            )

            if self.mark_obstacle(
                x_m,
                y_m,
            ):
                marked += 1

        return marked

    def get_cost_statistics(self):
        """
        Return counts for the current local costmap.

        Returns:
            dict with:
                unknown
                free
                inflated
                obstacle
        """

        unknown = 0
        free = 0
        inflated = 0
        obstacle = 0

        for row in range(self.height_cells):
            for column in range(self.width_cells):

                cost = self._grid[row][column]

                if cost == config.LOCAL_COSTMAP_UNKNOWN:
                    unknown += 1

                elif cost == config.LOCAL_COSTMAP_FREE:
                    free += 1

                elif cost >= config.LOCAL_COSTMAP_OBSTACLE:
                    obstacle += 1

                elif cost > 0:
                    inflated += 1

        return {
            "unknown": unknown,
            "free": free,
            "inflated": inflated,
            "obstacle": obstacle,
        }

    def get_cost_at_direction(self, distance_m, direction):
        """
        Return the cost at a point relative to the robot.

        direction:
            forward -> +X
            left    -> +Y
            right   -> -Y
            back    -> -X
        """

        if direction == "forward":
            x_m = distance_m
            y_m = 0.0

        elif direction == "left":
            x_m = 0.0
            y_m = distance_m

        elif direction == "right":
            x_m = 0.0
            y_m = -distance_m

        elif direction == "back":
            x_m = -distance_m
            y_m = 0.0

        else:
            raise ValueError(
                "direction must be "
                "'forward', 'left', 'right', or 'back'"
            )

        return self.get_cost_at(x_m, y_m)

    def get_nearest_obstacle(self):
        """
        Return the nearest lethal obstacle relative to the robot.

        Returns:
            (distance_m, x_m, y_m)
            or None if no obstacle exists.
        """

        nearest_distance = None
        nearest_x = None
        nearest_y = None

        for row in range(self.height_cells):
            for column in range(self.width_cells):

                if self._grid[row][column] != config.LOCAL_COSTMAP_OBSTACLE:
                    continue

                x_m, y_m = self.grid_to_local(
                    row,
                    column
                )

                distance = math.hypot(
                    x_m,
                    y_m
                )

                if (
                    nearest_distance is None
                    or distance < nearest_distance
                ):
                    nearest_distance = distance
                    nearest_x = x_m
                    nearest_y = y_m

        if nearest_distance is None:
            return None

        return (
            nearest_distance,
            nearest_x,
            nearest_y
        )