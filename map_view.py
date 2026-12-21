"""
Orion-Nav V2
2D MAP / WORLD Visualization

This module is visualization only.

Responsibilities
----------------
MAIN VIEW
    - Fixed MAP/WORLD grid
    - Fixed MAP/WORLD axes
    - Live LiDAR
    - Robot pose
    - Robot heading
    - Robot local coordinate frame
    - Pan
    - Zoom
    - Fit

MAPPING VIEW
    - Everything above
    - Persistent occupied occupancy cells

This module does NOT:
    - communicate with ESP32
    - parse LiDAR packets
    - calculate odometry
    - calculate localization
    - transform LiDAR sensor geometry
    - build the occupancy map

The caller supplies LiDAR points already transformed into
MAP/WORLD coordinates.

Coordinate convention
---------------------

MAP / WORLD:

    +X = forward from initial robot heading
    +Y = left
    theta = counter-clockwise

ROBOT:

    +X = forward
    +Y = left

The MAP/WORLD frame is fixed.

The robot moves and rotates inside that frame.

The world/grid NEVER rotates with the robot.
"""

from __future__ import annotations

import math
from pathlib import Path
import numpy as np
from typing import Iterable

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QPainter,
    QPen,
    QPixmap,
    QImage,
    QTransform,
)
from PySide6.QtGui import QPolygonF
from PySide6.QtWidgets import (
    QFrame,
    QVBoxLayout,
    QWidget,
)


# ============================================================
# CONSTANTS
# ============================================================

# ------------------------------------------------------------
# View scale
# ------------------------------------------------------------

DEFAULT_ZOOM = 120.0

MIN_ZOOM = 20.0
MAX_ZOOM = 500.0

ZOOM_STEP = 1.20


# ------------------------------------------------------------
# Grid
# ------------------------------------------------------------

GRID_MINOR_SPACING_M = 0.10
GRID_MAJOR_SPACING_M = 0.50


# ------------------------------------------------------------
# Robot
# ------------------------------------------------------------

ROBOT_DISPLAY_DIAMETER_M = 0.15

ROBOT_FRAME_LENGTH_M = 0.30


# ------------------------------------------------------------
# LiDAR
# ------------------------------------------------------------

LIDAR_POINT_RADIUS_PX = 2.5

# ============================================================
# INCREMENTAL LIVE LiDAR
# ============================================================

LIDAR_ANGLE_BIN_COUNT = 720

# ------------------------------------------------------------
# Fit
# ------------------------------------------------------------

FIT_MARGIN = 1.12


# ------------------------------------------------------------
# Robot icon
# ------------------------------------------------------------

ROBOT_ICON_PATH = (
    Path(__file__).resolve().parent
    / "assets"
    / "robot_icon.png"
)

# ------------------------------------------------------------
# Waypoint icon
# ------------------------------------------------------------

WAYPOINT_ICON_PATH = (
    Path(__file__).resolve().parent
    / "assets"
    / "waypoint_icon.png"
)
HOME_ICON_PATH = Path(__file__).resolve().parent / "assets" / "home_waypoint.png"


# ------------------------------------------------------------
# Occupancy visualization
# ------------------------------------------------------------

DEFAULT_MAP_RESOLUTION_M = 0.02

# The occupancy grid is large (600 x 600).
#
# We therefore refresh the visualization cache only when the
# occupancy update counter changes.
#
# The OccupancyGrid itself remains owned by ui.py.
# ------------------------------------------------------------


# ============================================================
# MAIN MAP VIEW
# ============================================================

class LidarMapView(QFrame):
    """
    Fixed MAP/WORLD 2D visualization.

    All incoming LiDAR coordinates are expected to already be
    expressed in MAP/WORLD coordinates.

    All incoming robot pose values are also MAP/WORLD values.

    No robotics calculations are performed here.
    """

    view_changed = Signal()

    waypoint_position_selected = Signal(
        float,
        float,
    )

    waypoint_orientation_selected = Signal(
        float,
    )
    home_position_selected = Signal(float, float)
    home_orientation_selected = Signal(float)
    normal_waypoint_edited = Signal(int, float)

    def __init__(
        self,
        parent: QWidget | None = None,
        show_occupancy_map: bool = False,
    ) -> None:

        super().__init__(parent)

        # ====================================================
        # DISPLAY OPTIONS
        # ====================================================

        self.show_occupancy_map = bool(
            show_occupancy_map
        )

        self.show_grid = True

        self.show_lidar = True

        self.show_robot = True

        # ====================================================
        # WAYPOINT COORDINATE PREVIEW
        # ====================================================
        #
        # When waypoint-selection mode is active, these store
        # the MAP/WORLD coordinate currently under the mouse.
        #
        # None means the cursor is not currently over the map.
        # ====================================================

        self.waypoint_preview_x = None
        self.waypoint_preview_y = None
        self.waypoint_preview_visible = False

        # Screen position of the mouse while previewing.
        self.waypoint_preview_screen_x = None
        self.waypoint_preview_screen_y = None

        # ====================================================
        # LIVE LIDAR
        # ====================================================

        # These are MAP/WORLD coordinates.
        #
        # They represent ONLY the latest valid completed scan.
        #
        # They are NOT the persistent occupancy map.

        self.lidar_points: list[
            tuple[float, float]
        ] = []

        # Number of the latest scan accepted by this renderer.
        #
        # This is informational only.
        self.lidar_scan_id = 0

        # ====================================================
        # INCREMENTAL LIVE LiDAR BUFFER
        # ====================================================

        # One displayed point for each LiDAR angular sector.
        #
        # The buffer is intentionally persistent between LiDAR
        # revolutions.
        #
        # A new measurement replaces only its own angular sector.
        #
        # This prevents the complete LiDAR display from being
        # cleared at the beginning of every revolution.

        self._lidar_bins: dict[
            int,
            tuple[float, float]
        ] = {}

        # Generation is kept only for diagnostics.
        #
        # IMPORTANT:
        # A generation change must NOT clear _lidar_bins.

        self._lidar_generation = None

        # ====================================================
        # AUTONOMOUS NAVIGATION
        # ====================================================

        # Accepted smoothed global path in MAP/WORLD coordinates.
        #
        # Each item is expected to contain:
        #
        #     (x, y)
        #
        # or an object with:
        #
        #     .x
        #     .y

        self.rrtx_detour_path = []
        self._local_overlay = QPixmap()
        self._local_overlay_pose = None
        self._local_overlay_size = (0.,0.)

        self.autonomous_path: list[
            tuple[float, float]
        ] = []

        # ====================================================
        # ROBOT POSE
        # ====================================================

        self.robot_x_m = 0.0

        self.robot_y_m = 0.0

        self.robot_heading_deg = 0.0

        # ====================================================
        # OCCUPANCY MAP
        # ====================================================

        self.occupancy_grid = None

        self._occupied_world_points: list[
            tuple[float, float]
        ] = []

        self._free_world_points: list[
            tuple[float, float]
        ] = []

        self._background_key = None
        self._background = QPixmap()
        self._occupancy_update_count = -1

        # ====================================================
        # ROBOT ICON
        # ====================================================

        self.robot_icon = QPixmap()

        if ROBOT_ICON_PATH.exists():

            self.robot_icon = QPixmap(
                str(ROBOT_ICON_PATH)
            )

        # ====================================================
        # VIEW STATE
        # ====================================================

        self.zoom = DEFAULT_ZOOM

        # MAP/WORLD coordinate displayed at viewport center.

        self.pan_x_m = 0.0

        self.pan_y_m = 0.0

        # ====================================================
        # MOUSE STATE
        # ====================================================

        self.dragging = False

        self.last_mouse_position = QPointF()

        # ====================================================
        # WAYPOINT STATE
        # ====================================================

        self.waypoint_selection_mode = False
        self.normal_waypoints = []
        self.selected_normal_id = None

        self.waypoint_visible = False

        self.waypoint_x_m = 0.0

        self.waypoint_y_m = 0.0

        # ----------------------------------------------------
        # Waypoint orientation.
        # ----------------------------------------------------

        self.waypoint_orientation_deg = None

        # ----------------------------------------------------
        # True while the radial orientation selector is open.
        # ----------------------------------------------------

        self.waypoint_orientation_selector_visible = False
        self.waypoint_orientation_selector_target = "normal"
        self.waypoint_hover_heading = None
        self.selection_waypoint_kind = "normal"

        # One independent Home marker, never part of the normal waypoint list.
        self.home_visible = False
        self.home_x_m = 0.0
        self.home_y_m = 0.0
        self.home_orientation_deg = None
        self.home_icon = QPixmap(str(HOME_ICON_PATH))

        # ----------------------------------------------------
        # Waypoint icon.
        # ----------------------------------------------------

        self.waypoint_icon = QPixmap(
            str(
                WAYPOINT_ICON_PATH
            )
        )

        # ====================================================
        # WIDGET CONFIGURATION
        # ====================================================

        self.setMinimumSize(
            500,
            400,
        )

        self.setFrameShape(
            QFrame.NoFrame
        )

        self.setMouseTracking(
            True
        )

        self.setFocusPolicy(
            Qt.StrongFocus
        )

        self.setObjectName(
            "LidarMapViewport"
        )

        self.setStyleSheet(
            """
            QFrame#LidarMapViewport {
                background: #091522;
                border: 1px solid #2b4961;
                border-radius: 4px;
            }
            """
        )

    # ========================================================
    # DISPLAY OPTIONS
    # ========================================================

    def set_grid_visible(
        self,
        visible: bool,
    ) -> None:

        self.show_grid = bool(
            visible
        )

        self.update()

    def set_lidar_visible(
        self,
        visible: bool,
    ) -> None:

        self.show_lidar = bool(
            visible
        )

        self.update()

    def set_robot_visible(
        self,
        visible: bool,
    ) -> None:

        self.show_robot = bool(
            visible
        )

        self.update()

    def set_occupancy_enabled(
        self,
        enabled: bool,
    ) -> None:

        self.show_occupancy_map = bool(
            enabled
        )

        self.update()

    # ========================================================
    # LIVE LIDAR
    # ========================================================

    def set_lidar_points(
        self,
        points: Iterable,
    ) -> None:
        """
        Replace the displayed live LiDAR scan.

        Incoming points MUST be MAP/WORLD coordinates.

        Accepted formats:

            (x, y)

        or:

            {
                "x": x,
                "y": y,
            }

        IMPORTANT:

        An empty input does NOT erase the last valid scan.

        This prevents the renderer from visually flashing empty
        between valid completed LiDAR scans.
        """

        new_points = self._parse_world_points(
            points
        )

        # ----------------------------------------------------
        # Do not erase a valid scan because an empty/invalid
        # update arrived.
        # ----------------------------------------------------

        if not new_points:

            return

        self.lidar_points = new_points

        self.update()

    def update_lidar_point(
        self,
        generation: int,
        bin_index: int,
        x_m: float,
        y_m: float,
    ) -> None:
        """
        Update ONE live LiDAR angular sector.

        The previous value for this sector is replaced.

        The rest of the LiDAR display remains untouched.

        A new LiDAR revolution does NOT clear the display.
        """

        try:

            generation = int(
                generation
            )

            bin_index = int(
                bin_index
            )

            x_m = float(
                x_m
            )

            y_m = float(
                y_m
            )

        except (
            TypeError,
            ValueError,
        ):

            return

        # --------------------------------------------------------
        # Validate point.
        # --------------------------------------------------------

        if not (
            math.isfinite(x_m)
            and
            math.isfinite(y_m)
        ):

            return

        # --------------------------------------------------------
        # Validate angular bin.
        # --------------------------------------------------------

        if not (
            0
            <=
            bin_index
            <
            LIDAR_ANGLE_BIN_COUNT
        ):

            return

        # --------------------------------------------------------
        # Store generation for diagnostics only.
        #
        # DO NOT clear _lidar_bins here.
        # --------------------------------------------------------

        self._lidar_generation = generation

        # --------------------------------------------------------
        # Replace ONLY this angular sector.
        # --------------------------------------------------------

        self._lidar_bins[
            bin_index
        ] = (
            x_m,
            y_m,
        )

        # --------------------------------------------------------
        # Synchronize the visible point list.
        #
        # Maximum size = 720 points.
        # --------------------------------------------------------

        self.lidar_points = list(
            self._lidar_bins.values()
        )

        # --------------------------------------------------------
        # Request repaint.
        #
        # Qt will paint the newly updated state.
        # --------------------------------------------------------

        self.update()

    def update_lidar_scan(
        self,
        points: Iterable,
        scan_id: int | None = None,
    ) -> None:
        """
        Update the current live LiDAR scan.

        This is the preferred API used by ui.py.

        The old scan remains visible until a new valid scan
        arrives.
        """

        new_points = self._parse_world_points(
            points
        )

        if not new_points:

            return

        self.lidar_points = new_points

        if scan_id is not None:

            try:

                self.lidar_scan_id = int(
                    scan_id
                )

            except (
                TypeError,
                ValueError,
            ):

                pass

        self.update()

    def _parse_world_points(
        self,
        points: Iterable,
    ) -> list[tuple[float, float]]:
        """
        Validate and normalize incoming MAP/WORLD points.
        """

        if points is None:

            return []

        new_points = []

        try:

            iterator = iter(points)

        except TypeError:

            return []

        for point in iterator:

            try:

                if isinstance(
                    point,
                    dict,
                ):

                    x_m = float(
                        point["x"]
                    )

                    y_m = float(
                        point["y"]
                    )

                else:

                    x_m = float(
                        point[0]
                    )

                    y_m = float(
                        point[1]
                    )

            except (
                KeyError,
                IndexError,
                TypeError,
                ValueError,
            ):

                continue

            if not (
                math.isfinite(x_m)
                and
                math.isfinite(y_m)
            ):

                continue

            new_points.append(
                (
                    x_m,
                    y_m,
                )
            )

        return new_points

    def clear_lidar(
        self,
    ) -> None:
        """
        Explicitly clear the live LiDAR display.

        This is only called when the user presses CLEAR or
        another part of the UI intentionally requests clearing.
        """

        self.lidar_points.clear()

        self._lidar_bins.clear()

        self._lidar_generation = None

        self.update()

    def clear_points(
        self,
    ) -> None:

        self.clear_lidar()

    # ========================================================
    # AUTONOMOUS PATH / TRAJECTORY
    # ========================================================

    def set_rrtx_detour(self, path):
        parsed=self._parse_world_points(path or [])
        self.rrtx_detour_path=[(float(x),float(y)) for x,y in parsed]
        self.update()

    def clear_rrtx_detour(self):
        self.rrtx_detour_path=[]
        self.update()

    def set_local_costmap_overlay(self,costmap,pose):
        """Snapshot actual nonlethal inflation costs into a cached raster.

        The raster is located/rotated in fixed MAP frame using the pose at
        scan capture. No per-cell Qt painting is done in paintEvent.
        """
        from config import LOCAL_COSTMAP_OBSTACLE
        image=QImage(costmap.width_cells,costmap.height_cells,
                     QImage.Format_ARGB32_Premultiplied)
        image.fill(Qt.transparent)
        for y,row in enumerate(costmap._grid):
            for x,value in enumerate(row):
                if value>=LOCAL_COSTMAP_OBSTACLE:
                    image.setPixelColor(x,y,QColor(239,73,75,190))
                elif 0<value<LOCAL_COSTMAP_OBSTACLE:
                    image.setPixelColor(x,y,QColor(246,114,128,int(36+value*.95)))
        self._local_overlay=QPixmap.fromImage(image)
        self._local_overlay_pose=(float(pose.x),float(pose.y),float(pose.theta))
        self._local_overlay_size=(float(costmap.width_m),float(costmap.height_m))
        self.update()

    def clear_local_costmap_overlay(self):
        self._local_overlay=QPixmap()
        self._local_overlay_pose=None
        self.update()

    def _draw_local_overlay(self,painter):
        if self._local_overlay_pose is None or self._local_overlay.isNull():
            return
        x,y,theta=self._local_overlay_pose
        center=self.world_to_screen(x,y)
        w,h=self._local_overlay_size
        painter.save()
        painter.translate(center)
        # In this viewer MAP +X is screen UP and MAP +Y is screen LEFT.
        # Local raster columns are +robot-X, hence a -90 degree base turn.
        painter.rotate(-90.0-math.degrees(theta))
        painter.setRenderHint(QPainter.SmoothPixmapTransform,False)
        painter.drawPixmap(QRectF(-w*self.zoom*.5,-h*self.zoom*.5,
                                  w*self.zoom,h*self.zoom),self._local_overlay,
                           QRectF(0,0,self._local_overlay.width(),self._local_overlay.height()))
        painter.restore()

    def _draw_rrtx_detour(self,painter):
        if len(self.rrtx_detour_path)<2:
            return
        painter.save()
        glow=QPen(QColor(0,191,255,65));glow.setWidthF(8.)
        painter.setPen(glow)
        screen=[self.world_to_screen(x,y) for x,y in self.rrtx_detour_path]
        for a,b in zip(screen,screen[1:]):painter.drawLine(a,b)
        pen=QPen(QColor('#00BFFF'));pen.setWidthF(3.)
        painter.setPen(pen)
        for a,b in zip(screen,screen[1:]):painter.drawLine(a,b)
        painter.restore()

    def set_autonomous_path(
        self,
        path,
    ) -> None:
        """
        Set the accepted smoothed global path in MAP/WORLD coordinates.

        Accepted point formats:

            (x, y)

        or:

            object.x
            object.y
        """

        if path is None:

            self.autonomous_path = []

            self.update()

            return

        new_path = []

        try:

            iterator = iter(path)

        except TypeError:

            self.autonomous_path = []

            self.update()

            return

        for point in iterator:

            try:

                if hasattr(point, "x") and hasattr(point, "y"):

                    x_m = float(point.x)
                    y_m = float(point.y)

                else:

                    x_m = float(point[0])
                    y_m = float(point[1])

            except (
                AttributeError,
                IndexError,
                TypeError,
                ValueError,
            ):

                continue

            if not (
                math.isfinite(x_m)
                and
                math.isfinite(y_m)
            ):

                continue

            new_path.append(
                (
                    x_m,
                    y_m,
                )
            )

        self.autonomous_path = new_path

        self.update()




    def clear_autonomous_path(
        self,
    ) -> None:
        """
        Clear the accepted autonomous path
        from the visualization.
        """

        self.autonomous_path.clear()


        self.update()

    # ========================================================
    # ROBOT POSE
    # ========================================================

    def set_robot_pose(
        self,
        x_m: float,
        y_m: float,
        heading_deg: float,
    ) -> None:
        """
        Set robot pose in MAP/WORLD coordinates.
        """

        try:

            x_m = float(
                x_m
            )

            y_m = float(
                y_m
            )

            heading_deg = float(
                heading_deg
            )

        except (
            TypeError,
            ValueError,
        ):

            return

        if not (
            math.isfinite(x_m)
            and
            math.isfinite(y_m)
            and
            math.isfinite(heading_deg)
        ):

            return

        self.robot_x_m = x_m

        self.robot_y_m = y_m

        self.robot_heading_deg = (
            heading_deg
        )

        self.update()

    # ========================================================
    # OCCUPANCY MAP
    # ========================================================

    def set_occupancy_grid(
        self,
        occupancy_grid,
        force: bool = False,
    ) -> None:
        """
        Attach the persistent OccupancyGrid.

        The actual OccupancyGrid remains owned by ui.py.

        This renderer copies the occupied and free cell centers
        into lightweight visualization caches.
        """

        if occupancy_grid is None:

            return

        self.occupancy_grid = (
            occupancy_grid
        )

        # ----------------------------------------------------
        # Main view normally has occupancy disabled.
        #
        # We still retain the grid object so that the same API
        # works for both MapViewPanel and MappingViewPanel.
        # ----------------------------------------------------

        if not self.show_occupancy_map:

            return

        update_count = getattr(
            occupancy_grid,
            "update_count",
            0,
        )

        try:

            update_count = int(
                update_count
            )

        except (
            TypeError,
            ValueError,
        ):

            update_count = 0

        # ----------------------------------------------------
        # No change -> no expensive rebuild.
        # ----------------------------------------------------

        grid_key = (id(occupancy_grid), update_count,
                    occupancy_grid.width_cells, occupancy_grid.height_cells,
                    occupancy_grid.resolution, occupancy_grid.origin_x, occupancy_grid.origin_y)
        if not force and grid_key == getattr(self, '_occupancy_grid_key', None):

            return

        self._occupancy_update_count = (
            update_count
        )

        self._rebuild_occupancy_cache()
        self._occupancy_grid_key = grid_key

        self.update()

    def _rebuild_occupancy_cache(self) -> None:
        """Snapshot occupancy into one raster, not one Qt rectangle per cell.

        Both map axes are reversed in screen space (+X up, +Y left).
        The array snapshot also supplies world points for the existing FIT action.
        """
        self._background_key = None
        self._occupancy_image = QImage()
        grid = self.occupancy_grid
        self._occupied_world_points = []
        self._free_world_points = []
        if grid is None:
            return
        cells = np.asarray(grid.get_grid_copy(), dtype=np.int16).reshape(
            grid.height_cells, grid.width_cells)
        free = cells == 0
        occupied = cells == 100
        for mask, attribute in ((free, '_free_world_points'),
                                (occupied, '_occupied_world_points')):
            yy, xx = np.nonzero(mask)
            points = np.column_stack((grid.origin_x + (xx + .5) * grid.resolution,
                                      grid.origin_y + (yy + .5) * grid.resolution))
            setattr(self, attribute, points)
        pixels = np.zeros((*cells.shape, 4), dtype=np.uint8)
        pixels[free] = (44, 70, 90, 255)
        pixels[occupied] = (250, 250, 250, 255)
        pixels = np.ascontiguousarray(pixels.transpose(1, 0, 2)[::-1, ::-1])
        height, width, _ = pixels.shape
        self._occupancy_image = QImage(pixels.data, width, height, width * 4,
                                       QImage.Format_RGBA8888).copy()
        self._occupancy_bounds = (grid.origin_x, grid.origin_y,
                                  grid.width_m, grid.height_m)

    def clear_map_display(
        self,
    ) -> None:
        """
        Clear only the visualization cache.

        This does NOT clear the actual OccupancyGrid.

        Clearing the real map belongs to ui.py.
        """

        self.clear_rrtx_detour()
        self.clear_local_costmap_overlay()
        self._background_key = None
        self._occupied_world_points = []

        self._free_world_points = []

        self._occupancy_update_count = -1
        self._occupancy_grid_key = None
        self._occupancy_image = QImage()

        self.update()

    # ========================================================
    # WORLD <-> SCREEN
    # ========================================================

    def world_to_screen(
        self,
        x_m: float,
        y_m: float,
    ) -> QPointF:
        """
        Convert MAP/WORLD coordinates to Qt screen coordinates.

        MAP:

            +X = up
            +Y = left

        SCREEN:

            +X = right
            +Y = down

        Therefore:

            MAP +X -> screen UP
            MAP +Y -> screen LEFT

        Robot heading is deliberately NOT used here.

        This is what keeps the world fixed.
        """

        center_x = (
            self.width()
            /
            2.0
        )

        center_y = (
            self.height()
            /
            2.0
        )

        dx = (
            x_m
            -
            self.pan_x_m
        )

        dy = (
            y_m
            -
            self.pan_y_m
        )

        screen_x = (
            center_x
            -
            dy
            *
            self.zoom
        )

        screen_y = (
            center_y
            -
            dx
            *
            self.zoom
        )

        return QPointF(
            screen_x,
            screen_y,
        )

    def screen_to_world(
        self,
        screen_x: float,
        screen_y: float,
    ) -> tuple[float, float]:
        """
        Convert Qt screen coordinates to MAP/WORLD coordinates.
        """

        center_x = (
            self.width()
            /
            2.0
        )

        center_y = (
            self.height()
            /
            2.0
        )

        world_y = (
            self.pan_y_m
            +
            (
                center_x
                -
                screen_x
            )
            /
            self.zoom
        )

        world_x = (
            self.pan_x_m
            +
            (
                center_y
                -
                screen_y
            )
            /
            self.zoom
        )

        return (
            world_x,
            world_y,
        )

    # ========================================================
    # GRID
    # ========================================================

    def _draw_grid(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw a fixed metric MAP/WORLD grid.
        """

        top_left = (
            self.screen_to_world(
                0,
                0,
            )
        )

        bottom_right = (
            self.screen_to_world(
                self.width(),
                self.height(),
            )
        )

        min_x = min(
            top_left[0],
            bottom_right[0],
        )

        max_x = max(
            top_left[0],
            bottom_right[0],
        )

        min_y = min(
            top_left[1],
            bottom_right[1],
        )

        max_y = max(
            top_left[1],
            bottom_right[1],
        )

        # ====================================================
        # MINOR GRID
        # ====================================================

        minor_pen = QPen(
            QColor("#0e1d2c")
        )

        minor_pen.setWidthF(
            0.5
        )

        painter.setPen(
            minor_pen
        )

        x = (
            math.floor(
                min_x
                /
                GRID_MINOR_SPACING_M
            )
            *
            GRID_MINOR_SPACING_M
        )

        while x <= max_x:

            p1 = (
                self.world_to_screen(
                    x,
                    min_y,
                )
            )

            p2 = (
                self.world_to_screen(
                    x,
                    max_y,
                )
            )

            painter.drawLine(
                p1,
                p2,
            )

            x += GRID_MINOR_SPACING_M

        y = (
            math.floor(
                min_y
                /
                GRID_MINOR_SPACING_M
            )
            *
            GRID_MINOR_SPACING_M
        )

        while y <= max_y:

            p1 = (
                self.world_to_screen(
                    min_x,
                    y,
                )
            )

            p2 = (
                self.world_to_screen(
                    max_x,
                    y,
                )
            )

            painter.drawLine(
                p1,
                p2,
            )

            y += GRID_MINOR_SPACING_M

        # ====================================================
        # MAJOR GRID
        # ====================================================

        major_pen = QPen(
            QColor("#243a50")
        )

        major_pen.setWidthF(
            0.9
        )

        painter.setPen(
            major_pen
        )

        x = (
            math.floor(
                min_x
                /
                GRID_MAJOR_SPACING_M
            )
            *
            GRID_MAJOR_SPACING_M
        )

        while x <= max_x:

            p1 = (
                self.world_to_screen(
                    x,
                    min_y,
                )
            )

            p2 = (
                self.world_to_screen(
                    x,
                    max_y,
                )
            )

            painter.drawLine(
                p1,
                p2,
            )

            x += GRID_MAJOR_SPACING_M

        y = (
            math.floor(
                min_y
                /
                GRID_MAJOR_SPACING_M
            )
            *
            GRID_MAJOR_SPACING_M
        )

        while y <= max_y:

            p1 = (
                self.world_to_screen(
                    min_x,
                    y,
                )
            )

            p2 = (
                self.world_to_screen(
                    max_x,
                    y,
                )
            )

            painter.drawLine(
                p1,
                p2,
            )

            y += GRID_MAJOR_SPACING_M

    # ========================================================
    # FIXED MAP AXES
    # ========================================================

    def _draw_axes(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw fixed MAP/WORLD axes.

        X+ is upward.

        Y+ is left.

        These axes NEVER rotate with the robot.
        """

        origin = (
            self.world_to_screen(
                0.0,
                0.0,
            )
        )

        # ----------------------------------------------------
        # X axis
        # ----------------------------------------------------

        x_pen = QPen(
            QColor("#4da3ff")
        )

        x_pen.setWidthF(
            1.2
        )

        painter.setPen(
            x_pen
        )

        x_start = (
            self.world_to_screen(
                -20.0,
                0.0,
            )
        )

        x_end = (
            self.world_to_screen(
                20.0,
                0.0,
            )
        )

        painter.drawLine(
            x_start,
            x_end,
        )

        # ----------------------------------------------------
        # Y axis
        # ----------------------------------------------------

        y_pen = QPen(
            QColor("#55c6b1")
        )

        y_pen.setWidthF(
            1.2
        )

        painter.setPen(
            y_pen
        )

        y_start = (
            self.world_to_screen(
                0.0,
                -20.0,
            )
        )

        y_end = (
            self.world_to_screen(
                0.0,
                20.0,
            )
        )

        painter.drawLine(
            y_start,
            y_end,
        )

        # ----------------------------------------------------
        # Origin
        # ----------------------------------------------------

        painter.setPen(
            QPen(
                QColor("#e1e6ec"),
                1.0,
            )
        )

        painter.setBrush(
            QBrush(
                QColor("#e1e6ec")
            )
        )

        painter.drawEllipse(
            origin,
            2.5,
            2.5,
        )

        # ----------------------------------------------------
        # Labels
        # ----------------------------------------------------

        painter.setPen(
            QColor("#62bfff")
        )

        painter.drawText(
            x_end
            +
            QPointF(
                6,
                4,
            ),
            "X+",
        )

        painter.setPen(
            QColor("#55c6b1")
        )

        painter.drawText(
            y_end
            +
            QPointF(
                -18,
                4,
            ),
            "Y+",
        )

        painter.setPen(
            QColor("#707985")
        )

        painter.drawText(
            origin
            +
            QPointF(
                6,
                -6,
            ),
            "MAP 0,0",
        )

    # ========================================================
    # OCCUPANCY MAP RENDERING
    # ========================================================

    def _draw_occupancy_map(self, painter: QPainter) -> None:
        image = getattr(self, '_occupancy_image', None)
        if not self.show_occupancy_map or image is None or image.isNull():
            return
        x, y, width_m, height_m = self._occupancy_bounds
        corner = self.world_to_screen(x + width_m, y + height_m)
        painter.save()
        try:
            painter.setRenderHint(QPainter.SmoothPixmapTransform, False)
            painter.drawImage(QRectF(corner.x(), corner.y(),
                                    height_m * self.zoom, width_m * self.zoom), image)
        finally:
            painter.restore()

    def _draw_autonomous_path(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw the accepted smoothed global path in MAP/WORLD coordinates.
        """

        if len(self.autonomous_path) < 2:

            return

        pen = QPen(
            QColor("#f0c674")
        )

        pen.setWidthF(
            4.0
        )

        painter.setPen(
            pen
        )

        previous = None

        for x_m, y_m in self.autonomous_path:

            point = (
                self.world_to_screen(
                    x_m,
                    y_m,
                )
            )

            if previous is not None:

                painter.drawLine(
                    previous,
                    point,
                )

            previous = point

    # ========================================================
    # AUTONOMOUS PATH
    # ========================================================


    # ========================================================
    # LIVE LIDAR
    # ========================================================

    def _draw_lidar_points(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw the latest valid live LiDAR scan.

        The points are already MAP/WORLD coordinates.
        """

        if not self.show_lidar:

            return

        if not self.lidar_points:

            return

        painter.setPen(
            Qt.NoPen
        )

        painter.setBrush(
            QBrush(
                QColor("#4da3ff")
            )
        )

        radius = (
            LIDAR_POINT_RADIUS_PX
        )

        for x_m, y_m in (
            self.lidar_points
        ):

            point = (
                self.world_to_screen(
                    x_m,
                    y_m,
                )
            )

            # ------------------------------------------------
            # Avoid unnecessary work for far-off points.
            # ------------------------------------------------

            if (
                point.x()
                <
                -10
                or
                point.x()
                >
                self.width()
                +
                10
                or
                point.y()
                <
                -10
                or
                point.y()
                >
                self.height()
                +
                10
            ):

                continue

            painter.drawEllipse(
                point,
                radius,
                radius,
            )

    # ========================================================
    # WAYPOINT
    # ========================================================

    def set_waypoint_selection_mode(
        self,
        enabled: bool,
    ) -> None:
        """
        Enable or disable waypoint position selection.

        When enabled, the next right click on the map selects
        a MAP/WORLD coordinate instead of starting map panning.
        """

        self.waypoint_selection_mode = bool(enabled)
        if self.waypoint_selection_mode:
            self.waypoint_orientation_selector_visible = False
            self.waypoint_hover_heading = None

        # Never keep an old drag operation alive when
        # entering waypoint-selection mode.
        self.dragging = False

        if self.waypoint_selection_mode:

            # Start with no preview until the mouse actually
            # moves over the map.
            self.waypoint_preview_visible = False

            self.waypoint_preview_x = None
            self.waypoint_preview_y = None
            self.waypoint_preview_screen_x = None
            self.waypoint_preview_screen_y = None

            self.setCursor(
                Qt.CrossCursor
            )

        else:

            # Completely remove the temporary preview state.
            self.waypoint_preview_visible = False

            self.waypoint_preview_x = None
            self.waypoint_preview_y = None
            self.waypoint_preview_screen_x = None
            self.waypoint_preview_screen_y = None

            self.setCursor(
                Qt.ArrowCursor
            )

        self.update()

    def clear_waypoint(
        self,
    ) -> None:
        """
        Remove the waypoint and all associated orientation
        state.
        """

        self.waypoint_visible = False

        self.waypoint_x_m = 0.0

        self.waypoint_y_m = 0.0

        self.waypoint_orientation_deg = 90.0

        self.waypoint_orientation_selector_visible = False

        self.waypoint_selection_mode = False

        self.dragging = False

        self.setCursor(
            Qt.ArrowCursor
        )

        self.update()

    def set_normal_waypoints(self, waypoints):
        """Display every completed normal waypoint; Home is not in this list."""
        self.normal_waypoints = [dict(point) for point in waypoints]
        if self.selected_normal_id is not None and not any(
                point['id'] == self.selected_normal_id for point in self.normal_waypoints):
            self.selected_normal_id = None
        self.update()

    def _draw_normal_waypoints(self, painter):
        original = (self.waypoint_visible, self.waypoint_x_m,
                    self.waypoint_y_m, self.waypoint_orientation_deg)
        try:
            for point in self.normal_waypoints:
                self.waypoint_visible = True
                self.waypoint_x_m = point['x']
                self.waypoint_y_m = point['y']
                self.waypoint_orientation_deg = point['heading_deg']
                self._draw_waypoint(painter)
                screen = self.world_to_screen(point['x'], point['y'])
                painter.save()
                label_font = QFont('Segoe UI', 9)
                label_font.setBold(True)
                painter.setFont(label_font)
                metrics = painter.fontMetrics()
                maximum_width = min(150, max(0, self.width() - 12))
                if maximum_width > 25:
                    name = metrics.elidedText(point.get('name', 'Waypoint'),
                                              Qt.ElideRight, maximum_width - 12)
                    label_width = min(maximum_width, metrics.horizontalAdvance(name) + 14)
                    label_height = max(20, metrics.height() + 6)
                    label_x = max(4.0, min(screen.x() - label_width / 2,
                                           self.width() - label_width - 4.0))
                    label_y = max(4.0, min(screen.y() - 59.0,
                                           self.height() - label_height - 4.0))
                    rect = QRectF(label_x, label_y, label_width, label_height)
                    painter.setPen(QPen(QColor('#527b98'), 1))
                    painter.setBrush(QBrush(QColor('#152635')))
                    painter.drawRoundedRect(rect, 5, 5)
                    painter.setPen(QColor('#a9e3ff'))
                    painter.drawText(rect, Qt.AlignCenter, name)
                painter.restore()
            # An unfinished new pin remains visible until its heading is chosen.
            if original[0] and self.selected_normal_id is None:
                self.waypoint_visible, self.waypoint_x_m, self.waypoint_y_m, self.waypoint_orientation_deg = original
                self._draw_waypoint(painter)
        finally:
            (self.waypoint_visible, self.waypoint_x_m,
             self.waypoint_y_m, self.waypoint_orientation_deg) = original

    def _normal_at_screen(self, x, y):
        for point in reversed(self.normal_waypoints):
            screen = self.world_to_screen(point['x'], point['y'])
            if math.hypot(x - screen.x(), y - screen.y()) <= 23.0:
                return point
        return None

    def set_home_waypoint(self, x_m: float, y_m: float, heading_deg=None) -> None:
        """Set the separate Home visual; the owner enforces uniqueness/persistence."""
        x_m = float(x_m)
        y_m = float(y_m)
        if not all(math.isfinite(v) for v in (x_m, y_m)):
            return
        if heading_deg is not None:
            heading_deg = float(heading_deg)
            if not math.isfinite(heading_deg):
                return
        self.home_x_m = x_m
        self.home_y_m = y_m
        self.home_orientation_deg = heading_deg
        self.home_visible = True
        self.update()

    def clear_home_waypoint(self) -> None:
        """Remove Home and cancel any pending Home orientation interaction."""
        self.home_visible = False
        self.home_x_m = 0.0
        self.home_y_m = 0.0
        self.home_orientation_deg = None
        if self.waypoint_orientation_selector_target == "home":
            self.waypoint_orientation_selector_visible = False
            self.waypoint_hover_heading = None
            self.waypoint_orientation_selector_target = "normal"
            self.setCursor(Qt.ArrowCursor)
        self.update()

    def home_screen_position(self) -> QPointF:
        return self.world_to_screen(self.home_x_m, self.home_y_m)

    def home_hit_test(self, screen_x: float, screen_y: float) -> bool:
        if not self.home_visible:
            return False
        point = self.home_screen_position()
        return math.hypot(screen_x - point.x(), screen_y - point.y()) <= 24.0

    def _draw_home_waypoint(self, painter: QPainter) -> None:
        if not self.home_visible:
            return
        point = self.home_screen_position()
        if self.home_icon.isNull():
            painter.setBrush(QColor("#4CFF00"))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(point, 9, 9)
        else:
            icon = self.home_icon.scaled(43, 43, Qt.KeepAspectRatio,
                                          Qt.SmoothTransformation)
            painter.drawPixmap(QPointF(point.x()-icon.width()/2,
                                       point.y()-icon.height()), icon)
        painter.setPen(QColor("#8AFF70"))
        painter.drawText(QPointF(point.x()+23,point.y()-43), "HOME")
        painter.setPen(QColor("#e1effb"))
        painter.drawText(QPointF(point.x()+23,point.y()-27),
                         f"X={self.home_x_m:+.3f} m")
        painter.drawText(QPointF(point.x()+23,point.y()-12),
                         f"Y={self.home_y_m:+.3f} m")
        if self.home_orientation_deg is not None:
            painter.drawText(QPointF(point.x()+23,point.y()+3),
                             f"θ={self.home_orientation_deg:+.1f}°")
        else:
            painter.drawText(QPointF(point.x()+23,point.y()+3), "θ=SELECT")

    # ========================================================
    # WAYPOINT ORIENTATION
    # ========================================================

    def open_waypoint_orientation_selector(self, target="normal") -> None:
        """Open a 16-direction selector for an existing normal/Home marker."""
        if target not in ("home", "normal"):
            return
        if target == "home" and not self.home_visible:
            return
        if target == "normal" and not self.waypoint_visible:
            return
        self.waypoint_orientation_selector_target = target
        self.waypoint_hover_heading = None
        self.waypoint_orientation_selector_visible = True
        self.setCursor(Qt.CrossCursor)
        self.update()

    def close_waypoint_orientation_selector(
        self,
    ) -> None:
        """
        Close the radial orientation selector.
        """

        self.waypoint_orientation_selector_visible = False
        self.waypoint_hover_heading = None
        self.setCursor(Qt.ArrowCursor)
        self.update()

    def normalize_waypoint_heading(
        self,
        heading_deg: float,
    ) -> float:
        """
        Normalize heading to:

            -180 <= heading < 180
        """

        return (
            (
                heading_deg
                +
                180.0
            )
            %
            360.0
        ) - 180.0

    def waypoint_screen_position(
        self,
    ) -> QPointF:
        """
        Return the waypoint position in screen coordinates.
        """

        if self.waypoint_orientation_selector_target == "home":
            return self.home_screen_position()
        return self.world_to_screen(self.waypoint_x_m, self.waypoint_y_m)

    def heading_from_screen_position(
        self,
        screen_x: float,
        screen_y: float,
    ) -> float:
        """
        Convert a screen position around the waypoint into
        the MAP/WORLD heading convention.

        MAP/WORLD convention:

            0°   = +X = screen UP
            +90° = +Y = screen LEFT
            180° = -X = screen DOWN
            -90° = -Y = screen RIGHT
        """

        waypoint_screen = (
            self.waypoint_screen_position()
        )

        dx_screen = (
            screen_x
            -
            waypoint_screen.x()
        )

        dy_screen = (
            screen_y
            -
            waypoint_screen.y()
        )

        # ----------------------------------------------------
        # Ignore clicks exactly at the waypoint center.
        # ----------------------------------------------------

        if (
            abs(dx_screen) < 0.001
            and
            abs(dy_screen) < 0.001
        ):

            return 0.0

        # ----------------------------------------------------
        # Convert screen direction into MAP/WORLD heading.
        #
        # Screen:
        #     right = +Xscreen
        #     down  = +Yscreen
        #
        # MAP:
        #     +X = up
        #     +Y = left
        # ----------------------------------------------------

        heading_rad = math.atan2(
            -dx_screen,
            -dy_screen,
        )

        heading_deg = math.degrees(
            heading_rad
        )

        return self.normalize_waypoint_heading(
            heading_deg
        )

    def snap_waypoint_heading(self, heading_deg: float) -> float:
        """Snap to 16 headings (22.5° steps) for finer goal alignment."""
        value = self.normalize_waypoint_heading(heading_deg)
        return self.normalize_waypoint_heading(math.floor(value / 22.5 + 0.5) * 22.5)

    def select_waypoint_orientation(self, screen_x: float, screen_y: float) -> None:
        heading_deg = self.snap_waypoint_heading(
            self.heading_from_screen_position(screen_x, screen_y)
        )
        target = self.waypoint_orientation_selector_target
        if target == "home":
            self.home_orientation_deg = heading_deg
        else:
            self.waypoint_orientation_deg = heading_deg
        self.close_waypoint_orientation_selector()
        if target == "home":
            self.home_orientation_selected.emit(heading_deg)
        elif self.selected_normal_id is not None:
            self.normal_waypoint_edited.emit(self.selected_normal_id, heading_deg)
        else:
            self.waypoint_orientation_selected.emit(heading_deg)

    def set_waypoint_position(
        self,
        x_m: float,
        y_m: float,
    ) -> None:
        """
        Set the waypoint in MAP/WORLD coordinates.
        """

        try:

            x_m = float(
                x_m
            )

            y_m = float(
                y_m
            )

        except (
            TypeError,
            ValueError,
        ):

            return

        if not (
            math.isfinite(x_m)
            and
            math.isfinite(y_m)
        ):

            return

        self.selected_normal_id = None
        self.waypoint_x_m = x_m

        self.waypoint_y_m = y_m

        self.waypoint_visible = True

        self.update()

    def _draw_waypoint(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw the selected waypoint using the supplied
        waypoint PNG icon.

        The waypoint coordinate represents the TIP of
        the pin, not the center of the image.

        The waypoint is stored in MAP/WORLD coordinates
        and converted using the same world_to_screen()
        transform as the map.
        """

        if not self.waypoint_visible:

            return

        # ----------------------------------------------------
        # Convert waypoint MAP/WORLD position to screen.
        # ----------------------------------------------------

        point = (
            self.world_to_screen(
                self.waypoint_x_m,
                self.waypoint_y_m,
            )
        )

        # ----------------------------------------------------
        # Make sure the icon was loaded successfully.
        # ----------------------------------------------------

        if self.waypoint_icon.isNull():

            # ------------------------------------------------
            # Fallback marker.
            #
            # This only appears if waypoint_icon.png cannot
            # be loaded.
            # ------------------------------------------------

            painter.setPen(
                QPen(
                    QColor("#ffffff"),
                    2.0,
                )
            )

            painter.setBrush(
                QBrush(
                    QColor("#4da3ff"),
                )
            )

            painter.drawEllipse(
                point,
                8.0,
                8.0,
            )

            return

        # ----------------------------------------------------
        # Fixed screen size.
        #
        # The waypoint icon remains readable even when the
        # user zooms the map.
        # ----------------------------------------------------

        icon_size = 34

        icon = (
            self.waypoint_icon.scaled(
                icon_size,
                icon_size,
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation,
            )
        )

        # ----------------------------------------------------
        # The bottom-center of the icon is the exact
        # waypoint coordinate.
        # ----------------------------------------------------

        icon_x = (
            point.x()
            -
            icon.width() / 2.0
        )

        icon_y = (
            point.y()
            -
            icon.height()
        )

        painter.drawPixmap(
            QPointF(
                icon_x,
                icon_y,
            ),
            icon,
        )

        # ----------------------------------------------------
        # Coordinate label.
        # ----------------------------------------------------

        painter.setPen(
            QColor("#e1effb")
        )

        # ----------------------------------------------------
        # Complete waypoint pose label.
        #
        # θ is the desired MAP/WORLD orientation.
        # ----------------------------------------------------

        heading_text = "θ=+90°"

        if (
            self.waypoint_orientation_deg
            is not None
        ):

            heading_text = (
                f"θ={self.waypoint_orientation_deg:+.0f}°"
            )

        label_x = (
            point.x()
            +
            18.0
        )

        label_y = (
            point.y()
            -
            22.0
        )

        painter.setPen(
            QColor("#e1effb")
        )

        painter.drawText(
            QPointF(
                label_x,
                label_y,
            ),
            (
                f"X={self.waypoint_x_m:+.3f} m"
            ),
        )

        painter.drawText(
            QPointF(
                label_x,
                label_y + 16.0,
            ),
            (
                f"Y={self.waypoint_y_m:+.3f} m"
            ),
        )

        painter.drawText(
            QPointF(
                label_x,
                label_y + 32.0,
            ),
            heading_text,
        )

        # Selector is drawn as a foreground overlay after both markers.

    def _draw_waypoint_orientation_selector(self, painter: QPainter) -> None:
        """Compact, hover-highlighted 16-direction wheel in MAP orientation."""
        if not self.waypoint_orientation_selector_visible:
            return
        center = self.waypoint_screen_position()
        outer = 83.0
        inner = 32.0
        current = (self.home_orientation_deg
                   if self.waypoint_orientation_selector_target == "home"
                   else self.waypoint_orientation_deg)
        heading = self.waypoint_hover_heading
        if heading is None:
            heading = current if current is not None else 0.0
        highlight = ("#62FF50" if self.waypoint_orientation_selector_target == "home"
                     else "#52B8FF")
        painter.save()
        painter.setBrush(QColor(16, 24, 34, 238))
        painter.setPen(QPen(QColor("#58738F"), 2))
        painter.drawEllipse(center, outer, outer)
        # Only the hovered/selected sector receives a soft fill.
        a = math.radians(heading)
        sector = QPolygonF([center])
        for i in range(13):
            t = a + math.radians(-11.25 + i * 22.5 / 12)
            sector.append(QPointF(center.x() - math.sin(t) * (outer-2),
                                  center.y() - math.cos(t) * (outer-2)))
        shade = QColor(highlight)
        shade.setAlpha(53)
        painter.setBrush(shade)
        painter.setPen(Qt.NoPen)
        painter.drawPolygon(sector)
        for i in range(16):
            a = math.radians(i * 22.5)
            dx, dy = -math.sin(a), -math.cos(a)
            start = QPointF(center.x() + dx * 55,center.y() + dy * 55)
            end = QPointF(center.x() + dx * 72,center.y() + dy * 72)
            chosen = abs(self.normalize_waypoint_heading(i*22.5-heading)) < 0.01
            painter.setPen(QPen(QColor(highlight if chosen else "#A2B6C8"),
                                3.5 if chosen else 1.7))
            painter.drawLine(start, end)
        painter.setBrush(QColor("#17212A"))
        painter.setPen(QPen(QColor(highlight), 1.4))
        painter.drawEllipse(center, inner, inner)
        painter.setPen(QColor("#E8F4FF"))
        painter.drawText(QRectF(center.x()-30, center.y()-13,60,24),
                         Qt.AlignCenter, f"{heading:+.1f}°")
        painter.setPen(QColor("#D8E7F5"))
        for angle, text in ((0,"0°"),(90,"90°"),(180,"180°"),(-90,"-90°")):
            a = math.radians(angle)
            at = QPointF(center.x()-math.sin(a)*102,center.y()-math.cos(a)*102)
            painter.drawText(QRectF(at.x()-22,at.y()-10,44,20),Qt.AlignCenter,text)
        painter.restore()

    def waypoint_hit_test(
        self,
        screen_x: float,
        screen_y: float,
    ) -> bool:
        """
        Return True when the supplied screen position is
        close enough to the waypoint pin to count as a click
        on the waypoint.
        """

        if not self.waypoint_visible:

            return False

        # Hit testing the normal marker must never depend on which
        # (normal/Home) orientation wheel was opened most recently.
        point = self.world_to_screen(self.waypoint_x_m, self.waypoint_y_m)

        dx = (
            screen_x
            -
            point.x()
        )

        dy = (
            screen_y
            -
            point.y()
        )

        distance = math.hypot(
            dx,
            dy,
        )

        # ----------------------------------------------------
        # The actual PNG is about 34 px high, but give the
        # user a larger and easier click target.
        # ----------------------------------------------------

        return distance <= 22.0

    # ========================================================
    # ROBOT
    # ========================================================

    def _draw_robot(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw the robot at its current MAP/WORLD pose.
        """

        if not self.show_robot:

            return

        center = (
            self.world_to_screen(
                self.robot_x_m,
                self.robot_y_m,
            )
        )

        # ====================================================
        # ROBOT ICON
        # ====================================================

        icon_size_px = max(
            8.0,
            ROBOT_DISPLAY_DIAMETER_M
            *
            self.zoom,
        )

        if not self.robot_icon.isNull():

            scaled = (
                self.robot_icon.scaled(
                    int(icon_size_px),
                    int(icon_size_px),
                    Qt.KeepAspectRatio,
                    Qt.SmoothTransformation,
                )
            )

            transform = (
                QTransform()
            )

            # Qt screen coordinates have Y downward.
            #
            # MAP heading is CCW.
            #
            # Therefore visual icon rotation uses the
            # opposite sign.

            transform.rotate(
                -self.robot_heading_deg
            )

            rotated = (
                scaled.transformed(
                    transform,
                    Qt.SmoothTransformation,
                )
            )

            painter.drawPixmap(
                QPointF(
                    center.x()
                    -
                    rotated.width()
                    /
                    2.0,

                    center.y()
                    -
                    rotated.height()
                    /
                    2.0,
                ),
                rotated,
            )

        else:

            # ------------------------------------------------
            # Fallback robot body.
            # ------------------------------------------------

            radius_px = (
                ROBOT_DISPLAY_DIAMETER_M
                *
                0.5
                *
                self.zoom
            )

            painter.setPen(
                QPen(
                    QColor("#9aa7b5"),
                    1.5,
                )
            )

            painter.setBrush(
                QBrush(
                    QColor("#1b3043")
                )
            )

            painter.drawEllipse(
                center,
                radius_px,
                radius_px,
            )

        # ====================================================
        # ROBOT LOCAL FRAME
        # ====================================================

        x_axis_world = (
            self._robot_local_to_world(
                ROBOT_FRAME_LENGTH_M,
                0.0,
            )
        )

        y_axis_world = (
            self._robot_local_to_world(
                0.0,
                ROBOT_FRAME_LENGTH_M,
            )
        )

        x_axis_end = (
            self.world_to_screen(
                x_axis_world[0],
                x_axis_world[1],
            )
        )

        y_axis_end = (
            self.world_to_screen(
                y_axis_world[0],
                y_axis_world[1],
            )
        )

        # ----------------------------------------------------
        # Robot X+
        # ----------------------------------------------------

        x_pen = QPen(
            QColor("#4da3ff")
        )

        x_pen.setWidthF(
            1.6
        )

        painter.setPen(
            x_pen
        )

        painter.drawLine(
            center,
            x_axis_end,
        )

        # ----------------------------------------------------
        # Robot Y+
        # ----------------------------------------------------

        y_pen = QPen(
            QColor("#55c6b1")
        )

        y_pen.setWidthF(
            1.6
        )

        painter.setPen(
            y_pen
        )

        painter.drawLine(
            center,
            y_axis_end,
        )

        # ----------------------------------------------------
        # Labels
        # ----------------------------------------------------

        painter.setPen(
            QColor("#62bfff")
        )

        painter.drawText(
            x_axis_end
            +
            QPointF(
                5,
                4,
            ),
            "X+",
        )

        painter.setPen(
            QColor("#55c6b1")
        )

        painter.drawText(
            y_axis_end
            +
            QPointF(
                -18,
                4,
            ),
            "Y+",
        )

        # ----------------------------------------------------
        # Robot center marker
        # ----------------------------------------------------

        painter.setPen(
            QPen(
                QColor("#dfe5eb"),
                1.0,
            )
        )

        painter.setBrush(
            Qt.NoBrush
        )

        painter.drawEllipse(
            center,
            3.0,
            3.0,
        )

    def _robot_local_to_world(
        self,
        x_robot_m: float,
        y_robot_m: float,
    ) -> tuple[float, float]:
        """
        Convert a robot-frame visualization vector into
        MAP/WORLD coordinates using the current robot pose.
        """

        theta = math.radians(
            self.robot_heading_deg
        )

        cos_theta = math.cos(
            theta
        )

        sin_theta = math.sin(
            theta
        )

        world_x = (
            self.robot_x_m
            +
            x_robot_m
            *
            cos_theta
            -
            y_robot_m
            *
            sin_theta
        )

        world_y = (
            self.robot_y_m
            +
            x_robot_m
            *
            sin_theta
            +
            y_robot_m
            *
            cos_theta
        )

        return (
            world_x,
            world_y,
        )

    # ========================================================
    # VIEW INFORMATION
    # ========================================================

    def _draw_view_info(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw compact engineering-style information.
        """

        painter.setPen(
            QColor("#7f8b98")
        )

        text = (
            f"LiDAR: "
            f"{len(self.lidar_points)} points    "
            f"Zoom: "
            f"{self.zoom:.1f} px/m"
        )

        if self.show_occupancy_map:

            text += (
                f"    OCC: "
                f"{len(self._occupied_world_points)}"
                f"    FREE: "
                f"{len(self._free_world_points)}"
            )

        painter.drawText(
            12,
            22,
            text,
        )

    # ========================================================
    # BUTTON ZOOM
    # ========================================================

    def zoom_in(
        self,
    ) -> None:
        """
        Zoom in using the viewport center as the anchor.
        """

        self.zoom = min(
            self.zoom * ZOOM_STEP,
            MAX_ZOOM,
        )

        self.view_changed.emit()

        self.update()

    def zoom_out(
        self,
    ) -> None:
        """
        Zoom out using the viewport center as the anchor.
        """

        self.zoom = max(
            self.zoom / ZOOM_STEP,
            MIN_ZOOM,
        )

        self.view_changed.emit()

        self.update()

    # ========================================================
    # FIT VIEW
    # ========================================================

    def fit_view(
        self,
    ) -> None:
        """
        Fit the visible data.

        MAIN VIEW:
            live LiDAR + robot

        MAPPING VIEW:
            occupancy + live LiDAR + robot
        """

        points: list[
            tuple[float, float]
        ] = []

        # ----------------------------------------------------
        # Persistent map
        # ----------------------------------------------------

        if self.show_occupancy_map:

            points.extend(
                self._occupied_world_points
            )

            points.extend(
                self._free_world_points
            )

        # ----------------------------------------------------
        # Live LiDAR
        # ----------------------------------------------------

        points.extend(
            self.lidar_points
        )

        # ----------------------------------------------------
        # Robot
        # ----------------------------------------------------

        points.append(
            (
                self.robot_x_m,
                self.robot_y_m,
            )
        )

        if not points:

            self.reset_view()

            return

        min_x = min(
            point[0]
            for point in points
        )

        max_x = max(
            point[0]
            for point in points
        )

        min_y = min(
            point[1]
            for point in points
        )

        max_y = max(
            point[1]
            for point in points
        )

        width_m = max(
            max_x - min_x,
            0.5,
        )

        height_m = max(
            max_y - min_y,
            0.5,
        )

        available_width = max(
            self.width()
            -
            64,
            100,
        )

        available_height = max(
            self.height()
            -
            64,
            100,
        )

        zoom_x = (
            available_width
            /
            width_m
            /
            FIT_MARGIN
        )

        zoom_y = (
            available_height
            /
            height_m
            /
            FIT_MARGIN
        )

        self.zoom = min(
            zoom_x,
            zoom_y,
        )

        self.zoom = max(
            MIN_ZOOM,
            min(
                self.zoom,
                MAX_ZOOM,
            ),
        )

        self.pan_x_m = (
            min_x
            +
            max_x
        ) / 2.0

        self.pan_y_m = (
            min_y
            +
            max_y
        ) / 2.0

        self.view_changed.emit()

        self.update()

    def reset_view(
        self,
    ) -> None:
        """
        Reset camera to the MAP origin.
        """

        self.zoom = DEFAULT_ZOOM

        self.pan_x_m = 0.0

        self.pan_y_m = 0.0

        self.view_changed.emit()

        self.update()

    # ========================================================
    # MOUSE 
    # ========================================================

    def mousePressEvent(
        self,
        event,
    ) -> None:
        """
        Handle mouse interaction.

        Normal mode:
            Left click + drag = pan.

        Waypoint selection mode:
            Right click = select waypoint position.

        Waypoint already selected:
            Left click on pin = open orientation wheel.

        Orientation wheel open:
            Left click near an arrow = select orientation.
        """

        mouse_position = (
            event.position()
        )

        screen_x = (
            mouse_position.x()
        )

        screen_y = (
            mouse_position.y()
        )

        # ====================================================
        # ORIENTATION SELECTOR
        # ====================================================

        if (
            self.waypoint_orientation_selector_visible
            and
            event.button()
            ==
            Qt.LeftButton
        ):

            waypoint_screen = (
                self.waypoint_screen_position()
            )

            dx = (
                screen_x
                -
                waypoint_screen.x()
            )

            dy = (
                screen_y
                -
                waypoint_screen.y()
            )

            distance = math.hypot(
                dx,
                dy,
            )

            # ------------------------------------------------
            # Only accept clicks inside the orientation wheel.
            # ------------------------------------------------

            if (
                distance >= 25.0
                and
                distance <= 95.0
            ):

                self.select_waypoint_orientation(
                    screen_x,
                    screen_y,
                )

                event.accept()

                return

            # ------------------------------------------------
            # Click outside the wheel.
            #
            # Close the selector and do not pan.
            # ------------------------------------------------

            self.close_waypoint_orientation_selector()

            event.accept()

            return

        # ====================================================
        # WAYPOINT POSITION SELECTION
        # ====================================================

        if (
            self.waypoint_selection_mode
            and
            event.button()
            ==
            Qt.RightButton
        ):

            waypoint_x, waypoint_y = (
                self.screen_to_world(
                    screen_x,
                    screen_y,
                )
            )

            if self.selection_waypoint_kind == "home":
                self.set_home_waypoint(waypoint_x, waypoint_y, None)
            else:
                self.set_waypoint_position(waypoint_x, waypoint_y)

            self.waypoint_selection_mode = False

            self.waypoint_preview_visible = False
            self.waypoint_preview_x = None
            self.waypoint_preview_y = None
            self.waypoint_preview_screen_x = None
            self.waypoint_preview_screen_y = None

            self.dragging = False

            self.setCursor(
                Qt.ArrowCursor
            )

            self.update()

            if self.selection_waypoint_kind == "home":
                self.home_position_selected.emit(waypoint_x, waypoint_y)
            else:
                self.waypoint_position_selected.emit(waypoint_x, waypoint_y)

            event.accept()

            return

        # Home marker gets its own orientation wheel without changing normal goal.
        if (not self.waypoint_selection_mode and self.home_visible
                and event.button() == Qt.LeftButton
                and self.home_hit_test(screen_x, screen_y)):
            self.dragging = False
            self.open_waypoint_orientation_selector("home")
            event.accept()
            return

        # ====================================================
        # OPEN ORIENTATION SELECTOR
        # ====================================================

        if not self.waypoint_selection_mode and event.button() == Qt.LeftButton:
            selected = self._normal_at_screen(screen_x, screen_y)
            if selected is not None:
                self.selected_normal_id = selected['id']
                self.waypoint_x_m = selected['x']
                self.waypoint_y_m = selected['y']
                self.waypoint_orientation_deg = selected['heading_deg']
                self.waypoint_visible = True
                self.dragging = False
                self.open_waypoint_orientation_selector('normal')
                event.accept()
                return
            if self.waypoint_visible and self.selected_normal_id is None \
                    and self.waypoint_hit_test(screen_x, screen_y):
                self.dragging = False
                self.open_waypoint_orientation_selector('normal')
                event.accept()
                return

        # ====================================================
        # NORMAL MAP PANNING
        # ====================================================

        if (
            event.button()
            ==
            Qt.LeftButton
        ):

            self.dragging = True

            self.last_mouse_position = (
                mouse_position
            )

            self.setCursor(
                Qt.ClosedHandCursor
            )

            event.accept()

            return

        super().mousePressEvent(
            event
        )

    def mouseMoveEvent(
        self,
        event,
    ) -> None:

        if self.waypoint_orientation_selector_visible:
            mouse = event.position()
            center = self.waypoint_screen_position()
            radius = math.hypot(mouse.x()-center.x(),mouse.y()-center.y())
            if 24 <= radius <= 110:
                hover = self.snap_waypoint_heading(
                    self.heading_from_screen_position(mouse.x(),mouse.y()))
            else:
                hover = None
            if hover != self.waypoint_hover_heading:
                self.waypoint_hover_heading = hover
                self.update()
            event.accept()
            return

        # ====================================================
        # WAYPOINT COORDINATE PREVIEW
        # ====================================================
        #
        # Only calculate the preview while waypoint
        # selection mode is active.
        #
        # IMPORTANT:
        #
        # Use the exact same screen_to_world() conversion
        # used by the actual right-click waypoint placement.
        # ====================================================

        if self.waypoint_selection_mode:

            mouse_position = event.position()

            preview_x, preview_y = (
                self.screen_to_world(
                    mouse_position.x(),
                    mouse_position.y(),
                )
            )

            self.waypoint_preview_x = preview_x
            self.waypoint_preview_y = preview_y

            self.waypoint_preview_screen_x = (
                mouse_position.x()
            )

            self.waypoint_preview_screen_y = (
                mouse_position.y()
            )

            self.waypoint_preview_visible = True

            self.update()

        # ====================================================
        # NORMAL MAP PANNING
        # ====================================================

        if self.dragging:

            current_position = (
                event.position()
            )

            delta = (
                current_position
                -
                self.last_mouse_position
            )

            # ------------------------------------------------
            # Horizontal screen movement corresponds to MAP Y.
            #
            # Dragging LEFT  -> view moves LEFT
            # Dragging RIGHT -> view moves RIGHT
            #
            # MAP +Y points LEFT on screen.
            # ------------------------------------------------

            self.pan_y_m += (
                delta.x()
                /
                self.zoom
            )

            # ------------------------------------------------
            # Vertical screen movement corresponds to MAP X.
            #
            # This direction is already correct.
            # DO NOT CHANGE IT.
            # ------------------------------------------------

            self.pan_x_m += (
                delta.y()
                /
                self.zoom
            )

            self.last_mouse_position = (
                current_position
            )

            self.view_changed.emit()

            self.update()

            event.accept()

            return

        super().mouseMoveEvent(
            event
        )

    def mouseReleaseEvent(
        self,
        event,
    ) -> None:

        if (
            event.button()
            ==
            Qt.LeftButton
        ):

            self.dragging = False

            self.setCursor(
                Qt.ArrowCursor
            )

            event.accept()

            return

        super().mouseReleaseEvent(
            event
        )

    # ========================================================
    # MOUSE WHEEL ZOOM
    # ========================================================

    def wheelEvent(
        self,
        event,
    ) -> None:

        delta = (
            event.angleDelta().y()
        )

        if delta == 0:

            event.accept()

            return

        mouse_position = (
            event.position()
        )

        # ----------------------------------------------------
        # World coordinate under mouse BEFORE zoom.
        # ----------------------------------------------------

        before_x, before_y = (
            self.screen_to_world(
                mouse_position.x(),
                mouse_position.y(),
            )
        )

        if delta > 0:

            self.zoom = min(
                self.zoom
                *
                ZOOM_STEP,
                MAX_ZOOM,
            )

        else:

            self.zoom = max(
                self.zoom
                /
                ZOOM_STEP,
                MIN_ZOOM,
            )

        # ----------------------------------------------------
        # World coordinate under mouse AFTER zoom.
        # ----------------------------------------------------

        after_x, after_y = (
            self.screen_to_world(
                mouse_position.x(),
                mouse_position.y(),
            )
        )

        # ----------------------------------------------------
        # Move camera so the same world point stays under
        # the mouse.
        # ----------------------------------------------------

        self.pan_x_m += (
            before_x
            -
            after_x
        )

        self.pan_y_m += (
            before_y
            -
            after_y
        )

        self.view_changed.emit()

        self.update()

        event.accept()

    # ========================================================
    # PAINT
    # ========================================================

    def paintEvent(
        self,
        event,
    ) -> None:
        """
        Render all visualization layers.

        Rendering order:

            1. Background
            2. Fixed world grid
            3. Persistent occupancy
            4. Fixed world axes
            5. Live LiDAR
            6. Robot
            7. Information
        """

        painter = QPainter(
            self
        )

        painter.setRenderHint(
            QPainter.Antialiasing,
            True,
        )

        painter.setRenderHint(
            QPainter.SmoothPixmapTransform,
            True,
        )

        # ----------------------------------------------------
        # Background
        # ----------------------------------------------------

        # Pose and LiDAR frames share a static background until the view
        # transform, grid contents, or display scale changes.
        ratio = self.devicePixelRatioF()
        key = (self.width(), self.height(), ratio, self.zoom, self.pan_x_m,
               self.pan_y_m, self.show_grid, self.show_occupancy_map)
        if key != self._background_key:
            layer = QPixmap(math.ceil(self.width() * ratio),
                            math.ceil(self.height() * ratio))
            layer.setDevicePixelRatio(ratio)
            layer.fill(QColor("#091522"))
            background = QPainter(layer)
            try:
                background.setRenderHints(painter.renderHints())
                if self.show_grid:
                    self._draw_grid(background)
                self._draw_occupancy_map(background)
            finally:
                background.end()
            self._background = layer
            self._background_key = key
        painter.drawPixmap(0, 0, self._background)

        # ----------------------------------------------------
        # Fixed world axes
        # ----------------------------------------------------

        self._draw_axes(
            painter
        )

        # ----------------------------------------------------
        # Autonomous A* path
        # ----------------------------------------------------

        self._draw_autonomous_path(
            painter
        )
        self._draw_local_overlay(painter)
        self._draw_rrtx_detour(painter)

        # ----------------------------------------------------
        # Autonomous path
        # ----------------------------------------------------


        # ----------------------------------------------------
        # Live LiDAR
        # ----------------------------------------------------

        self._draw_lidar_points(
            painter
        )

        # ----------------------------------------------------
        # Robot
        # ----------------------------------------------------

        self._draw_robot(
            painter
        )

        # ----------------------------------------------------
        # Waypoint
        # ----------------------------------------------------

        self._draw_normal_waypoints(painter)
        self._draw_home_waypoint(painter)
        self._draw_waypoint_orientation_selector(painter)

        # ----------------------------------------------------
        # Waypoint coordinate preview
        # ----------------------------------------------------

        self._draw_waypoint_coordinate_preview(
            painter
        )

        # ----------------------------------------------------
        # Information
        # ---------------------------------------------------------------------------------------------------

        self._draw_view_info(
            painter
        )

        painter.end()

    # ========================================================
    # WAYPOINT COORDINATE PREVIEW
    # ========================================================

    def _draw_waypoint_coordinate_preview(
        self,
        painter: QPainter,
    ) -> None:
        """
        Draw the MAP/WORLD coordinate currently under
        the mouse while waypoint-selection mode is active.
        """

        if not self.waypoint_selection_mode:
            return

        if not self.waypoint_preview_visible:
            return

        if (
            self.waypoint_preview_x is None
            or
            self.waypoint_preview_y is None
            or
            self.waypoint_preview_screen_x is None
            or
            self.waypoint_preview_screen_y is None
        ):
            return

        # ----------------------------------------------------
        # Mouse position stored directly from mouseMoveEvent().
        # ----------------------------------------------------

        mouse_x = (
            self.waypoint_preview_screen_x
        )

        mouse_y = (
            self.waypoint_preview_screen_y
        )

        # ----------------------------------------------------
        # Coordinate text.
        # ----------------------------------------------------

        label = (
            f"X: {self.waypoint_preview_x:+.3f} m    "
            f"Y: {self.waypoint_preview_y:+.3f} m"
        )

        # ----------------------------------------------------
        # Font.
        # ----------------------------------------------------

        painter.save()

        font = QFont(
            "Consolas",
            10,
        )

        font.setBold(
            True
        )

        painter.setFont(
            font
        )

        # ----------------------------------------------------
        # Label dimensions.
        # ----------------------------------------------------

        label_width = 190.0
        label_height = 24.0

        margin = 8.0

        # ----------------------------------------------------
        # Normally place the label to the lower-right
        # of the cursor.
        # ----------------------------------------------------

        label_x = (
            mouse_x
            + 16.0
        )

        label_y = (
            mouse_y
            + 16.0
        )

        # ----------------------------------------------------
        # Prevent the label from going outside the viewport.
        # ----------------------------------------------------

        if (
            label_x
            +
            label_width
            >
            self.width()
            -
            margin
        ):

            label_x = (
                mouse_x
                -
                label_width
                -
                16.0
            )

        if (
            label_y
            +
            label_height
            >
            self.height()
            -
            margin
        ):

            label_y = (
                mouse_y
                -
                label_height
                -
                16.0
            )

        # ----------------------------------------------------
        # Final rectangle.
        # ----------------------------------------------------

        text_rect = QRectF(
            label_x,
            label_y,
            label_width,
            label_height,
        )

        # ----------------------------------------------------
        # Background.
        # ----------------------------------------------------

        painter.fillRect(
            text_rect,
            QColor(
                15,
                20,
                26,
                220,
            ),
        )

        # ----------------------------------------------------
        # Border.
        # ----------------------------------------------------

        painter.setPen(
            QColor(
                "#4da3ff"
            )
        )

        painter.drawRect(
            text_rect
        )

        # ----------------------------------------------------
        # Coordinate text.
        # ----------------------------------------------------

        painter.setPen(
            QColor(
                "#e1effb"
            )
        )

        painter.drawText(
            text_rect,
            Qt.AlignmentFlag.AlignCenter,
            label,
        )

        painter.restore()


# ============================================================
# MAIN MAP PANEL
# ============================================================

class MapViewPanel(QWidget):
    """
    Main Orion-Nav navigation viewport.

    Occupancy rendering is disabled.

    Displays:

        - fixed MAP/WORLD grid
        - live MAP/WORLD LiDAR
        - robot
        - robot heading
        - robot local coordinate frame
    """

    def __init__(
        self,
        parent: QWidget | None = None,
    ) -> None:

        super().__init__(parent)

        self.view = LidarMapView(
            self,
            show_occupancy_map=False,
        )

        layout = QVBoxLayout(
            self
        )

        layout.setContentsMargins(
            0,
            0,
            0,
            0,
        )

        layout.setSpacing(
            0
        )

        layout.addWidget(
            self.view,
            1,
        )

    def set_rrtx_detour(self,path):
        self.view.set_rrtx_detour(path)

    def clear_rrtx_detour(self):
        self.view.clear_rrtx_detour()

    def set_local_costmap_overlay(self,costmap,pose):
        self.view.set_local_costmap_overlay(costmap,pose)

    def clear_local_costmap_overlay(self):
        self.view.clear_local_costmap_overlay()

    def set_autonomous_path(
        self,
        path,
    ) -> None:

        self.view.set_autonomous_path(
            path
        )




    def clear_autonomous_path(
        self,
    ) -> None:

        self.view.clear_autonomous_path()

    # ========================================================
    # DATA API
    # ========================================================

    def set_lidar_points(
        self,
        points: Iterable,
    ) -> None:

        self.view.set_lidar_points(
            points
        )

    def update_lidar_point(
        self,
        generation: int,
        bin_index: int,
        x_m: float,
        y_m: float,
    ) -> None:

        self.view.update_lidar_point(
            generation,
            bin_index,
            x_m,
            y_m,
        )

    def update_lidar_scan(
        self,
        points: Iterable,
        scan_id: int | None = None,
    ) -> None:

        self.view.update_lidar_scan(
            points,
            scan_id=scan_id,
        )

    def set_robot_pose(
        self,
        x_m: float,
        y_m: float,
        heading_deg: float,
    ) -> None:

        self.view.set_robot_pose(
            x_m,
            y_m,
            heading_deg,
        )

    def set_occupancy_grid(
        self,
        occupancy_grid,
        force: bool = False,
    ) -> None:

        self.view.set_occupancy_grid(
            occupancy_grid,
            force=force,
        )

    # ========================================================
    # DISPLAY OPTIONS
    # ========================================================

    def set_grid_visible(
        self,
        visible: bool,
    ) -> None:

        self.view.set_grid_visible(
            visible
        )

    def set_lidar_visible(
        self,
        visible: bool,
    ) -> None:

        self.view.set_lidar_visible(
            visible
        )

    def set_robot_visible(
        self,
        visible: bool,
    ) -> None:

        self.view.set_robot_visible(
            visible
        )

    # ========================================================
    # VIEW CONTROL
    # ========================================================

    def clear_points(
        self,
    ) -> None:

        self.view.clear_points()

    def clear_map_display(
        self,
    ) -> None:

        self.view.clear_map_display()

    def fit_view(
        self,
    ) -> None:

        self.view.fit_view()

    def reset_view(
        self,
    ) -> None:

        self.view.reset_view()

    def zoom_in(
        self,
    ) -> None:

        self.view.zoom_in()

    def zoom_out(
        self,
    ) -> None:

        self.view.zoom_out()


# ============================================================
# MAPPING MAP PANEL
# ============================================================

class MappingViewPanel(QWidget):
    """
    Dedicated Mapping viewport.

    Uses the SAME renderer and SAME MAP/WORLD coordinate system
    as MapViewPanel.

    Difference:

        occupancy rendering = ENABLED
    """

    waypoint_position_selected = Signal(
        float,
        float,
    )

    waypoint_orientation_selected = Signal(
        float,
    )
    home_position_selected = Signal(float, float)
    home_orientation_selected = Signal(float)

    def __init__(
        self,
        parent: QWidget | None = None,
    ) -> None:

        super().__init__(parent)

        self.view = LidarMapView(
            self,
            show_occupancy_map=True,
        )

        self.view.waypoint_position_selected.connect(
            self.waypoint_position_selected.emit
        )

        self.view.waypoint_orientation_selected.connect(
            self.waypoint_orientation_selected.emit
        )
        self.view.home_position_selected.connect(self.home_position_selected.emit)
        self.view.home_orientation_selected.connect(self.home_orientation_selected.emit)

        layout = QVBoxLayout(
            self
        )

        layout.setContentsMargins(
            0,
            0,
            0,
            0,
        )

        layout.setSpacing(
            0
        )

        layout.addWidget(
            self.view,
            1,
        )

    def set_rrtx_detour(self,path):
        self.view.set_rrtx_detour(path)

    def clear_rrtx_detour(self):
        self.view.clear_rrtx_detour()

    def set_local_costmap_overlay(self,costmap,pose):
        self.view.set_local_costmap_overlay(costmap,pose)

    def clear_local_costmap_overlay(self):
        self.view.clear_local_costmap_overlay()

    def set_autonomous_path(
        self,
        path,
    ) -> None:

        self.view.set_autonomous_path(
            path
        )




    def clear_autonomous_path(
        self,
    ) -> None:

        self.view.clear_autonomous_path()

    # ========================================================
    # DATA API
    # ========================================================

    def set_waypoint_selection_mode(
        self,
        enabled: bool,
    ) -> None:

        self.view.set_waypoint_selection_mode(
            enabled
        )

    def set_normal_waypoints(self, waypoints):
        self.view.set_normal_waypoints(waypoints)

    def set_home_waypoint(self, x_m, y_m, heading_deg=None):
        self.view.set_home_waypoint(x_m, y_m, heading_deg)

    def clear_home_waypoint(self):
        self.view.clear_home_waypoint()

    def open_waypoint_orientation_selector(self, kind="normal"):
        self.view.open_waypoint_orientation_selector(kind)

    def set_waypoint_position(
        self,
        x_m: float,
        y_m: float,
    ) -> None:

        self.view.set_waypoint_position(
            x_m,
            y_m,
        )

    def clear_waypoint(
        self,
    ) -> None:

        self.view.clear_waypoint()

    def set_waypoint_orientation(
        self,
        heading_deg: float,
    ) -> None:

        self.view.waypoint_orientation_deg = (
            float(heading_deg)
        )

        self.view.update()


    def set_lidar_points(
        self,
        points: Iterable,
    ) -> None:

        self.view.set_lidar_points(
            points
        )

    def update_lidar_point(
        self,
        generation: int,
        bin_index: int,
        x_m: float,
        y_m: float,
    ) -> None:

        self.view.update_lidar_point(
            generation,
            bin_index,
            x_m,
            y_m,
        )

    def update_lidar_scan(
        self,
        points: Iterable,
        scan_id: int | None = None,
    ) -> None:

        self.view.update_lidar_scan(
            points,
            scan_id=scan_id,
        )

    def set_robot_pose(
        self,
        x_m: float,
        y_m: float,
        heading_deg: float,
    ) -> None:

        self.view.set_robot_pose(
            x_m,
            y_m,
            heading_deg,
        )

    def set_occupancy_grid(
        self,
        occupancy_grid,
        force: bool = False,
    ) -> None:

        self.view.set_occupancy_grid(
            occupancy_grid,
            force=force,
        )

    # ========================================================
    # DISPLAY OPTIONS
    # ========================================================

    def set_grid_visible(
        self,
        visible: bool,
    ) -> None:

        self.view.set_grid_visible(
            visible
        )

    def set_lidar_visible(
        self,
        visible: bool,
    ) -> None:

        self.view.set_lidar_visible(
            visible
        )

    def set_robot_visible(
        self,
        visible: bool,
    ) -> None:

        self.view.set_robot_visible(
            visible
        )

    # ========================================================
    # VIEW CONTROL
    # ========================================================

    def clear_points(
        self,
    ) -> None:

        self.view.clear_points()

    def clear_map_display(
        self,
    ) -> None:

        self.view.clear_map_display()

    def fit_view(
        self,
    ) -> None:

        self.view.fit_view()

    def reset_view(
        self,
    ) -> None:

        self.view.reset_view()

    def zoom_in(
        self,
    ) -> None:

        self.view.zoom_in()

    def zoom_out(
        self,
    ) -> None:

        self.view.zoom_out()
