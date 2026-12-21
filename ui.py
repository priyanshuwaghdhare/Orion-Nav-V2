import sys
import math
import time
import ipaddress
import threading
from PySide6.QtCore import (
    Qt,
    QTimer,
    QObject,
    QEvent,
    QThread,
    Signal,
    QSize,
    QRectF,
    QSettings,
)
from PySide6.QtGui import QTextDocument
from PySide6.QtGui import (
    QAction,
    QFont,
    QPixmap,
    QPainter,
)
from PySide6.QtSvg import (
    QSvgRenderer,
)
from mapping_recording import MappingRecorder
from orion_chat import OrionChatDialog
from battery_return import BatteryReturn
from phone_map import PhoneMapFeed
from phone_drive import PhoneManualDrive
from manual_mapping_session import ManualMappingSession
from mapping_planner_process import MappingPlannerProcess, planning_snapshot
from communication import RobotCommunicator
from manual_control import ManualController
from map_view import (
    MapViewPanel,
    MappingViewPanel,
)
from navigation import Navigation
from mapping import OccupancyGrid
from transforms import Point2D, Pose2D, robot_to_map
from map_management import MapManager
from localization import Localization
import multiprocessing
import queue
from path_planner import (
    AStarPlanner,
    run_astar_process,
)


from path_smoother import PathSmoother, RoundedGlobalPath
from autonomous_controller import (
    AutonomousController,
    FINAL_POSITION_TOLERANCE_M,
    HEADING_TOLERANCE_RAD,
)

from local_costmap import LocalCostmap
from mission_manager import MissionManager, MissionStep
from mission_programming import MissionProgrammingDialog
from waypoint_names import default_waypoint_name, validate_waypoint_name
from destination_commands import parse_destination_command
from trajectory_manager import TrajectoryManager, local_rejoin_candidates, forward_polyline
from rrtx_planner import closest_on_path
from rrtx_worker import run_rrtx_worker
from dynamic_obstacle_tracker import DynamicObstacleTracker
from safety_gate import RouteSafetyGate
from config import (AUTONOMOUS_MAX_LINEAR_VELOCITY, RRTX_REQUEST_MIN_INTERVAL_S,
                    RRTX_SCAN_TIMEOUT_S, RRTX_CLEAR_CONFIRM_SCANS)

from config import GUI_UPDATE_INTERVAL_MS

from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDoubleSpinBox,
    QAbstractSpinBox,
    QTextEdit,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QInputDialog,
    QPushButton,
    QSizePolicy,
    QPlainTextEdit,
    QTabWidget,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
    QStyleFactory,
)
from PySide6.QtWidgets import QDialog

from pathlib import Path

# ============================================================
# MAP WINDOW STATUS ICONS
# ============================================================

STATUS_ICON_FOLDER = (
    Path(__file__).resolve().parent
    / "assets"
)

STATUS_LOADING_ICON = (
    STATUS_ICON_FOLDER / "loading-svg.svg"
)

STATUS_SUCCESS_ICON = (
    STATUS_ICON_FOLDER / "done.png"
)

STATUS_FAILED_ICON = (
    STATUS_ICON_FOLDER / "alert.png"
)

STATUS_PENDING_ICON = (
    STATUS_ICON_FOLDER / "pending.png"
)

# ============================================================
# DEBUG PRINT CONTROL
# ============================================================

DEBUG_LOCALIZATION_PROCESS = False
DEBUG_LOCAL_TRACK_PROCESS = False
DEBUG_AUTO_PLANNING = False

# ============================================================
# BACKGROUND LOCALIZATION PROCESS
# ============================================================

def saved_scan_has_history(history, stamp):
    return bool(history and math.isfinite(stamp)
                and history[0].timestamp <= stamp <= history[-1].timestamp)


def cleanup_saved_worker(process, channels):
    # All waits run in a cleanup thread, never in Qt/control callbacks.
    if process is not None:
        try:
            process.join(timeout=.3)
            if process.is_alive():
                process.terminate()
                process.join(timeout=.3)
        except (AssertionError, ValueError, OSError):
            pass
    for channel in channels:
        if channel is not None:
            try:
                channel.cancel_join_thread()
                channel.close()
            except (ValueError, OSError):
                pass


def run_saved_verification(result_queue, request_id, occupancy_grid, points, pose, competitors=()):
    try:
        result = Localization(occupancy_grid).verify_saved(points, pose, competitors)
        result_queue.put((request_id, result, result, None))
    except Exception as exc:
        result_queue.put((request_id, None, None, str(exc)))


def run_localization_process(result_queue, request_id, occupancy_grid, scan_points, heading_rad):
    try:
        result = Localization(occupancy_grid).localize(scan_points, heading_rad)
        result_queue.put((request_id, result, result if result.success else None, None))
    except Exception as exc:
        result_queue.put((request_id, None, None, str(exc)))

# ============================================================
# CONTINUOUS LOCAL LiDAR TRACKING PROCESS
# ============================================================

def run_local_tracking_process(input_queue, result_queue, occupancy_grid, session_id):
    """The audit's local scan-matching worker; never performs global search."""
    localizer = Localization(occupancy_grid)
    while True:
        request = input_queue.get()
        if request is None:
            return
        request_id, scan_id, points, x, y, theta, stamp = request
        started = time.perf_counter()
        try:
            result = localizer.track_local(points, x, y, theta,
                                           position_window_m=.25, heading_window_deg=8.)
            error = None
        except Exception as exc:
            result, error = None, str(exc)
        result_queue.put((session_id, request_id, scan_id, x, y, theta, result,
                          (time.perf_counter()-started)*1000., stamp, error))

# ============================================================
# BACKGROUND A* PLANNING WORKER
# ============================================================

class AutonomousPlanningWorker(QObject):
    """
    Runs A* path planning outside the Qt GUI thread.

    IMPORTANT:
        This worker only performs path planning.

        It does NOT:
            - modify the GUI
            - move the robot
            - send motor commands
            - modify localization
            - modify Navigation
    """

    finished = Signal(
        int,
        object,
        object,
    )

    def __init__(
        self,
        request_id,
        occupancy_grid,
        start_x,
        start_y,
        goal_x,
        goal_y,
    ):
        super().__init__()

        self.request_id = request_id

        self.occupancy_grid = (
            occupancy_grid
        )

        self.start_x = start_x
        self.start_y = start_y

        self.goal_x = goal_x
        self.goal_y = goal_y

    def run(self):
        """
        Execute A* planning.

        This function runs inside the background
        QThread.

        The GUI must never be touched here.
        """

        try:

            # ------------------------------------------------
            # Create planner.
            #
            # This is intentionally done inside the worker
            # thread because building the inflated obstacle
            # set can itself take time.
            # ------------------------------------------------
            start_time = time.perf_counter()

            print(
                f"[AUTO-THREAD] A* worker started | "
                f"START=({self.start_x:+.3f}, {self.start_y:+.3f}) | "
                f"GOAL=({self.goal_x:+.3f}, {self.goal_y:+.3f})"
            )

            planner = AStarPlanner(
                self.occupancy_grid
            )

            # ------------------------------------------------
            # Run A*.
            # ------------------------------------------------

            world_path = (
                planner.plan_world_path(
                    self.start_x,
                    self.start_y,
                    self.goal_x,
                    self.goal_y,
                )
            )

            elapsed = time.perf_counter() - start_time

            print(
                f"[AUTO-THREAD] A* worker finished | "
                f"TIME={elapsed:.3f}s"
            )

            # ------------------------------------------------
            # Send successful result back to the GUI thread.
            #
            # request_id allows the UI to reject stale results
            # later when we implement dynamic replanning.
            # ------------------------------------------------

            self.finished.emit(
                self.request_id,
                world_path,
                None,
            )

        except Exception as error:

            # ------------------------------------------------
            # Send error back to the GUI thread.
            # ------------------------------------------------

            self.finished.emit(
                self.request_id,
                None,
                str(error),
            )

# ============================================================
# CONSOLE MONITOR WINDOW
# ============================================================

class ConsoleMonitorWindow(QMainWindow):
    """
    Large monitor window for SYSTEM / TELEMETRY / LIDAR.

    The monitor shares the exact same QTextDocument as the
    console embedded in the main window. Therefore both views
    always show the same data.

    Copy, Clear and Auto Scroll are synchronized with the
    corresponding main-window console.
    """

    def __init__(self, owner, key, title):
        super().__init__(owner)

        self.owner = owner
        self.console_key = key

        self.setWindowTitle(
            f"Orion-Nav V2 — {title}"
        )

        self.resize(1100, 700)
        self.setMinimumSize(700, 450)

        central = QWidget()
        central.setObjectName("MonitorCentral")

        self.setCentralWidget(central)

        layout = QVBoxLayout(central)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        header = QHBoxLayout()

        title_label = QLabel(title.upper())
        title_label.setObjectName("MonitorTitle")

        header.addWidget(title_label)
        header.addStretch()

        layout.addLayout(header)

        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setObjectName("Console")
        self.console.setMaximumBlockCount(2500)

        # Share the main UI's QTextDocument.
        self.console.setDocument(
            owner.get_console(key).document()
        )

        layout.addWidget(self.console, 1)

        controls = QHBoxLayout()

        self.copy_button = owner.create_small_button("COPY")
        self.clear_button = owner.create_small_button("CLEAR")

        self.auto_scroll = QCheckBox("AUTO SCROLL")
        self.auto_scroll.setObjectName("ConsoleCheckBox")

        self.copy_button.clicked.connect(
            lambda: owner.copy_console(
                owner.get_console(key)
            )
        )

        self.clear_button.clicked.connect(
            lambda: owner.clear_console(key)
        )

        self.auto_scroll.toggled.connect(
            lambda checked: owner.set_console_auto_scroll(
                key,
                checked,
            )
        )

        controls.addWidget(self.copy_button)
        controls.addWidget(self.clear_button)
        controls.addSpacing(8)
        controls.addWidget(self.auto_scroll)
        controls.addStretch()

        layout.addLayout(controls)

        # Synchronize initial state with the main UI.
        self.sync_from_owner()

        self.apply_monitor_theme()

    def sync_from_owner(self):
        self.auto_scroll.blockSignals(True)

        self.auto_scroll.setChecked(
            self.owner.get_console_auto_scroll(
                self.console_key
            )
        )

        self.auto_scroll.blockSignals(False)

        if self.owner.get_console_auto_scroll(
            self.console_key
        ):
            self.scroll_to_bottom()

    def set_auto_scroll_state(self, enabled):
        self.auto_scroll.blockSignals(True)
        self.auto_scroll.setChecked(enabled)
        self.auto_scroll.blockSignals(False)

        if enabled:
            self.scroll_to_bottom()

    def scroll_to_bottom(self):
        scrollbar = self.console.verticalScrollBar()

        scrollbar.setValue(
            scrollbar.maximum()
        )

    def closeEvent(self, event):
        self.owner.monitor_windows[
            self.console_key
        ] = None

        event.accept()

    def apply_monitor_theme(self):
        self.setStyleSheet(
            """
            QMainWindow {
                background: #0c1725;
                color: #e1effb;
            }

            QWidget#MonitorCentral {
                background: #0c1725;
                color: #e1effb;
            }

            QWidget {
                font-family: "Segoe UI";
                font-size: 12px;
                color: #e1effb;
            }

            QLabel#MonitorTitle {
                color: #e5f2fd;
                font-size: 12px;
                font-weight: 700;
                letter-spacing: 1px;
            }

            QPlainTextEdit#Console {
                background: #08121e;
                border: 1px solid #2b4357;
                border-radius: 5px;
                color: #9aa4af;
                font-family: "Consolas";
                font-size: 11px;
            }

            QPushButton#SmallButton {
                background: #1b3043;
                border: 1px solid #2c485e;
                border-radius: 4px;
                color: #cbd1d8;
                font-weight: 600;
                min-height: 30px;
                padding: 0 14px;
            }

            QPushButton#SmallButton:hover {
                background: #2d333c;
                border-color: #4da3ff;
            }

            QCheckBox#ConsoleCheckBox {
                color: #99b2c8;
                font-size: 10px;
                spacing: 5px;
            }

            QCheckBox#ConsoleCheckBox::indicator {
                width: 12px;
                height: 12px;
            }

            QCheckBox#ConsoleCheckBox::indicator:unchecked {
                background: #1b3043;
                border: 1px solid #4a6980;
                border-radius: 2px;
            }

            QCheckBox#ConsoleCheckBox::indicator:checked {
                background: #4da3ff;
                border: 1px solid #67b8ff;
                border-radius: 2px;
            }
            """
        )

# ============================================================
# MAPPING WINDOW
# ============================================================

class MappingWindow(QMainWindow):
    """
    Dedicated live occupancy-grid mapping window.

    The mapping viewport uses the same MAP/WORLD coordinate
    system as the main navigation view.

    Responsibilities:
        - display persistent occupancy grid
        - display live LiDAR
        - display robot pose
        - provide map view controls

    Mapping itself remains owned by OrionNavWindow.
    """

    def __init__(self, owner):
        super().__init__(owner)

        self.owner = owner

        self.setWindowTitle(
            "Orion-Nav V2 — MAPPING"
        )

        self.resize(
            1100,
            750,
        )

        self.setMinimumSize(
            800,
            550,
        )

        # ----------------------------------------------------
        # Central widget
        # ----------------------------------------------------

        central = QWidget()

        central.setObjectName(
            "MappingCentral"
        )

        self.setCentralWidget(
            central
        )

        layout = QVBoxLayout(
            central
        )

        layout.setContentsMargins(6, 5, 6, 5)
        layout.setSpacing(5)

        # ----------------------------------------------------
        # Header
        # ----------------------------------------------------

        header = QHBoxLayout()

        title = QLabel(
            "2D OCCUPANCY MAPPING"
        )

        title.setObjectName(
            "MonitorTitle"
        )

        header.addWidget(
            title
        )

        header.addStretch()

        self.status_label = QLabel(
            "MAPPING ACTIVE"
        )

        self.status_label.setObjectName(
            "ViewStatus"
        )

        header.addWidget(
            self.status_label
        )

        layout.addLayout(
            header
        )

        # ----------------------------------------------------
        # Mapping viewport
        # ----------------------------------------------------

        self.map_view = MappingViewPanel()

        layout.addWidget(
            self.map_view,
            1,
        )

        # ----------------------------------------------------
        # Controls
        # ----------------------------------------------------

        controls = QHBoxLayout()

        self.zoom_out_button = (
            owner.create_small_button("−")
        )

        self.zoom_in_button = (
            owner.create_small_button("+")
        )

        self.fit_button = (
            owner.create_small_button("FIT")
        )

        self.clear_view_button = (
            owner.create_small_button("CLEAR LiDAR")
        )

        controls.addWidget(
            self.zoom_out_button
        )

        controls.addWidget(
            self.zoom_in_button
        )

        controls.addWidget(
            self.fit_button
        )

        controls.addWidget(
            self.clear_view_button
        )

        # Keep safety control available even when this view is detached.
        self.workspace_emergency_stop = QPushButton("EMERGENCY STOP")
        self.workspace_emergency_stop.setObjectName("WorkspaceEmergencyStop")
        self.workspace_emergency_stop.setToolTip("Immediately stop robot motion")
        self.workspace_emergency_stop.setFixedHeight(29)
        self.workspace_emergency_stop.clicked.connect(owner.emergency_stop)
        controls.addWidget(self.workspace_emergency_stop)

        self.detached_dock_button = QPushButton("DOCK BACK")
        self.detached_dock_button.setObjectName("WorkspaceDockBack")
        self.detached_dock_button.setFixedHeight(29)
        self.detached_dock_button.clicked.connect(
            lambda: owner.dock_workspace_view("mapping")
        )
        self.detached_dock_button.hide()
        controls.addWidget(self.detached_dock_button)

        controls.addStretch()

        workflow = QHBoxLayout()
        self.return_status = QLabel()
        self.return_status.setWordWrap(True)
        workflow.addWidget(self.return_status, 1)
        self.finish_mapping_button = owner.create_small_button("Stop Mapping && Return to Start")
        self.finish_mapping_button.clicked.connect(owner.start_mapping_return)
        self.cancel_return_button = owner.create_small_button("Cancel Return")
        self.cancel_return_button.clicked.connect(owner.cancel_mapping_return)
        self.retry_return_button = owner.create_small_button("Retry Return")
        self.retry_return_button.clicked.connect(owner.start_mapping_return)
        self.resume_mapping_button = owner.create_small_button("Resume Mapping")
        self.resume_mapping_button.clicked.connect(owner.resume_manual_mapping)
        self.save_without_return_button = owner.create_small_button("Save Without Returning")
        self.save_without_return_button.clicked.connect(owner.save_mapping_without_return)
        self.save_mapping_button = owner.create_small_button("Save Map")
        self.save_mapping_button.clicked.connect(owner.save_map_as)

        mapping_action_style = """
            QPushButton {
                background-color: #1e4864;
                border: 1px solid #438bad;
                border-radius: 6px;
                color: #edf8ff;
                padding: 0px 14px;
                font-size: 12px;
                font-weight: 700;
            }
            QPushButton:hover {
                background-color: #286080;
                border-color: #69b6dc;
            }
            QPushButton:focus {
                border-color: #9ad8f7;
            }
            QPushButton:pressed {
                background-color: #163a52;
            }
            QPushButton:disabled {
                background-color: #1a2a38;
                border-color: #354b5c;
                color: #8da4b6;
            }
        """

        for button, width in (
            (self.finish_mapping_button, 240),
            (self.save_mapping_button, 130),
        ):
            button.setMinimumWidth(width)
            button.setFixedHeight(36)
            button.setStyleSheet(mapping_action_style)

        for button in (
            self.finish_mapping_button, self.cancel_return_button,
            self.retry_return_button, self.resume_mapping_button,
            self.save_without_return_button, self.save_mapping_button,
        ):
            workflow.addWidget(button)
        layout.addLayout(workflow)
        self.show_mapping_phase("starting", "Keep robot still · setting start", False, True)

        self.coordinates = QLabel(
            "X: +0.000 m    "
            "Y: +0.000 m    "
            "θ: +0.0°"
        )

        self.coordinates.setObjectName(
            "CoordinateReadout"
        )

        controls.addWidget(
            self.coordinates
        )

        layout.addLayout(
            controls
        )

        # ----------------------------------------------------
        # Connect controls
        # ----------------------------------------------------

        self.zoom_in_button.clicked.connect(
            self.map_view.zoom_in
        )

        self.zoom_out_button.clicked.connect(
            self.map_view.zoom_out
        )

        self.fit_button.clicked.connect(
            self.map_view.fit_view
        )

        self.clear_view_button.clicked.connect(
            self.map_view.clear_points
        )

        self.apply_theme()

    # ========================================================
    # DATA UPDATE API
    # ========================================================

    def set_robot_pose(
        self,
        x_m,
        y_m,
        heading_deg,
    ):

        self.map_view.set_robot_pose(
            x_m,
            y_m,
            heading_deg,
        )

        self.coordinates.setText(
            f"X: {x_m:+.3f} m    "
            f"Y: {y_m:+.3f} m    "
            f"θ: {heading_deg:+.1f}°"
        )

    def set_occupancy_grid(
        self,
        occupancy_grid,
    ):

        self.map_view.set_occupancy_grid(
            occupancy_grid
        )

    def update_lidar_point(
        self,
        generation,
        bin_index,
        x_m,
        y_m,
    ):

        self.map_view.update_lidar_point(
            generation,
            bin_index,
            x_m,
            y_m,
        )

    def update_lidar_scan(
        self,
        points,
        scan_id=None,
    ):
        """
        Update the complete live LiDAR scan in one operation.

        This is intentionally delegated to MappingViewPanel so
        the renderer can replace the complete scan at once
        instead of repainting once for every LiDAR point.
        """

        self.map_view.update_lidar_scan(
            points,
            scan_id=scan_id,
        )

    def set_status(
        self,
        text,
    ):

        self.status_label.setText(
            text
        )

    # ========================================================
    # THEME
    # ========================================================

    def apply_theme(self):

        self.setStyleSheet(
            """
            QMainWindow {
                background: #0c1725;
                color: #e1effb;
            }

            QWidget#MappingCentral {
                background: #0c1725;
                color: #e1effb;
            }

            QLabel {
                color: #e1effb;
            }

            QLabel#MonitorTitle {
                color: #e5f2fd;
                font-size: 13px;
                font-weight: 700;
                letter-spacing: 1px;
            }

            QLabel#ViewStatus {
                color: #91c6e7;
                font-size: 11px;
                font-weight: 700;
            }

            QLabel#CoordinateReadout {
                color: #8cacc4;
                font-family: "Consolas";
                font-size: 11px;
            }
            
            QPushButton#WorkspaceEmergencyStop {
                background: #49242d;
                border: 1px solid #a6475d;
                color: #ffc4cf;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 10px;
                font-weight: 700;
            }
            QPushButton#WorkspaceEmergencyStop:hover {
                background: #67303d;
                border-color: #ee8296;
            }
            QPushButton#WorkspaceDockBack {
                background: #1e4864;
                border: 1px solid #438bad;
                color: #dcf3ff;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 10px;
                font-weight: 700;
            }
            QPushButton#WorkspaceDockBack:hover {
                background: #286b91;
                color: white;
            }

            QPushButton#SmallButton {
                background: #1b3043;
                color: #c4dfef;
                border: 1px solid #365971;
                border-radius: 5px;
                padding: 4px 9px;
            }
            QPushButton#SmallButton:hover {
                background: #27455d;
                border-color: #59bfff;
            }
"""
        )

    def show_mapping_phase(self, phase, message, has_home, can_resume):
        self.return_status.setText(message)
        self.finish_mapping_button.setVisible(phase in ("starting", "mapping"))
        self.finish_mapping_button.setEnabled(phase == "mapping" and has_home)
        self.cancel_return_button.setVisible(phase in ("stopping", "planning", "verifying", "returning"))
        self.retry_return_button.setVisible(phase == "paused" and has_home and can_resume)
        self.resume_mapping_button.setVisible(phase == "paused" and can_resume)
        self.save_without_return_button.setVisible(phase in ("paused", "failed") and has_home)
        self.save_mapping_button.setVisible(phase == "ready")

    def closeEvent(
        self,
        event,
    ):
        if (getattr(self, "_workspace_detached", False)
                and not getattr(self, "_workspace_programmatic_close", False)
                and not getattr(self.owner, "_workspace_shutdown", False)):
            event.ignore()
            self.owner.dock_workspace_view("mapping")
            return

        # ----------------------------------------------------
        # Clear the owner's reference first.
        #
        # This prevents set_manual_mode() or other mode
        # changes from trying to close this same window again.
        # ----------------------------------------------------

        self.owner.cancel_mapping_return()
        self.owner.mapping_window = None

        # ----------------------------------------------------
        # If the user closed the mapping window while mapping
        # was active, closing the window means:
        #
        #     MAPPING -> MANUAL
        #
        # Stop mapping and restore manual control.
        # ----------------------------------------------------

        if self.owner.current_mode == "MAPPING":

            self.owner.current_mode = "MANUAL"

            self.owner._close_manual_mapping()
            self.owner.map_manager.stop_mapping()

            self.owner.manual_button.setChecked(
                True
            )

            self.owner.mapping_button.setChecked(
                False
            )

            self.owner.autonomous_button.setChecked(
                False
            )

            if self.owner.manual_controller is not None:

                self.owner.manual_controller.enable()

            self.owner.robot_mode_value.setText(
                "MANUAL"
            )

            self.owner.statusBar().showMessage(
                "MANUAL MODE  |  Mapping window closed"
            )

            self.owner.append_console_line(
                self.owner.system_console,
                (
                    "[CONTROL] Mapping window closed. "
                    "Mapping session stopped."
                ),
            )

        event.accept()

# ============================================================
# MAP WINDOW STATUS INDICATOR
# ============================================================

class SvgStatusIcon(QWidget):
    """
    Small status icon renderer used by MapStatusIndicator.

    Supports:

        SVG:
            loading
            success
            failed

        PNG:
            pending

    SVG icons can be animated by rotation.

    PNG icons remain static.

    This class is UI-only.
    """

    def __init__(
        self,
        parent=None,
    ):
        super().__init__(parent)

        # ----------------------------------------------------
        # Current SVG renderer
        # ----------------------------------------------------

        self.renderer = None

        # ----------------------------------------------------
        # Current PNG pixmap
        # ----------------------------------------------------

        self.pixmap = None

        # ----------------------------------------------------
        # SVG rotation
        # ----------------------------------------------------

        self.rotation_angle = 0.0

        # ----------------------------------------------------
        # Animation timer
        # ----------------------------------------------------

        self.animation_timer = QTimer(
            self
        )

        self.animation_timer.setInterval(
            30
        )

        self.animation_timer.timeout.connect(
            self._advance_animation
        )

        # ----------------------------------------------------
        # Fixed icon size
        # ----------------------------------------------------

        self.setFixedSize(
            26,
            26,
        )

        self.setAttribute(
            Qt.WidgetAttribute.WA_TranslucentBackground,
            True,
        )

    # ========================================================
    # SVG
    # ========================================================

    def set_svg(
        self,
        path,
    ):
        """
        Load an SVG icon.

        Any existing PNG is cleared.
        Any existing animation is stopped.
        """

        self.stop_animation()

        # Clear PNG mode.
        self.pixmap = None

        # Create SVG renderer.
        renderer = QSvgRenderer(
            str(path),
            self,
        )

        if not renderer.isValid():

            print(
                "[MAP STATUS] Invalid SVG: "
                f"{path}"
            )

            self.renderer = None

            self.update()

            return

        self.renderer = renderer

        self.rotation_angle = 0.0

        self.update()

    # ========================================================
    # PNG
    # ========================================================

    def set_pixmap(
        self,
        pixmap,
    ):
        """
        Display a static PNG/QPixmap.

        Any existing SVG is cleared.
        Any animation is stopped.
        """

        self.stop_animation()

        # Clear SVG mode.
        self.renderer = None

        if pixmap is None or pixmap.isNull():

            print(
                "[MAP STATUS] Invalid PNG pixmap."
            )

            self.pixmap = None

            self.update()

            return

        self.pixmap = pixmap

        self.update()

    # ========================================================
    # START ANIMATION
    # ========================================================

    def start_animation(self):

        if self.renderer is None:

            return

        self.animation_timer.start()

    # ========================================================
    # STOP ANIMATION
    # ========================================================

    def stop_animation(self):

        self.animation_timer.stop()

        self.rotation_angle = 0.0

        self.update()

    # ========================================================
    # ANIMATION STEP
    # ========================================================

    def _advance_animation(self):

        self.rotation_angle = (
            self.rotation_angle
            +
            6.0
        ) % 360.0

        self.update()

    # ========================================================
    # PAINT
    # ========================================================

    def paintEvent(
        self,
        event,
    ):
        """
        Render either:

            SVG
        or
            PNG

        depending on the current state.
        """

        painter = QPainter(
            self
        )

        painter.setRenderHint(
            QPainter.RenderHint.Antialiasing,
            True,
        )

        painter.setRenderHint(
            QPainter.RenderHint.SmoothPixmapTransform,
            True,
        )

        # ----------------------------------------------------
        # SVG
        # ----------------------------------------------------

        if self.renderer is not None:

            center = self.rect().center()

            painter.translate(
                center
            )

            painter.rotate(
                self.rotation_angle
            )

            # ------------------------------------------------
            # IMPORTANT:
            #
            # Render into a centered QRectF.
            #
            # The previous implementation mixed widget
            # coordinates with translated painter coordinates.
            #
            # This version keeps the SVG completely inside
            # the 26 x 26 icon area.
            # ------------------------------------------------

            target_rect = QRectF(
                -13.0,
                -13.0,
                26.0,
                26.0,
            )

            self.renderer.render(
                painter,
                target_rect,
            )

            return

        # ----------------------------------------------------
        # PNG
        # ----------------------------------------------------

        if self.pixmap is not None:

            target_rect = QRectF(
                self.rect()
            )

            painter.drawPixmap(
                target_rect,
                self.pixmap,
                QRectF(
                    self.pixmap.rect()
                ),
            )

class MapStatusIndicator(QWidget):
    """
    Small status indicator used by MapWindow.

    States:

        pending:
            PNG

        running:
            animated loading SVG

        success:
            PNG

        failed:
            PNG

    This class is UI-only.

    It performs no localization,
    planning, navigation, or robot processing.
    """

    def __init__(
        self,
        title,
        parent=None,
    ):
        super().__init__(parent)

        self.title = title

        # ----------------------------------------------------
        # Layout
        # ----------------------------------------------------

        layout = QHBoxLayout(
            self
        )

        layout.setContentsMargins(
            0,
            0,
            0,
            0,
        )

        layout.setSpacing(
            7
        )

        # ----------------------------------------------------
        # Icon
        # ----------------------------------------------------

        self.icon_widget = SvgStatusIcon(
            self
        )

        layout.addWidget(
            self.icon_widget
        )

        # ----------------------------------------------------
        # Title
        # ----------------------------------------------------

        self.title_label = QLabel(
            self.title
        )

        self.title_label.setObjectName(
            "MapStatusTitle"
        )

        layout.addWidget(
            self.title_label
        )

        # ----------------------------------------------------
        # State
        # ----------------------------------------------------

        self.state_label = QLabel(
            "PENDING"
        )

        self.state_label.setObjectName(
            "MapStatusState"
        )

        layout.addWidget(
            self.state_label
        )

        layout.addStretch()

        # ----------------------------------------------------
        # Default state
        # ----------------------------------------------------

        self.set_pending()

    # ========================================================
    # PENDING
    # ========================================================

    def set_pending(self):

        # ----------------------------------------------------
        # Stop loading animation.
        # ----------------------------------------------------

        self.icon_widget.stop_animation()

        # ----------------------------------------------------
        # Load pending PNG.
        # ----------------------------------------------------

        pixmap = QPixmap(
            str(STATUS_PENDING_ICON)
        )

        if pixmap.isNull():

            print(
                "[MAP STATUS] Pending icon not found: "
                f"{STATUS_PENDING_ICON}"
            )

        else:

            self.icon_widget.set_pixmap(
                pixmap
            )

        # ----------------------------------------------------
        # State text.
        # ----------------------------------------------------

        self.state_label.setText(
            "PENDING"
        )

        self.state_label.setObjectName(
            "MapStatusPending"
        )

        self._refresh_style()

    # ========================================================
    # RUNNING
    # ========================================================

    def set_running(
        self,
        text,
    ):

        # ----------------------------------------------------
        # Load animated loading SVG.
        # ----------------------------------------------------

        self.icon_widget.set_svg(
            STATUS_LOADING_ICON
        )

        # ----------------------------------------------------
        # Start rotation animation.
        # ----------------------------------------------------

        self.icon_widget.start_animation()

        # ----------------------------------------------------
        # State text.
        # ----------------------------------------------------

        self.state_label.setText(
            text
        )

        self.state_label.setObjectName(
            "MapStatusRunning"
        )

        self._refresh_style()

    # ========================================================
    # SUCCESS
    # ========================================================

    def set_success(self):

        # ----------------------------------------------------
        # Stop loading animation.
        # ----------------------------------------------------

        self.icon_widget.stop_animation()

        # ----------------------------------------------------
        # Load success PNG.
        # ----------------------------------------------------

        pixmap = QPixmap(
            str(STATUS_SUCCESS_ICON)
        )

        if pixmap.isNull():

            print(
                "[MAP STATUS] Success icon not found: "
                f"{STATUS_SUCCESS_ICON}"
            )

        else:

            self.icon_widget.set_pixmap(
                pixmap
            )

        # ----------------------------------------------------
        # State text.
        # ----------------------------------------------------

        self.state_label.setText(
            "SUCCESS"
        )

        self.state_label.setObjectName(
            "MapStatusSuccess"
        )

        self._refresh_style()

    # ========================================================
    # FAILED
    # ========================================================

    def set_failed(self):

        # ----------------------------------------------------
        # Stop loading animation.
        # ----------------------------------------------------

        self.icon_widget.stop_animation()

        # ----------------------------------------------------
        # Load rejected PNG.
        # ----------------------------------------------------

        pixmap = QPixmap(
            str(STATUS_FAILED_ICON)
        )

        if pixmap.isNull():

            print(
                "[MAP STATUS] Failed icon not found: "
                f"{STATUS_FAILED_ICON}"
            )

        else:

            self.icon_widget.set_pixmap(
                pixmap
            )

        # ----------------------------------------------------
        # State text.
        # ----------------------------------------------------

        self.state_label.setText(
            "REJECTED"
        )

        self.state_label.setObjectName(
            "MapStatusFailed"
        )

        self._refresh_style()

    # ========================================================
    # STYLE REFRESH
    # ========================================================

    def _refresh_style(self):

        self.state_label.style().unpolish(
            self.state_label
        )

        self.state_label.style().polish(
            self.state_label
        )

        self.state_label.update()

# ============================================================
# SAVED MAP VIEW WINDOW
# ============================================================

class MapWindow(QMainWindow):
    """
    Dedicated saved-map viewer window.

    Displays:
        - persistent occupancy map
        - live LiDAR
        - live robot pose
        - fixed MAP/WORLD frame

    This window is a VIEWER only.

    It does NOT start or control mapping.
    """

    def __init__(self, owner, map_name):
        super().__init__(owner)

        self.owner = owner
        self.map_name = map_name

        self.setWindowTitle(
            f"Orion-Nav V2 — MAP | {map_name}"
        )

        self.resize(
            1100,
            750,
        )

        self.setMinimumSize(
            800,
            550,
        )

        # ----------------------------------------------------
        # Central widget
        # ----------------------------------------------------

        central = QWidget()

        central.setObjectName(
            "MapViewerCentral"
        )

        self.setCentralWidget(
            central
        )

        layout = QVBoxLayout(
            central
        )

        layout.setContentsMargins(6, 5, 6, 5)
        layout.setSpacing(5)

        # ----------------------------------------------------
        # Header
        # ----------------------------------------------------

        header = QHBoxLayout()

        title = QLabel(
            "2D SAVED MAP"
        )

        title.setObjectName(
            "MonitorTitle"
        )

        header.addWidget(
            title
        )

        header.addStretch()

        self.status_label = QLabel(
            f"MAP LOADED  |  {map_name}"
        )

        self.status_label.setObjectName(
            "ViewStatus"
        )

        header.addWidget(
            self.status_label
        )

        layout.addLayout(
            header
        )

        # ----------------------------------------------------
        # Autonomous status indicators
        # ----------------------------------------------------

        status_row = QHBoxLayout()

        status_row.setContentsMargins(0, 0, 0, 0)
        status_row.setSpacing(14)

        # ----------------------------------------------------
        # Localization indicator
        # ----------------------------------------------------

        self.localization_status_indicator = (
            MapStatusIndicator(
                "LOCALIZATION",
                self,
            )
        )

        self.localization_status_indicator.setSizePolicy(
            QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Preferred
        )
        status_row.addWidget(
            self.localization_status_indicator
        )

        # ----------------------------------------------------
        # Path planning indicator
        # ----------------------------------------------------

        self.planning_status_indicator = (
            MapStatusIndicator(
                "PATH PLANNING",
                self,
            )
        )

        self.planning_status_indicator.setSizePolicy(
            QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Preferred
        )
        status_row.addWidget(
            self.planning_status_indicator
        )

        # One compact header: title | localization | path planning | map name.
        header.insertSpacing(1, 20)
        header.insertLayout(2, status_row)

        # ----------------------------------------------------
        # Status reset timers
        # ----------------------------------------------------

        self.localization_status_reset_timer = QTimer(
            self
        )

        self.localization_status_reset_timer.setSingleShot(
            True
        )

        # Initial localization status changes only on an explicit request/reset.

        self.planning_status_reset_timer = QTimer(
            self
        )

        self.planning_status_reset_timer.setSingleShot(
            True
        )

        self.planning_status_reset_timer.timeout.connect(
            self.planning_status_indicator.set_pending
        )

        # Name-based destination commands stay with the saved map, including
        # when its view is detached into a separate window.
        layout.addLayout(owner.build_destination_command_row())

        # ----------------------------------------------------
        # Saved map viewport
        # ----------------------------------------------------

        self.map_view = MappingViewPanel()

        self.map_view.waypoint_position_selected.connect(
            self.owner.on_waypoint_position_selected
        )

        self.map_view.waypoint_orientation_selected.connect(
            self.owner.on_waypoint_orientation_selected
        )
        self.map_view.home_position_selected.connect(
            self.owner.on_home_position_selected
        )
        self.map_view.home_orientation_selected.connect(
            self.owner.on_home_orientation_selected
        )
        self.map_view.view.normal_waypoint_edited.connect(
            self.owner.on_existing_waypoint_orientation_edited
        )

        layout.addWidget(
            self.map_view,
            1,
        )

        # ----------------------------------------------------
        # Controls
        # ----------------------------------------------------

        controls = QHBoxLayout()

        self.zoom_out_button = (
            owner.create_small_button("−")
        )

        self.zoom_in_button = (
            owner.create_small_button("+")
        )

        self.fit_button = (
            owner.create_small_button("FIT")
        )

        self.clear_lidar_button = (
            owner.create_small_button("CLEAR LiDAR")
        )

        controls.addWidget(
            self.zoom_out_button
        )

        controls.addWidget(
            self.zoom_in_button
        )

        controls.addWidget(
            self.fit_button
        )

        controls.addWidget(
            self.clear_lidar_button
        )

        # Keep safety control available even when this view is detached.
        self.workspace_emergency_stop = QPushButton("EMERGENCY STOP")
        self.workspace_emergency_stop.setObjectName("WorkspaceEmergencyStop")
        self.workspace_emergency_stop.setToolTip("Immediately stop robot motion")
        self.workspace_emergency_stop.setFixedHeight(29)
        self.workspace_emergency_stop.clicked.connect(owner.emergency_stop)
        controls.addWidget(self.workspace_emergency_stop)

        self.detached_dock_button = QPushButton("DOCK BACK")
        self.detached_dock_button.setObjectName("WorkspaceDockBack")
        self.detached_dock_button.setFixedHeight(29)
        self.detached_dock_button.clicked.connect(
            lambda: owner.dock_workspace_view("saved")
        )
        self.detached_dock_button.hide()
        controls.addWidget(self.detached_dock_button)

        controls.addStretch()

        self.coordinates = QLabel(
            "X: +0.000 m    "
            "Y: +0.000 m    "
            "θ: +0.0°"
        )

        self.coordinates.setObjectName(
            "CoordinateReadout"
        )

        controls.addWidget(
            self.coordinates
        )

        layout.addLayout(
            controls
        )

        # ----------------------------------------------------
        # Connect controls
        # ----------------------------------------------------

        self.zoom_in_button.clicked.connect(
            self.map_view.zoom_in
        )

        self.zoom_out_button.clicked.connect(
            self.map_view.zoom_out
        )

        self.fit_button.clicked.connect(
            self.map_view.fit_view
        )

        self.clear_lidar_button.clicked.connect(
            self.map_view.clear_points
        )

        self.apply_theme()

    def set_rrtx_detour(self,path):
        self.map_view.set_rrtx_detour(path)

    def clear_rrtx_detour(self):
        self.map_view.clear_rrtx_detour()

    def set_local_costmap_overlay(self,costmap,pose):
        self.map_view.set_local_costmap_overlay(costmap,pose)

    def clear_local_costmap_overlay(self):
        self.map_view.clear_local_costmap_overlay()

    def set_autonomous_path(
        self,
        path,
    ):

        self.map_view.set_autonomous_path(
            path
        )




    def clear_autonomous_path(
        self,
    ):

        self.map_view.clear_autonomous_path()

    # ========================================================
    # DATA UPDATE API
    # ========================================================

    def set_robot_pose(
        self,
        x_m,
        y_m,
        heading_deg,
    ):

        self.map_view.set_robot_pose(
            x_m,
            y_m,
            heading_deg,
        )

        self.coordinates.setText(
            f"X: {x_m:+.3f} m    "
            f"Y: {y_m:+.3f} m    "
            f"θ: {heading_deg:+.1f}°"
        )

    def set_occupancy_grid(
        self,
        occupancy_grid,
    ):

        self.map_view.set_occupancy_grid(
            occupancy_grid
        )

    def update_lidar_point(
        self,
        generation,
        bin_index,
        x_m,
        y_m,
    ):

        self.map_view.update_lidar_point(
            generation,
            bin_index,
            x_m,
            y_m,
        )

    def update_lidar_scan(
        self,
        points,
        scan_id=None,
    ):
        """
        Update the complete live LiDAR scan in one operation.

        This delegates the complete scan to MappingViewPanel
        so the renderer updates the LiDAR display once per scan
        instead of once for every individual LiDAR point.

        scan_id is accepted for compatibility with the main
        update_live_data() pipeline.
        """

        self.map_view.update_lidar_scan(
            points,
            scan_id=scan_id,
        )

    # ========================================================
    # LOCALIZATION STATUS
    # ========================================================

    def show_localization_running(self):

        self.localization_status_reset_timer.stop()

        self.localization_status_indicator.set_running(
            "LOCALIZING..."
        )

    def show_localization_success(self):

        self.localization_status_reset_timer.stop()

        self.localization_status_indicator.set_success()

    def show_localization_failed(self):

        self.localization_status_reset_timer.stop()

        self.localization_status_indicator.set_failed()

        # Keep the failed initial result visible until retry or map reset.

    # ========================================================
    # PATH PLANNING STATUS
    # ========================================================

    def show_planning_running(self):

        self.planning_status_reset_timer.stop()

        self.planning_status_indicator.set_running(
            "PLANNING..."
        )

    def show_planning_success(self):

        self.planning_status_reset_timer.stop()

        self.planning_status_indicator.set_success()

        self.planning_status_reset_timer.start(
            3000
        )

    def show_planning_failed(self):

        self.planning_status_reset_timer.stop()

        self.planning_status_indicator.set_failed()

        self.planning_status_reset_timer.start(
            3000
        )

    # ========================================================
    # THEME
    # ========================================================

    def apply_theme(self):

        self.setStyleSheet(
            """
            QMainWindow {
                background: #0c1725;
                color: #e1effb;
            }

            QWidget#MapViewerCentral {
                background: #0c1725;
                color: #e1effb;
            }

            QLabel {
                color: #e1effb;
            }

            QLabel#MonitorTitle {
                color: #e5f2fd;
                font-size: 13px;
                font-weight: 700;
                letter-spacing: 1px;
            }

            QLabel#ViewStatus {
                color: #91c6e7;
                font-size: 11px;
                font-weight: 700;
            }

            QLabel#CoordinateReadout {
                color: #8cacc4;
                font-family: "Consolas";
                font-size: 11px;
            }
            QLabel#DestinationCommandLabel {
                color: #9bc3df;
                font-size: 10px;
                font-weight: 700;
            }
            QLineEdit#DestinationCommandInput {
                background: #0c1928;
                color: #e5f2fd;
                border: 1px solid #345674;
                border-radius: 5px;
                padding: 4px 10px;
                selection-background-color: #237db7;
            }
            QLineEdit#DestinationCommandInput:focus {
                border: 1px solid #57b9f1;
            }
            QPushButton#DestinationGoButton {
                background: #176eae;
                border: 1px solid #438fca;
                color: #ffffff;
                border-radius: 5px;
                font-weight: 700;
            }
            QPushButton#DestinationGoButton:hover {
                background: #278bca;
            }
            
            QPushButton#WorkspaceEmergencyStop {
                background: #49242d;
                border: 1px solid #a6475d;
                color: #ffc4cf;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 10px;
                font-weight: 700;
            }
            QPushButton#WorkspaceEmergencyStop:hover {
                background: #67303d;
                border-color: #ee8296;
            }
            QPushButton#WorkspaceDockBack {
                background: #1e4864;
                border: 1px solid #438bad;
                color: #dcf3ff;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 10px;
                font-weight: 700;
            }
            QPushButton#WorkspaceDockBack:hover {
                background: #286b91;
                color: white;
            }

            QPushButton#SmallButton {
                background: #1b3043;
                color: #c4dfef;
                border: 1px solid #365971;
                border-radius: 5px;
                padding: 4px 9px;
            }
            QPushButton#SmallButton:hover {
                background: #27455d;
                border-color: #59bfff;
            }
"""
        )

    def closeEvent(
        self,
        event,
    ):
        if (getattr(self, "_workspace_detached", False)
                and not getattr(self, "_workspace_programmatic_close", False)
                and not getattr(self.owner, "_workspace_shutdown", False)):
            event.ignore()
            self.owner.dock_workspace_view("saved")
            return

        self.owner.map_window = None
        self.owner.destination_command_input = None
        self.owner.destination_go_button = None

        # ----------------------------------------------------
        # The saved-map viewer is no longer available for
        # waypoint selection.
        # ----------------------------------------------------

        self.owner.saved_map_window_open = False

        self.owner.waypoint_selection_active = False
        self.owner.home_pending_position = None

        self.owner.update_waypoint_button_state()

        event.accept()

# ============================================================
# NETWORK SETUP DIALOG
# ============================================================

class NetworkSetupDialog(QDialog):
    def __init__(self, window):
        super().__init__(window)
        self.owner = window
        self.setObjectName("NetworkSetupDialog")
        self.setWindowTitle("Orion-Nav | Setup")
        self.setFixedWidth(380)
        self.setStyleSheet("""
            QDialog#NetworkSetupDialog { background: #122232; }
            QLabel#NetworkSetupError { color: #ffac9d; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(12)

        form = QFormLayout()
        form.setHorizontalSpacing(16)
        form.setVerticalSpacing(8)
        self.main_ip_input = QLineEdit()
        self.xiao_ip_input = QLineEdit()
        for label, field in (
            ("Main ESP IP", self.main_ip_input),
            ("XIAO IP", self.xiao_ip_input),
        ):
            field.setObjectName("RobotIpInput")
            field.setMinimumHeight(30)
            field.setPlaceholderText("IPv4 address")
            form.addRow(label, field)
        layout.addLayout(form)

        self.error_label = QLabel()
        self.error_label.setObjectName("NetworkSetupError")
        self.error_label.setWordWrap(True)
        self.error_label.hide()
        layout.addWidget(self.error_label)

        buttons = QHBoxLayout()
        buttons.addStretch()
        reset = QPushButton("RESET")
        reset.setObjectName("NetworkResetButton")
        reset.setToolTip("Clear both addresses saved in Orion-Nav")
        reset.setFixedSize(72, 30)
        reset.setAutoDefault(False)
        reset.clicked.connect(self._reset)
        buttons.addWidget(reset)
        save = QPushButton("SAVE")
        save.setObjectName("NetworkSaveButton")
        save.setFixedSize(72, 30)
        save.setDefault(True)
        save.clicked.connect(self._save)
        buttons.addWidget(save)
        layout.addLayout(buttons)

    def show_settings(self):
        if not self.isVisible():
            self.main_ip_input.setText(self.owner.saved_robot_ip or "")
            self.xiao_ip_input.setText(self.owner.saved_xiao_ip or "")
            self.error_label.hide()
            self.show()
            self.main_ip_input.setFocus()
        self.raise_()
        self.activateWindow()

    def _save(self):
        addresses = []
        for label, field in (
            ("Main ESP", self.main_ip_input),
            ("XIAO", self.xiao_ip_input),
        ):
            entered = field.text().strip()
            address = self.owner._validated_robot_ip(entered)
            if entered and not address:
                self.error_label.setText(f"Enter a valid IPv4 address for {label}.")
                self.error_label.show()
                field.setFocus()
                field.selectAll()
                return
            addresses.append(address)

        self.owner._apply_network_settings(*addresses)
        self.accept()

    def _reset(self):
        self.owner._apply_network_settings(None, None)
        self.main_ip_input.clear()
        self.xiao_ip_input.clear()
        self.error_label.hide()
        self.main_ip_input.setFocus()


# ============================================================
# KEYBOARD CONTROL FILTER
# ============================================================

class KeyboardControlFilter(QObject):
    """
    Captures movement keys at the application level.

    This prevents child widgets such as buttons, tabs and
    other controls from consuming the arrow keys before
    they reach the robot controller.
    """

    KEY_MAP = {
        Qt.Key_W: "W",
        Qt.Key_Up: "UP",

        Qt.Key_S: "S",
        Qt.Key_Down: "DOWN",

        Qt.Key_A: "A",
        Qt.Key_Left: "LEFT",

        Qt.Key_D: "D",
        Qt.Key_Right: "RIGHT",

        Qt.Key_Space: "SPACE",
    }

    def __init__(self, window):

        super().__init__()

        self.window = window

    def eventFilter(self, watched, event):

        event_type = event.type()
        if event_type not in (QEvent.FocusIn, QEvent.KeyPress, QEvent.KeyRelease):
            return False

        # Focus entering a text field releases any manual-drive keys that
        # might still be held. This also sends an immediate zero command.
        if event_type == QEvent.FocusIn and isinstance(
                watched, (QLineEdit, QPlainTextEdit, QTextEdit, QAbstractSpinBox)):
            controller = getattr(self.window, 'manual_controller', None)
            if controller is not None and getattr(self.window, 'current_mode', None) == 'MANUAL':
                controller.clear_keys()

        # Robot movement shortcuts must never intercept typing in an editor.
        # Otherwise W/A/S/D and Space are consumed before the command text
        # or IP address can be entered (and can move the robot in MANUAL mode).
        if event_type in (QEvent.KeyPress, QEvent.KeyRelease):
            if isinstance(watched, (NetworkSetupDialog, OrionChatDialog)):
                return False
            focus = QApplication.focusWidget()
            while focus is not None:
                if isinstance(focus, (QLineEdit, QPlainTextEdit,
                                      QTextEdit, QAbstractSpinBox, NetworkSetupDialog,
                                      OrionChatDialog)):
                    return False
                focus = focus.parentWidget()

        # ----------------------------------------------------
        # KEY PRESS
        # ----------------------------------------------------

        if event.type() == QEvent.KeyPress:

            key = self.KEY_MAP.get(
                event.key()
            )

            if key is not None:

                if not event.isAutoRepeat():

                    self.window.handle_control_key_press(
                        key,
                        event,
                    )

                return True


        # ----------------------------------------------------
        # KEY RELEASE
        # ----------------------------------------------------

        if event.type() == QEvent.KeyRelease:

            key = self.KEY_MAP.get(
                event.key()
            )

            if key is not None:

                if not event.isAutoRepeat():

                    self.window.handle_control_key_release(
                        key,
                        event,
                    )

                return True


        return super().eventFilter(
            watched,
            event,
        )

# ============================================================
# ORION-NAV V2 MAIN WINDOW
# ============================================================

class OrionNavWindow(QMainWindow):
    """
    Orion-Nav V2 main application window.

    UI-only foundation.

    Robotics systems will be connected later:
        communication
        LiDAR
        navigation
        mapping
        localization

    This file intentionally contains no robot-processing logic.
    """

    def __init__(self):
        super().__init__()

        # Application-wide keyboard control.
        self.keyboard_filter = KeyboardControlFilter(self)

        QApplication.instance().installEventFilter(
            self.keyboard_filter
        )

        self.setWindowTitle("Orion-Nav V2")
        self.resize(1400, 850)
        self.setMinimumSize(1100, 700)

        # Both addresses are saved per user. The main ESP is the UDP target.
        self.network_settings = QSettings("OrionNav", "OrionNavV2")
        stored_ip = self.network_settings.value("network/esp32_ip", "")
        self.saved_robot_ip = self._validated_robot_ip(stored_ip)
        stored_xiao_ip = self.network_settings.value("network/xiao_ip", "")
        self.saved_xiao_ip = self._validated_robot_ip(stored_xiao_ip)
        self.network_setup_dialog = None
        self.orion_chat_dialog = None

        self._mapping_recorder = None
        self.manual_mapping_session = None
        self._recording_error_reported = False
        self.battery_return = BatteryReturn()
        self.battery_threshold = self.network_settings.value(
            "power/return_home_voltage", 0.0, type=float)
        if not 0 <= self.battery_threshold <= 60:
            self.battery_threshold = 0.0
        self.build_menu_bar()
        self.build_ui()
        self.apply_theme()

        self.communication = None

        self.manual_controller = None
        self.navigation = Navigation()
        self.mapping = OccupancyGrid()
        self.map_manager = MapManager(self.mapping)
        self.localization = Localization(self.mapping)
        self.current_mode = "MANUAL"

        # ========================================================
        # AUTONOMOUS NAVIGATION
        # ========================================================
        #
        # These objects are created here but are NOT allowed
        # to move the robot yet.
        #
        # First we will test:
        #
        #     map -> A* -> smoothed global path
        #
        # Only after that will we connect the controller
        # to the robot velocity commands.
        # ========================================================

        self.path_planner = None

        # ========================================================
        # BACKGROUND PATH PLANNING PROCESS
        # ========================================================

        self.planning_process = None
        self.planning_result_queue = None
        self.planning_result_timer = None

        self.planning_result_timer = QTimer(
            self
        )

        self.planning_result_timer.setInterval(
            50
        )

        self.planning_result_timer.timeout.connect(
            self.check_autonomous_planning_result
        )

        # Every planning request receives a unique ID.
        # This will become important when we add dynamic
        # obstacle replanning later.
        self.planning_request_id = 0

        # True while a background A* calculation is running.
        self.planning_active = False


        self.autonomous_dynamic_obstacle_points = []



        self.autonomous_controller = AutonomousController()

        # ========================================================
        # LIVE LOCAL COSTMAP
        # ========================================================
        #
        # The local costmap is retained as the live LiDAR-based
        # environment representation.
        #
        # IMPORTANT:
        # It does NOT control robot velocity yet.
        #
        # Reserved for a future local planner.
        # ========================================================

        self.local_costmap = LocalCostmap()
        self.local_costmap_last_scan_id = -1
        self.local_costmap_diagnostic_counter = 0
        self.trajectory_manager = TrajectoryManager()
        self.dynamic_obstacle_tracker = DynamicObstacleTracker()
        self.route_safety_gate = RouteSafetyGate()
        self.rrtx_process = None
        self.rrtx_input_queue = None
        self.rrtx_output_queue = None
        self.rrtx_session = 0
        self.rrtx_request_id = 0
        self.rrtx_last_request_time = 0.
        self.rrtx_last_request_scan = -1
        self.rrtx_last_processed_request = -1
        self.rrtx_rejoin = None
        self.rrtx_waiting = False
        self.rrtx_no_path = False
        self.rrtx_last_seen_scan = -1
        self.rrtx_last_control_status = None

        self.autonomous_world_path = []

        # Accepted global path.

        # Current autonomous goal.
        self.autonomous_goal_x = None
        self.autonomous_goal_y = None

        # ========================================================
        # WAYPOINT STATE
        # ========================================================

        # --------------------------------------------------------
        # True only when the saved-map window is open.
        # --------------------------------------------------------

        self.saved_map_window_open = False

        # --------------------------------------------------------
        # Waypoint selection state.
        # --------------------------------------------------------

        self.waypoint_selection_active = False

        # --------------------------------------------------------
        # Complete autonomous goal pose.
        #
        # X/Y = MAP/WORLD position
        # θ   = desired final orientation
        # --------------------------------------------------------

        self.waypoint_x = None
        self.waypoint_y = None
        self.waypoint_heading_deg = None
        self.normal_waypoints = []
        self.next_normal_waypoint_id = 1
        self.mission_program = None
        self.mission_manager = MissionManager()
        self._mission_goal = None
        self._direct_goal = None
        self._mission_auto_home = False
        self._battery_last_receive_time = 0.0
        self._battery_low_samples = 0
        self._battery_threshold_latched = False
        self.mission_timer = QTimer(self)
        self.mission_timer.setInterval(150)
        self.mission_timer.timeout.connect(self._mission_tick)
        self.mission_timer.start()

        self._mapping_phase = "starting"
        self._mapping_message = "Keep robot still · setting start"
        self._mapping_last_match = -math.inf
        self._mapping_retiring_planners = []
        self._mapping_rrtx_ready = None
        self._mapping_recheck_after = None
        # The Home pose is stored with its map on explicit Save.
        # The normal goal and Home remain independent; only one Home can exist.
        self.home_waypoint = None
        self.home_pending_position = None
        self.waypoint_placement_kind = "normal"
        self.home_navigation_requested = False
        self.home_navigation_active = False

        # ========================================================
        # LOCALIZATION VISUALIZATION STATE
        # ========================================================
        #
        # When localization succeeds, these values hold the
        # localized MAP/WORLD pose for visualization.
        #
        # IMPORTANT:
        #
        # This does NOT modify Navigation's official odometry
        # pose.
        #
        # It is only used to visually place the robot and
        # transform the live LiDAR onto the saved map.
        # ========================================================

        self.localization_active = False
        if getattr(self,'map_window',None) is not None:
            self.map_window.clear_local_costmap_overlay()

        self.localized_x = 0.0
        self.localized_y = 0.0
        self.localized_heading_rad = 0.0

        # AUTONOMOUS starts disabled because no complete
        # waypoint exists yet.
        self.update_waypoint_button_state()

        # Odometry pose captured at the moment global
        # localization succeeds.

        self.localization_odom_x = 0.0
        self.localization_odom_y = 0.0
        self.localization_odom_heading_rad = 0.0

        # ========================================================
        # LOCALIZATION MULTIPROCESSING STATE
        # ========================================================

        # True while a background localization process
        # is calculating a result.
        self.localization_process_active = False

        # Incremented for every localization request.
        #
        # This prevents an old worker result from being
        # accidentally applied to a newer localization request.
        self.localization_request_id = 0
        self._saved_verification_pending = None
        self._saved_wait_started = 0.
        self._local_match_sent_at = None
        self._local_match_session = None

        # multiprocessing.Process reference.
        self.localization_process = None

        # multiprocessing.Queue used to return the result.
        self.localization_result_queue = None

        # QTimer used only for non-blocking result polling.
        self.localization_result_timer = QTimer(self)

        self.localization_result_timer.setInterval(
            50
        )

        self.localization_result_timer.timeout.connect(
            self.check_localization_result
        )

        # ========================================================
        # CONTINUOUS LOCAL LiDAR TRACKING PROCESS
        # ========================================================

        # Persistent worker process.
        self.local_tracking_process = None

        # Queue sending scan requests to the worker.
        self.local_tracking_input_queue = None

        # Queue receiving results from the worker.
        self.local_tracking_result_queue = None

        # True when one local tracking request is currently
        # being processed.
        self.local_tracking_process_active = False

        # Request number.
        self.local_tracking_request_id = 0

        # Timer used only to poll the worker result queue.
        self.local_tracking_result_timer = QTimer(self)

        self.local_tracking_result_timer.setInterval(
            50
        )

        self.local_tracking_result_timer.timeout.connect(
            self.check_local_tracking_result
        )

        # ========================================================
        # LOCAL LiDAR TRACKING DIAGNOSTIC
        # ========================================================
        #
        # Diagnostic only.
        #
        # The local LiDAR tracker does NOT modify the robot pose.
        # These values are used only to prevent repeated logging
        # and to keep the diagnostic state separate from the
        # existing localization state.
        # ========================================================

        self.local_tracking_last_scan_id = -1
        self.local_tracking_last_log_time = 0.0

        # Mapping state.
        self.mapping_update_count = 0
        self.mapping_last_scan_id = 0

        # Latest LiDAR visualization state.
        self.latest_lidar_point_count = 0
        self.latest_lidar_scan_id = 0
        self.latest_lidar_coverage = 0.0

        # ========================================================
        # IMU / ENCODER DRIFT DIAGNOSTIC
        # ========================================================
        #
        # This diagnostic compares:
        #
        #     IMU yaw change
        #         VS
        #     encoder-implied heading change
        #
        # It does NOT modify navigation or robot control.
        # ========================================================

        self.imu_diagnostic_active = False

        self.imu_diagnostic_start_time = None
        self.imu_diagnostic_last_log_time = None

        self.imu_diagnostic_start_imu_yaw_deg = 0.0

        self.imu_diagnostic_start_left_ticks = 0
        self.imu_diagnostic_start_right_ticks = 0

        self.imu_diagnostic_last_left_ticks = 0
        self.imu_diagnostic_last_right_ticks = 0

        self.imu_diagnostic_encoder_heading_deg = 0.0

        # Last completed scan already written to the LiDAR monitor.
        self.latest_lidar_monitor_scan_id = 0

        # One optional large monitor window per console.
        # Each monitor shares the main console's QTextDocument.
        self.monitor_windows = {
            "system": None,
            "telemetry": None,
            "lidar": None,
        }

        # ========================================================
        # MAP WINDOWS
        # ========================================================

        self.mapping_window = None
        self.map_window = None

        self.console_auto_scroll = {
            "system": True,
            "telemetry": True,
            "lidar": True,
        }

        self.initialize_communication()

        if self.communication is not None:
            self.manual_controller = ManualController(
                self.communication
            )

        self.live_update_timer = QTimer(self)
        self.live_update_timer.timeout.connect(
            self.update_live_data
        )
        self.live_update_timer.start(
            GUI_UPDATE_INTERVAL_MS
        )

        self.manual_control_timer = QTimer(self)
        self.manual_control_timer.timeout.connect(
            self.update_manual_control
        )
        self.manual_control_timer.start(20)

        # ========================================================
        # AUTONOMOUS CONTROL TIMER
        # ========================================================
        #
        # Dedicated control loop for autonomous navigation.
        #
        # IMPORTANT:
        #     This is intentionally separate from:
        #         - manual_control_timer
        #         - live_update_timer
        #
        # Autonomous velocity commands are generated here only
        # when the robot is actually in AUTONOMOUS mode.
        # ========================================================

        self.autonomous_control_timer = QTimer(self)

        self.autonomous_control_timer.setInterval(
            50
        )

        self.autonomous_control_timer.timeout.connect(
            self.update_autonomous_control
        )

        self.phone_map_feed = PhoneMapFeed(self)
        self.phone_manual_drive = PhoneManualDrive(self)
        self.orion_chat_dialog = OrionChatDialog(self)
        QTimer.singleShot(0, self.orion_chat_dialog.start_phone_station)

        # IMPORTANT:
        # Do NOT start this timer here.
        #
        # It starts only after a valid global path has been
        # generated and validated.

    # ========================================================
    # MENU BAR
    # ========================================================

    def build_menu_bar(self):

        menu_bar = self.menuBar()

        # ----------------------------------------------------
        # FILE
        # ----------------------------------------------------

        file_menu = menu_bar.addMenu("File")

        open_map_action = QAction("Open Map...", self)
        save_map_action = QAction("Save Map", self)
        save_map_as_action = QAction("Save Map As...", self)
        delete_map_action = QAction("Delete Map...", self)

        file_menu.addAction(open_map_action)
        file_menu.addAction(save_map_action)
        file_menu.addAction(save_map_as_action)
        file_menu.addAction(delete_map_action)

        open_map_action.triggered.connect(
            self.open_map
        )

        save_map_action.triggered.connect(
            self.save_map
        )

        save_map_as_action.triggered.connect(
            self.save_map_as
        )

        delete_map_action.triggered.connect(
            self.delete_map
        )

        file_menu.addSeparator()
        self.record_mapping_action = QAction("Start Sensor Recording", self)
        self.stop_recording_action = QAction("Stop Sensor Recording", self)
        self.stop_recording_action.setEnabled(False)
        file_menu.addAction(self.record_mapping_action)
        file_menu.addAction(self.stop_recording_action)
        self.record_mapping_action.triggered.connect(self.start_sensor_recording)
        self.stop_recording_action.triggered.connect(self.stop_sensor_recording)
        file_menu.addSeparator()

        exit_action = QAction("Exit", self)
        exit_action.triggered.connect(self.close)

        file_menu.addAction(exit_action)

        # ----------------------------------------------------
        # CONTROL
        # ----------------------------------------------------

        control_menu = menu_bar.addMenu("Control")

        manual_action = QAction("Manual Mode", self)
        mapping_action = QAction("Mapping Mode", self)
        autonomous_action = QAction("Autonomous Mode", self)

        manual_action.triggered.connect(
            self.set_manual_mode
        )

        mapping_action.triggered.connect(
            self.set_mapping_mode
        )

        autonomous_action.triggered.connect(
            self.set_autonomous_mode
        )

        control_menu.addAction(manual_action)
        control_menu.addAction(mapping_action)
        control_menu.addAction(autonomous_action)
        control_menu.addSeparator()
        remove_home_action = QAction("Remove Home Waypoint...", self)
        remove_home_action.triggered.connect(self.remove_home_waypoint)
        control_menu.addAction(remove_home_action)
        control_menu.addSeparator()

        stop_action = QAction("Emergency Stop", self)
        stop_action.triggered.connect(self.emergency_stop)

        control_menu.addAction(stop_action)

        mission_menu = menu_bar.addMenu("Mission")
        program_action = QAction("Program...", self)
        program_action.triggered.connect(self.open_mission_programming)
        mission_menu.addAction(program_action)
        rename_waypoint_action = QAction("Rename Waypoint...", self)
        rename_waypoint_action.triggered.connect(self.rename_waypoint)
        mission_menu.addAction(rename_waypoint_action)

        # ----------------------------------------------------
        # ROBOT
        # ----------------------------------------------------

        robot_menu = menu_bar.addMenu("Robot")

        connect_action = QAction("Connect", self)
        disconnect_action = QAction("Disconnect", self)

        robot_menu.addAction(connect_action)
        robot_menu.addAction(disconnect_action)

        connect_action.triggered.connect(
            self.connect_robot
        )

        disconnect_action.triggered.connect(
            self.disconnect_robot
        )

        setup_action = QAction("Setup", self)
        setup_action.triggered.connect(self.open_network_setup)
        menu_bar.addAction(setup_action)

        chat_action = QAction("Orion Chat", self)
        chat_action.triggered.connect(self.open_orion_chat)
        menu_bar.addAction(chat_action)

        # ----------------------------------------------------
        # WORKSPACE (view changes do not affect robot mode)
        # ----------------------------------------------------

        workspace_menu = menu_bar.addMenu("Workspace")
        for name in self._WORKSPACE_ORDER:
            action = QAction(self._WORKSPACE_TITLES[name].title(), self)
            action.triggered.connect(
                lambda checked=False, destination=name:
                self.set_workspace_page(destination)
            )
            workspace_menu.addAction(action)
        workspace_menu.addSeparator()
        detach_action = QAction("Detach / Dock Active View", self)
        detach_action.triggered.connect(self.toggle_workspace_detach)
        workspace_menu.addAction(detach_action)

        # ----------------------------------------------------
        # MONITOR
        # ----------------------------------------------------

        monitor_menu = menu_bar.addMenu("Monitor")

        telemetry_action = QAction("Telemetry", self)
        lidar_action = QAction("LiDAR", self)
        system_action = QAction("System", self)

        monitor_menu.addAction(telemetry_action)
        monitor_menu.addAction(lidar_action)
        monitor_menu.addAction(system_action)

        telemetry_action.triggered.connect(
            lambda: self.open_monitor("telemetry")
        )

        lidar_action.triggered.connect(
            lambda: self.open_monitor("lidar")
        )

        system_action.triggered.connect(
            lambda: self.open_monitor("system")
        )

        # ----------------------------------------------------
        # HELP
        # ----------------------------------------------------

        help_menu = menu_bar.addMenu("Help")

        controls_action = QAction("Keyboard Controls", self)
        about_action = QAction("About Orion-Nav", self)

        help_menu.addAction(controls_action)
        help_menu.addAction(about_action)

    # ========================================================
    # MAIN UI
    # ========================================================

    def build_ui(self):

        central = QWidget()
        central.setObjectName("CentralWidget")

        self.setCentralWidget(central)

        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(7, 7, 7, 5)
        main_layout.setSpacing(5)

        # ====================================================
        # HEADER
        # ====================================================

        header = QFrame()
        header.setObjectName("HeaderPanel")

        header_layout = QHBoxLayout(header)
        header_layout.setContentsMargins(12, 7, 12, 7)

        title = QLabel("ORION-NAV")
        title.setObjectName("ApplicationTitle")

        version = QLabel("V2")
        version.setObjectName("VersionBadge")

        subtitle = QLabel("AUTONOMOUS ROBOT NAVIGATION")
        subtitle.setObjectName("ApplicationSubtitle")

        header_layout.setSpacing(7)
        header_layout.addWidget(title)
        header_layout.addWidget(version)
        header_layout.addSpacing(10)
        header_layout.addWidget(subtitle)
        header_layout.addStretch(1)

        main_ip_label = QLabel("MAIN ESP IP")
        main_ip_label.setObjectName("RobotIpLabel")
        self.main_ip_value = QLabel()
        self.main_ip_value.setObjectName("RobotIpValue")
        header_layout.addWidget(main_ip_label)
        header_layout.addWidget(self.main_ip_value)

        header_layout.addSpacing(9)
        xiao_ip_label = QLabel("XIAO IP")
        xiao_ip_label.setObjectName("RobotIpLabel")
        self.xiao_ip_value = QLabel()
        self.xiao_ip_value.setObjectName("RobotIpValue")
        for value in (self.main_ip_value, self.xiao_ip_value):
            value.setStyleSheet("color: #e1effb; font-size: 11px; font-weight: 600;")
        header_layout.addWidget(xiao_ip_label)
        header_layout.addWidget(self.xiao_ip_value)
        self._refresh_network_header()

        header_layout.addSpacing(14)
        self.connection_status = QLabel("●  DISCONNECTED")
        self.connection_status.setObjectName("ConnectionStatus")
        self.connection_status.setMinimumWidth(114)
        self.connection_status.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        header_layout.addWidget(self.connection_status)

        main_layout.addWidget(header)

        # ====================================================
        # WORKSPACE
        # ====================================================

        workspace = QHBoxLayout()
        workspace.setSpacing(6)

        # ----------------------------------------------------
        # LEFT CONTROL PANEL
        # ----------------------------------------------------

        left_panel = self.build_control_panel()
        workspace.addWidget(left_panel, 0)

        # ----------------------------------------------------
        # DOCKABLE CENTER WORKSPACE
        # ----------------------------------------------------

        center_panel = self.build_workspace_panel()
        workspace.addWidget(center_panel, 1)

        # ----------------------------------------------------
        # RIGHT ROBOT SETUP / MONITOR
        # ----------------------------------------------------

        right_panel = self.build_robot_panel()
        workspace.addWidget(right_panel, 0)

        main_layout.addLayout(workspace, 1)

        # ====================================================
        # BOTTOM TABS
        # ====================================================

        console_strip = QFrame()
        console_strip.setObjectName("ConsoleToggleStrip")
        console_strip_row = QHBoxLayout(console_strip)
        console_strip_row.setContentsMargins(8, 2, 8, 2)
        console_strip_row.setSpacing(8)

        self.console_toggle_button = QPushButton("▸  SHOW CONSOLE")
        self.console_toggle_button.setObjectName("ConsoleToggleButton")
        self.console_toggle_button.setToolTip(
            "Expand or collapse the System, Telemetry and LiDAR logs"
        )
        self.console_toggle_button.setFixedHeight(23)
        self.console_toggle_button.clicked.connect(self.toggle_console_panel)
        console_strip_row.addWidget(self.console_toggle_button)

        console_summary = QLabel("SYSTEM   /   TELEMETRY   /   LIDAR")
        console_summary.setObjectName("ConsoleToggleSummary")
        console_strip_row.addWidget(console_summary)
        console_strip_row.addStretch(1)
        main_layout.addWidget(console_strip, 0)

        self.bottom_tabs = QTabWidget()
        self.bottom_tabs.setObjectName("BottomTabs")
        self.bottom_tabs.setDocumentMode(True)
        self.bottom_tabs.setMaximumHeight(205)
        self.bottom_tabs.setMinimumHeight(150)

        self.build_system_tab()
        self.build_telemetry_tab()
        self.build_lidar_tab()

        # Logging continues while the panel is hidden. No timers, workers,
        # or QTextDocument instances are stopped or recreated here.
        self.console_expanded = False
        self.bottom_tabs.hide()
        main_layout.addWidget(self.bottom_tabs, 0)

        # ====================================================
        # STATUS BAR
        # ====================================================

        self.statusBar().showMessage(
            "READY  |  Orion-Nav V2 UI foundation"
        )

    def toggle_console_panel(self):
        """Show/hide the log viewer without changing logging or robot state."""
        self.console_expanded = not self.console_expanded
        self.bottom_tabs.setVisible(self.console_expanded)
        self.console_toggle_button.setText(
            "▾  HIDE CONSOLE" if self.console_expanded
            else "▸  SHOW CONSOLE"
        )

    # ========================================================
    # DOCKABLE WORKSPACES
    # ========================================================

    _WORKSPACE_ORDER = ("navigation", "mapping", "saved")
    _WORKSPACE_TITLES = {
        "navigation": "NAVIGATION",
        "mapping": "LIVE MAPPING",
        "saved": "SAVED MAP",
    }
    _WORKSPACE_WINDOW_NAMES = {
        "mapping": "mapping_window",
        "saved": "map_window",
    }

    def build_workspace_panel(self):
        """One viewport, three pages. Existing view objects remain singletons."""
        panel = QFrame()
        panel.setObjectName("WorkspaceContainer")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        bar = QFrame()
        bar.setObjectName("WorkspaceToolbar")
        bar_row = QHBoxLayout(bar)
        bar_row.setContentsMargins(6, 4, 6, 4)
        bar_row.setSpacing(5)

        self.workspace_back = QPushButton("‹")
        self.workspace_forward = QPushButton("›")
        for button in (self.workspace_back, self.workspace_forward):
            button.setObjectName("WorkspaceArrow")
            button.setFixedSize(30, 30)
        self.workspace_back.setToolTip("Previous workspace")
        self.workspace_forward.setToolTip("Next workspace")
        self.workspace_back.clicked.connect(lambda: self.step_workspace(-1))
        self.workspace_forward.clicked.connect(lambda: self.step_workspace(1))
        bar_row.addWidget(self.workspace_back)
        bar_row.addWidget(self.workspace_forward)
        bar_row.addSpacing(5)

        self.workspace_tabs = {}
        for name in self._WORKSPACE_ORDER:
            button = QPushButton(self._WORKSPACE_TITLES[name])
            button.setObjectName("WorkspaceTab")
            button.setCheckable(True)
            button.setFixedHeight(30)
            button.setMinimumWidth(95)
            button.clicked.connect(
                lambda checked=False, destination=name:
                self.set_workspace_page(destination)
            )
            self.workspace_tabs[name] = button
            bar_row.addWidget(button)

        bar_row.addStretch(1)
        self.workspace_location = QLabel("DOCKED")
        self.workspace_location.setObjectName("WorkspaceLocation")
        bar_row.addWidget(self.workspace_location)
        self.workspace_detach_button = QPushButton("DETACH")
        self.workspace_detach_button.setObjectName("WorkspaceDetachButton")
        self.workspace_detach_button.setFixedHeight(30)
        self.workspace_detach_button.setMinimumWidth(76)
        self.workspace_detach_button.clicked.connect(self.toggle_workspace_detach)
        bar_row.addWidget(self.workspace_detach_button)
        layout.addWidget(bar)

        self.workspace_stack = QStackedWidget()
        self.workspace_stack.setObjectName("WorkspaceStack")
        self._workspace_pages = {}
        self._workspace_host_layouts = {}
        self._workspace_empty_labels = {}
        self._workspace_empty_buttons = {}
        self._workspace_empty_widgets = {}
        self._workspace_contents = {}
        self._workspace_detached = {"mapping": False, "saved": False}
        self._workspace_shutdown = False

        nav_panel = self.build_map_panel()
        self._workspace_pages["navigation"] = nav_panel
        self.workspace_stack.addWidget(nav_panel)

        for name, heading, description, button_title in (
            ("mapping", "LIVE MAPPING WORKSPACE",
             "Start a mapping session to view LiDAR and the occupancy grid here.",
             "START MAPPING"),
            ("saved", "SAVED MAP WORKSPACE",
             "Open a saved map to localize the robot and manage named waypoints.",
             "OPEN MAP"),
        ):
            host = QFrame()
            host.setObjectName("WorkspaceEmbeddedHost")
            host_layout = QVBoxLayout(host)
            host_layout.setContentsMargins(0, 0, 0, 0)
            host_layout.setSpacing(0)
            empty = QWidget()
            empty.setObjectName("WorkspaceEmpty")
            empty_layout = QVBoxLayout(empty)
            empty_layout.setContentsMargins(20, 20, 20, 20)
            empty_layout.setSpacing(12)
            empty_layout.addStretch(1)
            title = QLabel(heading)
            title.setObjectName("WorkspaceEmptyHeading")
            title.setAlignment(Qt.AlignCenter)
            empty_layout.addWidget(title)
            help_label = QLabel(description)
            help_label.setObjectName("WorkspaceEmptyDescription")
            help_label.setAlignment(Qt.AlignCenter)
            help_label.setWordWrap(True)
            empty_layout.addWidget(help_label)
            action = QPushButton(button_title)
            action.setObjectName("WorkspaceEmptyAction")
            action.setFixedWidth(160)
            action.clicked.connect(
                lambda checked=False, destination=name:
                self.focus_workspace_view(destination)
            )
            empty_layout.addWidget(action, 0, Qt.AlignHCenter)
            empty_layout.addStretch(1)
            host_layout.addWidget(empty)
            self._workspace_pages[name] = host
            self._workspace_host_layouts[name] = host_layout
            self._workspace_empty_labels[name] = help_label
            self._workspace_empty_buttons[name] = action
            self._workspace_empty_widgets[name] = empty
            self.workspace_stack.addWidget(host)

        layout.addWidget(self.workspace_stack, 1)
        self._active_workspace = "navigation"
        self.set_workspace_page("navigation")
        return panel

    def set_workspace_page(self, name):
        """Change only the visible workspace; never change the robot mode."""
        if name not in self._WORKSPACE_ORDER:
            return
        self._active_workspace = name
        self.workspace_stack.setCurrentIndex(self._WORKSPACE_ORDER.index(name))
        for key, button in self.workspace_tabs.items():
            button.setChecked(key == name)
        index = self._WORKSPACE_ORDER.index(name)
        self.workspace_back.setEnabled(index > 0)
        self.workspace_forward.setEnabled(index < len(self._WORKSPACE_ORDER) - 1)
        detached = self._workspace_detached.get(name, False)
        available = name != "navigation" and self._workspace_window(name) is not None
        self.workspace_detach_button.setEnabled(available)
        self.workspace_detach_button.setText("DOCK" if detached else "DETACH")
        self.workspace_location.setText("SEPARATE WINDOW" if detached else "DOCKED")
        if name != "navigation":
            self._update_workspace_placeholder(name)

    def step_workspace(self, direction):
        index = self._WORKSPACE_ORDER.index(self._active_workspace)
        target = max(0, min(len(self._WORKSPACE_ORDER) - 1, index + direction))
        self.set_workspace_page(self._WORKSPACE_ORDER[target])

    def _workspace_window(self, name):
        attr = self._WORKSPACE_WINDOW_NAMES.get(name)
        return getattr(self, attr, None) if attr else None

    def _update_workspace_placeholder(self, name):
        if name not in self._workspace_empty_labels:
            return
        if self._workspace_detached.get(name, False):
            self._workspace_empty_labels[name].setText(
                "This live workspace is open in a separate window. "
                "Its state and sensor updates are preserved."
            )
            self._workspace_empty_buttons[name].setText("FOCUS WINDOW")
        elif name == "mapping":
            self._workspace_empty_labels[name].setText(
                "Start a mapping session to view LiDAR and the occupancy grid here."
            )
            self._workspace_empty_buttons[name].setText("START MAPPING")
        else:
            self._workspace_empty_labels[name].setText(
                "Open a saved map to localize the robot and manage named waypoints."
            )
            self._workspace_empty_buttons[name].setText("OPEN MAP")

    def focus_workspace_view(self, name):
        window = self._workspace_window(name)
        if window is not None and self._workspace_detached.get(name, False):
            window.show()
            window.raise_()
            window.activateWindow()
        elif name == "mapping" and window is None:
            self.set_mapping_mode()
        elif name == "saved" and window is None:
            self.open_map()
        else:
            self.set_workspace_page(name)

    def _embed_workspace_window(self, name, window):
        """Move its existing content widget; keep the QMainWindow and timers alive."""
        if name not in self._workspace_host_layouts:
            return
        content = window.takeCentralWidget()
        if content is None:
            raise RuntimeError(f"{name} window has no central widget")
        window._workspace_detached = False
        window._workspace_programmatic_close = False
        window.detached_dock_button.hide()
        self._workspace_contents[name] = content
        self._workspace_host_layouts[name].addWidget(content, 1)
        self._workspace_empty_widgets[name].hide()
        content.show()
        self._workspace_detached[name] = False
        self.set_workspace_page(name)

    def detach_workspace_view(self, name):
        if name == "navigation" or self._workspace_detached.get(name, False):
            return
        window = self._workspace_window(name)
        content = self._workspace_contents.get(name)
        if window is None or content is None:
            return
        self._workspace_host_layouts[name].removeWidget(content)
        window.setCentralWidget(content)
        window._workspace_detached = True
        window.detached_dock_button.show()
        self._workspace_detached[name] = True
        self._workspace_empty_widgets[name].show()
        self.set_workspace_page(name)
        window.show()
        window.raise_()
        window.activateWindow()

    def dock_workspace_view(self, name):
        window = self._workspace_window(name)
        if window is None or not self._workspace_detached.get(name, False):
            return
        window.hide()
        content = window.takeCentralWidget()
        if content is None:
            return
        self._workspace_contents[name] = content
        self._workspace_host_layouts[name].addWidget(content, 1)
        self._workspace_empty_widgets[name].hide()
        window._workspace_detached = False
        window.detached_dock_button.hide()
        self._workspace_detached[name] = False
        content.show()
        self.set_workspace_page(name)
        self.show()
        self.raise_()
        self.activateWindow()

    def toggle_workspace_detach(self):
        name = self._active_workspace
        if self._workspace_detached.get(name, False):
            self.dock_workspace_view(name)
        else:
            self.detach_workspace_view(name)

    def _dispose_workspace_window(self, name):
        """Explicit mode/map replacement retains the original close semantics."""
        window = self._workspace_window(name)
        if window is None:
            return
        window._workspace_programmatic_close = True
        if not self._workspace_detached.get(name, False):
            content = self._workspace_contents.pop(name, None)
            if content is not None:
                self._workspace_host_layouts[name].removeWidget(content)
                window.setCentralWidget(content)
        else:
            self._workspace_contents.pop(name, None)
        self._workspace_detached[name] = False
        window._workspace_detached = False
        # The QLineEdit belongs to the saved-map content. Avoid retaining a
        # Python wrapper to a deleted Qt widget when this map is replaced.
        if name == "saved":
            self.destination_command_input = None
            self.destination_go_button = None
        window.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose, True)
        window.close()
        self._workspace_empty_widgets[name].show()
        self._update_workspace_placeholder(name)
        if not self._workspace_shutdown and self._active_workspace == name:
            self.set_workspace_page("navigation")

    # ========================================================
    # LEFT CONTROL PANEL
    # ========================================================

    def build_control_panel(self):

        panel = QFrame()
        panel.setObjectName("SidePanel")
        panel.setFixedWidth(190)

        layout = QVBoxLayout(panel)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(7)

        title = QLabel("OPERATION")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.manual_button = self.create_mode_button(
            "MANUAL",
            active=True,
        )

        self.mapping_button = self.create_mode_button(
            "MAPPING"
        )

        self.autonomous_button = self.create_mode_button(
            "AUTONOMOUS"
        )
        self.autonomous_button.setEnabled(False)

        self.manual_button.clicked.connect(
            self.set_manual_mode
        )

        self.mapping_button.clicked.connect(
            self.set_mapping_mode
        )

        self.autonomous_button.clicked.connect(
            self.set_autonomous_mode
        )

        layout.addWidget(self.manual_button)
        layout.addWidget(self.mapping_button)
        layout.addWidget(self.autonomous_button)

        self.move_home_button = self.create_action_button("MOVE HOME")
        self.move_home_button.setEnabled(False)
        self.move_home_button.clicked.connect(self.move_home)
        layout.addWidget(self.move_home_button)

        self.add_separator(layout)

        title = QLabel("MAP")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        open_map = self.create_action_button(
            "OPEN MAP"
        )

        save_map = self.create_action_button(
            "SAVE MAP"
        )

        localize_button = self.create_action_button(
            "LOCALIZE"
        )

        self.waypoint_button = (
            self.create_action_button(
                "SET WAYPOINT"
            )
        )

        self.waypoint_button.setEnabled(
            False
        )

        self.clear_waypoint_button = (
            self.create_action_button(
                "CLEAR WAYPOINT"
            )
        )

        self.clear_waypoint_button.setEnabled(
            False
        )

        open_map.clicked.connect(
            self.open_map
        )

        save_map.clicked.connect(
            self.save_map
        )

        localize_button.clicked.connect(
            self.localize_robot
        )

        self.waypoint_button.clicked.connect(
            self.start_waypoint_selection
        )

        self.clear_waypoint_button.clicked.connect(
            self.clear_waypoint
        )

        layout.addWidget(
            open_map
        )

        layout.addWidget(
            save_map
        )

        layout.addWidget(
            localize_button
        )

        layout.addWidget(
            self.waypoint_button
        )

        layout.addWidget(
            self.clear_waypoint_button
        )

        self.add_separator(layout)

        title = QLabel("MANUAL CONTROL")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.stop_button = self.create_action_button(
            "EMERGENCY STOP",
            danger=True,
        )

        layout.addWidget(self.stop_button)

        controls = QLabel(
            "W / ↑     Forward\n"
            "S / ↓     Reverse\n"
            "A / ←     Left\n"
            "D / →     Right\n"
            "SPACE     Stop"
        )
        controls.setObjectName("HelpText")

        layout.addWidget(controls)

        layout.addStretch()

        info = QLabel(
            "SYSTEM\n"
            "Orion-Nav V2\n"
            "UI foundation"
        )
        info.setObjectName("PanelInfo")

        layout.addWidget(info)

        self.stop_button.clicked.connect(
            self.emergency_stop
        )

        return panel

    def build_destination_command_row(self):
        """Text commands target one named waypoint, never the mission loop.

        The Saved Map window owns the actual input widget. This builder is
        called once whenever that map viewer is created, and the same widget
        stays alive through dock/undock transitions.
        """
        # Named-destination command input. This runs a single navigation goal,
        # not the programmed mission or its loop.
        command_row = QHBoxLayout()
        command_row.setSpacing(7)
        command_label = QLabel("COMMAND")
        command_label.setObjectName("DestinationCommandLabel")
        command_row.addWidget(command_label)

        self.destination_command_input = QLineEdit()
        self.destination_command_input.setObjectName("DestinationCommandInput")
        self.destination_command_input.setPlaceholderText(
            "go to Kitchen   |   go home   |   stop"
        )
        self.destination_command_input.setMaxLength(128)
        self.destination_command_input.setFixedHeight(32)
        self.destination_command_input.setToolTip(
            "Enter a saved-in-session waypoint name, e.g. go to Kitchen. "
            "Also supports go home and stop."
        )
        self.destination_command_input.returnPressed.connect(
            self.execute_destination_command
        )
        command_row.addWidget(self.destination_command_input, 1)

        self.destination_go_button = QPushButton("GO")
        self.destination_go_button.setObjectName("DestinationGoButton")
        self.destination_go_button.setFixedSize(58, 32)
        self.destination_go_button.clicked.connect(self.execute_destination_command)
        command_row.addWidget(self.destination_go_button)
        return command_row

    # ========================================================
    # CENTER MAP PANEL
    # ========================================================

    def build_map_panel(self):

        panel = QFrame()
        panel.setObjectName("WorkspacePanel")

        layout = QVBoxLayout(panel)
        layout.setContentsMargins(6, 5, 6, 5)
        layout.setSpacing(5)

        # ----------------------------------------------------
        # Map header
        # ----------------------------------------------------

        header = QHBoxLayout()

        title = QLabel("2D NAVIGATION VIEW")
        title.setObjectName("SectionTitle")

        header.addWidget(title)
        header.addStretch()

        self.map_mode_label = QLabel(
            "LIVE VIEW"
        )
        self.map_mode_label.setObjectName("ViewStatus")

        header.addWidget(self.map_mode_label)

        layout.addLayout(header)

        # Commands belong to the Saved Map workspace, where named
        # waypoints are displayed. This live navigation view stays focused
        # on LiDAR and robot motion.
        self.destination_command_input = None
        self.destination_go_button = None

        # ----------------------------------------------------
        # REAL MAP VIEW
        # ----------------------------------------------------

        self.map_view = MapViewPanel()

        layout.addWidget(
            self.map_view,
            1,
        )

        # ----------------------------------------------------
        # View information
        # ----------------------------------------------------

        controls = QHBoxLayout()

        self.map_zoom_out_button = (
            self.create_small_button("−")
        )

        self.map_zoom_in_button = (
            self.create_small_button("+")
        )

        self.map_fit_button = (
            self.create_small_button("FIT")
        )

        self.map_clear_button = (
            self.create_small_button("CLEAR")
        )

        controls.addWidget(
            self.map_zoom_out_button
        )

        controls.addWidget(
            self.map_zoom_in_button
        )

        controls.addWidget(
            self.map_fit_button
        )

        controls.addWidget(
            self.map_clear_button
        )

        controls.addStretch()

        self.map_coordinates = QLabel(
            "X: +0.000 m    "
            "Y: +0.000 m    "
            "θ: +0.0°"
        )

        self.map_coordinates.setObjectName(
            "CoordinateReadout"
        )

        controls.addWidget(
            self.map_coordinates
        )

        layout.addLayout(
            controls
        )

        # ----------------------------------------------------
        # Connect map controls
        # ----------------------------------------------------

        self.map_zoom_in_button.clicked.connect(
            self.map_view.zoom_in
        )

        self.map_zoom_out_button.clicked.connect(
            self.map_view.zoom_out
        )

        self.map_fit_button.clicked.connect(
            self.map_view.fit_view
        )

        self.map_clear_button.clicked.connect(
            self.map_view.clear_points
        )

        return panel

    # ========================================================
    # RIGHT ROBOT PANEL
    # ========================================================

    def build_robot_panel(self):

        panel = QFrame()
        panel.setObjectName("SidePanel")
        panel.setFixedWidth(255)

        layout = QVBoxLayout(panel)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(7)

        title = QLabel("ROBOT SETUP")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.robot_connection_value = self.add_value(
            layout,
            "CONNECTION",
            "DISCONNECTED",
        )

        self.robot_mode_value = self.add_value(
            layout,
            "MODE",
            "MANUAL",
        )

        self.robot_position_value = self.add_value(
            layout,
            "POSITION",
            "X +0.000  Y +0.000",
        )

        self.robot_heading_value = self.add_value(
            layout,
            "HEADING",
            "+0.0°",
        )

        self.robot_global_heading_value = self.add_value(
            layout,
            "GLOBAL HEADING",
            "UNKNOWN",
        )

        self.robot_linear_value = self.add_value(
            layout,
            "LINEAR VELOCITY",
            "0.000 m/s",
        )

        self.robot_angular_value = self.add_value(
            layout,
            "ANGULAR VELOCITY",
            "0.000 rad/s",
        )

        self.add_separator(layout)

        title = QLabel("SENSORS")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.robot_lidar_value = self.add_value(
            layout,
            "LIDAR",
            "OFFLINE",
        )

        self.robot_encoders_value = self.add_value(
            layout,
            "ENCODERS",
            "WAITING",
        )

        self.robot_imu_value = self.add_value(
            layout,
            "IMU",
            "WAITING",
        )

        self.add_separator(layout)

        title = QLabel("POWER")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        self.robot_battery_value = self.add_value(
            layout,
            "BATTERY",
            "-- V",
        )
        threshold_label = QLabel("RETURN HOME BELOW")
        threshold_label.setObjectName("SectionTitle")
        layout.addWidget(threshold_label)
        self.battery_threshold_input = QDoubleSpinBox()
        self.battery_threshold_style = QStyleFactory.create("Fusion")
        self.battery_threshold_input.setStyle(
            self.battery_threshold_style
        )
        self.battery_threshold_input.setMinimumHeight(36)
        up_arrow = (
            Path(__file__).resolve().parent / "assets" / "spin_up.svg"
        ).as_posix()

        down_arrow = (
            Path(__file__).resolve().parent / "assets" / "spin_down.svg"
        ).as_posix()

        self.battery_threshold_input.setStyleSheet("""
            QDoubleSpinBox {
                background-color: #0d1d2b;
                color: #ffffff;
                border: 1px solid #385b73;
                border-radius: 5px;
                padding: 6px 30px 6px 8px;
                font-size: 14px;
                selection-background-color: #2479b5;
                selection-color: #ffffff;
            }

            QDoubleSpinBox:focus {
                border-color: #49adff;
            }

            QDoubleSpinBox::up-button {
                subcontrol-origin: border;
                subcontrol-position: top right;
                width: 24px;
                height: 17px;
                background-color: #243e50;
                border: none;
            }

            QDoubleSpinBox::down-button {
                subcontrol-origin: border;
                subcontrol-position: bottom right;
                width: 24px;
                height: 17px;
                background-color: #243e50;
                border: none;
            }

            QDoubleSpinBox::up-button:hover,
            QDoubleSpinBox::down-button:hover {
                background-color: #325b76;
            }

            QDoubleSpinBox::up-arrow {
                image: url("UP_ARROW_PATH");
                width: 12px;
                height: 8px;
            }

            QDoubleSpinBox::down-arrow {
                image: url("DOWN_ARROW_PATH");
                width: 12px;
                height: 8px;
            }
        """.replace("UP_ARROW_PATH", up_arrow)
           .replace("DOWN_ARROW_PATH", down_arrow))
        
        self.battery_threshold_input.setButtonSymbols(
            QAbstractSpinBox.ButtonSymbols.UpDownArrows
        )
        self.battery_threshold_input.setRange(0.0, 60.0)
        self.battery_threshold_input.setDecimals(2)
        self.battery_threshold_input.setSingleStep(0.1)
        self.battery_threshold_input.setSuffix(" V")
        self.battery_threshold_input.setSpecialValueText("Off")
        self.battery_threshold_input.setValue(self.battery_threshold)
        self.battery_threshold_input.setKeyboardTracking(False)
        self.battery_threshold_input.valueChanged.connect(self._set_battery_threshold)
        self.battery_threshold_input.setToolTip("Shared low-battery threshold. Off disables automatic return.")
        layout.addWidget(self.battery_threshold_input)

        layout.addStretch()

        self.connect_button = self.create_action_button(
            "CONNECT ROBOT"
        )
        self.connect_button.clicked.connect(
            self.connect_robot
        )

        layout.addWidget(self.connect_button)

        return panel

    # ========================================================
    # BOTTOM TABS
    # ========================================================

    def build_system_tab(self):

        widget, console, copy_button, clear_button, auto_scroll = (
            self.create_console_tab(
                initial_text=(
                    "[SYSTEM] Orion-Nav V2 initialized.\n"
                    "[SYSTEM] UI foundation loaded.\n"
                )
            )
        )

        self.system_console = console

        self.system_copy_button = copy_button
        self.system_clear_button = clear_button
        self.system_auto_scroll = auto_scroll

        self.system_auto_scroll.toggled.connect(
            lambda checked, console_key="system":
                self.set_console_auto_scroll(
                    console_key,
                    checked,
                )
        )

        self.bottom_tabs.addTab(
            widget,
            "SYSTEM",
        )


    def build_telemetry_tab(self):

        widget, console, copy_button, clear_button, auto_scroll = (
            self.create_console_tab()
        )

        self.telemetry_console = console

        self.telemetry_copy_button = copy_button
        self.telemetry_clear_button = clear_button
        self.telemetry_auto_scroll = auto_scroll

        self.telemetry_auto_scroll.toggled.connect(
            lambda checked, console_key="telemetry":
                self.set_console_auto_scroll(
                    console_key,
                    checked,
                )
        )

        self.bottom_tabs.addTab(
            widget,
            "TELEMETRY",
        )


    def build_lidar_tab(self):

        widget, console, copy_button, clear_button, auto_scroll = (
            self.create_console_tab()
        )

        self.lidar_console = console

        self.lidar_copy_button = copy_button
        self.lidar_clear_button = clear_button
        self.lidar_auto_scroll = auto_scroll

        self.lidar_auto_scroll.toggled.connect(
            lambda checked, console_key="lidar":
                self.set_console_auto_scroll(
                    console_key,
                    checked,
                )
        )

        self.bottom_tabs.addTab(
            widget,
            "LIDAR",
        )


    def create_console_tab(self, initial_text=""):

        widget = QWidget()

        layout = QVBoxLayout(widget)
        layout.setContentsMargins(
            6,
            6,
            6,
            6,
        )
        layout.setSpacing(5)

        # ----------------------------------------------------
        # Console
        # ----------------------------------------------------

        console = QPlainTextEdit()

        console.setReadOnly(True)

        console.setObjectName(
            "Console"
        )

        # Keep a bounded number of lines. This is important
        # for long-running LiDAR/telemetry sessions.
        console.setMaximumBlockCount(
            2500
        )

        if initial_text:

            console.setPlainText(
                initial_text
            )

        layout.addWidget(
            console,
            1,
        )

        # ----------------------------------------------------
        # Console controls
        # ----------------------------------------------------

        controls = QHBoxLayout()

        copy_button = self.create_small_button(
            "COPY"
        )

        clear_button = self.create_small_button(
            "CLEAR"
        )

        auto_scroll = QCheckBox(
            "AUTO SCROLL"
        )

        auto_scroll.setObjectName(
            "ConsoleCheckBox"
        )

        auto_scroll.setChecked(
            True
        )

        copy_button.clicked.connect(
            lambda: self.copy_console(
                console
            )
        )

        clear_button.clicked.connect(
            lambda: console.clear()
        )

        controls.addWidget(
            copy_button
        )

        controls.addWidget(
            clear_button
        )

        controls.addSpacing(
            8
        )

        controls.addWidget(
            auto_scroll
        )

        controls.addStretch()

        layout.addLayout(
            controls
        )

        return (
            widget,
            console,
            copy_button,
            clear_button,
            auto_scroll,
        )


    def copy_console(self, console):

        QApplication.clipboard().setText(
            console.toPlainText()
        )


    def append_console_line(
        self,
        console,
        text,
        auto_scroll=True,
    ):

        scrollbar = console.verticalScrollBar()

        was_at_bottom = (
            scrollbar.value()
            >= scrollbar.maximum() - 3
        )

        console.appendPlainText(
            text
        )

        if auto_scroll and was_at_bottom:

            self.scroll_console_views(
                self.console_key_from_widget(console)
            )

    def console_key_from_widget(self, console):
        if console is self.system_console:
            return "system"

        if console is self.telemetry_console:
            return "telemetry"

        if console is self.lidar_console:
            return "lidar"

        return None



    # ========================================================
    # CONSOLE / MONITOR WINDOWS
    # ========================================================

    def get_console(self, key):
        """
        Return the embedded console for a monitor key.
        """

        consoles = {
            "system": self.system_console,
            "telemetry": self.telemetry_console,
            "lidar": self.lidar_console,
        }

        return consoles[key]

    def get_console_auto_scroll(self, key):
        return self.console_auto_scroll[key]

    def set_console_auto_scroll(self, key, enabled):
        """
        Keep the main console and its monitor window
        synchronized.
        """

        enabled = bool(enabled)

        self.console_auto_scroll[key] = enabled

        checkboxes = {
            "system": self.system_auto_scroll,
            "telemetry": self.telemetry_auto_scroll,
            "lidar": self.lidar_auto_scroll,
        }

        checkbox = checkboxes[key]

        checkbox.blockSignals(True)
        checkbox.setChecked(enabled)
        checkbox.blockSignals(False)

        monitor = self.monitor_windows.get(key)

        if monitor is not None:
            monitor.set_auto_scroll_state(enabled)

        if enabled:
            self.scroll_console_views(key)

    def clear_console(self, key):
        """
        Clear the shared console document.

        Because the monitor and main UI use the same document,
        clearing one clears both.
        """

        self.get_console(key).clear()

    def open_monitor(self, key):
        """
        Open or focus a large monitor window.
        """

        titles = {
            "system": "System Monitor",
            "telemetry": "Telemetry Monitor",
            "lidar": "LiDAR Monitor",
        }

        monitor = self.monitor_windows.get(key)

        if monitor is None:
            monitor = ConsoleMonitorWindow(
                self,
                key,
                titles[key],
            )

            self.monitor_windows[key] = monitor

        monitor.sync_from_owner()
        monitor.show()
        monitor.raise_()
        monitor.activateWindow()

    def scroll_console_views(self, key):
        """
        Scroll both the embedded console and its monitor,
        if open, to the latest line.
        """

        console = self.get_console(key)

        console.verticalScrollBar().setValue(
            console.verticalScrollBar().maximum()
        )

        monitor = self.monitor_windows.get(key)

        if monitor is not None:
            monitor.scroll_to_bottom()

    # ========================================================
    # MAPPING WINDOW
    # ========================================================

    def open_mapping_window(self):

        # ----------------------------------------------------
        # A live mapping session and saved-map viewer should
        # never be open simultaneously.
        # ----------------------------------------------------

        if self.map_window is not None:

            self._dispose_workspace_window("saved")

        # ----------------------------------------------------
        # If already open, bring mapping window to front.
        # ----------------------------------------------------

        if self.mapping_window is not None:
            self.focus_workspace_view("mapping")
            return

        # ----------------------------------------------------
        # Create mapping window.
        # ----------------------------------------------------

        self.mapping_window = MappingWindow(
            self
        )

        # ----------------------------------------------------
        # Give it the current occupancy grid.
        # ----------------------------------------------------

        self.mapping_window.set_occupancy_grid(
            self.mapping
        )

        # ----------------------------------------------------
        # Give it the SAME visualization pose used by
        # the main map.
        # ----------------------------------------------------

        visualization_pose = (
            self.get_visualization_pose()
        )

        visualization_heading_deg = math.degrees(
            visualization_pose.theta
        )

        self.mapping_window.set_robot_pose(
            visualization_pose.x,
            visualization_pose.y,
            visualization_heading_deg,
        )

        # ----------------------------------------------------
        # Show.
        # ----------------------------------------------------

        if self.home_waypoint is not None:
            home = self.home_waypoint
            self.mapping_window.map_view.set_home_waypoint(home["x"], home["y"], home["heading_deg"])
        self._set_mapping_phase(self._mapping_phase, self._mapping_message)
        self._embed_workspace_window("mapping", self.mapping_window)

        self.append_console_line(
            self.system_console,
            "[MAPPING] Mapping window opened."
        )

    def set_autonomous_ready_state(self):
        """
        Return the AUTONOMOUS button to the BLUE READY state.

        The waypoint remains unchanged.
        The button stays enabled as long as a complete
        waypoint exists.
        """

        if not hasattr(
            self,
            "autonomous_button",
        ):
            return

        self.autonomous_button.setChecked(
            False
        )

        self.autonomous_button.setEnabled(
            True
        )

        self.autonomous_button.setObjectName(
            "AutonomousReadyButton"
        )

        self.autonomous_button.style().unpolish(
            self.autonomous_button
        )

        self.autonomous_button.style().polish(
            self.autonomous_button
        )

        self.autonomous_button.update()

    # ========================================================
    # WAYPOINT BUTTON STATE
    # ========================================================

    def update_waypoint_button_state(self):
        """
        Update waypoint and autonomous controls.

        SET WAYPOINT is available only when:

            1. A saved-map viewer is open.
            2. The robot is globally localized.

        CLEAR WAYPOINT is available when X/Y exist.

        AUTONOMOUS is available ONLY when a complete
        waypoint pose exists:

            X
            Y
            heading θ

        IMPORTANT:

            AUTONOMOUS does NOT independently check:
                - map loaded
                - localization active

            Those conditions are already required before
            a waypoint can be created.

            Therefore the single enable rule for AUTONOMOUS
            is:

                complete waypoint = X + Y + θ
        """

        if not hasattr(
            self,
            "waypoint_button",
        ):
            return

        # ========================================================
        # SET WAYPOINT
        # ========================================================

        can_set_waypoint = (
            not self.mission_manager.active
            and self.saved_map_window_open
            and
            self.localization_active
        )

        self.waypoint_button.setEnabled(
            can_set_waypoint
        )

        # ========================================================
        # CLEAR WAYPOINT
        # ========================================================

        waypoint_exists = (
            (self.waypoint_x is not None and self.waypoint_y is not None)
            or self.home_waypoint is not None
            or self.home_pending_position is not None
            or bool(self.normal_waypoints)
            or self.waypoint_selection_active
        )

        if hasattr(
            self,
            "clear_waypoint_button",
        ):

            self.clear_waypoint_button.setEnabled(
                waypoint_exists
            )

        # ========================================================
        # COMPLETE WAYPOINT
        # ========================================================
        #
        # THIS IS THE ONLY RULE THAT ENABLES AUTONOMOUS.
        #
        # All three values must exist.
        # ========================================================

        complete_waypoint = (
            (self.mission_program is not None and len(self.normal_waypoints) >= 2
             and self.home_waypoint is not None)
            or (self._direct_goal is not None)
            or (self.waypoint_x is not None
            and
            self.waypoint_y is not None
            and
            self.waypoint_heading_deg is not None)
        )

        # MOVE HOME requires one complete in-session Home pose and localization.
        if hasattr(self, "move_home_button"):
            self.move_home_button.setEnabled(
                self.home_waypoint is not None
                and self.map_manager.has_map_file
                and self.localization_active
                and not self.home_navigation_active
            )

        # ========================================================
        # AUTONOMOUS BUTTON
        # ========================================================
        if hasattr(
            self,
            "autonomous_button",
        ):

            # ----------------------------------------------------
            # NO COMPLETE WAYPOINT
            #
            # Button returns to the normal/default ModeButton
            # appearance and becomes disabled.
            # ----------------------------------------------------

            if not complete_waypoint and not self.home_navigation_active:

                self.autonomous_button.setEnabled(
                    False
                )

                self.autonomous_button.setObjectName(
                    "ModeButton"
                )

                self.autonomous_button.setChecked(
                    False
                )

            # ----------------------------------------------------
            # COMPLETE WAYPOINT
            #
            # Button becomes available and changes to the
            # blue READY state.
            # ----------------------------------------------------

            else:

                self.autonomous_button.setEnabled(
                    True
                )

                # ------------------------------------------------
                # The button itself determines whether
                # autonomous mode is currently active.
                #
                # Do NOT use current_mode here because
                # current_mode can remain AUTONOMOUS after
                # the previous run has finished.
                # ------------------------------------------------

                if self.autonomous_button.isChecked():

                    self.autonomous_button.setObjectName(
                        "AutonomousActiveButton"
                    )

                else:

                    self.autonomous_button.setObjectName(
                        "AutonomousReadyButton"
                    )

            # ----------------------------------------------------
            # Force Qt to immediately apply the new object name.
            # ----------------------------------------------------

            self.autonomous_button.style().unpolish(
                self.autonomous_button
            )

            self.autonomous_button.style().polish(
                self.autonomous_button
            )

            self.autonomous_button.update()

    # ========================================================
    # SAVED MAP WINDOW
    # ========================================================

    def open_map_window(self):

        map_name = (
            self.map_manager.current_map_name
        )

        if map_name is None:
            return

        # ----------------------------------------------------
        # If already open, refresh and bring to front.
        # ----------------------------------------------------

        if self.map_window is not None:

            self.map_window.set_occupancy_grid(
                self.mapping
            )
            self.refresh_session_waypoints_on_map()

            visualization_pose = (
                self.get_visualization_pose()
            )

            self.map_window.set_robot_pose(
                visualization_pose.x,
                visualization_pose.y,
                math.degrees(
                    visualization_pose.theta
                ),
            )

            self.focus_workspace_view("saved")
            return

        # ----------------------------------------------------
        # A saved-map viewer and live mapping window should
        # never be open simultaneously.
        # ----------------------------------------------------

        if self.mapping_window is not None:

            self._dispose_workspace_window("mapping")

        # ----------------------------------------------------
        # Create saved-map viewer.
        # ----------------------------------------------------

        self.map_window = MapWindow(
            self,
            map_name,
        )

        # ----------------------------------------------------
        # Give it the loaded occupancy grid.
        # ----------------------------------------------------

        self.map_window.set_occupancy_grid(
            self.mapping
        )
        self.refresh_session_waypoints_on_map()

        # ----------------------------------------------------
        # Give it the SAME visualization pose as the
        # main navigation view.
        # ----------------------------------------------------

        visualization_pose = (
            self.get_visualization_pose()
        )

        self.map_window.set_robot_pose(
            visualization_pose.x,
            visualization_pose.y,
            math.degrees(
                visualization_pose.theta
            ),
        )

        # ----------------------------------------------------
        # Show.
        # ----------------------------------------------------

        self.map_window.clear_local_costmap_overlay()
        self._embed_workspace_window("saved", self.map_window)

        # Fit once, after Qt has laid out the embedded viewport at its
        # actual size. Switching tabs or docking later does not overwrite
        # the operator's manual zoom and pan.
        fitted_window = self.map_window
        QTimer.singleShot(
            0,
            lambda: fitted_window.map_view.fit_view()
            if self.map_window is fitted_window else None,
        )

        # ----------------------------------------------------
        # The saved-map viewer is now open.
        # ----------------------------------------------------

        self.saved_map_window_open = True
        if self.localization_active:
            self.map_window.show_localization_success()

        self.update_waypoint_button_state()

        self.append_console_line(
            self.system_console,
            (
                "[MAP] Map viewer opened: "
                f"{map_name}"
            ),
        )

    # ========================================================
    # LOCALIZATION
    # ========================================================

    def localize_robot(self):
        """One user-requested global search, then two fresh local confirmations."""
        if self.localization_process_active:
            self.statusBar().showMessage('LOCALIZATION | Already in progress')
            return
        if self.current_mode == 'MAPPING' or not self.map_manager.has_map_file:
            QMessageBox.warning(self, 'Localization', 'Open a saved map before localizing.')
            return
        if self.communication is None or not self.communication.is_connected():
            QMessageBox.warning(self, 'Localization', 'Connect the robot and wait for sensor data.')
            return
        lidar = self.communication.lidar_processor
        scan = lidar.get_completed_scan()
        if scan is None or not -.05 <= time.monotonic()-scan.end_time <= .5:
            self.statusBar().showMessage('LOCALIZATION | A fresh completed LiDAR scan is required')
            return
        points = lidar.get_completed_scan_points(scan)
        if not points:
            return
        self._stop_global_navigation(cancel_planning=True)
        self._cancel_saved_localization()
        self.update_waypoint_button_state()
        self._saved_map_path = self.map_manager.current_map_path
        self._saved_scan_id, self._saved_scan_time = scan.scan_id, scan.end_time
        self._saved_start_odom = self.navigation.get_odom_pose()
        self._saved_verification_count = 0
        self._saved_attempt_started = time.monotonic()
        self._saved_worker_started = self._saved_attempt_started
        self.localization_process_active = True
        self.map_mode_label.setText('LOCALIZING...')
        if self.map_window is not None:
            self.map_window.show_localization_running()
        if not self._start_initial_localization_worker(run_localization_process,
                self.mapping, points, self.navigation.get_pose().theta):
            return
        self._saved_event('localization_started', scan_id=scan.scan_id)

    def check_localization_result(self):
        if (self.current_mode == 'MAPPING'
                or self.map_manager.current_map_path != getattr(self, '_saved_map_path', None)):
            self._cancel_saved_localization()
            return
        if self._saved_verification_pending is not None:
            self.on_localization_finished(*self._saved_verification_pending)
            return
        channel = self.localization_result_queue
        if channel is None:
            return
        timeout = 30. if self._saved_verification_count == 0 else 10.
        if time.monotonic()-self._saved_worker_started > timeout:
            self._invalidate_saved_localization('Initial localization worker timed out; retry')
            return
        try:
            packet = channel.get_nowait()
        except queue.Empty:
            if self.localization_process is not None and not self.localization_process.is_alive():
                self._invalidate_saved_localization('Initial localization worker exited; retry')
            return
        except (OSError, EOFError, ValueError) as exc:
            self._invalidate_saved_localization('Initial localization queue failed: '+str(exc))
            return
        if packet[0] != self.localization_request_id:
            return
        process = self.localization_process
        self.localization_process, self.localization_result_queue = None, None
        threading.Thread(target=cleanup_saved_worker, args=(process, (channel,)), daemon=True).start()
        self._saved_wait_started = time.monotonic()
        self.on_localization_finished(*packet)

    def on_localization_finished(self, request_id, position_result, orientation_result, error):
        if (request_id != self.localization_request_id or self.current_mode == 'MAPPING'
                or self.map_manager.current_map_path != self._saved_map_path):
            return
        if (error is not None or position_result is None or orientation_result is None
                or not position_result.success or not orientation_result.success):
            detail = str(error) if error is not None else str(getattr(position_result, 'diagnostics', {}))
            self._invalidate_saved_localization('Initial localization rejected: '+detail)
            return
        current, start = self.navigation.get_odom_pose(), self._saved_start_odom
        if (math.hypot(current.x-start.x, current.y-start.y)>.03
                or abs(self.normalize_angle_rad(current.theta-start.theta))>math.radians(3)):
            self._invalidate_saved_localization('Robot moved during initial localization; stop and retry')
            return
        now = time.monotonic()
        self._saved_verification_pending = (request_id, position_result, orientation_result, error)
        if self._saved_verification_count >= 2:
            if not saved_scan_has_history(self.navigation.pose_history, self._saved_scan_time):
                if now-self._saved_wait_started < .4:
                    return
                self._invalidate_saved_localization('Initial pose timestamp is outside odometry history; retry')
                return
            self._saved_verification_pending = None
            self.localization_process_active = False
            self.localization_result_timer.stop()
            self._apply_verified_localization(request_id, position_result, orientation_result, error)
            return
        lidar = self.communication.lidar_processor
        scan = lidar.get_completed_scan()
        if (scan is None or scan.scan_id <= self._saved_scan_id or scan.end_time <= self._saved_scan_time
                or not 0 <= now-scan.end_time <= .5
                or not saved_scan_has_history(self.navigation.pose_history, scan.end_time)):
            if now-self._saved_wait_started < .75:
                return
            self._invalidate_saved_localization('Fresh confirmation scan/odometry unavailable; retry')
            return
        self._saved_scan_id, self._saved_scan_time = scan.scan_id, scan.end_time
        self._saved_verification_count += 1
        self._saved_verification_pending = None
        self._start_initial_localization_worker(run_saved_verification,
            self.mapping, lidar.get_completed_scan_points(scan),
            (position_result.x, position_result.y, position_result.theta),
            getattr(position_result, 'diagnostics', {}).get('competitors', ()))

    def _start_initial_localization_worker(self, target, *args):
        try:
            self.localization_result_queue = multiprocessing.Queue(maxsize=1)
            self.localization_process = multiprocessing.Process(target=target,
                args=(self.localization_result_queue, self.localization_request_id, *args), daemon=True)
            self._saved_worker_started = time.monotonic()
            self.localization_process.start()
            self.localization_process_active = True
            self.localization_result_timer.start()
            return True
        except Exception as exc:
            self._invalidate_saved_localization('Initial localization worker unavailable: '+str(exc))
            return False

    def _reset_saved_tracking_worker(self):
        self.local_tracking_result_timer.stop()
        process = self.local_tracking_process
        channels = (self.local_tracking_input_queue, self.local_tracking_result_queue)
        self.local_tracking_process = self.local_tracking_input_queue = self.local_tracking_result_queue = None
        self.local_tracking_process_active = False
        self._local_match_sent_at = None
        self._local_match_session = None
        self.local_tracking_last_scan_id = -1
        self.local_tracking_request_id += 1
        if process is not None or any(channel is not None for channel in channels):
            threading.Thread(target=cleanup_saved_worker, args=(process, channels), daemon=True).start()

    def _saved_event(self, event, **fields):
        prefix = '[SCAN-MATCH] ' if event.startswith('scan_match') else '[LOCALIZATION] '
        self.append_console_line(self.system_console, prefix+event+' | '+str(fields))
        if self._mapping_recorder is not None:
            self._mapping_recorder.record(event, **fields)

    def _cancel_saved_localization(self):
        self.localization_request_id += 1
        self.localization_active = False
        self.localization_process_active = False
        self._saved_verification_pending = None
        self.localization_result_timer.stop()
        process, channel = self.localization_process, self.localization_result_queue
        self.localization_process = self.localization_result_queue = None
        if process is not None or channel is not None:
            threading.Thread(target=cleanup_saved_worker,
                args=(process, (() if channel is None else (channel,))), daemon=True).start()
        self._reset_saved_tracking_worker()

    def _invalidate_saved_localization(self, reason):
        # Only an initial localization request uses this path.
        self._cancel_saved_localization()
        self._stop_global_navigation(cancel_planning=True)
        self.update_waypoint_button_state()
        self.map_mode_label.setText('LOCALIZATION REJECTED')
        self.statusBar().showMessage(reason)
        if self.map_window is not None:
            self.map_window.show_localization_failed()
            self.map_window.clear_local_costmap_overlay()
        self._saved_event('localization_rejected', reason=reason)

    def _apply_verified_localization(self, request_id, position_result, orientation_result, error):
        if (request_id != self.localization_request_id or error is not None
                or position_result is None or orientation_result is None
                or not position_result.success or not orientation_result.success
                or self.current_mode == 'MAPPING' or self.map_manager.current_map_path != self._saved_map_path):
            return
        q = (position_result.x, position_result.y, orientation_result.theta)
        if not all(math.isfinite(v) for v in q) or not saved_scan_has_history(self.navigation.pose_history, self._saved_scan_time):
            self._invalidate_saved_localization('Initial pose/time validation failed; retry')
            return
        self.navigation.apply_map_correction_at_time(q[0], q[1], math.degrees(q[2]),
            self._saved_scan_time, position_gain=1., heading_gain=1.)
        self.localization_active = True
        self.map_mode_label.setText('LOCALIZED')
        self.statusBar().showMessage('LOCALIZATION SUCCESS | Add a waypoint and select Autonomous')
        if self.map_window is not None:
            self.map_window.show_localization_success()
            self.map_window.clear_local_costmap_overlay()
        pose = self.get_visualization_pose()
        self.map_coordinates.setText(f'LOC X: {pose.x:+.3f} m    Y: {pose.y:+.3f} m    θ: {math.degrees(pose.theta):+.1f}°')
        self.map_view.set_robot_pose(pose.x, pose.y, math.degrees(pose.theta))
        if self.map_window is not None:
            self.map_window.set_robot_pose(pose.x, pose.y, math.degrees(pose.theta))
        self.update_waypoint_button_state()
        self._saved_event('localization_verified', request_id=request_id, pose=list(q),
            scan_end_time=self._saved_scan_time, elapsed_ms=(time.monotonic()-self._saved_attempt_started)*1000.,
            diagnostics=orientation_result.diagnostics)
        self.start_local_tracking_process()
        self.start_imu_drift_diagnostic()

    def start_local_tracking_process(self):
        if self.local_tracking_process is not None and self.local_tracking_process.is_alive():
            return True
        self._reset_saved_tracking_worker()
        self._local_match_session = self.localization_request_id
        try:
            self.local_tracking_input_queue = multiprocessing.Queue(maxsize=1)
            self.local_tracking_result_queue = multiprocessing.Queue(maxsize=1)
            self.local_tracking_process = multiprocessing.Process(target=run_local_tracking_process,
                args=(self.local_tracking_input_queue, self.local_tracking_result_queue,
                      self.mapping, self._local_match_session), daemon=True)
            self.local_tracking_process.start()
            self.local_tracking_result_timer.start()
            return True
        except Exception as exc:
            self._saved_event('scan_match_worker_unavailable', reason=str(exc))
            self._reset_saved_tracking_worker()
            # The accepted initial pose and normal navigation gates are unchanged.
            return False

    def submit_local_tracking_scan(self, completed_scan, scan_points):
        if (not self.localization_active or self.current_mode == 'MAPPING' or completed_scan is None
                or not scan_points or self.local_tracking_process_active
                or self.local_tracking_input_queue is None):
            return
        stamp, scan_id = completed_scan.end_time, completed_scan.scan_id
        if (scan_id == self.local_tracking_last_scan_id or not 0 <= time.monotonic()-stamp <= .5
                or not saved_scan_has_history(self.navigation.pose_history, stamp)):
            return
        pose = self.get_visualization_pose_at_time(stamp)
        self.local_tracking_request_id += 1
        request = (self.local_tracking_request_id, scan_id, scan_points,
                   pose.x, pose.y, pose.theta, stamp)
        try:
            self.local_tracking_input_queue.put_nowait(request)
        except queue.Full:
            return
        self.local_tracking_last_scan_id = scan_id
        self.local_tracking_process_active = True
        self._local_match_sent_at = time.monotonic()

    def check_local_tracking_result(self):
        """Apply good local corrections; skip bad ones without revoking the initial pose."""
        if not self.localization_active or self.current_mode == 'MAPPING':
            self._reset_saved_tracking_worker()
            return
        process = self.local_tracking_process
        if (process is None or not process.is_alive()
                or (self.local_tracking_process_active and self._local_match_sent_at is not None
                    and time.monotonic()-self._local_match_sent_at > 3.)):
            self._saved_event('scan_match_worker_restart')
            self._reset_saved_tracking_worker()
            self.start_local_tracking_process()
            return
        try:
            packet = self.local_tracking_result_queue.get_nowait()
        except queue.Empty:
            packet = None
        except (OSError, EOFError, ValueError):
            self._reset_saved_tracking_worker()
            self.start_local_tracking_process()
            return
        if packet is not None:
            session_id, request_id, scan_id, x, y, theta, result, elapsed_ms, stamp, error = packet
            if (session_id != self.localization_request_id or session_id != self._local_match_session
                    or request_id != self.local_tracking_request_id or scan_id != self.local_tracking_last_scan_id):
                return
            self.local_tracking_process_active = False
            self._local_match_sent_at = None
            age_ms = (time.monotonic()-stamp)*1000.
            finite = result is not None and all(math.isfinite(v) for v in (result.x, result.y, result.theta))
            distance = math.hypot(result.x-x, result.y-y) if finite else float('inf')
            angle = abs(math.degrees(self.normalize_angle_rad(result.theta-theta))) if finite else float('inf')
            accepted = (error is None and finite and result.success and result.valid_points>0
                and result.matched_points/result.valid_points>=.70 and 0<=age_ms<=600
                and distance<=.25 and angle<=12. and saved_scan_has_history(self.navigation.pose_history, stamp))
            if accepted:
                self.navigation.apply_map_correction_at_time(result.x, result.y, math.degrees(result.theta),
                    stamp, position_gain=.10, heading_gain=.10)
            self._saved_event('scan_match_correction', accepted=accepted, scan_id=scan_id,
                scan_end_time=stamp, age_ms=age_ms, elapsed_ms=elapsed_ms,
                reason=error, diagnostics=getattr(result, 'diagnostics', {}))
        if not self.local_tracking_process_active:
            lidar = self.communication.lidar_processor
            scan = lidar.get_completed_scan()
            if (scan is not None and scan.scan_id != self.local_tracking_last_scan_id
                    and 0<=time.monotonic()-scan.end_time<=.5
                    and saved_scan_has_history(self.navigation.pose_history, scan.end_time)):
                self.submit_local_tracking_scan(scan, lidar.get_completed_scan_points(scan))

    # ========================================================
    # MAP FILE MANAGEMENT
    # ========================================================

    def _map_dialog_directory(self):
        """Use the project's map folder regardless of the launch directory."""
        directory = Path(__file__).resolve().parent / "map"
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            QMessageBox.critical(
                self, "Map Folder Unavailable",
                f"The map folder could not be created or accessed.\n\n{error}",
            )
            return None
        return str(directory)

    def open_map(self):
        """
        Open a saved .orionmap file.

        Opening a map:
            - loads the occupancy grid
            - stops mapping
            - switches to MANUAL mode
            - disables old localization visualization
            - closes the mapping window
            - opens the saved-map viewer
        """

        self.cancel_mapping_return()
        map_directory = self._map_dialog_directory()
        if map_directory is None:
            return

        file_path, _ = QFileDialog.getOpenFileName(
            self,
            "Open Orion-Nav Map",
            map_directory,
            "Orion-Nav Maps (*.orionmap)",
        )

        if not file_path:
            return

        self._open_map_file(file_path)

    def _open_map_file(self, file_path, *, show_error=True):
        self._stop_global_navigation(cancel_planning=True)
        self.home_navigation_active = False
        self.home_navigation_requested = False

        try:

            self._cancel_saved_localization()
            self.map_manager.open(
                file_path
            )
            self._close_manual_mapping()

        except Exception as error:

            if show_error:
                QMessageBox.critical(
                    self, "Open Map Failed", f"The map could not be opened.\n\n{error}"
                )

            self.append_console_line(
                self.system_console,
                (
                    "[MAP] ERROR opening map: "
                    f"{error}"
                ),
            )

            return str(error)

        # ----------------------------------------------------
        # A new saved map has now been successfully loaded.
        #
        # The previous global localization belongs to the
        # previous map, so it must be invalidated.
        # ----------------------------------------------------

        self.localization_active = False
        self.phone_map_feed.invalidate()
        if getattr(self,'map_window',None) is not None:
            self.map_window.clear_local_costmap_overlay()
            map_name = self.map_manager.current_map_name
            self.map_window.map_name = map_name
            self.map_window.setWindowTitle(f"Orion-Nav V2 — MAP | {map_name}")
            self.map_window.status_label.setText(f"MAP LOADED  |  {map_name}")
            self.map_window.localization_status_reset_timer.stop()
            self.map_window.localization_status_indicator.set_pending()
            self.map_window.planning_status_reset_timer.stop()
            self.map_window.planning_status_indicator.set_pending()
            self.map_window.map_view.set_occupancy_grid(self.mapping, force=True)

        self.localized_x = 0.0
        self.localized_y = 0.0
        self.localized_heading_rad = 0.0

        self.waypoint_selection_active = False

        self.waypoint_x = None
        self.waypoint_y = None
        self.waypoint_heading_deg = None
        self.home_waypoint = self.map_manager.home_waypoint
        self.home_pending_position = None
        self.normal_waypoints.clear()
        self.next_normal_waypoint_id = 1
        self._cancel_mission(clear_program=True)
        stored_plan = self.map_manager.navigation_plan
        if stored_plan is not None:
            self.normal_waypoints.extend(stored_plan["waypoints"])
            self.next_normal_waypoint_id = max((p["id"] for p in self.normal_waypoints), default=0) + 1
            self.mission_program = stored_plan["mission"]
        self.home_navigation_requested = False
        self.home_navigation_active = False

        if self.map_window is not None:

            self.map_window.map_view.clear_waypoint()
            self.map_window.map_view.clear_home_waypoint()

        self.update_waypoint_button_state()

        # ----------------------------------------------------
        # Loaded map -> MANUAL mode.
        # ----------------------------------------------------

        self.current_mode = "MANUAL"

        self.manual_button.setChecked(True)
        self.mapping_button.setChecked(False)
        self.autonomous_button.setChecked(False)

        if self.manual_controller is not None:

            self.manual_controller.enable()

        self.robot_mode_value.setText(
            "MANUAL"
        )

        # ----------------------------------------------------
        # Reset mapping bookkeeping.
        # ----------------------------------------------------

        self.mapping_last_scan_id = (
            self.latest_lidar_scan_id
        )

        self.mapping_update_count = 0

        # ----------------------------------------------------
        # Close live mapping window.
        # ----------------------------------------------------

        if self.mapping_window is not None:

            self._dispose_workspace_window("mapping")

        # ----------------------------------------------------
        # Main view remains live LiDAR.
        # Saved map is shown in the separate viewer.
        # ----------------------------------------------------

        self.map_mode_label.setText(
            "LIVE LiDAR"
        )

        self.open_map_window()

        self.statusBar().showMessage(
            (
                "MAP LOADED  |  "
                f"{self.map_manager.current_map_name}"
            )
        )

        self.append_console_line(
            self.system_console,
            (
                "[MAP] Loaded map: "
                f"{self.map_manager.current_map_name}"
            ),
        )

    def save_map(self):
        """
        Save the current map.

        If this map has never been saved before,
        open Save As instead.
        """

        if not self._mapping_save_allowed():
            return
        if not self.map_manager.has_map_file:

            self.save_map_as()

            return

        self.map_manager.home_waypoint = self.home_waypoint
        self.map_manager.navigation_plan = {
            "waypoints": self.normal_waypoints, "mission": self.mission_program,
        } if self.normal_waypoints else None
        try:

            saved_path = self.map_manager.save()

        except Exception as error:

            QMessageBox.critical(
                self,
                "Save Map Failed",
                (
                    "The map could not be saved.\n\n"
                    f"{error}"
                ),
            )

            self.append_console_line(
                self.system_console,
                (
                    "[MAP] ERROR saving map: "
                    f"{error}"
                ),
            )

            return

        # ----------------------------------------------------
        # Saving completes the mapping session.
        # Return to MANUAL mode.
        # ----------------------------------------------------

        self.set_manual_mode()

        self.map_mode_label.setText(
            f"MAP SAVED  |  "
            f"{self.map_manager.current_map_name}"
        )

        self.statusBar().showMessage(
            (
                f"MAP SAVED  |  "
                f"{self.map_manager.current_map_name}"
            )
        )

        self.append_console_line(
            self.system_console,
            (
                "[MAP] Map saved: "
                f"{saved_path}"
            ),
        )

    def save_map_as(self):
        """
        Save the current map to a new .orionmap file.
        """

        if not self._mapping_save_allowed():
            return
        map_directory = self._map_dialog_directory()
        if map_directory is None:
            return

        file_path, _ = QFileDialog.getSaveFileName(
            self,
            "Save Orion-Nav Map As",
            map_directory,
            "Orion-Nav Maps (*.orionmap)",
        )

        if not file_path:

            return

        self.map_manager.home_waypoint = self.home_waypoint
        self.map_manager.navigation_plan = {
            "waypoints": self.normal_waypoints, "mission": self.mission_program,
        } if self.normal_waypoints else None
        try:

            saved_path = self.map_manager.save_as(
                file_path
            )

        except Exception as error:

            QMessageBox.critical(
                self,
                "Save Map Failed",
                (
                    "The map could not be saved.\n\n"
                    f"{error}"
                ),
            )

            self.append_console_line(
                self.system_console,
                (
                    "[MAP] ERROR saving map: "
                    f"{error}"
                ),
            )

            return

        # ----------------------------------------------------
        # Saving completes mapping.
        # ----------------------------------------------------

        self.set_manual_mode()

        self.map_mode_label.setText(
            f"MAP SAVED  |  "
            f"{self.map_manager.current_map_name}"
        )

        self.statusBar().showMessage(
            (
                f"MAP SAVED  |  "
                f"{self.map_manager.current_map_name}"
            )
        )

        self.append_console_line(
            self.system_console,
            (
                "[MAP] Map saved as: "
                f"{saved_path}"
            ),
        )

    def delete_map(self):
        """
        Delete an existing .orionmap file.
        """

        map_directory = self._map_dialog_directory()
        if map_directory is None:
            return

        file_path, _ = QFileDialog.getOpenFileName(
            self,
            "Delete Orion-Nav Map",
            map_directory,
            "Orion-Nav Maps (*.orionmap)",
        )

        if not file_path:

            return

        map_name = Path(
            file_path
        ).stem

        # ----------------------------------------------------
        # Delete confirmation
        # ----------------------------------------------------

        message_box = QMessageBox(
            self
        )

        message_box.setIcon(
            QMessageBox.Question
        )

        message_box.setWindowTitle(
            "Delete Map"
        )

        message_box.setText(
            f"Delete map '{map_name}'?"
        )

        message_box.setInformativeText(
            "This action cannot be undone."
        )

        message_box.setStandardButtons(
            QMessageBox.Yes
            |
            QMessageBox.No
        )

        message_box.setDefaultButton(
            QMessageBox.No
        )

        message_box.setStyleSheet(
            """
            QMessageBox {
                background: #20242b;
            }

            QMessageBox QLabel {
                color: #e8eaed;
                font-family: "Segoe UI";
                font-size: 12px;
            }

            QMessageBox QPushButton {
                background: #252a32;
                border: 1px solid #3b424c;
                border-radius: 4px;
                color: #e8eaed;
                min-width: 80px;
                min-height: 30px;
                padding: 0 12px;
            }

            QMessageBox QPushButton:hover {
                background: #2d333c;
                border-color: #4f7cff;
            }

            QMessageBox QPushButton:pressed {
                background: #20242b;
            }
            """
        )

        answer = message_box.exec()

        if answer != QMessageBox.Yes:

            return

        # ----------------------------------------------------
        # Remember whether this is the map currently loaded
        # in memory before MapManager removes its file
        # association.
        # ----------------------------------------------------

        was_current_map = False

        if self.map_manager.current_map_path is not None:

            was_current_map = (
                Path(
                    self.map_manager.current_map_path
                ).resolve()
                ==
                Path(
                    file_path
                ).resolve()
            )

        if was_current_map:
            self._cancel_saved_localization()
            self.set_manual_mode()  # Cancel any A*/RRTX motion before map removal.

        try:

            self.map_manager.delete(
                file_path
            )

        except Exception as error:

            QMessageBox.critical(
                self,
                "Delete Map Failed",
                (
                    "The map could not be deleted.\n\n"
                    f"{error}"
                ),
            )

            self.append_console_line(
                self.system_console,
                (
                    "[MAP] ERROR deleting map: "
                    f"{error}"
                ),
            )

            return

        # Clean up any *legacy* Home sidecar when its map is deleted.
        # Waypoints are session-only in this version: we never create or read it.
        try:
            Path(file_path).with_suffix(".orionmission").unlink(missing_ok=True)
        except OSError as error:
            QMessageBox.warning(self, "Legacy Mission Cleanup Failed", str(error))

        if was_current_map:
            # A deleted map invalidates every session waypoint and goal.
            self.home_waypoint = None
            self.map_manager.home_waypoint = None
            self.clear_waypoint()

        # ----------------------------------------------------
        # If the deleted map was the map currently loaded,
        # clear the in-memory workspace and close its viewer.
        # ----------------------------------------------------

        if was_current_map:

            # ------------------------------------------------
            # Close the saved-map viewer because the map file
            # it represents has just been deleted.
            # ------------------------------------------------

            if self.map_window is not None:

                self._dispose_workspace_window("saved")

            # ------------------------------------------------
            # Clear the in-memory occupancy grid.
            # ------------------------------------------------

            self.mapping.clear()

            self.map_view.set_occupancy_grid(
                self.mapping
            )

            self.map_mode_label.setText(
                "LIVE VIEW"
            )

        self.statusBar().showMessage(
            f"MAP DELETED  |  {map_name}"
        )

        self.append_console_line(
            self.system_console,
            (
                "[MAP] Map deleted: "
                f"{map_name}"
            ),
        )

    # ========================================================
    # COMMUNICATION INTEGRATION
    # ========================================================

    def initialize_communication(self):

        try:

            self.communication = RobotCommunicator(
                esp32_ip=self.saved_robot_ip
            )

            self.communication.start_receiver()

            # Preserve auto-reconnect on startup only when an IP is saved.
            if self.saved_robot_ip:
                self.communication.connect()

            self.append_console_line(
                self.system_console,
                "[COMM] UDP receiver started."
            )

            if self.saved_robot_ip:
                self.append_console_line(
                    self.system_console,
                    f"[COMM] ESP32 target: {self.saved_robot_ip}:"
                    f"{self.communication.esp32_port}"
                )
            else:
                self.append_console_line(
                    self.system_console,
                    "[COMM] No main ESP IP saved. Open Setup to enter it."
                )

        except Exception as error:

            self.communication = None

            self.append_console_line(
                self.system_console,
                (
                    "[COMM] ERROR: "
                    f"{error}"
                )
            )

            self.statusBar().showMessage(
                "COMMUNICATION ERROR"
            )


    def start_sensor_recording(self):
        if self._mapping_recorder is not None:
            return
        if self.communication is None or not self.communication.is_connected():
            self.statusBar().showMessage("Connect the robot before starting sensor recording")
            return
        import config
        metadata = {
            'purpose': 'manual_mapping_baseline',
            'lidar_mount_translation_m': None,
            'config': {key: value for key, value in vars(config).items()
                       if key.isupper() and isinstance(value, (int, float, bool, str))
                       and not any(part in key for part in ('IP', 'PASSWORD', 'TOKEN'))},
        }
        try:
            recorder = MappingRecorder(Path(__file__).resolve().parent / 'recordings', metadata)
        except OSError as error:
            QMessageBox.critical(self, "Recording Failed", str(error))
            return
        self._mapping_recorder = recorder
        self._recording_error_reported = False
        self.communication.mapping_recorder = recorder
        self.record_mapping_action.setEnabled(False)
        self.stop_recording_action.setEnabled(True)
        self.statusBar().showMessage(f"RECORDING | {recorder.path.name}")
        self.append_console_line(self.system_console, f"[RECORDING] Started: {recorder.path}")

    def stop_sensor_recording(self):
        recorder = self._mapping_recorder
        if recorder is None:
            return
        if self.communication is not None:
            self.communication.mapping_recorder = None
        recorder.close()  # Drain asynchronously; never wait inside a control tick.
        self.stop_recording_action.setEnabled(False)
        self.statusBar().showMessage("Recording is finishing; robot control is unchanged")

    def _poll_sensor_recording(self):
        recorder = self._mapping_recorder
        if recorder is None:
            return
        if recorder.error and not self._recording_error_reported:
            self._recording_error_reported = True
            self.append_console_line(self.system_console, f"[RECORDING] FAILED: {recorder.error}")
            self.statusBar().showMessage("Recording failed; see system console")
        if not recorder.alive:
            if self.communication is not None:
                self.communication.mapping_recorder = None
            message = (f"[RECORDING] Closed: {recorder.path} | "
                       f"dropped={recorder.dropped} | error={recorder.error or 'none'}")
            self.append_console_line(self.system_console, message)
            self.statusBar().showMessage(message)
            self._mapping_recorder = None
            self.record_mapping_action.setEnabled(True)
            self.stop_recording_action.setEnabled(False)

    def update_live_data(self):

        live_update_start = time.monotonic()
        self._poll_sensor_recording()

        if self.communication is None:
            return

        # ========================================================
        # CONNECTION STATUS
        # ========================================================

        connected = self.communication.is_connected()

        if self.connection_status.property("connected") != connected:
            label = "CONNECTED" if connected else "DISCONNECTED"
            self.connection_status.setText(f"●  {label}")
            self.robot_connection_value.setText(label)
            for widget in (self.connection_status, self.robot_connection_value):
                widget.setProperty("connected", connected)
            self.refresh_connection_colors()
            if connected:
                self.statusBar().showMessage("CONNECTED  |  ESP32 telemetry active")

        # ========================================================
        # TIMESTAMPED TELEMETRY
        # ========================================================

        latest_telemetry = None

        for _ in range(50):

            item = (
                self.communication.get_telemetry_sample()
            )

            if item is None:
                break

            receive_time, telemetry_sample = item

            synchronized_time = (
                self.communication
                .esp32_time_to_monotonic(
                    telemetry_sample.esp32_time_ms
                )
            )

            if synchronized_time is None:
                break

            # ----------------------------------------------------
            # Reject out-of-order samples.
            # ----------------------------------------------------

            if (
                self.navigation.last_update_timestamp is not None
                and
                synchronized_time
                <=
                self.navigation.last_update_timestamp
            ):
                continue

            # ----------------------------------------------------
            # Update Navigation using the actual synchronized
            # ESP32 telemetry timestamp.
            # ----------------------------------------------------

            self.navigation.update(
                telemetry_sample.left_ticks,
                telemetry_sample.right_ticks,
                telemetry_sample.yaw,
                timestamp=synchronized_time,
            )

            if self._mapping_recorder is not None:
                pose = self.navigation.get_odom_pose()
                self._mapping_recorder.record(
                    'odom', timestamp=synchronized_time,
                    left_ticks=telemetry_sample.left_ticks,
                    right_ticks=telemetry_sample.right_ticks, yaw=telemetry_sample.yaw,
                    x=pose.x, y=pose.y, theta=pose.theta,
                )

            latest_telemetry = telemetry_sample

        # ========================================================
        # CURRENT TELEMETRY FOR UI
        # ========================================================

        if latest_telemetry is None:

            latest_telemetry = (
                self.communication.get_telemetry()
            )

        telemetry = latest_telemetry
        self._mission_battery_update(telemetry)

        self.robot_linear_value.setText(
            f"{telemetry.linear_velocity:+.3f} m/s"
        )

        self.robot_angular_value.setText(
            f"{telemetry.angular_velocity:+.3f} rad/s"
        )

        self.robot_battery_value.setText(
            f"{telemetry.battery_voltage:.2f} V"
        )

        # ========================================================
        # ODOMETRY
        # ========================================================

        pose = self.navigation.get_pose()

        # ========================================================
        # IMU / ENCODER DRIFT DIAGNOSTIC
        # ========================================================

        self.update_imu_drift_diagnostic()

        visualization_pose = (
            self.get_visualization_pose()
        )

        visualization_heading_deg = math.degrees(
            visualization_pose.theta
        )

        # --------------------------------------------------------
        # Robot information panel.
        #
        # Keep this as raw Navigation odometry.
        # --------------------------------------------------------

        heading_deg = (
            self.navigation.get_heading_degrees()
        )

        self.robot_position_value.setText(
            f"X {pose.x:+.3f}  "
            f"Y {pose.y:+.3f}"
        )

        self.robot_heading_value.setText(
            f"{heading_deg:+.1f}°"
        )

        if self.localization_active:
            self.robot_global_heading_value.setText(
                f"{visualization_heading_deg:+.1f}°"
            )
        else:
            self.robot_global_heading_value.setText(
                "UNKNOWN"
            )

        # ========================================================
        # MAP/WORLD COORDINATES
        # ========================================================

        if self.localization_active:

            self.map_coordinates.setText(
                f"LOC X: {visualization_pose.x:+.3f} m    "
                f"Y: {visualization_pose.y:+.3f} m    "
                f"θ: {visualization_heading_deg:+.1f}°"
            )

        else:

            self.map_coordinates.setText(
                f"X: {visualization_pose.x:+.3f} m    "
                f"Y: {visualization_pose.y:+.3f} m    "
                f"θ: {visualization_heading_deg:+.1f}°"
            )

        # ========================================================
        # MAIN MAP POSE
        # ========================================================

        self.map_view.set_robot_pose(
            visualization_pose.x,
            visualization_pose.y,
            visualization_heading_deg,
        )

        # ========================================================
        # MAPPING WINDOW POSE
        # ========================================================

        if self.mapping_window is not None:

            self.mapping_window.set_robot_pose(
                visualization_pose.x,
                visualization_pose.y,
                visualization_heading_deg,
            )

        # ========================================================
        # SAVED MAP WINDOW POSE
        # ========================================================

        if self.map_window is not None:

            self.map_window.set_robot_pose(
                visualization_pose.x,
                visualization_pose.y,
                visualization_heading_deg,
            )

        # ========================================================
        # SENSOR STATUS
        # ========================================================

        self.robot_encoders_value.setText(
            "ACTIVE"
        )

        self.robot_imu_value.setText(
            "ACTIVE"
        )

        # ========================================================
        # TELEMETRY CONSOLE
        # ========================================================

        telemetry_lines = []

        for _ in range(25):

            item = (
                self.communication.get_telemetry_packet()
            )

            if item is None:
                break

            _, packet = item

            telemetry_lines.append(
                self.format_telemetry_packet(
                    packet
                )
            )

        if telemetry_lines:

            self.append_console_batch(
                self.telemetry_console,
                telemetry_lines,
                self.telemetry_auto_scroll.isChecked(),
            )

        # ========================================================
        # DIAGNOSTIC CONSOLE
        # ========================================================

        system_lines = []

        for _ in range(10):

            item = (
                self.communication.get_diagnostic()
            )

            if item is None:
                break

            _, diagnostic = item

            system_lines.append(
                f"[{diagnostic.level}] "
                f"{diagnostic.message}"
            )

        if system_lines:

            self.append_console_batch(
                self.system_console,
                system_lines,
                self.system_auto_scroll.isChecked(),
            )

        # ========================================================
        # LiDAR
        # ========================================================

        lidar_processor = (
            self.communication.lidar_processor
        )

        completed_scan = (
            lidar_processor.get_completed_scan()
        )

        if completed_scan is not None:

            scan_points = (
                lidar_processor
                .get_completed_scan_points(completed_scan)
            )

            scan_id = completed_scan.scan_id

            # ====================================================
            # PROCESS ONLY A NEW COMPLETED SCAN
            # ====================================================

            if scan_id != self.latest_lidar_scan_id:

                if self._mapping_recorder is not None:
                    history = self.navigation.pose_history
                    brackets = bool(history and history[0].timestamp <= completed_scan.start_time
                                    <= completed_scan.end_time <= history[-1].timestamp)
                    self._mapping_recorder.record(
                        'scan_observed', scan_id=scan_id, mode=self.current_mode,
                        start_time=completed_scan.start_time, end_time=completed_scan.end_time,
                        pose_history_brackets_scan=brackets,
                    )

                # ------------------------------------------------
                # These two lists are prepared together.
                #
                # world_lidar_updates:
                #     used by the visual renderers.
                #
                # mapping_lidar_updates:
                #     used by the occupancy grid.
                #
                # IMPORTANT:
                #
                # Historical pose lookup + transformation happen
                # ONLY ONCE per LiDAR point.
                # ------------------------------------------------

                world_lidar_updates = []
                mapping_lidar_updates = []

                # ====================================================
                # LiDAR TIMING DIAGNOSTIC
                # ====================================================

                if scan_points:

                    first_point = scan_points[0]
                    last_point = scan_points[-1]

                    first_time = float(
                        first_point["receive_time"]
                    )

                    last_time = float(
                        last_point["receive_time"]
                    )

                    first_pose = (
                        self.navigation
                        .get_pose_at_time(
                            first_time
                        )
                    )

                    last_pose = (
                        self.navigation
                        .get_pose_at_time(
                            last_time
                        )
                    )

                    self.append_console_line(
                        self.lidar_console,
                        (
                            f"[TIMING] SCAN={scan_id:05d} | "
                            f"DT={(last_time - first_time) * 1000.0:6.2f} ms | "
                            f"POSE1=("
                            f"{first_pose.x:+.3f},"
                            f"{first_pose.y:+.3f},"
                            f"{math.degrees(first_pose.theta):+.2f}°) | "
                            f"POSE2=("
                            f"{last_pose.x:+.3f},"
                            f"{last_pose.y:+.3f},"
                            f"{math.degrees(last_pose.theta):+.2f}°)"
                        ),
                        self.lidar_auto_scroll.isChecked(),
                    )

                # ====================================================
                # CONTINUOUS LOCAL LiDAR TRACKING
                # ====================================================
                #
                # Submit the newest completed LiDAR scan to the
                # persistent local-tracking worker.
                #
                # The expensive scan-to-map matching runs in the
                # background process.
                #
                # The GUI thread only submits the scan.
                #
                # The returned result is later validated and, if accepted,
                # applied as a timestamp-aware MAP correction.
                # ====================================================

                if self.localization_active:

                    self.submit_local_tracking_scan(
                        completed_scan,
                        scan_points,
                    )

                # ====================================================
                # TRANSFORM LiDAR POINTS
                # ====================================================

                for point in scan_points:

                    try:

                        angle_deg = float(
                            point["angle_deg"]
                        )

                        x_robot = float(
                            point["x"]
                        )

                        y_robot = float(
                            point["y"]
                        )

                        receive_time = float(
                            point["receive_time"]
                        )

                    except (
                        KeyError,
                        TypeError,
                        ValueError,
                    ):

                        continue

                    # ------------------------------------------------
                    # Reject invalid values.
                    # ------------------------------------------------

                    if not (
                        math.isfinite(angle_deg)
                        and
                        math.isfinite(x_robot)
                        and
                        math.isfinite(y_robot)
                        and
                        math.isfinite(receive_time)
                    ):

                        continue

                    # ------------------------------------------------
                    # Get historical MAP/WORLD pose.
                    #
                    # This is the important timing correction that
                    # fixed the rotational mapping distortion.
                    #
                    # DO NOT remove this.
                    # ------------------------------------------------

                    transform_pose = (
                        self.get_visualization_pose_at_time(
                            receive_time
                        )
                    )

                    robot_point = Point2D(
                        x=x_robot,
                        y=y_robot,
                    )

                    # ------------------------------------------------
                    # ROBOT FRAME -> MAP/WORLD FRAME
                    # ------------------------------------------------

                    world_point = robot_to_map(
                        robot_point,
                        transform_pose,
                    )

                    # ------------------------------------------------
                    # Store renderer point.
                    # ------------------------------------------------

                    world_lidar_updates.append(
                        {
                            "x": world_point.x,
                            "y": world_point.y,
                        }
                    )

                    # ------------------------------------------------
                    # Store already-transformed point for occupancy
                    # mapping.
                    #
                    # This avoids doing the expensive historical
                    # pose lookup + coordinate transform AGAIN.
                    # ------------------------------------------------

                    mapping_lidar_updates.append(
                        {
                            "x": world_point.x,
                            "y": world_point.y,
                            "robot_x": transform_pose.x,
                            "robot_y": transform_pose.y,
                        }
                    )

                # ====================================================
                # LOCAL COSTMAP
                # ====================================================
                #
                # The LocalCostmap uses LiDAR points directly in the
                # robot frame.
                #
                # LiDAR coordinates:
                #     +X = forward
                #     +Y = left
                #
                # DO NOT use world_lidar_updates here.
                # DO NOT use mapping_lidar_updates here.
                #
                # The existing scan_points already contain the
                # required robot-frame coordinates.
                # ====================================================

                local_costmap_points = []

                for point in scan_points:

                    try:
                        x_robot = float(point["x"])
                        y_robot = float(point["y"])

                    except (
                        KeyError,
                        TypeError,
                        ValueError,
                    ):

                        continue

                    if not (
                        math.isfinite(x_robot)
                        and math.isfinite(y_robot)
                    ):

                        continue

                    local_costmap_points.append(
                        (
                            x_robot,
                            y_robot,
                        )
                    )

                if local_costmap_points:

                    self.local_costmap.update_from_scan(
                        local_costmap_points
                    )

                    self.local_costmap.inflate()
                    if self._navigation_mode_active():
                        self._rrtx_scan_update(world_lidar_updates, completed_scan)
                    self._update_navigation_costmap_overlay(completed_scan.end_time)

                    self.local_costmap_last_scan_id = scan_id
                    self.local_costmap_diagnostic_counter += 1

                    if self.local_costmap_diagnostic_counter >= 20:

                        stats = self.local_costmap.get_cost_statistics()
                        nearest_obstacle = (
                            self.local_costmap.get_nearest_obstacle()
                        )

                        # --------------------------------------------------------
                        # LIVE FORWARD TRAJECTORY SAFETY TEST
                        # --------------------------------------------------------
                        #
                        # This is ONLY a diagnostic.
                        # It does NOT command the robot to move.
                        #
                        # The trajectory is expressed in the local robot frame:
                        # +X = forward
                        # +Y = left
                        #

                        forward_test_trajectory = []

                        test_distance_m = 0.50
                        test_spacing_m = 0.05

                        test_x = 0.0

                        while test_x <= test_distance_m:

                            forward_test_trajectory.append(
                                (test_x, 0.0)
                            )

                            test_x += test_spacing_m

                        forward_collision = (
                            self.local_costmap.trajectory_collision(
                                forward_test_trajectory
                            )
                        )

                        if forward_collision:
                            forward_safety_text = "COLLISION"
                        else:
                            forward_safety_text = "SAFE"

                        if nearest_obstacle is None:

                            nearest_text = "NONE"

                        else:

                            distance_m, obstacle_x, obstacle_y = (
                                nearest_obstacle
                            )

                            nearest_text = (
                                f"D={distance_m:.2f}m "
                                f"X={obstacle_x:+.2f}m "
                                f"Y={obstacle_y:+.2f}m"
                            )

                        print(
                            "[LOCAL COSTMAP] "
                            f"SCAN={scan_id:05d} | "
                            f"POINTS={len(local_costmap_points):03d} | "
                            f"UNKNOWN={stats['unknown']:05d} | "
                            f"FREE={stats['free']:05d} | "
                            f"INFLATED={stats['inflated']:05d} | "
                            f"OBSTACLE={stats['obstacle']:04d} | "
                            f"NEAREST={nearest_text} | "
                            f"FORWARD_0.50M={forward_safety_text}"
                        )

                        self.local_costmap_diagnostic_counter = 0

                # ====================================================
                # UPDATE LiDAR RENDERERS
                # ====================================================
                #
                # IMPORTANT PERFORMANCE CHANGE:
                #
                # OLD:
                #
                #     update_lidar_point()
                #     update_lidar_point()
                #     update_lidar_point()
                #     ...
                #
                # Hundreds of calls per scan.
                #
                # NEW:
                #
                #     update_lidar_scan()
                #
                # One renderer update per scan.
                #
                # This should dramatically reduce GUI workload.
                # ====================================================

                if world_lidar_updates:
                    if self.localization_active and self.current_mode != "MAPPING":
                        self.phone_map_feed.layers.lidar(completed_scan.end_time, world_lidar_updates)

                    # ------------------------------------------------
                    # MAIN NAVIGATION VIEW
                    # ------------------------------------------------

                    self.map_view.update_lidar_scan(
                        world_lidar_updates,
                    )

                    # ------------------------------------------------
                    # MAPPING VIEW
                    # ------------------------------------------------

                    if self.mapping_window is not None:

                        self.mapping_window.update_lidar_scan(
                            world_lidar_updates,
                            scan_id=scan_id,
                        )

                    # ------------------------------------------------
                    # SAVED MAP VIEW
                    # ------------------------------------------------

                    if self.map_window is not None:

                        self.map_window.update_lidar_scan(
                            world_lidar_updates,
                            scan_id=scan_id,
                        )

                # ====================================================
                # OCCUPANCY GRID MAPPING
                # ====================================================

                if self.current_mode == "MAPPING":

                    if (self.manual_mapping_session is not None
                            and completed_scan.start_time >= self._mapping_started_at):
                        self.manual_mapping_session.offer(completed_scan, scan_points)

                # ------------------------------------------------
                # Mark scan as processed.
                # ------------------------------------------------

                self.latest_lidar_scan_id = scan_id

            # ====================================================
            # LiDAR STATUS
            # ====================================================

            self.latest_lidar_point_count = (
                len(scan_points)
            )

            self.latest_lidar_coverage = (
                completed_scan.coverage_percent
            )

            self.robot_lidar_value.setText(
                "ACTIVE"
            )

            if self.localization_active:

                self.map_mode_label.setText(
                    f"LOCALIZED  |  "
                    f"{len(scan_points)} POINTS"
                )

            else:

                self.map_mode_label.setText(
                    f"LIVE LiDAR  |  "
                    f"{len(scan_points)} POINTS"
                )

            # ====================================================
            # LiDAR MONITOR
            # ====================================================

            if scan_id != self.latest_lidar_monitor_scan_id:

                duration_ms = (
                    completed_scan.end_time
                    -
                    completed_scan.start_time
                ) * 1000.0

                lidar_lines = [
                    (
                        f"[SCAN {scan_id:05d}] "
                        f"POINTS={len(scan_points):03d} | "
                        f"COVERAGE="
                        f"{completed_scan.coverage_percent:6.2f}% | "
                        f"SPEED="
                        f"{completed_scan.speed_dps:7.1f} deg/s | "
                        f"DURATION="
                        f"{duration_ms:6.1f} ms"
                    )
                ]

                for index, point in enumerate(
                    scan_points[:6],
                    start=1,
                ):

                    lidar_lines.append(
                        (
                            f"  P{index:02d}  "
                            f"A={point['angle_deg']:7.2f}° | "
                            f"D={point['distance_m']:5.3f} m | "
                            f"X={point['x']:+6.3f} m | "
                            f"Y={point['y']:+6.3f} m | "
                            f"I={point['intensity']:3d}"
                        )
                    )

                self.append_console_batch(
                    self.lidar_console,
                    lidar_lines,
                    self.lidar_auto_scroll.isChecked(),
                )

                self.latest_lidar_monitor_scan_id = scan_id

        else:

            stats = (
                self.communication.get_statistics()
            )

            if stats["lidar_packets"] == 0:

                self.robot_lidar_value.setText(
                    "WAITING"
                )


        self._service_mapping_workflow(self._service_manual_mapping())
        if self._mapping_recorder is not None:
            self._mapping_recorder.record(
                'ui_cycle', mode=self.current_mode,
                elapsed_ms=(time.monotonic() - live_update_start) * 1000.0,
            )

    # ========================================================
    # MAP-ASSOCIATED SINGLE HOME WAYPOINT
    # ========================================================

    def _cancel_mission(self, clear_program=False):
        chat = getattr(self, "orion_chat_dialog", None)
        if chat is not None:
            chat.tasks.cancel()
        self.mission_manager.cancel()
        self._mission_goal = None
        self._direct_goal = None
        self._mission_auto_home = False
        self._battery_low_samples = 0
        self._battery_threshold_latched = False
        self._battery_last_receive_time = 0.0
        if clear_program:
            self.mission_program = None

    _WAYPOINT_NAME_DIALOG_STYLE = """
        QInputDialog { background: #1d2128; color: #e6edf3; }
        QLabel { color: #e6edf3; font-size: 12px; background: transparent; }
        QLineEdit, QComboBox { background: #293340; color: #ffffff;
            border: 1px solid #566579; border-radius: 5px;
            padding: 7px 9px; selection-background-color: #17658c; }
        QLineEdit:focus, QComboBox:focus { border-color: #39acdc; }
        QComboBox QAbstractItemView { background: #293340; color: #ffffff;
            selection-background-color: #17658c; }
        QPushButton { background: #304050; color: #ffffff;
            border: 1px solid #546779; border-radius: 5px;
            min-width: 85px; padding: 7px 12px; }
        QPushButton:hover { background: #17658c; border-color: #39acdc; }
    """

    def _ask_waypoint_name(self, initial_name, exclude_id=None, new_waypoint=False):
        """Ask for a unique name. Cancelling a new waypoint keeps its default label."""
        others = [point['name'] for point in self.normal_waypoints
                  if point['id'] != exclude_id]
        current_text = initial_name
        while True:
            dialog = QInputDialog(self)
            dialog.setWindowTitle('Orion-Nav | Name Waypoint')
            dialog.setLabelText('Waypoint name (e.g., Kitchen or Study Room):')
            dialog.setInputMode(QInputDialog.TextInput)
            dialog.setTextValue(current_text)
            dialog.setOkButtonText('Save Name')
            if new_waypoint:
                dialog.setCancelButtonText('Use Default')
            dialog.setMinimumWidth(420)
            dialog.setStyleSheet(self._WAYPOINT_NAME_DIALOG_STYLE)
            editor = dialog.findChild(QLineEdit)
            if editor is not None:
                editor.setMaxLength(64)  # Validation below enforces 32 characters.
                editor.selectAll()
            if dialog.exec() != QDialog.DialogCode.Accepted:
                return initial_name if new_waypoint else None
            current_text = dialog.textValue()
            try:
                return validate_waypoint_name(current_text, others)
            except ValueError as exc:
                self._mission_warning('Invalid Waypoint Name', str(exc))

    def rename_waypoint(self):
        """Rename an existing session waypoint without changing its ID or mission order."""
        if not self.normal_waypoints:
            self._mission_warning('No Waypoints',
                'Add a normal waypoint to the saved map before renaming it.')
            return
        if (self.current_mode == 'AUTONOMOUS' or self.mission_manager.active
                or self.planning_active or self.home_navigation_active
                or self.home_navigation_requested):
            self._mission_warning('Navigation Active',
                'Stop autonomous navigation before renaming a waypoint.')
            return

        picker = QInputDialog(self)
        picker.setWindowTitle('Orion-Nav | Rename Waypoint')
        picker.setLabelText('Select a waypoint:')
        choices = [f"{point['name']}  (WP {point['id']})"
                   for point in self.normal_waypoints]
        picker.setComboBoxItems(choices)
        picker.setComboBoxEditable(False)
        picker.setMinimumWidth(420)
        picker.setStyleSheet(self._WAYPOINT_NAME_DIALOG_STYLE)
        if picker.exec() != QDialog.DialogCode.Accepted:
            return
        choice_index = picker.comboBoxItems().index(picker.textValue())
        point = self.normal_waypoints[choice_index]
        new_name = self._ask_waypoint_name(point['name'], exclude_id=point['id'])
        if new_name is None or new_name == point['name']:
            return
        old_name = point['name']
        point['name'] = new_name
        # Mission priorities and durations are keyed by waypoint ID, not label.
        self.refresh_session_waypoints_on_map()
        self.append_console_line(self.system_console,
            f'[WAYPOINT] Renamed {old_name} -> {new_name} (WP {point["id"]})')
        self.statusBar().showMessage(f'WAYPOINT RENAMED  |  {new_name}')

    def on_existing_waypoint_orientation_edited(self, point_id, heading):
        if self.mission_manager.active or self.current_mode == 'AUTONOMOUS':
            QMessageBox.warning(self, 'Mission Running', 'Stop the mission before editing waypoints.')
            self.refresh_session_waypoints_on_map()
            return
        for point in self.normal_waypoints:
            if point['id'] == point_id:
                point['heading_deg'] = float(heading)
                self.mission_program = None
                self.waypoint_x, self.waypoint_y = point['x'], point['y']
                self.waypoint_heading_deg = float(heading)
                self.append_console_line(self.system_console,
                    f"[WAYPOINT] {point['name']} heading changed to {heading:+.1f} deg")
                break
        self.refresh_session_waypoints_on_map()
        self.update_waypoint_button_state()

    def _destination_warning(self, title, message):
        self.append_console_line(self.system_console,
                                 f'[DESTINATION] {title}: {message}')
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle(title)
        box.setText(message)
        box.setStandardButtons(QMessageBox.Ok)
        box.setStyleSheet("""
            QMessageBox { background: #20242b; color: #e8eaed; }
            QMessageBox QLabel { background: transparent; color: #e8eaed;
                font: 12px 'Segoe UI'; min-width: 300px; }
            QMessageBox QPushButton { background: #304050; color: #ffffff;
                border: 1px solid #546779; border-radius: 5px;
                min-width: 82px; min-height: 30px; padding: 3px 12px; }
            QMessageBox QPushButton:hover { background: #17658c;
                border-color: #39acdc; }
        """)
        box.exec()

    def execute_destination_command(self):
        """Dispatch a validated text command using the existing navigation stack."""
        if self.destination_command_input is None:
            self._destination_warning(
                'Saved Map Required',
                'Open a saved map to enter a named destination command.'
            )
            return
        try:
            request = parse_destination_command(
                self.destination_command_input.text(), self.normal_waypoints
            )
        except ValueError as exc:
            self._destination_warning('Invalid Destination Command', str(exc))
            return

        if request.action == 'stop':
            self.set_manual_mode()
            self.append_console_line(self.system_console,
                                     '[DESTINATION] Stop command received')
            self.statusBar().showMessage('NAVIGATION STOPPED  |  Manual mode')
            return

        if request.action == 'home':
            self.move_home()  # Existing Move Home cancels any active mission.
            return

        # A new single-destination command is not allowed to silently replace
        # a mission, Home return, mapping run, or another active goal.
        if (self.current_mode != 'MANUAL' or self.mission_manager.active
                or self.planning_active or self.home_navigation_active
                or self.home_navigation_requested
                or self.autonomous_controller.is_active()):
            self._destination_warning('Navigation Busy',
                'Stop the current navigation or switch to Manual before '
                'sending another named destination.')
            return

        if not self.map_manager.has_map_file or not self.localization_active:
            self._destination_warning('Localization Required',
                'Open a saved map and localize the robot before navigating.')
            return

        if self.communication is None or not self.communication.is_connected():
            self._destination_warning('Robot Disconnected',
                'Connect to the ESP32 and wait for live telemetry first.')
            return

        point = next((point for point in self.normal_waypoints
                      if point['id'] == request.waypoint_id), None)
        if point is None:
            self._destination_warning('Destination Not Found',
                'This waypoint no longer exists. Set a new destination.')
            return
        try:
            valid_pose = all(math.isfinite(float(point[k]))
                             for k in ('x', 'y', 'heading_deg'))
        except (KeyError, TypeError, ValueError):
            valid_pose = False
        if not valid_pose:
            self._destination_warning('Invalid Destination',
                'The selected waypoint has an invalid position or heading.')
            return

        # Snapshot the goal. Mission Programming still retains its own target.
        self._direct_goal = dict(point)
        self.autonomous_button.setChecked(True)
        self.set_autonomous_mode()
        if self._direct_goal is not None and self.current_mode == 'AUTONOMOUS':
            self.append_console_line(self.system_console,
                f'[DESTINATION] Go to {point["name"]} (WP {point["id"]}) | '
                f'X={point["x"]:+.3f} Y={point["y"]:+.3f} '
                f'heading={point["heading_deg"]:+.0f} deg')
            self.statusBar().showMessage(
                f'DESTINATION  |  Planning route to {point["name"]}'
            )

    def _mission_warning(self, title, message):
        """Display a readable warning and keep its reason in the console."""
        self.append_console_line(self.system_console, f'[MISSION] {title}: {message}')
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle(title)
        box.setText(message)
        box.setStandardButtons(QMessageBox.Ok)
        box.setStyleSheet("""
            QMessageBox { background: #20242b; color: #e8eaed; }
            QMessageBox QLabel { background: transparent; color: #e8eaed;
                font: 12px 'Segoe UI'; min-width: 280px; }
            QMessageBox QPushButton { background: #304050; color: #ffffff;
                border: 1px solid #546779; border-radius: 5px;
                min-width: 82px; min-height: 30px; padding: 3px 12px; }
            QMessageBox QPushButton:hover { background: #17658c;
                border-color: #39acdc; }
        """)
        box.exec()

    def open_mission_programming(self):
        if not self.map_manager.has_map_file or not self.localization_active:
            self._mission_warning('Mission Unavailable',
                                'Open a saved map and localize the robot first.')
            return
        if self.home_waypoint is None or len(self.normal_waypoints) < 2:
            self._mission_warning('Waypoints Required',
                'Mission programming requires exactly one Home waypoint and at least '
                'two normal waypoints. Set them on the saved map first.')
            return
        if self.mission_manager.active or self.planning_active:
            self._mission_warning('Mission Running',
                                'Stop navigation before modifying the mission.')
            return
        dialog = MissionProgrammingDialog(self.normal_waypoints, self.home_waypoint,
                                          self.mission_program, self,
                                          shared_voltage=self.battery_threshold)
        
        if dialog.exec() == QDialog.DialogCode.Accepted and dialog.result_data is not None:

            self.mission_program = dialog.result_data
            self.update_waypoint_button_state()
            ordered = sorted(self.normal_waypoints,
                             key=lambda p: self.mission_program['priorities'][p['id']])
            looping = bool(self.mission_program.get('loop_enabled', False))
            self.append_console_line(self.system_console,
                '[MISSION] Program saved in session (' +
                ('LOOP' if looping else 'ONE CYCLE') + '): ' +
                ' -> '.join(p['name'] for p in ordered))
            self.statusBar().showMessage(
                'MISSION SAVED  |  ' +
                ('Loop enabled - click AUTONOMOUS to start' if looping
                 else 'Click AUTONOMOUS to run once')
            )

    def _mission_planning_failed(self):
        if self._mapping_return_active():
            detail = self.statusBar().currentMessage().partition("|")[2].strip()
            self._pause_mapping_return(detail or "No safe route to Home")
            return
        if self._direct_goal is not None:
            name = self._direct_goal['name']
            voice = self._direct_goal.get("voice")
            battery_return = self._direct_goal.get("battery_return")
            if voice and not battery_return and self.orion_chat_dialog.tasks.active:
                self.orion_chat_dialog.tasks.failed(f"No safe route to {name}.", planning=True)
            else:
                self.set_manual_mode()
            if battery_return:
                self.orion_chat_dialog.battery_notice("return unavailable")
            self.append_console_line(self.system_console,
                f'[DESTINATION] Route to {name} could not be started safely')
            self.statusBar().showMessage(f'DESTINATION FAILED  |  {name}')
        elif self.mission_manager.active:
            voice = self.mission_manager.voice_started
            self.append_console_line(self.system_console,
                '[MISSION] Stopped: no safe navigation path for current task')
            if voice and self.orion_chat_dialog.tasks.active:
                self.orion_chat_dialog.tasks.failed("The mission route is blocked.", planning=True)
            else:
                self.set_manual_mode()
        elif self.home_navigation_active:
            self._finish_home_navigation(False)

    def _mission_steps(self):
        if self.mission_program is None:
            return []
        return [MissionStep(
            point['id'], self.mission_program['priorities'][point['id']],
            self.mission_program['durations'][point['id']],
            point['x'], point['y'], point['heading_deg'])
            for point in self.normal_waypoints]

    def _mission_dispatch(self, event):
        if not event:
            return
        action, payload = event
        if action == 'waypoint':
            if self.mission_manager.loop_enabled and self.mission_manager.index == 0:
                self.append_console_line(self.system_console,
                    f'[MISSION] Starting cycle {self.mission_manager.completed_cycles + 1}')
            self._mission_goal = payload
            self.autonomous_button.setChecked(True)
            self.set_autonomous_mode()
            self.append_console_line(self.system_console,
                f'[MISSION] Priority {payload.priority}: Waypoint {payload.waypoint_id}')
        elif action == 'home':
            self._mission_goal = None
            self._mission_auto_home = True
            self.append_console_line(self.system_console,
                                     '[MISSION] Low battery: remaining waypoints cancelled; returning Home')
            self.move_home()
        elif action in ('finished', 'finished_home'):
            self._mission_complete(action == 'finished_home')

    def _mission_complete(self, at_home):
        message = ('[MISSION] Home reached; mission terminated' if at_home else
                   '[MISSION] All programmed waypoints completed')
        self.append_console_line(self.system_console, message)
        if self.mission_manager.voice_started and self.orion_chat_dialog.tasks.active:
            self.orion_chat_dialog.tasks.mission_finished()
        else:
            self._cancel_mission()
            self.set_manual_mode()
        self.statusBar().showMessage(message)

    def _mission_tick(self):
        if self.mission_manager.active and (
                not self.localization_active or self.communication is None
                or not self.communication.is_connected()):
            self.append_console_line(self.system_console,
                '[MISSION] Stopped: localization or telemetry is unavailable')
            if self.mission_manager.voice_started and self.orion_chat_dialog.tasks.active:
                self.orion_chat_dialog.tasks.failed("Localization or the robot connection is unavailable.")
            else:
                self.set_manual_mode()
            return
        if self.mission_manager.state == 'WAITING':
            event = self.mission_manager.tick()
            if event:
                self._mission_dispatch(event)

    def _set_battery_threshold(self, voltage):
        self.battery_threshold = voltage
        self.battery_return = BatteryReturn()
        self.network_settings.setValue("power/return_home_voltage", voltage)
        if self.mission_program and voltage > 0:
            self.mission_program["battery_threshold"] = voltage

    def _mission_battery_update(self, telemetry):
        if (self.communication is None or not self.communication.is_connected()
                or self.current_mode == "MAPPING" or self.localization_process_active
                or self._saved_verification_pending is not None):
            return
        if (self.mission_manager.active and self.mission_program
                and not self.mission_program.get("battery_enabled")):
            return
        power = self.battery_return
        voltage = telemetry.battery_voltage
        if not power.observe(voltage, self.battery_threshold,
                             self.communication.last_telemetry_time, time.monotonic()):
            return
        goal = self._direct_goal or {}
        if self.home_navigation_active or goal.get("target") == "home":
            return
        manual = self.manual_controller
        if (self.phone_manual_drive.gesture is not None or manual is not None and any((
                manual.forward_pressed, manual.reverse_pressed, manual.left_pressed,
                manual.right_pressed, manual.current_linear_velocity, manual.current_angular_velocity))):
            if not power.warned:
                power.warned = True
                self.orion_chat_dialog.battery_notice("manual control", voltage)
            return
        power.triggered = True
        self.set_manual_mode()
        try:
            self.phone_map_feed.start_voice_destination("home", battery_return=True)
        except (PermissionError, ValueError):
            self.orion_chat_dialog.battery_notice("return unavailable", voltage)

    def refresh_session_waypoints_on_map(self):
        """Display the current Home and session waypoint markers."""
        if self.map_window is None:
            return
        view = self.map_window.map_view
        view.set_normal_waypoints(self.normal_waypoints)
        view.clear_home_waypoint()
        if self.home_waypoint is not None:
            home = self.home_waypoint
            view.set_home_waypoint(home["x"], home["y"], home["heading_deg"])
        if (self.waypoint_x is not None and self.waypoint_y is not None
                and self.waypoint_heading_deg is None):
            view.set_waypoint_position(self.waypoint_x, self.waypoint_y)
            view.view.waypoint_orientation_deg = None
        else:
            view.clear_waypoint()
        view.update()

    def on_home_position_selected(self, x_m, y_m):
        """A Home placement remains provisional until heading selection succeeds."""
        if self.home_waypoint is not None:
            if self.map_window is not None:
                self.refresh_session_waypoints_on_map()
            return
        self.home_pending_position = (float(x_m), float(y_m))
        self.waypoint_selection_active = False
        self.statusBar().showMessage("HOME POSITION SELECTED | Choose heading on wheel")
        if self.map_window is not None:
            self.map_window.map_view.open_waypoint_orientation_selector("home")

    def on_home_orientation_selected(self, heading_deg):
        """Finalize or edit Home for the next explicit map save."""
        if self.current_mode == "MAPPING":
            return
        if self.mission_manager.active or self.home_navigation_active:
            QMessageBox.warning(self, "Home In Use", "Stop Home navigation before editing Home.")
            self.refresh_session_waypoints_on_map()
            return
        try:
            heading = float(heading_deg)
        except (TypeError, ValueError, OverflowError):
            return
        if not math.isfinite(heading):
            return
        heading = (heading + 180.0) % 360.0 - 180.0

        if self.home_pending_position is not None:
            x, y = self.home_pending_position
            if not all(math.isfinite(v) for v in (x, y)):
                return
            # Only this pending position may create a new Home. Another Home
            # cannot be added until the existing Home is cleared/removed.
            if self.home_waypoint is not None:
                self.home_pending_position = None
                self.refresh_session_waypoints_on_map()
                QMessageBox.warning(self, "Home Already Exists", "Only one Home waypoint is allowed.")
                return
            self.home_waypoint = {"x": x, "y": y, "heading_deg": heading}
        elif self.home_waypoint is not None:
            # Re-selecting the current Home's orientation is not a second Home.
            self.home_waypoint["heading_deg"] = heading
        else:
            return

        self.home_pending_position = None
        self.map_manager.mark_modified()
        self.refresh_session_waypoints_on_map()
        self.update_waypoint_button_state()
        home = self.home_waypoint
        msg = (f"[HOME] Set for this session X={home['x']:+.3f} m "
               f"Y={home['y']:+.3f} m heading={home['heading_deg']:+.1f} deg")
        self.append_console_line(self.system_console, msg)
        self.statusBar().showMessage(msg)

    def remove_home_waypoint(self):
        """Remove Home from the current map on the next save."""
        if self.current_mode == "MAPPING":
            return
        if self.mission_manager.active or self.home_navigation_active:
            QMessageBox.warning(self, "Home In Use", "Stop Home navigation before removing Home.")
            return
        if self.home_waypoint is None and self.home_pending_position is None:
            return
        if self.home_waypoint is not None and QMessageBox.question(
            self, "Remove Home Waypoint",
            "Remove the current Home waypoint? Save the map to keep this change.",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        ) != QMessageBox.Yes:
            return
        self.home_waypoint = None
        self.map_manager.mark_modified()
        self.home_pending_position = None
        self._cancel_mission(clear_program=True)
        if self.map_window is not None:
            self.map_window.map_view.clear_home_waypoint()
        self.update_waypoint_button_state()
        self.statusBar().showMessage("HOME WAYPOINT REMOVED")

    def move_home(self):
        """Use existing A* -> RRTX -> controller pipeline, with Home as goal."""
        if (self.home_waypoint is None or not self.localization_active
                or not self.map_manager.has_map_file):
            QMessageBox.warning(
                self, "Move Home Unavailable",
                "Set one Home waypoint and localize the robot before moving Home.",
            )
            return
        if self.home_navigation_active:
            return
        if self.communication is None or not self.communication.is_connected():
            QMessageBox.warning(self, "Robot Disconnected", "Robot telemetry connection is unavailable.")
            return
        # A manual Home request cancels programmed waypoint execution.
        if not self._mission_auto_home:
            self._cancel_mission()
        self._stop_global_navigation(cancel_planning=True)
        self.home_navigation_requested = True
        self.autonomous_button.setChecked(True)
        self.set_autonomous_mode()

    # ========================================================
    # WAYPOINT SELECTION
    # ========================================================

    def start_waypoint_selection(self):

        if self.mission_manager.active:
            QMessageBox.warning(self, 'Mission Running',
                                'Stop the active mission before adding waypoints.')
            return

        """
        Enter waypoint-selection mode.

        A saved map must be open and the robot must already
        be globally localized.

        The next RIGHT CLICK on the saved map selects the
        waypoint MAP/WORLD X/Y position.
        """

        # ----------------------------------------------------
        # Safety check: saved map must be open.
        # ----------------------------------------------------

        if not self.saved_map_window_open:

            self.append_console_line(
                self.system_console,
                (
                    "[WAYPOINT] Cannot select waypoint: "
                    "saved map viewer is not open."
                ),
            )

            return

        # ----------------------------------------------------
        # Safety check: robot must be globally localized.
        # ----------------------------------------------------

        if not self.localization_active:

            self.append_console_line(
                self.system_console,
                (
                    "[WAYPOINT] Cannot select waypoint: "
                    "robot is not globally localized."
                ),
            )

            return

        # ----------------------------------------------------
        # Enable waypoint selection on the saved-map viewer.
        # ----------------------------------------------------

        if self.map_window is None:

            return

        # Keep the waypoint-type dialog consistent with the dark application.
        dialog = QInputDialog(self)
        dialog.setWindowTitle("Orion-Nav | Set Waypoint")
        dialog.setLabelText("Select waypoint type:")
        dialog.setComboBoxItems(["Normal waypoint", "Home waypoint"])
        dialog.setComboBoxEditable(False)
        dialog.setMinimumWidth(400)
        dialog.setMinimumHeight(180)
        dialog.setStyleSheet("""
            QInputDialog { background-color: #1d2128; color: #e6edf3; }
            QLabel { color: #e6edf3; font-size: 13px; font-weight: 600;
                     padding: 6px 0px; background: transparent; }
            QComboBox { background-color: #292f39; color: #ffffff;
                        border: 1px solid #465160; border-radius: 6px;
                        padding: 8px 12px; min-height: 25px; font-size: 12px; }
            QComboBox:hover, QComboBox:focus { border: 1px solid #00bfff; }
            QComboBox QAbstractItemView { background-color: #252c36; color: #ffffff;
                 border: 1px solid #465160; selection-background-color: #17658c;
                 selection-color: #ffffff; outline: none; padding: 4px; }
            QPushButton { background-color: #303946; color: #e6edf3;
                          border: 1px solid #465160; border-radius: 6px;
                          padding: 8px 20px; min-width: 75px;
                          font-size: 12px; font-weight: 600; }
            QPushButton:hover { background-color: #405269; border: 1px solid #00bfff; }
            QPushButton:pressed { background-color: #17658c; }
            QPushButton:default { background-color: #17658c; color: #ffffff;
                                  border: 1px solid #258ec0; }
        """)
        if dialog.exec() != QInputDialog.Accepted:
            return
        kind = dialog.textValue()
        if kind == "Home waypoint":
            if self.home_waypoint is not None or self.home_pending_position is not None:
                QMessageBox.warning(
                    self, "Home Already Exists",
                    "Only one Home waypoint is allowed at a time. "
                    "Click Clear Waypoint or use Control > Remove Home Waypoint first.",
                )
                return
            self.waypoint_placement_kind = "home"
        else:
            self.waypoint_placement_kind = "normal"
        self.waypoint_selection_active = True
        self.map_window.map_view.view.selection_waypoint_kind = self.waypoint_placement_kind

        self.map_window.map_view.set_waypoint_selection_mode(
            True
        )

        # ----------------------------------------------------
        # Status.
        # ----------------------------------------------------

        self.statusBar().showMessage(
            (
                "WAYPOINT SELECTION  |  "
                "RIGHT-CLICK a location on the saved map"
            )
        )

        self.append_console_line(
            self.system_console,
            (
                "[WAYPOINT] Selection mode enabled. "
                "RIGHT-CLICK a location on the saved map."
            ),
        )

    def clear_waypoint(self):
        """Clear normal waypoints and optionally Home."""
        if self.current_mode == "MAPPING":
            return
        remove_home = False
        if self.home_waypoint is not None:
            dialog = QMessageBox(self)
            dialog.setWindowTitle("Clear Waypoints")
            dialog.setText("Clear all normal waypoints?")
            include_home = QCheckBox("Also remove Home")
            include_home.setStyleSheet("""
                QCheckBox::indicator:unchecked {
                    background-color: #14283a;
                    border: 1px solid #8eacc2;
                    border-radius: 4px;
                }
                QCheckBox::indicator:checked {
                    background-color: #4da3ff;
                    border: 1px solid #acd8ff;
                    border-radius: 4px;
                }
                QCheckBox::indicator:hover {
                    border-color: #cceaff;
                }
            """)
            dialog.setCheckBox(include_home)
            dialog.setStandardButtons(QMessageBox.Ok | QMessageBox.Cancel)
            dialog.setDefaultButton(QMessageBox.Cancel)
            if dialog.exec() != QMessageBox.Ok:
                return
            remove_home = include_home.isChecked()

        if (self.current_mode == "AUTONOMOUS" or self.planning_active
                or self.home_navigation_active or self.home_navigation_requested
                or self.autonomous_controller.is_active()):
            self.set_manual_mode()  # Cancels A*/RRTX worker and stops the robot.

        self._cancel_mission(clear_program=True)
        self.normal_waypoints.clear()
        self.next_normal_waypoint_id = 1
        self.waypoint_selection_active = False
        self.waypoint_placement_kind = "normal"
        self.waypoint_x = None
        self.waypoint_y = None
        self.waypoint_heading_deg = None
        if remove_home:
            self.home_waypoint = None
            self.map_manager.mark_modified()
        self.home_pending_position = None
        self.home_navigation_requested = False
        self.home_navigation_active = False

        if self.map_window is not None:
            view = self.map_window.map_view
            view.clear_waypoint()
            view.set_normal_waypoints([])
            if remove_home:
                view.clear_home_waypoint()
            view.view.selection_waypoint_kind = "normal"
            view.set_waypoint_selection_mode(False)

        self.update_waypoint_button_state()
        message = "All waypoints cleared" if remove_home else "Normal waypoints cleared"
        self.statusBar().showMessage(message)
        self.append_console_line(self.system_console, f"[WAYPOINT] {message}")

    def on_waypoint_position_selected(
        self,
        x_m,
        y_m,
    ):
        """
        Receive a waypoint MAP/WORLD position from the
        saved-map viewer.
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

        # ----------------------------------------------------
        # Store waypoint MAP/WORLD position.
        # ----------------------------------------------------

        self.waypoint_x = x_m

        self.waypoint_y = y_m

        # ----------------------------------------------------
        # Orientation is intentionally NOT selected yet.
        # ----------------------------------------------------

        self.waypoint_heading_deg = None

        # ----------------------------------------------------
        # Selection mode is finished.
        # ----------------------------------------------------

        self.waypoint_selection_active = False

        # ----------------------------------------------------
        # Update status.
        # ----------------------------------------------------

        self.statusBar().showMessage(
            (
                "WAYPOINT POSITION SELECTED  |  "
                f"X={x_m:+.3f} m  |  "
                f"Y={y_m:+.3f} m  |  "
                "Orientation pending"
            )
        )

        self.append_console_line(
            self.system_console,
            (
                "[WAYPOINT] Position selected | "
                f"X={x_m:+.3f} m | "
                f"Y={y_m:+.3f} m | "
                "θ=PENDING"
            ),
        )

        # ----------------------------------------------------
        # Update button state.
        # ----------------------------------------------------

        self.update_waypoint_button_state()

    def on_waypoint_orientation_selected(
        self,
        heading_deg,
    ):
        """
        Receive the final waypoint orientation from the
        saved-map viewer.
        """

        try:

            heading_deg = float(
                heading_deg
            )

        except (
            TypeError,
            ValueError,
        ):

            return

        if not math.isfinite(
            heading_deg
        ):

            return

        # ----------------------------------------------------
        # Normalize to [-180, +180).
        # ----------------------------------------------------

        heading_deg = (
            (
                heading_deg
                +
                180.0
            )
            %
            360.0
        ) - 180.0

        # ----------------------------------------------------
        # Store final target orientation.
        # ----------------------------------------------------

        self.waypoint_heading_deg = (
            heading_deg
        )

        # ----------------------------------------------------
        # Update status.
        # ----------------------------------------------------

        self.statusBar().showMessage(
            (
                "WAYPOINT COMPLETE  |  "
                f"X={self.waypoint_x:+.3f} m  |  "
                f"Y={self.waypoint_y:+.3f} m  |  "
                f"θ={heading_deg:+.0f}°"
            )
        )

        self.append_console_line(
            self.system_console,
            (
                "[WAYPOINT] Orientation selected | "
                f"θ={heading_deg:+.0f}°"
            ),
        )

        self.append_console_line(
            self.system_console,
            (
                "[WAYPOINT] COMPLETE | "
                f"X={self.waypoint_x:+.3f} m | "
                f"Y={self.waypoint_y:+.3f} m | "
                f"θ={heading_deg:+.0f}°"
            ),
        )

        # ----------------------------------------------------
        # Waypoint is now a complete pose.
        # ----------------------------------------------------

        self.waypoint_selection_active = False
        if self.waypoint_x is None or self.waypoint_y is None:
            return
        point_id = self.next_normal_waypoint_id
        default_name = default_waypoint_name(
            point_id, [point['name'] for point in self.normal_waypoints]
        )
        chosen_name = self._ask_waypoint_name(default_name, new_waypoint=True)
        self.next_normal_waypoint_id += 1
        self.normal_waypoints.append({
            'id': point_id,
            'name': chosen_name,
            'x': self.waypoint_x,
            'y': self.waypoint_y,
            'heading_deg': heading_deg,
        })
        self.mission_program = None  # The waypoint set has changed.
        self.refresh_session_waypoints_on_map()
        self.update_waypoint_button_state()
        self.append_console_line(self.system_console,
            f'[WAYPOINT] Added {chosen_name} (WP {point_id})')
        self.statusBar().showMessage(f'WAYPOINT SAVED  |  {chosen_name}')

    # ========================================================
    # IMU / ENCODER DRIFT DIAGNOSTIC
    # ========================================================

    def start_imu_drift_diagnostic(self):
        """
        Start the IMU-versus-encoder heading diagnostic.

        This captures the current sensor state and then
        compares:

            IMU yaw change

        against:

            encoder-implied heading change.

        IMPORTANT:

            This function does NOT modify:
                - Navigation
                - localization
                - global pose
                - LiDAR
                - motor commands

            It is diagnostic only.
        """

        if self.communication is None:
            return

        try:

            telemetry = (
                self.communication.get_telemetry()
            )

        except Exception:

            return

        # ----------------------------------------------------
        # Current sensor values.
        # ----------------------------------------------------

        imu_yaw_deg = float(
            telemetry.yaw
        )

        left_ticks = int(
            telemetry.left_ticks
        )

        right_ticks = int(
            telemetry.right_ticks
        )

        # ----------------------------------------------------
        # Capture diagnostic reference.
        # ----------------------------------------------------

        self.imu_diagnostic_active = True

        self.imu_diagnostic_start_time = (
            time.monotonic()
        )

        self.imu_diagnostic_last_log_time = (
            self.imu_diagnostic_start_time
        )

        self.imu_diagnostic_start_imu_yaw_deg = (
            imu_yaw_deg
        )

        self.imu_diagnostic_last_left_ticks = (
            left_ticks
        )

        self.imu_diagnostic_last_right_ticks = (
            right_ticks
        )

        self.imu_diagnostic_encoder_heading_deg = 0.0

        # ----------------------------------------------------
        # Log diagnostic start.
        # ----------------------------------------------------

        self.append_console_line(
            self.system_console,
            (
                "[IMU-DRIFT] START | "
                f"IMU YAW="
                f"{imu_yaw_deg:+.2f}° | "
                f"L TICKS={left_ticks} | "
                f"R TICKS={right_ticks}"
            ),
        )

    def update_imu_drift_diagnostic(self):
        """
        Update the IMU-versus-encoder heading diagnostic.

        The diagnostic estimates heading change independently
        from the wheel encoders:

            Δtheta_encoder =
                (Δright - Δleft) / track_width

        and compares it against the IMU yaw change.

        The result is logged once per second.

        IMPORTANT:

            This function is diagnostic only.
            It never changes Navigation's pose.
        """

        if not self.imu_diagnostic_active:
            return

        if self.communication is None:
            return

        try:

            telemetry = (
                self.communication.get_telemetry()
            )

            imu_yaw_deg = float(
                telemetry.yaw
            )

            left_ticks = int(
                telemetry.left_ticks
            )

            right_ticks = int(
                telemetry.right_ticks
            )

        except Exception:

            return

        # ----------------------------------------------------
        # Convert incremental encoder movement into meters.
        # ----------------------------------------------------

        delta_left_ticks = (
            left_ticks
            -
            self.imu_diagnostic_last_left_ticks
        )

        delta_right_ticks = (
            right_ticks
            -
            self.imu_diagnostic_last_right_ticks
        )

        delta_left_m = (
            delta_left_ticks
            *
            self.navigation.left_meters_per_tick
        )

        delta_right_m = (
            delta_right_ticks
            *
            self.navigation.right_meters_per_tick
        )

        # ----------------------------------------------------
        # Differential-drive encoder heading change.
        #
        # Positive:
        #     counter-clockwise
        #
        # Negative:
        #     clockwise
        # ----------------------------------------------------

        delta_encoder_heading_rad = (
            delta_right_m
            -
            delta_left_m
        ) / self.navigation.track_width_m

        self.imu_diagnostic_encoder_heading_deg += (
            math.degrees(
                delta_encoder_heading_rad
            )
        )

        # ----------------------------------------------------
        # Save latest encoder counts.
        # ----------------------------------------------------

        self.imu_diagnostic_last_left_ticks = (
            left_ticks
        )

        self.imu_diagnostic_last_right_ticks = (
            right_ticks
        )

        # ----------------------------------------------------
        # Calculate total IMU heading change.
        # ----------------------------------------------------

        imu_heading_change_deg = (
            self.normalize_angle_deg(
                imu_yaw_deg
                -
                self.imu_diagnostic_start_imu_yaw_deg
            )
        )

        # ----------------------------------------------------
        # Difference between IMU and encoder estimates.
        # ----------------------------------------------------

        heading_difference_deg = (
            self.normalize_angle_deg(
                imu_heading_change_deg
                -
                self.imu_diagnostic_encoder_heading_deg
            )
        )

        # ----------------------------------------------------
        # Diagnostic elapsed time.
        # ----------------------------------------------------

        now = time.monotonic()

        elapsed = (
            now
            -
            self.imu_diagnostic_start_time
        )

        # ----------------------------------------------------
        # Log once every second.
        # ----------------------------------------------------

        if (
            self.imu_diagnostic_last_log_time is not None
            and
            (
                now
                -
                self.imu_diagnostic_last_log_time
            )
            < 1.0
        ):

            return

        self.imu_diagnostic_last_log_time = now

        # ----------------------------------------------------
        # Current odometry pose.
        # ----------------------------------------------------

        pose = self.navigation.get_pose()

        # ----------------------------------------------------
        # Log.
        # ----------------------------------------------------

        self.append_console_line(
            self.system_console,
            (
                "[IMU-DRIFT] "
                f"T={elapsed:6.1f}s | "
                f"IMU Δθ="
                f"{imu_heading_change_deg:+7.2f}° | "
                f"ENC Δθ="
                f"{self.imu_diagnostic_encoder_heading_deg:+7.2f}° | "
                f"ERROR="
                f"{heading_difference_deg:+7.2f}° | "
                f"POSE=("
                f"{pose.x:+.3f},"
                f"{pose.y:+.3f},"
                f"{math.degrees(pose.theta):+.2f}°)"
            ),
        )

    def stop_imu_drift_diagnostic(self):
        """
        Stop the IMU-versus-encoder diagnostic.
        """

        if not self.imu_diagnostic_active:
            return

        self.imu_diagnostic_active = False

        self.append_console_line(
            self.system_console,
            "[IMU-DRIFT] STOP"
        )

    

    # ========================================================
    # LOCALIZATION VISUALIZATION POSE
    # ========================================================

    def normalize_angle_rad(self, angle):
        """
        Normalize an angle to the range:

            -π <= angle < π
        """

        return (
            angle + math.pi
        ) % (
            2.0 * math.pi
        ) - math.pi

    def normalize_angle_deg(self, angle):
        """
        Normalize an angle to:

            -180° <= angle < +180°
        """

        return (
            angle + 180.0
        ) % 360.0 - 180.0


    def get_visualization_pose(self):
        """
        Return the authoritative current MAP/WORLD robot pose.

        Navigation owns the MAP -> ODOM relationship.

        Therefore:
            - LiDAR localization establishes MAP pose.
            - Navigation stores MAP -> ODOM.
            - Odometry provides continuous local motion.
            - Continuous LiDAR corrections update MAP -> ODOM.
            - GUI and autonomous navigation both read the same
            authoritative MAP pose.

        This function performs NO additional localization math.
        """

        pose = (
            self.navigation.get_map_pose()
        )

        return Pose2D(
            x=pose.x,
            y=pose.y,
            theta=pose.theta,
        )

    def get_visualization_pose_at_time(
        self,
        timestamp,
    ):
        """
        Return the authoritative MAP/WORLD robot pose at a
        historical timestamp.

        Navigation owns the MAP -> ODOM transform and the
        timestamped ODOM history.

        This is used when transforming a LiDAR point that was
        measured in the past.

        No separate UI localization anchor is used here.
        """

        pose = (
            self.navigation.get_map_pose_at_time(
                timestamp
            )
        )

        return Pose2D(
            x=pose.x,
            y=pose.y,
            theta=pose.theta,
        )

    # ========================================================
    # MAPPING INTEGRATION
    # ========================================================

    def _mapping_return_active(self):
        return self.current_mode == "MAPPING" and self._mapping_phase in (
            "stopping", "planning", "verifying", "returning",
        )

    def _navigation_mode_active(self):
        return self.current_mode == "AUTONOMOUS" or self._mapping_return_active()

    def _navigation_pose_available(self):
        if self._mapping_return_active():
            return self._mapping_return_problem() is None
        return self.current_mode == "AUTONOMOUS" and self.localization_active

    def _navigation_view(self):
        if self._mapping_return_active():
            return self.mapping_window.map_view if self.mapping_window is not None else None
        return self.map_window

    def _update_navigation_costmap_overlay(self, scan_end):
        if self._mapping_return_active():
            if self._mapping_phase != "returning" or self._mapping_return_problem() is not None:
                return
            view = self._navigation_view()
        elif self.map_window is not None and self.localization_active:
            view = self.map_window
        elif self.localization_active and self.current_mode != "MAPPING":
            view = None
        else:
            return
        pose = self.get_visualization_pose_at_time(scan_end)
        if view is not None:
            view.set_local_costmap_overlay(self.local_costmap, pose)
        if self.localization_active and self.current_mode != "MAPPING":
            renderer = view.map_view.view if view is not None else None
            self.phone_map_feed.layers.costmap(scan_end, self.local_costmap, pose, renderer)

    def _record_mapping_return_event(self, event, **fields):
        if self._mapping_recorder is not None and self._mapping_return_active():
            self._mapping_recorder.record(event, **fields)

    def _record_mapping_return_safety(self, status, reason, distance=None):
        if self._mapping_recorder is None or not self._mapping_return_active():
            return
        decision = (status, reason)
        if self._mapping_return_last_safety == decision:
            return
        self._mapping_return_last_safety = decision
        self._record_mapping_return_event(
            "mapping_return_safety", status=status, reason=reason,
            scan_id=self.rrtx_last_seen_scan,
            distance_m=float(distance) if distance is not None and math.isfinite(distance) else None,
        )

    def _set_mapping_phase(self, phase, message):
        self._mapping_phase = phase
        self._mapping_message = message
        if self.mapping_window is not None:
            self.mapping_window.show_mapping_phase(
                phase, message, self.home_waypoint is not None,
                self.manual_mapping_session is not None,
            )

    def _mapping_return_problem(self, require_fresh=True):
        if self.communication is None or not self.communication.is_connected():
            return "Robot disconnected"
        if self.manual_mapping_session is None or not self.map_manager.mapping_active:
            return "Mapping pose unavailable"
        if not require_fresh:
            return None
        if self.manual_mapping_session.needs_fresh_match:
            return "Late mapping scan · waiting for fresh alignment"
        now = time.monotonic()
        telemetry = self.navigation.last_update_timestamp
        if telemetry is None or not -.15 <= now - telemetry <= .65:
            return "Waiting for fresh robot telemetry"
        scan_end = self.manual_mapping_session.last_scan_end
        if scan_end is None or not 0 <= now - scan_end <= RRTX_SCAN_TIMEOUT_S:
            return "Waiting for fresh LiDAR scans"
        if not 0 <= now - self._mapping_last_match <= 2.0:
            return "No recent accepted mapping scan"
        return None

    def _service_mapping_workflow(self, accepted):
        if self.current_mode != "MAPPING":
            return
        if accepted is not None:
            self._mapping_last_match = accepted["end_time"]
            if self.home_waypoint is None:
                x, y, theta = map(float, accepted["pose"])
                self.home_waypoint = {"x": x, "y": y, "heading_deg": math.degrees(theta)}
                if self.mapping_window is not None:
                    self.mapping_window.map_view.set_home_waypoint(x, y, math.degrees(theta))
                if self._mapping_phase == "starting":
                    if self.manual_controller is not None:
                        self.manual_controller.enable()
                    self._set_mapping_phase("mapping", "Mapping · Home marked")
                else:
                    self._set_mapping_phase(self._mapping_phase, self._mapping_message)

        if self._mapping_return_active():
            phase = self._mapping_phase
            problem = self._mapping_return_problem(require_fresh=phase == "returning")
            if problem:
                self._pause_mapping_return(problem)
            elif phase != "returning" and time.monotonic() > self._mapping_plan_deadline:
                self._pause_mapping_return("Return planning or fresh scan timed out")
            elif (phase == "stopping" and accepted is not None
                  and accepted["end_time"] >= self._mapping_stopped_at + .30):
                self._plan_mapping_return()
            elif phase == "verifying":
                self._verify_mapping_return(accepted)
        elif self._mapping_phase in ("starting", "mapping", "paused"):
            if self.manual_mapping_session is None:
                if self.manual_controller is not None and self.manual_controller.enabled:
                    self.manual_controller.disable()
                self._set_mapping_phase("failed", "Mapping paused · scan matcher unavailable")

    def _verify_mapping_return(self, accepted):
        planner = self.rrtx_process
        if planner is None or planner.exitcode is not None:
            self._pause_mapping_return("Local return planner failed to start")
            return
        if not planner.started.is_set() or not self._mapping_rrtx_ready.is_set():
            return
        if self._mapping_recheck_after is None:
            self._mapping_recheck_after = time.monotonic()
            self._log_mapping_planner_start("RRTX", planner)
            self._set_mapping_phase("verifying", "Checking a fresh mapping scan…")
            return
        if (accepted is None or accepted["end_time"] <= self._mapping_recheck_after
                or self._mapping_return_problem() is not None):
            return
        pose = self.get_visualization_pose()
        if math.dist((pose.x, pose.y), self.autonomous_world_path[0]) > .02:
            self._pause_mapping_return("Pose changed while planning · retry return")
            return
        self._set_mapping_phase("returning", "Returning to start…")
        self.autonomous_control_timer.start()

    def _log_mapping_planner_start(self, name, planner):
        self.append_console_line(self.system_console,
            f"[MAPPING RETURN] {name} process start: {planner.start_ms:.0f} ms")
        if self._mapping_recorder is not None:
            self._mapping_recorder.record(
                "mapping_planner_start", planner=name, elapsed_ms=planner.start_ms,
            )

    def _retire_mapping_planner(self, planner):
        planner.close()
        self._mapping_retiring_planners = [
            item for item in self._mapping_retiring_planners if not item.finished.is_set()
        ]
        self._mapping_retiring_planners.append(planner)

    def start_mapping_return(self):
        if (self.current_mode != "MAPPING" or self.home_waypoint is None
                or self._mapping_phase not in ("mapping", "paused")):
            return
        if self.manual_controller is not None:
            self.manual_controller.disable()
        if any(not item.finished.is_set() for item in self._mapping_retiring_planners):
            self._set_mapping_phase("paused", "Previous return is stopping · retry shortly")
            return
        problem = self._mapping_return_problem(require_fresh=False)
        if problem:
            self._pause_mapping_return(problem)
            return
        self.route_safety_gate = RouteSafetyGate()
        self.dynamic_obstacle_tracker = DynamicObstacleTracker()
        self._mapping_blocked_since = None
        self._mapping_return_last_safety = None
        self._mapping_stopped_at = time.monotonic()
        self._mapping_plan_deadline = self._mapping_stopped_at + 15.0
        self._set_mapping_phase("stopping", "Stopping before return…")

    def _mapping_at_home(self, pose):
        home = self.home_waypoint
        heading_error = AutonomousController.normalize_angle(
            pose.theta - math.radians(home["heading_deg"])
        )
        return (
            math.hypot(pose.x - home["x"], pose.y - home["y"])
            <= FINAL_POSITION_TOLERANCE_M
            and abs(heading_error) <= HEADING_TOLERANCE_RAD
        )

    def _plan_mapping_return(self):
        pose = self.get_visualization_pose()
        if self._mapping_at_home(pose):
            self._finish_mapping("At Home · ready to save")
            return
        self._set_mapping_phase("planning", "Planning route to Home…")
        home = self.home_waypoint
        if not self.plan_autonomous_waypoint(
            home["x"], home["y"], goal_heading_deg=home["heading_deg"],
        ):
            self._pause_mapping_return("Could not start return planning")

    def _pause_mapping_return(self, message):
        if self.current_mode != "MAPPING":
            return
        self._record_mapping_return_event(
            "mapping_return_end", outcome="stopped", reason=message,
        )
        if self.manual_controller is not None:
            # Disable clears held keys and sends zero before retiring workers.
            self.manual_controller.disable()
        self._stop_global_navigation(cancel_planning=True)
        if self.mapping_window is not None:
            self.mapping_window.map_view.clear_autonomous_path()
            self.mapping_window.map_view.clear_rrtx_detour()
        self._set_mapping_phase("paused", message)

    def cancel_mapping_return(self):
        if self._mapping_return_active():
            self._pause_mapping_return("Return cancelled · robot stopped")

    def resume_manual_mapping(self):
        if (self.current_mode != "MAPPING" or self._mapping_phase != "paused"
                or self.manual_mapping_session is None):
            return
        if self.home_waypoint is None:
            self._set_mapping_phase("starting", "Keep robot still · setting start")
            return
        if self.manual_controller is not None:
            self.manual_controller.enable()
        self._set_mapping_phase("mapping", "Mapping · Home marked")

    def _finish_mapping(self, message):
        self._record_mapping_return_event(
            "mapping_return_end", outcome="arrived", reason=message,
        )
        if self.manual_controller is not None:
            self.manual_controller.disable()
        self._stop_global_navigation(cancel_planning=True)
        if self.mapping_window is not None:
            self.mapping_window.map_view.clear_autonomous_path()
            self.mapping_window.map_view.clear_rrtx_detour()
            self.mapping_window.status_label.setText("MAPPING COMPLETE")
        self.map_manager.stop_mapping()
        self._close_manual_mapping()
        self._set_mapping_phase("ready", message)

    def save_mapping_without_return(self):
        if (self.current_mode == "MAPPING" and self.home_waypoint is not None
                and self._mapping_phase in ("paused", "failed")):
            self._finish_mapping("Mapping stopped · ready to save")
            self.save_map_as()

    def _mapping_save_allowed(self):
        if self.current_mode != "MAPPING" or self._mapping_phase == "ready":
            return True
        self.statusBar().showMessage("Finish mapping from the Mapping window before saving")
        self.focus_workspace_view("mapping")
        return False

    def _close_manual_mapping(self):
        session = self.manual_mapping_session
        self.manual_mapping_session = None
        if session is not None:
            session.close()

    def _service_manual_mapping(self):
        session = self.manual_mapping_session
        if session is None:
            return
        if self.current_mode != "MAPPING" or not self.map_manager.mapping_active:
            self._close_manual_mapping()
            return
        history = [(p.timestamp, p.pose.x, p.pose.y, p.pose.theta)
                   for p in self.navigation.pose_history]

        def initial_pose_at(timestamp):
            pose = self.navigation.get_map_pose_at_time(timestamp)
            return (pose.x, pose.y, pose.theta)

        result = session.poll(history, initial_pose_at)
        if session.error is not None:
            # Keep the accepted map, but never insert uncertain/late scans.
            message = "MAPPING PAUSED: " + session.error
            self.append_console_line(self.system_console, "[MAPPING] " + message)
            self._close_manual_mapping()
        else:
            message = session.status
        if self.mapping_window is not None:
            self.mapping_window.status_label.setText(message)
        if result is None:
            return
        if self._mapping_recorder is not None:
            diagnostics = {k: v for k, v in result.items() if k not in ('rays', 'pose')}
            if 'pose' in result:
                diagnostics['pose'] = result['pose'].tolist()
            self._mapping_recorder.record('mapping_match', **diagnostics)
        if not result['accepted']:
            return
        pose = result['pose']
        self.navigation.apply_map_correction_at_time(
            float(pose[0]), float(pose[1]), math.degrees(float(pose[2])),
            result['end_time'], position_gain=1.0, heading_gain=1.0,
        )
        self.mapping.insert_rays(result['rays'])
        session.confirm_applied(result)
        self.mapping_last_scan_id = result['scan_id']
        self.mapping_update_count += 1
        self.mapping.update_count += 1
        self.map_manager.dirty = True
        if self.mapping_window is not None:
            self.mapping_window.set_occupancy_grid(self.mapping)
        return result

    def format_telemetry_packet(self, packet):
        """
        Convert one ESP32 T packet into a human-readable line
        while preserving every telemetry field.
        """

        fields = packet.strip().split(",")

        if len(fields) != 21 or fields[0] != "T":
            return packet

        try:
            return (
                f"ESP32 Time={int(fields[1])} ms | "
                f"Linear={float(fields[2]):+.3f} m/s | "
                f"Angular={float(fields[3]):+.3f} rad/s | "
                f"Target L RPM={float(fields[4]):+.2f} | "
                f"Target R RPM={float(fields[5]):+.2f} | "
                f"Commanded L RPM={float(fields[6]):+.2f} | "
                f"Commanded R RPM={float(fields[7]):+.2f} | "
                f"Actual L RPM={float(fields[8]):+.2f} | "
                f"Actual R RPM={float(fields[9]):+.2f} | "
                f"L PWM={float(fields[10]):+.1f} | "
                f"R PWM={float(fields[11]):+.1f} | "
                f"L Ticks={int(fields[12])} | "
                f"R Ticks={int(fields[13])} | "
                f"Yaw={float(fields[14]):+.2f} deg | "
                f"Target Heading={float(fields[15]):+.2f} deg | "
                f"Heading Error={float(fields[16]):+.2f} deg | "
                f"Gyro Z={float(fields[17]):+.3f} rad/s | "
                f"Heading Correction={float(fields[18]):+.3f} | "
                f"Heading Hold={'ON' if fields[19] == '1' else 'OFF'} | "
                f"Battery={float(fields[20]):.2f} V"
            )

        except (ValueError, TypeError, IndexError):
            return packet

    # ====================================================
    # AUTONOMOUS PATH PLANNING
    # ====================================================

    @staticmethod
    def _robot_points_to_world(
        robot_points,
        robot_x,
        robot_y,
        robot_heading_rad,
    ):
        """
        Convert robot-frame XY points into MAP/WORLD coordinates.

        Input:
            robot_points:
                Iterable of (x, y) LiDAR points in ROBOT frame.

            robot_x:
                Current robot MAP/WORLD X position.

            robot_y:
                Current robot MAP/WORLD Y position.

            robot_heading_rad:
                Current robot MAP/WORLD heading in radians.

        Output:
            List of (x, y) points in MAP/WORLD coordinates.
        """

        cos_theta = math.cos(
            robot_heading_rad
        )

        sin_theta = math.sin(
            robot_heading_rad
        )

        world_points = []

        for point in robot_points:

            if point is None:
                continue

            if len(point) < 2:
                continue

            try:

                x_robot = float(
                    point[0]
                )

                y_robot = float(
                    point[1]
                )

            except (
                TypeError,
                ValueError,
            ):

                continue

            if not math.isfinite(
                x_robot
            ):

                continue

            if not math.isfinite(
                y_robot
            ):

                continue

            world_x = (
                robot_x
                +
                cos_theta * x_robot
                -
                sin_theta * y_robot
            )

            world_y = (
                robot_y
                +
                sin_theta * x_robot
                +
                cos_theta * y_robot
            )

            world_points.append(
                (
                    world_x,
                    world_y,
                )
            )

        return world_points


    def _validate_controller_path(self, path):
        """Validate a bounded initial-turn start adjustment; never smooth it."""
        checker = PathSmoother(self.mapping, self.autonomous_dynamic_obstacle_points)
        return all(checker._line_is_safe(*a, *b)
                   for a, b in zip(path, path[1:]))

    def _finish_home_navigation(self, reached):
        """End special Home request without affecting the ordinary waypoint."""
        mission_return = self.mission_manager.state == 'RETURNING_HOME'
        if mission_return:
            if reached:
                self.mission_manager.reached()
            else:
                self._cancel_mission()
        if self.communication is not None:
            try:
                self.communication.stop()
            except Exception:
                pass
        self.home_navigation_active = False
        self.home_navigation_requested = False
        self.autonomous_button.setChecked(False)
        self.current_mode = "MANUAL"
        self.manual_button.setChecked(True)
        self.mapping_button.setChecked(False)
        self.robot_mode_value.setText("MANUAL")
        if self.manual_controller is not None:
            self.manual_controller.enable()
        self.update_waypoint_button_state()
        self.append_console_line(
            self.system_console,
            "[HOME] Arrived and stopped" if reached else "[HOME] Navigation aborted",
        )
        if mission_return and reached:
            self._mission_complete(True)

    def _report_autonomous_stop(self, reason):
        self._record_navigation_rrtx("autonomous_stop", reason=reason)
        if self._mapping_return_active():
            self._pause_mapping_return(reason)
            return
        if self._direct_goal is not None:
            battery_return = self._direct_goal.get("battery_return")
            if (self._direct_goal.get("voice") and not battery_return
                    and self.orion_chat_dialog.tasks.active):
                self.orion_chat_dialog.tasks.failed(reason)
            else:
                self.set_manual_mode()
            if battery_return:
                self.orion_chat_dialog.battery_notice("return unavailable")
        if self.mission_manager.active:
            if self.mission_manager.voice_started and self.orion_chat_dialog.tasks.active:
                self.orion_chat_dialog.tasks.failed(reason)
            else:
                self._cancel_mission()
                self.set_manual_mode()
        if self.home_navigation_active:
            self._finish_home_navigation(False)
        message = f"[AUTO STOP] {reason}"
        print(message)
        self.append_console_line(self.system_console, message)
        self.statusBar().showMessage(message)

    def _stop_global_navigation(self, cancel_planning=False):
        """Clear motion state; optionally invalidate and retire the A* worker."""
        self._rrtx_stop_session()
        self.autonomous_controller.stop()
        if self.autonomous_control_timer is not None:
            self.autonomous_control_timer.stop()
        self.autonomous_world_path = []
        if self.mapping_window is not None:
            self.mapping_window.map_view.clear_local_costmap_overlay()
        if self.map_window is not None:
            self.map_window.clear_autonomous_path()
        if self.communication is not None:
            try:
                self.communication.stop()
            except Exception:
                pass
        if cancel_planning:
            self.planning_request_id += 1
            self.planning_active = False
            if self.planning_result_timer is not None:
                self.planning_result_timer.stop()
            process = self.planning_process
            queue = self.planning_result_queue
            self.planning_process = None
            self.planning_result_queue = None
            if isinstance(process, MappingPlannerProcess):
                self._retire_mapping_planner(process)
                return
            if process is not None:
                try:
                    if process.is_alive():
                        process.terminate()
                    process.join(timeout=0.2)
                except Exception:
                    pass
            if queue is not None:
                try:
                    queue.close()
                except Exception:
                    pass

    def plan_autonomous_waypoint(
        self,
        goal_x,
        goal_y,
        dynamic_obstacle_points=None,
        goal_heading_deg=None,
        *,
        round_corners=True,
    ):
        """
        Start collision-free path planning from the current
        localized GLOBAL position to a MAP/WORLD waypoint.

        IMPORTANT:

            A* runs in a separate multiprocessing process.

            This function itself NEVER performs A* directly
            in the GUI thread.

            It does NOT move the robot.
        """

        if self.planning_active:
            return False
        self._stop_global_navigation(cancel_planning=True)
        mapping_return = self._mapping_return_active()
        if not self._navigation_mode_active():
            return False

        # ====================================================
        # 1. ROBOT MUST BE LOCALIZED
        # ====================================================

        if not self._navigation_pose_available():

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Cannot plan path: "
                    "robot is not globally localized."
                ),
            )

            self.statusBar().showMessage(
                "AUTO PATH FAILED  |  Robot is not localized"
            )

            return False

        # ====================================================
        # 2. SAVED MAP MUST EXIST
        # ====================================================

        if not mapping_return and not self.map_manager.has_map_file:

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Cannot plan path: "
                    "no saved map is loaded."
                ),
            )

            self.statusBar().showMessage(
                "AUTO PATH FAILED  |  No saved map"
            )

            return False

        # ====================================================
        # 3. VALIDATE GOAL
        # ====================================================

        try:

            goal_x = float(goal_x)
            goal_y = float(goal_y)
            if not all(math.isfinite(v) for v in (goal_x, goal_y)):
                raise ValueError("Non-finite goal")

        except (
            TypeError,
            ValueError,
        ):

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Invalid waypoint: "
                    f"X={goal_x}, Y={goal_y}"
                ),
            )

            return False

        # ====================================================
        # 3B. VALIDATE DYNAMIC OBSTACLE POINTS
        # ====================================================

        if dynamic_obstacle_points is None:

            dynamic_obstacle_points = []

        else:

            dynamic_obstacle_points = list(
                dynamic_obstacle_points
            )

        # ====================================================
        # 4. DO NOT START TWO PLANNERS AT ONCE
        #
        # For Stage 1 we allow only one active planning
        # request.
        #
        # Later, when dynamic replanning is implemented,
        # this will be upgraded to support replacement
        # planning requests safely.
        # ====================================================

        if self.planning_active:

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Planning already in progress. "
                    "New request ignored."
                ),
            )

            self.statusBar().showMessage(
                "AUTO PATH  |  Planning already in progress"
            )

            return False

        # ----------------------------------------------------
        # Temporary obstacles belong to this planning request.
        self.autonomous_dynamic_obstacle_points = (
            list(dynamic_obstacle_points)
        )

        # ====================================================
        # 5. CURRENT GLOBAL ROBOT POSE
        # ====================================================

        current_pose = (
            self.get_visualization_pose()
        )

        if not all(math.isfinite(v) for v in (current_pose.x, current_pose.y, current_pose.theta)):
            return False
        self.autonomous_plan_start = (current_pose.x, current_pose.y)
        self.autonomous_plan_heading_deg = (
            self.waypoint_heading_deg if goal_heading_deg is None
            else float(goal_heading_deg)
        )

        # ====================================================
        # 6. CREATE NEW REQUEST ID
        # ====================================================

        self.planning_request_id += 1

        request_id = (
            self.planning_request_id
        )

        # ====================================================
        # 7. STORE CURRENT GOAL
        # ====================================================

        self.autonomous_goal_x = (
            goal_x
        )

        self.autonomous_goal_y = (
            goal_y
        )

        # ----------------------------------------------------
        # Clear the old global path.
        #
        # We don't want an old path to accidentally be used
        # while the new one is being calculated.
        # ----------------------------------------------------

        self.autonomous_world_path = []


        # ====================================================
        # 8. LOG REQUEST
        # ====================================================

        self.append_console_line(
            self.system_console,
            (
                "[AUTO] Planning started | "
                f"Request #{request_id} | "
                f"START=("
                f"{current_pose.x:+.3f}, "
                f"{current_pose.y:+.3f}) | "
                f"GOAL=("
                f"{goal_x:+.3f}, "
                f"{goal_y:+.3f})"
            ),
        )

        # ====================================================
        # 9. UPDATE PLANNING STATE
        # ====================================================

        self.planning_active = True

        if self.map_window is not None:

            self.map_window.show_planning_running()

        self.statusBar().showMessage(
            (
                "AUTO PATH  |  "
                f"Planning request #{request_id}..."
            )
        )

        # ====================================================
        # 10. CREATE SEPARATE PLANNING PROCESS
        # ====================================================

        try:

            context = multiprocessing.get_context("spawn") if mapping_return else multiprocessing
            result_queue = context.Queue(maxsize=1)

            process = context.Process(
                target=run_astar_process,
                args=(
                    result_queue,
                    request_id,
                    planning_snapshot(self.mapping) if mapping_return else self.mapping,
                    current_pose.x,
                    current_pose.y,
                    goal_x,
                    goal_y,
                    dynamic_obstacle_points,
                ),
                kwargs={"smooth": True, "round_corners": round_corners and not mapping_return},
            )

        except Exception as exc:

            self.planning_active = False

            if self.map_window is not None:

                self.map_window.show_planning_failed()

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Could not create planning process | "
                    f"Request #{request_id} | "
                    f"{exc}"
                ),
            )

            self.statusBar().showMessage(
                "AUTO PATH FAILED  |  Process creation error"
            )

            return False


        # ====================================================
        # 11. STORE PROCESS REFERENCES
        # ====================================================

        self.planning_process = process

        self.planning_result_queue = result_queue


        # ====================================================
        # 12. START PROCESS
        # ====================================================

        try:
            if mapping_return:
                self.planning_process = MappingPlannerProcess(process, result_queue)
            else:
                process.start()
        except Exception as exc:
            self._stop_global_navigation(cancel_planning=True)
            if self.map_window is not None:
                self.map_window.show_planning_failed()
            self.statusBar().showMessage(f"AUTO PATH FAILED | {exc}")
            return False

        # ====================================================
        # 13. START RESULT POLLING
        # ====================================================

        self.planning_result_timer.start()


        return True

    def check_autonomous_planning_result(self):
        """Poll A* without letting old results mutate a newer request."""
        if self.planning_result_queue is None:
            return
        if (isinstance(self.planning_process, MappingPlannerProcess)
                and not self.planning_process.started.is_set()):
            return
        try:
            request_id, world_path, error = self.planning_result_queue.get_nowait()
        except queue.Empty:
            process = self.planning_process
            if process is not None and process.exitcode is not None:
                self._stop_global_navigation(cancel_planning=True)
                if self.map_window is not None:
                    self.map_window.show_planning_failed()
                detail = (process.error if isinstance(process, MappingPlannerProcess) else None)
                self.statusBar().showMessage(f"AUTO PATH FAILED | {detail or 'Planner exited without a result'}")
                self._mission_planning_failed()
            return
        except Exception as exc:
            self._stop_global_navigation(cancel_planning=True)
            if self.map_window is not None:
                self.map_window.show_planning_failed()
            self.statusBar().showMessage(f"AUTO PATH FAILED | {exc}")
            self._mission_planning_failed()
            return
        if request_id != self.planning_request_id:
            return
        if self.planning_result_timer is not None:
            self.planning_result_timer.stop()
        process = self.planning_process
        result_queue = self.planning_result_queue
        self.planning_process = None
        self.planning_result_queue = None
        self.planning_active = False
        if isinstance(process, MappingPlannerProcess):
            self._log_mapping_planner_start("A*", process)
            self._retire_mapping_planner(process)
        else:
            if process is not None:
                process.join(timeout=0.2)
            try:
                result_queue.close()
            except Exception:
                pass
        self.on_autonomous_planning_finished(request_id, world_path, error)

    def on_autonomous_planning_finished(
        self,
        request_id,
        world_path,
        error,
    ):
        """
        Receive the result of a background A* planning request.

        This slot runs in the GUI thread.

        Therefore all GUI updates and path acceptance
        happen here.
        """

        pipeline_start = time.perf_counter()

        # ====================================================
        # 1. PLANNING IS NO LONGER ACTIVE
        # ====================================================


        # ====================================================
        # 2. REJECT STALE RESULTS
        #
        # This protection is important for the future
        # dynamic-obstacle replanning system.
        # ====================================================

        if request_id != self.planning_request_id:

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Ignoring stale planning result | "
                    f"Request #{request_id}"
                ),
            )

            return

        # ====================================================
        # 3. PROCESS REFERENCES ARE ALREADY RELEASED
        # ====================================================

        mapping_return = self._mapping_return_active()
        if mapping_return:
            problem = self._mapping_return_problem(require_fresh=False)
            if problem:
                self._pause_mapping_return(problem)
                return
        elif not self._navigation_pose_available():
            self._stop_global_navigation()
            return
        self.planning_active = False
        self._stop_global_navigation()
        self.planning_process = None
        self.planning_result_queue = None

        # ====================================================
        # 4. HANDLE PLANNER ERROR
        # ====================================================

        if error is not None:
            if self.home_navigation_active:
                self._finish_home_navigation(False)

            self.path_planner = None

            if self.map_window is not None:

                self.map_window.show_planning_failed()

            self.autonomous_world_path = []


            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] A* planning error | "
                    f"Request #{request_id} | "
                    f"{error}"
                ),
            )

            self.statusBar().showMessage(
                "AUTO PATH FAILED  |  A* error"
            )

            self._mission_planning_failed()
            return

        # ====================================================
        # 5. NO PATH
        # ====================================================

        rounded_stops = None
        if isinstance(world_path, RoundedGlobalPath):
            rounded_stops = world_path.stop_indices
            world_path = world_path.points
        if not world_path:
            if self.home_navigation_active:
                self._finish_home_navigation(False)

            self.path_planner = None

            if self.map_window is not None:

                self.map_window.show_planning_failed()

            self.autonomous_world_path = []


            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] NO PATH FOUND | "
                    f"Request #{request_id} | "
                    f"GOAL=("
                    f"{self.autonomous_goal_x:+.3f}, "
                    f"{self.autonomous_goal_y:+.3f})"
                ),
            )

            self.statusBar().showMessage(
                "AUTO PATH FAILED  |  No collision-free path"
            )

            self._mission_planning_failed()
            return

        # ====================================================
        # 6. ACCEPT THE SMOOTHED, COLLISION-CHECKED WORKER PATH
        # ====================================================

        try:
            pose = self.get_visualization_pose()
            if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.theta)):
                raise ValueError("Invalid current pose")
            if math.dist((pose.x, pose.y), self.autonomous_plan_start) > .02:
                raise ValueError("Robot moved while planning; select the goal again")
            self.autonomous_world_path = list(world_path)
        except Exception as exc:
            if self.map_window is not None:
                self.map_window.show_planning_failed()
            self.statusBar().showMessage(f"AUTO PATH FAILED | {exc}")
            self._mission_planning_failed()
            return

        self._record_navigation_rrtx("global_path", path=self.autonomous_world_path)

        # ====================================================
        # DIRECT GLOBAL PATH FOLLOWER
        # ====================================================


        if not self._navigation_mode_active():

            self.append_console_line(
                self.system_console,
                "[AUTO] Direct-path start cancelled: "
                "autonomous mode is inactive.",
            )

            return

        try:

            # Final waypoint orientation is stored in degrees.
            if self.autonomous_plan_heading_deg is None:
                raise ValueError(
                    "Waypoint final heading is missing."
                )

            goal_heading = math.radians(
                float(self.autonomous_plan_heading_deg)
            )

            if not math.isfinite(goal_heading):
                raise ValueError(
                    "Waypoint final heading is invalid."
                )

            # Load the collision-checked, smoothed A* path.

            accepted = self.autonomous_controller.set_path(
                self.autonomous_world_path,
                goal_heading,
                path_validator=self._validate_controller_path,
                rounded_stops=rounded_stops,
            )

            if not accepted:
                raise ValueError(
                    "Smoothed A* path is empty."
                )

        except Exception as error:

            self.autonomous_controller.stop()

            if self.autonomous_control_timer is not None:
                self.autonomous_control_timer.stop()

            self.autonomous_world_path = []

            if self.map_window is not None:
                self.map_window.clear_autonomous_path()
                self.map_window.show_planning_failed()

            self.append_console_line(
                self.system_console,
                f"[AUTO] DIRECT PATH REJECTED | {error}",
            )

            self.statusBar().showMessage(
                "AUTO PATH FAILED  |  Direct path setup error"
            )

            self._mission_planning_failed()
            return


        # Display the accepted smoothed global path.
        if self.map_window is not None:

            self.map_window.set_autonomous_path(
                self.autonomous_world_path
            )


            self.map_window.show_planning_success()

        self._rrtx_start_session(self.autonomous_world_path)
        if mapping_return:
            if self.mapping_window is not None:
                self.mapping_window.map_view.set_autonomous_path(self.autonomous_world_path)
            self._mapping_recheck_after = None
            self._set_mapping_phase("verifying", "Starting local return planner…")
        else:
            self.autonomous_control_timer.start()
            goal = self._direct_goal or {}
            if goal.get("battery_return") and not goal.get("battery_return_announced"):
                goal["battery_return_announced"] = True
                self.orion_chat_dialog.battery_notice("heading Home")

        self.append_console_line(
            self.system_console,
            (
                "[AUTO] DIRECT PATH READY | "
                f"POINTS={len(self.autonomous_world_path)}"
            ),
        )

        self.statusBar().showMessage(
            (
                "AUTO PATH READY  |  "
                f"{len(self.autonomous_world_path)} "
                "smoothed path points"
            )
        )

        return


    # ============================================================
    # RRTX INCREMENTAL DETOUR COORDINATOR (GUI thread only)
    # ============================================================

    def _rrtx_stop_session(self):
        self.rrtx_session += 1
        process = getattr(self,'rrtx_process',None)
        iq = getattr(self,'rrtx_input_queue',None)
        oq = getattr(self,'rrtx_output_queue',None)
        self.rrtx_process = None
        self.rrtx_input_queue = None
        self.rrtx_output_queue = None
        self._mapping_rrtx_ready = None
        if isinstance(process, MappingPlannerProcess):
            self._retire_mapping_planner(process)
            process, iq, oq = None, None, None
        if process is not None:
            try:
                if iq is not None:
                    iq.put_nowait(None)
            except (queue.Full, OSError, ValueError):
                pass
            try:
                process.join(timeout=.04)
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=.10)
            except Exception:
                pass
        for q in (iq,oq):
            if q is not None:
                try:
                    q.close()
                    q.cancel_join_thread()
                except Exception:
                    pass
        if hasattr(self,'trajectory_manager'):
            self.trajectory_manager.reset()
            self.dynamic_obstacle_tracker.reset()
        self.rrtx_rejoin = None
        self.rrtx_waiting = False
        self.rrtx_no_path = False
        self.rrtx_last_request_scan = -1
        self.rrtx_last_processed_request = -1
        if getattr(self,'map_window',None) is not None:
            self.map_window.clear_rrtx_detour()

    def _rrtx_start_session(self,global_path):
        self._rrtx_stop_session()
        self.trajectory_manager.initialize(global_path)
        self.rrtx_request_id = 0
        self.rrtx_last_seen_scan = -1
        self.rrtx_last_request_time = 0.
        # Multiprocessing uses a single persistent worker process. Qt and
        # UDP command ownership remain entirely in the parent process.
        mapping_return = self._mapping_return_active()
        context = multiprocessing.get_context("spawn") if mapping_return else multiprocessing
        if mapping_return:
            self._mapping_rrtx_ready = context.Event()
        self.rrtx_input_queue = context.Queue(maxsize=2)
        self.rrtx_output_queue = context.Queue(maxsize=2)
        self.rrtx_process = context.Process(
            target=run_rrtx_worker,
            args=(self.rrtx_input_queue, self.rrtx_output_queue,
                  planning_snapshot(self.mapping) if mapping_return else self.mapping),
            kwargs={"ready": self._mapping_rrtx_ready} if mapping_return else {},
            daemon=True)
        try:
            if mapping_return:
                self.rrtx_process = MappingPlannerProcess(
                    self.rrtx_process, self.rrtx_input_queue, self.rrtx_output_queue,
                )
            else:
                self.rrtx_process.start()
        except Exception as exc:
            self.append_console_line(self.system_console,
                                     f'[RRTX] Worker start failed: {exc}')
            self._rrtx_stop_session()
            self.trajectory_manager.initialize(global_path)

    def _rrtx_scan_update(self,world_lidar_updates,scan):
        points=[(float(p['x']),float(p['y'])) for p in world_lidar_updates
                if math.isfinite(float(p['x'])) and math.isfinite(float(p['y']))]
        if not points:
            return
        predicted=self.dynamic_obstacle_tracker.update(points,scan.end_time)
        self.route_safety_gate.update_scan(points,scan.end_time,predicted)
        self.rrtx_last_seen_scan=scan.scan_id

    def _record_navigation_rrtx(self, action, **fields):
        if self._mapping_return_active():
            self._record_mapping_return_event("mapping_return_rrtx", action=action, **fields)
        elif self.current_mode == "AUTONOMOUS" and self._mapping_recorder is not None:
            self._mapping_recorder.record("navigation_rrtx", action=action, **fields)

    def _rrtx_active_check(self, pose, now):
        manager = self.trajectory_manager
        controller = self.autonomous_controller
        current = (pose.x, pose.y)
        active = (manager.remaining_detour(controller.progress)
                  if controller.continuous_mode and not controller.rounded_global and manager.active
                  else controller.path)
        path_error = 0.
        if manager.detour and active:
            _, projection = closest_on_path(current, active)
            path_error = math.dist(current, projection)
        status = self.route_safety_gate.inspect(current, active, controller._command_linear, now)
        return status, path_error

    def _rrtx_submit(self, pose, scan_id, status):
        if (self.rrtx_input_queue is None or self.rrtx_process is None or
                not self.rrtx_process.is_alive() or not self.trajectory_manager.original):
            return
        now = time.monotonic()
        if (scan_id == self.rrtx_last_request_scan or
                now - self.rrtx_last_request_time < RRTX_REQUEST_MIN_INTERVAL_S):
            return
        route = self.trajectory_manager.original
        current = (pose.x, pose.y)
        candidates = local_rejoin_candidates(
            route, current, status.get("blocking_sample"), self.route_safety_gate.tree,
        )
        if not candidates:
            self.rrtx_no_path = True
            return
        self.rrtx_request_id += 1
        msg = dict(
            session=self.rrtx_session, request=self.rrtx_request_id,
            scan_id=scan_id, scan_time=self.route_safety_gate.last_scan_time,
            route_revision=self.trajectory_manager.revision,
            start=current, rejoin_candidates=candidates, global_path=route,
            obstacles=self.route_safety_gate.raw_points,
            predicted=self.route_safety_gate.predicted,
        )
        try:
            self.rrtx_input_queue.put_nowait(msg)
        except queue.Full:
            try:self.rrtx_input_queue.get_nowait()
            except queue.Empty:pass
            try:self.rrtx_input_queue.put_nowait(msg)
            except queue.Full:return
        except (OSError,ValueError):
            return
        self.rrtx_last_request_time=now
        self.rrtx_last_request_scan=scan_id
        self._record_navigation_rrtx(
            "requested", request_id=self.rrtx_request_id, scan_id=scan_id,
            route_revision=self.trajectory_manager.revision,
            obstacle_source=status.get("obstacle_source"),
            blocking_point=status.get("blocking_point"), rejoin_candidates=candidates,
        )

    def _rrtx_poll_result(self,pose):
        if self.rrtx_output_queue is None:
            return
        result=None
        while True:
            try:latest=self.rrtx_output_queue.get_nowait()
            except queue.Empty:break
            except (OSError,ValueError):return
            if latest.get('session')==self.rrtx_session:
                result=latest
        if not result:return
        request=result['request']
        manager = self.trajectory_manager
        if (result.get("route_revision") != manager.revision
            or request<=self.rrtx_last_processed_request or
            request<self.rrtx_request_id-2 or
            time.monotonic()-result['scan_time']>RRTX_SCAN_TIMEOUT_S):
            return
        self.rrtx_last_processed_request=request
        now = time.monotonic()
        stamp = self.navigation.last_update_timestamp
        if stamp is None or stamp > now + .15 or now - stamp > .65:
            return
        if self.autonomous_controller.get_state() in ("FINAL_TURN", "GOAL"):
            return
        status, path_error = self._rrtx_active_check(pose, now)
        off_path = path_error > .075
        if status["reason"] in ("STALE_OR_EMPTY_LIDAR", "INVALID_PATH_OR_POSE"):
            return
        if status["status"] == "CLEAR" and not off_path:
            return  # A new candidate cannot replace a usable route.
        replacing = bool(manager.detour)
        if replacing and manager.blocked_scans < RRTX_CLEAR_CONFIRM_SCANS:
            return
        path=result.get('path')
        if not path:
            self.rrtx_no_path=True
            self._record_navigation_rrtx(
                "no_path", request_id=request, scan_id=result["scan_id"],
                error=result.get("error"),
            )
            if result.get('error'):
                self.append_console_line(self.system_console,
                                        '[RRTX] Worker error: '+result['error'])
            return
        # Do not splice a stale planner start into the controller. In
        # particular, a 9 cm unvalidated connector is a large fraction of
        # our 10.5 cm collision clearance.
        if math.dist(path[0],(pose.x,pose.y))>.045:
            return
        rejoin = result.get("rejoin") or path[-1]
        _, projection = closest_on_path(rejoin, manager.original)
        if (projection is None or math.dist(rejoin, projection) > .02
                or math.dist(path[-1], rejoin) > .06):
            return
        # Local safety gate checks an executable immediate corridor against
        # the newest measurement; worker performs full static+dynamic validation.
        current = (pose.x, pose.y)
        executable = result.get("executable")
        if not executable:
            return
        # The worker validates from the request pose. Verify the short
        # connector as well when the robot has moved since that request.
        if math.dist(current, executable[0]) > 1e-6:
            checker = PathSmoother(self.mapping)
            if not checker._line_is_safe(*current, *executable[0]):
                return
            executable = [current, *executable]
        safety = self.route_safety_gate.inspect(current, executable)
        if safety["status"] != "CLEAR":
            return
        goal_heading = math.radians(self.autonomous_plan_heading_deg)
        complete = manager.adopt_detour(
            path, rejoin, request, executable=executable,
            apply=lambda route: self.autonomous_controller.adopt_continuous_path(route, goal_heading),
        )
        if complete is None:
            return
        self._record_navigation_rrtx(
            "replaced" if replacing else "accepted", request_id=request,
            scan_id=result["scan_id"], route_revision=manager.revision, path=complete,
            reason="DETOUR_OFF_PATH" if off_path else status["reason"],
            obstacle_source=status.get("obstacle_source"), rejoin=rejoin,
        )
        self.rrtx_rejoin = rejoin
        self.rrtx_waiting=False
        self.rrtx_no_path=False
        self.autonomous_controller.set_speed_limit(AUTONOMOUS_MAX_LINEAR_VELOCITY)
        view = self._navigation_view()
        if view is not None:
            view.set_rrtx_detour(complete)
        self.append_console_line(self.system_console,
            f"[RRTX] DETOUR ACCEPTED | rev={self.trajectory_manager.revision} "
            f"| points={len(path)} | {result['elapsed_ms']:.1f}ms "
            f"| reused={result['reused_vertices']} vertices | "
            f"repairs={result['repairs']}")

    def _rrtx_control_decision(self, pose):
        manager = self.trajectory_manager
        if not manager.original:
            return None
        now = time.monotonic()
        stamp = self.navigation.last_update_timestamp
        if stamp is None or stamp > now + .15 or now - stamp > .65:
            manager.reset_safety_evidence()
            self.rrtx_waiting = True
            manager.state = "CONTROLLED_BRAKE"
            self._record_mapping_return_safety("STOP", "STALE_TELEMETRY")
            return "STOP"

        controller = self.autonomous_controller
        current = (pose.x, pose.y)
        if controller.get_state() in ("FINAL_TURN", "GOAL"):
            gate = self.route_safety_gate
            if (gate.last_scan_time is None or now - gate.last_scan_time > RRTX_SCAN_TIMEOUT_S
                    or gate.tree is None):
                self._record_mapping_return_safety("STOP", "STALE_OR_EMPTY_LIDAR")
                return "STOP"
            nearest = gate.tree.query(current)[0]
            from config import ROBOT_COLLISION_CLEARANCE_M
            if nearest < ROBOT_COLLISION_CLEARANCE_M:
                self._record_mapping_return_safety("STOP", "FINAL_TURN_CLEARANCE", nearest)
                return "STOP"
            self._record_mapping_return_safety("CLEAR", "FINAL_TURN_CLEAR")
            return None

        status, path_error = self._rrtx_active_check(pose, now)
        off_path = path_error > .075
        if status["reason"] in ("STALE_OR_EMPTY_LIDAR", "INVALID_PATH_OR_POSE"):
            manager.reset_safety_evidence()
            self.rrtx_waiting = True
            manager.state = "CONTROLLED_BRAKE"
            self._record_mapping_return_safety("STOP", status["reason"])
            return "STOP"

        blocked = status["status"] != "CLEAR" or off_path
        previous_blocked = manager.blocked_scans
        manager.observe_safety(self.rrtx_last_seen_scan, blocked)
        if not blocked:
            if self.rrtx_waiting and manager.clear_scans < RRTX_CLEAR_CONFIRM_SCANS:
                self._record_mapping_return_safety("STOP", "WAITING_FOR_CLEAR_SCANS")
                return "STOP"
            self.rrtx_waiting = False
            self.rrtx_no_path = False
            if manager.finish_detour(controller.progress):
                self.rrtx_rejoin = None
                view = self._navigation_view()
                if view is not None:
                    view.clear_rrtx_detour()
                self._record_navigation_rrtx("rejoined", route_revision=manager.revision)
            elif not manager.detour:
                manager.state = "GLOBAL_FOLLOW"
            controller.set_speed_limit(AUTONOMOUS_MAX_LINEAR_VELOCITY)
            self._record_mapping_return_safety("CLEAR", status["reason"])
            return None

        reason = "DETOUR_OFF_PATH" if off_path else status["reason"]
        confirmed = manager.blocked_scans >= RRTX_CLEAR_CONFIRM_SCANS
        if manager.detour and previous_blocked < RRTX_CLEAR_CONFIRM_SCANS and confirmed:
            self._record_navigation_rrtx(
                "committed_route_blocked", scan_id=self.rrtx_last_seen_scan,
                route_revision=manager.revision, reason=reason,
            )
        if not manager.detour or confirmed:
            self._rrtx_submit(pose, self.rrtx_last_seen_scan, status)

        # Brake on the first unsafe observation. Only route replacement is
        # gated by repeated scans, so a flicker cannot switch detour sides.
        hard_off_path = path_error > .105
        if status["status"] == "STOP" or hard_off_path:
            self.rrtx_waiting = True
        if self.rrtx_waiting:
            manager.state = "WAIT_FOR_CLEAR_PATH"
            self._record_mapping_return_safety("STOP", reason, status["distance"])
            return "STOP"
        controller.set_speed_limit(.015 if off_path else .025)
        manager.state = "DETOUR_REPAIR" if manager.detour else "SLOW_AND_PLAN"
        self._record_mapping_return_safety("SLOW", reason, status["distance"])
        return None

    def update_manual_control(self):
        phone_velocity = self.phone_manual_drive.tick()

        if self.manual_controller is None:
            return

        if self.current_mode not in (
            "MANUAL",
            "MAPPING",
        ):
            return

        # Disabling ManualController clears keys but its update still sends
        # periodic zero packets. Yield command ownership for the entire return.
        if self._mapping_return_active():
            return

        if phone_velocity is None:
            phone_velocity = self.manual_controller.update()
        linear, angular = phone_velocity

        if linear != 0.0 or angular != 0.0:

            self.statusBar().showMessage(
                f"MANUAL CONTROL  |  "
                f"Linear {linear:+.3f} m/s  |  "
                f"Angular {angular:+.3f} rad/s"
            )

    # ============================================================
    # AUTONOMOUS CONTROL UPDATE
    # ============================================================

    def _replan_rounded_route(self, reason, diagnostics):
        """Stop now and retry the same goal with the legacy follower once."""
        if (self.current_mode != "AUTONOMOUS"
                or not diagnostics.get("rounded_route_replan")):
            return False
        try:
            if not self.communication.stop():
                return False
        except Exception:
            return False
        self._record_navigation_rrtx(
            "rounded_route_replan", reason=reason,
            path_error_m=diagnostics.get("path_error"),
            goal=(self.autonomous_goal_x, self.autonomous_goal_y),
        )
        if not self.plan_autonomous_waypoint(
            self.autonomous_goal_x, self.autonomous_goal_y,
            dynamic_obstacle_points=self.autonomous_dynamic_obstacle_points,
            goal_heading_deg=self.autonomous_plan_heading_deg,
            round_corners=False,
        ):
            return False
        self.statusBar().showMessage("AUTO PATH  |  Replanning with stop-and-turn corners…")
        return True

    def update_autonomous_control(
        self,
    ):
        """
        Execute one autonomous controller update.

        Direct collision-checked global polyline following.

        The local costmap remains active as an environment
        representation but does not directly control velocity.
        """

        # ========================================================
        # 1. AUTONOMOUS MODE CHECK
        # ========================================================

        mapping_return = self._mapping_return_active()
        if not self._navigation_mode_active():
            self._stop_global_navigation()
            return

        # ========================================================
        # 2. NEVER DRIVE WHILE GLOBAL PLANNING IS ACTIVE
        # ========================================================

        if self.planning_active or (mapping_return and self._mapping_phase != "returning"):

            try:
                self.communication.stop()
            except Exception:
                pass

            return

        # ========================================================
        # 3. COMMUNICATION MUST EXIST
        # ========================================================

        if (self.communication is None or not self.communication.is_connected()
                or not self._navigation_pose_available()):
            self._stop_global_navigation(cancel_planning=True)
            reason = (self._mapping_return_problem() if mapping_return
                      else "Telemetry or localization unavailable")
            self._report_autonomous_stop(reason)
            return

        # ========================================================
        # 4. ACTIVE GLOBAL NAVIGATION DATA MUST EXIST
        # ========================================================

        if not self.autonomous_world_path:
            self._stop_global_navigation()
            if mapping_return or self._direct_goal is not None:
                self._report_autonomous_stop('No active navigation path')
            return

        # ========================================================
        # 5. READ CURRENT ROBOT POSE
        # ========================================================

        try:
            current_pose = (
                self.get_visualization_pose()
            )

            # ========================================================
            # 6. AUTONOMOUS CONTROLLER
            # ========================================================
            #
            # Follow the accepted smoothed global path directly.
            # ========================================================

            self._rrtx_poll_result(current_pose)
            rrtx_control = self._rrtx_control_decision(current_pose)
            if mapping_return:
                if rrtx_control == "STOP":
                    now = time.monotonic()
                    if self._mapping_blocked_since is None:
                        self._mapping_blocked_since = now
                    elif now - self._mapping_blocked_since >= 5.0:
                        self._pause_mapping_return("Return blocked · no clear route")
                        return
                    message = "Stopped · checking return route"
                else:
                    self._mapping_blocked_since = None
                    message = ("Aligning at Home…" if self.autonomous_controller.get_state()
                               == "FINAL_TURN" else "Returning to start…")
                if message != self._mapping_message:
                    self._set_mapping_phase("returning", message)
            if rrtx_control == 'STOP':
                self.autonomous_controller._command_linear = 0.0
                self.autonomous_controller._command_angular = 0.0
                linear_velocity, angular_velocity = 0.0, 0.0
            else:
                linear_velocity, angular_velocity = self.autonomous_controller.update(
                    current_pose.x, current_pose.y, current_pose.theta)
        except Exception as exc:
            self._stop_global_navigation()
            self._report_autonomous_stop(f"Controller error: {exc}")
            return

        if self.autonomous_controller.get_state() == "FAULT":
            reason = self.autonomous_controller.last_error
            if self._replan_rounded_route(reason, self.autonomous_controller.diagnostics):
                return
            self._stop_global_navigation()
            self._report_autonomous_stop(reason)
            return

        if ((not self.autonomous_controller.continuous_mode
             or self.autonomous_controller.rounded_global)
                and self.autonomous_world_path != self.autonomous_controller.path):
            self.autonomous_world_path = list(self.autonomous_controller.path)
            if mapping_return and self.mapping_window is not None:
                self.mapping_window.map_view.set_autonomous_path(self.autonomous_world_path)
            elif self.map_window is not None:
                self.map_window.set_autonomous_path(self.autonomous_world_path)
            message = "[AUTO] Initial-turn start adjusted; map clearance revalidated"
            print(message)
            self.append_console_line(self.system_console, message)

        state = self.autonomous_controller.get_state()
        now = time.monotonic()
        if (state != getattr(self, "_auto_last_logged_state", None)
                or self.autonomous_controller.diagnostics.get("dt", 0.0) > 0.25
                or now - getattr(self, "_auto_last_log_time", 0.0) >= 1.0):
            self._auto_last_logged_state = state
            self._auto_last_log_time = now
            detail = self.autonomous_controller.diagnostics
            limiter = 'LIDAR_STOP' if rrtx_control == 'STOP' else detail.get('speed_limit_reason', state)
            message = (
                f"[AUTO CONTROL] STATE={state} | "
                f"DT={detail.get('dt', 0.0):.3f}s | "
                f"HEADING_ERR={math.degrees(detail.get('heading_error', 0.0)):+.2f}deg | "
                f"PATH_ERR={detail.get('path_error', 0.0):.3f}m | "
                f"TURN_PHASE={detail.get('turn_phase', 'TRACK')} | "
                f"YAW_RATE={math.degrees(detail.get('yaw_rate', 0.0)):+.2f}deg/s | "
                f"CMD_V={linear_velocity:+.3f} CMD_W={angular_velocity:+.3f} | "
                f"LIMIT={limiter} | "
                f"POSE=({current_pose.x:+.3f},{current_pose.y:+.3f},"
                f"{math.degrees(current_pose.theta):+.2f}deg)"
            )
            print(message)
            self.append_console_line(self.system_console, message)
            self._record_navigation_rrtx(
                'speed_limit', controller_state=state, limiter=limiter,
                linear_m_s=linear_velocity, angular_rad_s=angular_velocity,
                path_error_m=detail.get('path_error'), curvature=detail.get('curvature'),
            )

        # ========================================================
        # 7. GOAL REACHED
        # ========================================================

        if self.autonomous_controller.is_finished():
            if mapping_return:
                if self._mapping_at_home(current_pose):
                    self._finish_mapping("At Home · ready to save")
                else:
                    self._pause_mapping_return("Return ended outside Home position or heading tolerance")
                return
            if self._direct_goal is not None and not self.home_navigation_active:
                name = self._direct_goal['name']
                voice = self._direct_goal.get("voice")
                battery_return = self._direct_goal.get("battery_return")
                if voice and not battery_return and self.orion_chat_dialog.tasks.active:
                    self.orion_chat_dialog.tasks.reached()
                else:
                    self.set_manual_mode()
                if battery_return:
                    self.orion_chat_dialog.battery_notice("arrived Home")
                self.append_console_line(self.system_console,
                    f'[DESTINATION] Reached {name} | '
                    f'X={current_pose.x:+.3f} Y={current_pose.y:+.3f}')
                self.statusBar().showMessage(
                    f'DESTINATION REACHED  |  {name}  |  Awaiting next command'
                )
                return
            if self.mission_manager.state == 'NAVIGATING' and not self.home_navigation_active:
                result = self.mission_manager.reached()
                if self.communication is not None:
                    self.communication.stop()
                self._stop_global_navigation(cancel_planning=True)
                if result and result[0] == 'waiting':
                    self.append_console_line(self.system_console,
                        f'[MISSION] Waypoint reached; waiting {result[1]} seconds')
                    self.statusBar().showMessage(f'MISSION  |  Stop {result[1]} seconds')
                else:
                    epoch = self.phone_map_feed.motion_epoch
                    QTimer.singleShot(0, lambda: self._mission_dispatch(result)
                                      if self.phone_map_feed.motion_epoch == epoch else None)
                return
            self._auto_was_home = self.home_navigation_active
            if self.home_navigation_active:
                self._finish_home_navigation(True)
            self._rrtx_stop_session()

            try:
                self.communication.stop()
            except Exception:
                pass

            if self.autonomous_control_timer is not None:

                self.autonomous_control_timer.stop()

            self.autonomous_world_path = []

            if self.map_window is not None:

                self.map_window.clear_autonomous_path()

            self.autonomous_button.setObjectName(
                "AutonomousReadyButton"
            )

            self.autonomous_button.style().unpolish(
                self.autonomous_button
            )

            self.autonomous_button.style().polish(
                self.autonomous_button
            )

            self.autonomous_button.update()

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] GOAL REACHED | "
                    f"X={current_pose.x:+.3f} | "
                    f"Y={current_pose.y:+.3f}"
                ),
            )

            self.statusBar().showMessage(
                "HOME REACHED  |  Mission stopped" if self.home_waypoint is not None
                and getattr(self, "_auto_was_home", False)
                else "AUTONOMOUS  |  Goal reached"
            )
            self._auto_was_home = False
            self.update_waypoint_button_state()
            return

        # ========================================================
        # 8. SEND VELOCITY COMMAND
        # ========================================================

        try:
            success = self.communication.send_velocity(linear_velocity, angular_velocity)
        except Exception:
            success = False

        # ========================================================
        # 9. COMMUNICATION FAILURE
        # ========================================================

        if not success:

            self._stop_global_navigation()
            self._report_autonomous_stop("Velocity command failed")

            try:
                self.communication.stop()
            except Exception:
                pass

            if self.autonomous_control_timer is not None:
                self.autonomous_control_timer.stop()

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] VELOCITY COMMAND FAILED | "
                    "Autonomous control stopped."
                ),
            )

            self.statusBar().showMessage(
                "AUTONOMOUS FAILED  |  Velocity command failed"
            )

            return

        if mapping_return:
            self._record_mapping_return_event(
                "mapping_return_command", source="autonomous",
                linear_m_s=linear_velocity, angular_rad_s=angular_velocity,
                controller_state=state, safety_stop=rrtx_control == "STOP",
            )

        self.autonomous_controller._command_linear = linear_velocity
        self.autonomous_controller._command_angular = angular_velocity
        if rrtx_control == "STOP" and self.trajectory_manager.state == "WAIT_FOR_CLEAR_PATH":
            message = ("No safe detour found" if self.rrtx_no_path
                       else "Waiting for a clear route")
            self.statusBar().showMessage(f"AUTONOMOUS  |  {message}")
            return

        # ========================================================
        # 10. CONTROL STATUS
        # ========================================================

        self.statusBar().showMessage(
            (
                "AUTONOMOUS  |  "
                f"V={linear_velocity:+.3f} m/s  |  "
                f"W={angular_velocity:+.3f} rad/s  |  "
                f"STATE="
                f"{self.autonomous_controller.get_state()}"
            )
        )
        
    # ========================================================
    # CONNECTION COLOR REFRESH
    # ========================================================

    def refresh_connection_colors(self):

        for widget in (
            self.connection_status,
            self.robot_connection_value,
        ):

            widget.style().unpolish(widget)
            widget.style().polish(widget)
            widget.update()


    # ========================================================
    # CONSOLE BATCH APPEND
    # ========================================================

    def append_console_batch(
        self,
        console,
        lines,
        auto_scroll=True,
    ):

        if not lines:

            return

        scrollbar = console.verticalScrollBar()

        was_at_bottom = (
            scrollbar.value()
            >= scrollbar.maximum() - 3
        )

        console.appendPlainText(
            "\n".join(lines)
        )

        if auto_scroll and was_at_bottom:

            key = self.console_key_from_widget(
                console
            )

            if key is not None:
                self.scroll_console_views(key)


    # ========================================================
    # ROBOT NETWORK SETTINGS
    # ========================================================

    @staticmethod
    def _validated_robot_ip(value):
        """Return a canonical unicast IPv4 address, or None."""
        try:
            address = ipaddress.IPv4Address(str(value).strip())
        except (ValueError, TypeError, ipaddress.AddressValueError):
            return None

        if address.is_multicast or address.is_unspecified or address.is_loopback:
            return None
        if str(address) == "255.255.255.255":
            return None
        return str(address)

    def _change_robot_target(self, new_ip):
        """Stop current navigation and retire the old target before switching."""
        if self.communication is None:
            return

        if self.communication.esp32_ip == new_ip:
            return

        # Retargeting during a mission must never continue the old motion.
        self._cancel_mission()
        self.home_navigation_active = False
        self.home_navigation_requested = False
        self.autonomous_control_timer.stop()
        self.autonomous_controller.stop()

        # Existing disconnect routine stops navigation and sends zero velocity
        # to the OLD IP before the socket is closed.
        self.disconnect_robot()
        self.communication.set_target_ip(new_ip)

        self.current_mode = "MANUAL"
        self._close_manual_mapping()
        self.map_manager.stop_mapping()
        self.manual_button.setChecked(True)
        self.mapping_button.setChecked(False)
        self.autonomous_button.setChecked(False)
        self.robot_mode_value.setText("MANUAL")
        self.connection_status.setText("●  DISCONNECTED")
        self.connection_status.setProperty("connected", False)
        self.robot_connection_value.setText("DISCONNECTED")
        self.robot_connection_value.setProperty("connected", False)
        self.refresh_connection_colors()

    def open_network_setup(self):
        if self.network_setup_dialog is None:
            self.network_setup_dialog = NetworkSetupDialog(self)
        self.network_setup_dialog.show_settings()

    def open_orion_chat(self):
        self.orion_chat_dialog.show()
        self.orion_chat_dialog.raise_()
        self.orion_chat_dialog.activateWindow()
        self.orion_chat_dialog.message_input.setFocus()

    def _refresh_network_header(self):
        self.main_ip_value.setText(self.saved_robot_ip or "Not set")
        self.xiao_ip_value.setText(self.saved_xiao_ip or "Not set")

    def _apply_network_settings(self, robot_ip, xiao_ip):
        main_changed = robot_ip != self.saved_robot_ip
        if main_changed:
            self._change_robot_target(robot_ip)

        self.saved_robot_ip = robot_ip
        self.saved_xiao_ip = xiao_ip
        for key, address in (
            ("network/esp32_ip", robot_ip),
            ("network/xiao_ip", xiao_ip),
        ):
            if address:
                self.network_settings.setValue(key, address)
            else:
                self.network_settings.remove(key)
        self.network_settings.sync()
        self._refresh_network_header()

        if not robot_ip and not xiao_ip:
            message = "SAVED IP ADDRESSES CLEARED"
        elif main_changed and robot_ip:
            message = "IP ADDRESSES SAVED  |  Click CONNECT ROBOT"
        else:
            message = "IP ADDRESSES SAVED"
        self.statusBar().showMessage(message)
        self.append_console_line(
            self.system_console,
            f"[COMM] Main ESP IP: {self.main_ip_value.text()}  |  "
            f"XIAO IP: {self.xiao_ip_value.text()}"
        )

    # ========================================================
    # CONNECTION CONTROL
    # ========================================================

    def connect_robot(self):

        if not self.saved_robot_ip:
            self.statusBar().showMessage("ENTER AND SAVE THE MAIN ESP IP IN SETUP")
            self.append_console_line(
                self.system_console,
                "[COMM] Open Setup and save the main ESP IP shown on the OLED."
            )
            self.open_network_setup()
            return

        if self.communication is None:

            self.initialize_communication()

            if self.communication is not None:
                self.manual_controller = ManualController(
                    self.communication
                )

            return

        try:

            if self.communication.socket is None:
                self.communication.create_socket()

            if not self.communication.receiver_running:
                self.communication.start_receiver()

                self.append_console_line(
                    self.system_console,
                    "[COMM] UDP receiver started."
                )

            # Re-send the handshake. This is required when the
            # ESP32 was started after Orion-Nav V2.
            success = self.communication.connect()

        except Exception as error:

            success = False

            self.append_console_line(
                self.system_console,
                f"[COMM] ERROR: {error}"
            )

        if success:

            # A target change / disconnect disables manual control. Restore it
            # only after an explicit Connect in MANUAL mode, with no held keys.
            if self.current_mode == "MANUAL" and self.manual_controller is not None:
                self.manual_controller.clear_keys()
                self.manual_controller.enable()

            self.statusBar().showMessage(
                "CONNECT REQUEST SENT  |  WAITING FOR ESP32 TELEMETRY..."
            )

            self.append_console_line(
                self.system_console,
                "[COMM] Connection handshake sent."
            )

        else:

            self.statusBar().showMessage(
                "CONNECT REQUEST FAILED"
            )

            self.append_console_line(
                self.system_console,
                "[COMM] ERROR: connection handshake failed."
            )

    def disconnect_robot(self):
        self.phone_manual_drive.cancel(inhibit=True)
        self.orion_chat_dialog.pending_notice = None
        self.orion_chat_dialog.voice_driving.setChecked(False)

        if self.current_mode == "MAPPING" and self._mapping_phase in (
            "mapping", "stopping", "planning", "verifying", "returning",
        ):
            self._pause_mapping_return("Robot disconnected")
        self._cancel_saved_localization()
        self.update_waypoint_button_state()
        self._stop_global_navigation(cancel_planning=True)
        if self.communication is None:
            return

        if self.manual_controller is not None:
            self.manual_controller.disable()

        try:
            # Stop the robot before closing communication.
            self.communication.stop()

        except Exception:
            pass

        self.communication.close()

        self.connection_status.setText(
            "●  DISCONNECTED"
        )
        self.connection_status.setProperty(
            "connected",
            False,
        )

        self.robot_connection_value.setText(
            "DISCONNECTED"
        )
        self.robot_connection_value.setProperty(
            "connected",
            False,
        )

        self.robot_battery_value.setText(
            "-- V"
        )

        self.robot_encoders_value.setText(
            "WAITING"
        )

        self.robot_imu_value.setText(
            "WAITING"
        )

        self.robot_lidar_value.setText(
            "OFFLINE"
        )

        self.refresh_connection_colors()

        self.statusBar().showMessage(
            "DISCONNECTED  |  ESP32 communication closed"
        )

        self.append_console_line(
            self.system_console,
            "[COMM] Robot disconnected."
        )


    # ========================================================
    # UI HELPERS
    # ========================================================

    def create_mode_button(
        self,
        text,
        active=False,
    ):

        button = QPushButton(text)
        button.setMinimumHeight(38)
        button.setCheckable(True)

        if active:
            button.setChecked(True)
            button.setObjectName("ActiveModeButton")
        else:
            button.setObjectName("ModeButton")

        return button

    def create_action_button(
        self,
        text,
        danger=False,
    ):

        button = QPushButton(text)
        button.setMinimumHeight(34)

        if danger:
            button.setObjectName("DangerButton")
        else:
            button.setObjectName("ActionButton")

        return button

    def create_small_button(self, text):

        button = QPushButton(text)
        button.setFixedHeight(30)
        button.setMinimumWidth(48)
        button.setObjectName("SmallButton")

        return button

    def add_separator(self, layout):

        separator = QFrame()
        separator.setFrameShape(QFrame.HLine)
        separator.setObjectName("Separator")

        layout.addWidget(separator)

    def add_value(
        self,
        layout,
        name,
        value,
    ):

        frame = QFrame()
        frame.setObjectName("ValueFrame")

        frame_layout = QVBoxLayout(frame)
        frame_layout.setContentsMargins(
            8,
            6,
            8,
            6,
        )
        frame_layout.setSpacing(1)

        name_label = QLabel(name)
        name_label.setObjectName("ValueName")

        value_label = QLabel(value)
        value_label.setObjectName("ValueText")

        frame_layout.addWidget(name_label)
        frame_layout.addWidget(value_label)

        layout.addWidget(frame)

        return value_label

    def make_metric_card(
        self,
        title,
        value,
    ):

        frame = QFrame()
        frame.setObjectName("MetricCard")

        layout = QVBoxLayout(frame)
        layout.setContentsMargins(12, 7, 12, 7)
        layout.setSpacing(1)

        title_label = QLabel(title)
        title_label.setObjectName("MetricTitle")

        value_label = QLabel(value)
        value_label.setObjectName("MetricValue")

        layout.addWidget(title_label)
        layout.addWidget(value_label)

        return frame

    # ========================================================
    # ACTIONS
    # ========================================================

    def emergency_stop(self):
        self.phone_manual_drive.cancel(inhibit=True)
        self.phone_map_feed.motion_epoch += 1
        # A Stop suppresses a low-battery restart until voltage recovers.
        self.battery_return.triggered = True
        self.orion_chat_dialog.pending_notice = None
        self.orion_chat_dialog.pending_battery_notice = None
        if self.current_mode == "MAPPING" and self._mapping_phase != "ready":
            self._pause_mapping_return("Emergency stop · robot stopped")
        self._cancel_mission()
        self.orion_chat_dialog.voice_driving.setChecked(False)
        self.home_navigation_active = False
        self.home_navigation_requested = False
        self.update_waypoint_button_state()

        # ====================================================
        # STOP AUTONOMOUS CONTROL LOOP
        # ====================================================

        self._stop_global_navigation(cancel_planning=True)
        if self.autonomous_control_timer is not None:

            self.autonomous_control_timer.stop()

        # ====================================================
        # STOP AUTONOMOUS CONTROLLER
        # ====================================================

        self.autonomous_controller.stop()

        # ====================================================
        # SEND ZERO VELOCITY TO ESP32
        # ====================================================

        if self.communication is not None:

            try:

                success = (
                    self.communication.stop()
                )

            except Exception:

                success = False

        else:

            success = False

        # ====================================================
        # REPORT RESULT
        # ====================================================

        if success:

            self.statusBar().showMessage(
                "EMERGENCY STOP SENT"
            )

            self.append_console_line(
                self.system_console,
                "[CONTROL] Emergency stop sent to ESP32."
            )

        else:

            self.statusBar().showMessage(
                "EMERGENCY STOP SEND FAILED"
            )

            self.append_console_line(
                self.system_console,
                "[CONTROL] ERROR: emergency stop send failed."
            )

        return success

    def closeEvent(self, event):
        self._workspace_shutdown = True
        self._cancel_saved_localization()
        self._close_manual_mapping()
        self._stop_global_navigation(cancel_planning=True)

        if self.mapping_window is not None:

            self._dispose_workspace_window("mapping")

        if self.map_window is not None:

            self._dispose_workspace_window("saved")

        if self.manual_controller is not None:
            self.manual_controller.disable()

        if self.communication is not None:

            try:
                self.communication.stop()
            except Exception:
                pass

            self.communication.close()

        if self._mapping_recorder is not None:
            self._mapping_recorder.close(wait=True)

        if self.orion_chat_dialog is not None:
            self.orion_chat_dialog.shutdown()

        event.accept()

    # ========================================================
    # THEME
    # ========================================================

    def apply_theme(self):

        self.setStyleSheet(
            """
            /* ==================================================
               ORION-NAV V2
               Professional engineering / CAD-style theme
               ================================================== */

            QMainWindow {
                background: #0c1725;
                color: #e1effb;
            }

            QWidget#CentralWidget {
                background: #0c1725;
                color: #e1effb;
            }

            QWidget {
                font-family: "Segoe UI";
                font-size: 12px;
                color: #e1effb;
            }

            /* ==================================================
               MENU BAR
               ================================================== */

            QMenuBar {
                background: #122232;
                color: #dceaf7;
                border-bottom: 1px solid #2b4357;
                padding: 3px 4px;
            }

            QMenuBar::item {
                background: transparent;
                padding: 6px 11px;
                border-radius: 3px;
            }

            QMenuBar::item:selected {
                background: #24394b;
            }

            QMenu {
                background: #122232;
                color: #e1effb;
                border: 1px solid #35556d;
                padding: 4px;
            }

            QMenu::item {
                padding: 7px 28px 7px 12px;
                border-radius: 3px;
            }

            QMenu::item:selected {
                background: #274056;
            }

            QMenu::separator {
                height: 1px;
                background: #2c485e;
                margin: 5px 8px;
            }

            /* ==================================================
               HEADER
               ================================================== */

            QFrame#HeaderPanel {
                background: #122232;
                border: 1px solid #2b4357;
                border-radius: 6px;
            }

            QLabel#ApplicationTitle {
                color: #f1f3f5;
                font-size: 22px;
                font-weight: 700;
                letter-spacing: 1px;
            }

            QLabel#VersionBadge {
                background: #1b3043;
                color: #92d6ff;
                border: 1px solid #41627c;
                border-radius: 4px;
                padding: 3px 7px;
                font-size: 10px;
                font-weight: 700;
            }

            QLabel#ApplicationSubtitle {
                color: #95afc4;
                font-size: 10px;
                letter-spacing: 1px;
            }

            QLabel#RobotIpLabel {
                color: #8995a6;
                font-size: 10px;
                font-weight: 700;
                letter-spacing: 0.6px;
            }

            QLineEdit#RobotIpInput {
                background: #0e1c2c;
                color: #e3f1fb;
                border: 1px solid #395a73;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 11px;
                font-weight: 600;
                selection-background-color: #4da3ff;
            }

            QLineEdit#RobotIpInput:focus {
                border: 1px solid #61b8ff;
            }

            QPushButton#NetworkSaveButton,
            QPushButton#NetworkResetButton {
                border-radius: 5px;
                font-size: 10px;
                font-weight: 700;
                padding: 0;
            }

            QPushButton#NetworkSaveButton {
                background: #176eae;
                border: 1px solid #348dd0;
                color: #f4f7ff;
            }

            QPushButton#NetworkSaveButton:hover {
                background: #1888cc;
            }

            QPushButton#NetworkResetButton {
                background: #24394b;
                border: 1px solid #47657b;
                color: #d4dce7;
            }

            QPushButton#NetworkResetButton:hover {
                background: #2c4b61;
                border-color: #8295b2;
            }

            QLabel#ConnectionStatus {
                color: #91a9bc;
                font-size: 11px;
                font-weight: 700;
            }

            QLabel#ConnectionStatus[connected="true"] {
                color: #44d7a8;
            }

            QLabel#ValueText[connected="true"] {
                color: #44d7a8;
            }

            /* ==================================================
               PANELS
               ================================================== */

            QFrame#SidePanel {
                background: #142434;
                border: 1px solid #2b4357;
                border-radius: 6px;
            }

            QLabel#DestinationCommandLabel {
                color: #92a1b4;
                font-size: 10px;
                font-weight: 700;
                letter-spacing: 0.5px;
            }

            QLineEdit#DestinationCommandInput {
                background: #0e1c2c;
                color: #e3f1fb;
                border: 1px solid #395a73;
                border-radius: 5px;
                padding: 5px 10px;
                font-size: 11px;
                selection-background-color: #4da3ff;
            }

            QLineEdit#DestinationCommandInput:focus {
                border-color: #61b8ff;
            }

            QPushButton#DestinationGoButton {
                background: #176eae;
                color: #ffffff;
                border: 1px solid #348dd0;
                border-radius: 5px;
                font-size: 11px;
                font-weight: 700;
            }

            QPushButton#DestinationGoButton:hover {
                background: #1888cc;
            }

            QFrame#WorkspacePanel {
                background: #142434;
                border: 1px solid #2b4357;
                border-radius: 6px;
            }

            QLabel#SectionTitle {
                color: #e5f2fd;
                font-size: 11px;
                font-weight: 700;
                letter-spacing: 1px;
                padding-bottom: 2px;
            }

            QLabel#PanelInfo {
                color: #738fa7;
                font-size: 10px;
            }

            QLabel#HelpText {
                color: #91abc1;
                font-size: 10px;
                line-height: 1.4;
                padding-top: 4px;
            }

            /* ==================================================
               MODE BUTTONS
               ================================================== */

            QPushButton#ModeButton {
                background: #1b3043;
                border: 1px solid #2c485e;
                border-radius: 4px;
                color: #b6ccdf;
                font-weight: 600;
                text-align: left;
                padding-left: 12px;
            }

            QPushButton#ModeButton:hover {
                background: #254054;
                border-color: #456780;
            }

            QPushButton#ActiveModeButton {
                background: #4da3ff;
                border: 1px solid #67b8ff;
                border-radius: 4px;
                color: white;
                font-weight: 700;
                text-align: left;
                padding-left: 12px;
            }

            QPushButton#ActiveModeButton:hover {
                background: #6ab9ff;
            }

            /*  ==================================================
                AUTONOMOUS BUTTON STATES
                ================================================== */

            QPushButton#AutonomousReadyButton {
                background: #288bd4;
                border: 1px solid #288bd4;
                border-radius: 4px;
                color: white;
                font-weight: 700;
                text-align: left;
                padding-left: 12px;
            }

            QPushButton#AutonomousReadyButton:hover {
                background: #47a9ec;
                border-color: #47a9ec;
            }

            QPushButton#AutonomousActiveButton {
                background: #2FF964;
                border: 1px solid #2FF964;
                border-radius: 4px;
                color: #101510;
                font-weight: 700;
                text-align: left;
                padding-left: 12px;
            }

            QPushButton#AutonomousActiveButton:hover {
                background: #56e9aa;
                border-color: #56e9aa;
            }

            /* ==================================================
               ACTION BUTTONS
               ================================================== */

            QPushButton#ActionButton {
                background: #1b3043;
                border: 1px solid #2c485e;
                border-radius: 4px;
                color: #d4e7f5;
                font-weight: 600;
                text-align: left;
                padding-left: 10px;
            }

            QPushButton#ActionButton:hover {
                background: #274359;
                border-color: #4da3ff;
            }

            QPushButton#ActionButton:pressed {
                background: #122232;
            }

            QPushButton#DangerButton {
                background: #352225;
                border: 1px solid #6a353d;
                border-radius: 4px;
                color: #ff9da7;
                font-weight: 700;
            }

            QPushButton#DangerButton:hover {
                background: #47272c;
                border-color: #9b4652;
            }

            QPushButton#SmallButton {
                background: #1b3043;
                border: 1px solid #2c485e;
                border-radius: 4px;
                color: #c4dfef;
                font-weight: 600;
            }

            QPushButton#SmallButton:hover {
                background: #28455a;
                border-color: #4da3ff;
            }

            /* ==================================================
               MAP VIEWPORT
               ================================================== */

            QFrame#MapViewport {
                background: #08121e;
                border: 1px solid #2b4357;
                border-radius: 5px;
            }

            QLabel#ViewportPlaceholder {
                color: #505862;
                font-size: 13px;
                line-height: 1.5;
            }

            QLabel#ViewStatus {
                color: #59bfff;
                font-size: 10px;
                font-weight: 700;
                letter-spacing: 1px;
            }

            QLabel#CoordinateReadout {
                color: #91abc1;
                font-family: "Consolas";
                font-size: 10px;
                padding-right: 5px;
            }

            /* ==================================================
               ROBOT VALUES
               ================================================== */

            QFrame#ValueFrame {
                background: #1b3043;
                border: 1px solid #2c455c;
                border-radius: 4px;
            }

            QLabel#ValueName {
                color: #8ba9bd;
                font-size: 9px;
                font-weight: 600;
            }

            QLabel#ValueText {
                color: #e5f2fd;
                font-family: "Consolas";
                font-size: 11px;
                font-weight: 600;
            }

            /* ==================================================
               BOTTOM TABS
               ================================================== */

            QTabWidget#BottomTabs::pane {
                background: #142434;
                border: 1px solid #2b4357;
                border-radius: 4px;
                top: -1px;
            }

            QTabWidget#BottomTabs QTabBar::tab {
                background: #122232;
                color: #8ea9c0;
                border: none;
                padding: 7px 18px;
                margin-right: 2px;
            }

            QTabWidget#BottomTabs QTabBar::tab:selected {
                color: #dce2e9;
                border-bottom: 2px solid #4da3ff;
            }

            QTabWidget#BottomTabs QTabBar::tab:hover {
                color: #c5ccd5;
                background: #1b3043;
            }

            QFrame#MetricCard {
                background: #1b3043;
                border: 1px solid #2c455c;
                border-radius: 4px;
            }

            QLabel#MetricTitle {
                color: #85a5ba;
                font-size: 9px;
                font-weight: 600;
            }

            QLabel#MetricValue {
                color: #e0eef9;
                font-family: "Consolas";
                font-size: 14px;
                font-weight: 700;
            }

            QPlainTextEdit#Console {
                background: #08121e;
                border: 1px solid #2b4357;
                border-radius: 4px;
                color: #a3bdd1;
                font-family: "Consolas";
                font-size: 10px;
            }

            QCheckBox#ConsoleCheckBox {
                color: #95afc4;
                font-size: 10px;
                spacing: 5px;
            }

            QCheckBox#ConsoleCheckBox::indicator {
                width: 12px;
                height: 12px;
            }

            QCheckBox#ConsoleCheckBox::indicator:unchecked {
                background: #1b3043;
                border: 1px solid #4a6980;
                border-radius: 2px;
            }

            QCheckBox#ConsoleCheckBox::indicator:checked {
                background: #4da3ff;
                border: 1px solid #67b8ff;
                border-radius: 2px;
            }

            /* ==================================================
               SEPARATOR
               ================================================== */

            QFrame#Separator {
                background: #2c485e;
                max-height: 1px;
                min-height: 1px;
            }

            /* Dialogs inherit the desktop theme instead of Windows white. */
            QMessageBox {
                background-color: #122232;
                color: #e1effb;
            }

            QMessageBox QLabel {
                background: transparent;
                color: #e1effb;
                font-family: "Segoe UI";
                font-size: 12px;
                min-width: 280px;
            }

            QMessageBox QPushButton {
                background: #304050;
                color: #ffffff;
                border: 1px solid #546779;
                border-radius: 5px;
                min-width: 82px;
                min-height: 30px;
                padding: 3px 12px;
            }

            QMessageBox QPushButton:hover {
                background: #17658c;
                border-color: #39acdc;
            }

            /* ==================================================
               STATUS BAR
               ================================================== */

            QStatusBar {
                background: #122232;
                color: #8ba6bb;
                border-top: 1px solid #2b4357;
            }

            QStatusBar::item {
                border: none;
            }
            
            /* Compact, collapsible log drawer; the map gets the space back. */
            QFrame#ConsoleToggleStrip {
                background: #132638;
                border: 1px solid #2b465c;
                border-radius: 5px;
            }
            QPushButton#ConsoleToggleButton {
                background: #1d3e57;
                color: #bfe7fc;
                border: 1px solid #356585;
                border-radius: 4px;
                font-size: 10px;
                font-weight: 700;
                padding: 0 9px;
            }
            QPushButton#ConsoleToggleButton:hover {
                background: #245678;
                border-color: #57b9f1;
                color: #ffffff;
            }
            QLabel#ConsoleToggleSummary {
                color: #7fadc6;
                font-size: 9px;
                font-weight: 700;
            }
            QTabWidget#BottomTabs QTabBar {
                background: #122232;
            }

            /* OrionKine Lab-inspired workspace navigation */
            QFrame#WorkspaceContainer {
                background: transparent;
                border: none;
            }
            QFrame#WorkspaceToolbar {
                background: #142638;
                border: 1px solid #2c4860;
                border-radius: 7px;
            }
            QPushButton#WorkspaceArrow,
            QPushButton#WorkspaceDetachButton {
                background: #1c344a;
                color: #c6dff1;
                border: 1px solid #355972;
                border-radius: 5px;
                font-size: 12px;
                font-weight: 700;
            }
            QPushButton#WorkspaceArrow:hover,
            QPushButton#WorkspaceDetachButton:hover {
                background: #244962;
                border-color: #59bfff;
                color: #ffffff;
            }
            QPushButton#WorkspaceArrow:disabled,
            QPushButton#WorkspaceDetachButton:disabled {
                color: #617d91;
                border-color: #294052;
                background: #172839;
            }
            QPushButton#WorkspaceTab {
                background: transparent;
                border: 1px solid transparent;
                border-radius: 5px;
                color: #99b4ca;
                font-size: 10px;
                font-weight: 700;
                padding: 0 10px;
            }
            QPushButton#WorkspaceTab:hover {
                background: #213e55;
                color: #e3f3ff;
            }
            QPushButton#WorkspaceTab:checked {
                background: #17436a;
                color: #9fdbff;
                border: 1px solid #347caf;
            }
            QLabel#WorkspaceLocation {
                color: #83adc6;
                font-size: 9px;
                font-weight: 700;
            }
            QStackedWidget#WorkspaceStack,
            QFrame#WorkspaceEmbeddedHost {
                background: #101d2d;
                border: 0;
            }
            QWidget#WorkspaceEmpty {
                background: #112131;
                border: 1px solid #2c4860;
                border-radius: 7px;
            }
            QLabel#WorkspaceEmptyHeading {
                color: #6bc5f2;
                font-size: 16px;
                font-weight: 700;
                letter-spacing: 1px;
            }
            QLabel#WorkspaceEmptyDescription {
                color: #a5bed2;
                font-size: 12px;
            }
            QPushButton#WorkspaceEmptyAction {
                background: #176eae;
                color: #ffffff;
                border: 1px solid #3a9bd7;
                border-radius: 5px;
                min-height: 30px;
                font-weight: 700;
            }
            QPushButton#WorkspaceEmptyAction:hover {
                background: #1888cc;
            }

            QPushButton#WorkspaceEmergencyStop {
                background: #49242d;
                border: 1px solid #a6475d;
                color: #ffc4cf;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 10px;
                font-weight: 700;
            }
            QPushButton#WorkspaceEmergencyStop:hover {
                background: #67303d;
                border-color: #ee8296;
            }
            QPushButton#WorkspaceDockBack {
                background: #1e4864;
                border: 1px solid #438bad;
                color: #dcf3ff;
                border-radius: 5px;
                padding: 4px 8px;
                font-size: 10px;
                font-weight: 700;
            }
            QPushButton#WorkspaceDockBack:hover {
                background: #286b91;
                color: white;
            }
"""
        )

    def set_manual_mode(self):
        self.phone_map_feed.motion_epoch += 1
        self._cancel_mission()
        self.home_navigation_requested = False
        self.home_navigation_active = False
        self._stop_global_navigation(cancel_planning=True)
        self.current_mode = "MANUAL"

        self._close_manual_mapping()
        self.map_manager.stop_mapping()

        self.manual_button.setChecked(True)
        self.mapping_button.setChecked(False)
        self.autonomous_button.setChecked(False)

        if self.manual_controller is not None:
            self.manual_controller.enable()

        self.robot_mode_value.setText("MANUAL")
        self.update_waypoint_button_state()

        self.statusBar().showMessage(
            "MANUAL MODE  |  Keyboard control enabled"
        )

        self.append_console_line(
            self.system_console,
            "[CONTROL] Manual mode enabled."
        )

        if self.mapping_window is not None:

            self._dispose_workspace_window("mapping")

    def set_mapping_mode(self):
        self._cancel_mission(clear_program=True)
        self.home_navigation_requested = False
        self.home_navigation_active = False

        # ----------------------------------------------------
        # Already in mapping mode.
        #
        # Do not clear/restart the current mapping session
        # if the MAPPING button is pressed again.
        # ----------------------------------------------------

        if self.current_mode == "MAPPING":

            if self.mapping_window is not None:
                self.focus_workspace_view("mapping")
            else:
                self.open_mapping_window()
            return

        # ----------------------------------------------------
        # If a saved map is currently loaded, entering
        # mapping mode would replace it.
        #
        # Never erase a loaded map silently.
        # ----------------------------------------------------

        if self.map_manager.has_map_file:

            answer = QMessageBox.question(
                self,
                "Start New Mapping",
                (
                    "A saved map is currently loaded.\n\n"
                    "Starting a new mapping session will "
                    "clear the current map from memory.\n\n"
                    "Do you want to start a new map?"
                ),
                QMessageBox.Yes
                |
                QMessageBox.No,
                QMessageBox.No,
            )

            if answer != QMessageBox.Yes:

                return

        # ----------------------------------------------------
        # Starting a new map invalidates any previous
        # localization result.
        # ----------------------------------------------------

        self.localization_active = False
        if getattr(self,'map_window',None) is not None:
            self.map_window.clear_local_costmap_overlay()

        self.localized_x = 0.0
        self.localized_y = 0.0
        self.localized_heading_rad = 0.0

        self.waypoint_selection_active = False

        self.waypoint_x = None
        self.waypoint_y = None
        self.waypoint_heading_deg = None
        self.home_pending_position = None
        self.home_waypoint = None
        self.normal_waypoints.clear()
        self.next_normal_waypoint_id = 1
        self._cancel_mission(clear_program=True)
        self.home_navigation_requested = False
        self.home_navigation_active = False
        if self.map_window is not None:
            self.map_window.map_view.clear_waypoint()
            self.map_window.map_view.clear_home_waypoint()
            self.map_window.map_view.set_waypoint_selection_mode(False)

        self.update_waypoint_button_state()

        # ----------------------------------------------------
        # Prepare a completely new mapping session.
        # ----------------------------------------------------

        self._stop_global_navigation(cancel_planning=True)
        self._close_manual_mapping()
        self.map_manager.start_new_mapping()
        self._mapping_last_match = -math.inf
        self._set_mapping_phase("starting", "Keep robot still · setting start")
        self.manual_mapping_session = ManualMappingSession()
        self.localization_request_id += 1  # Reject a saved-map localization still in flight.

        # ----------------------------------------------------
        # Reset mapping bookkeeping.
        # ----------------------------------------------------

        self.mapping_last_scan_id = (
            self.latest_lidar_scan_id
        )

        self.mapping_update_count = 0

        # ----------------------------------------------------
        # Enter mapping mode.
        # ----------------------------------------------------

        self.current_mode = "MAPPING"

        self.manual_button.setChecked(
            False
        )

        self.mapping_button.setChecked(
            True
        )

        self.autonomous_button.setChecked(
            False
        )

        # ----------------------------------------------------
        # Mapping mode still allows manual driving.
        # ----------------------------------------------------

        if self.manual_controller is not None:

            self.manual_controller.disable()

        self._mapping_started_at = time.monotonic()

        self.robot_mode_value.setText(
            "MAPPING"
        )

        self.statusBar().showMessage(
            "MAPPING MODE  |  New map recording active"
        )

        self.append_console_line(
            self.system_console,
            "[CONTROL] New mapping session started."
        )

        # ----------------------------------------------------
        # Give the empty/new map to the renderer.
        # ----------------------------------------------------

        self.map_view.set_occupancy_grid(
            self.mapping
        )

        # ----------------------------------------------------
        # Open dedicated mapping window.
        # ----------------------------------------------------

        self.open_mapping_window()

    def set_autonomous_mode(self):
        """
        AUTONOMOUS is a true ON/OFF toggle.

        ON:
            - Requires a complete waypoint.
            - Enters AUTONOMOUS mode.
            - Stops the robot for safety.
            - Starts background A* planning.

        OFF:
            - Stops autonomous planning/control.
            - Stops the robot.
            - Returns to MANUAL mode.

        CURRENT AUTONOMOUS EXECUTION:

            A* planning, collision-safe path smoothing,
            and direct controller execution
            are active.

            The autonomous controller sends velocity commands
            through RobotCommunicator.

            Velocity limits come from config.py.
        """

        # ========================================================
        # AUTONOMOUS -> OFF
        # ========================================================

        if self.current_mode == "MAPPING":
            self.autonomous_button.setChecked(False)
            self.focus_workspace_view("mapping")
            return

        if not self.autonomous_button.isChecked():
            self._cancel_mission()
            self.home_navigation_requested = False
            self.home_navigation_active = False

            # ----------------------------------------------------
            # Invalidate the current planning request.
            #
            # If an old A* worker finishes after we turn
            # autonomous OFF, its result will be rejected as
            # stale by on_autonomous_planning_finished().
            # ----------------------------------------------------

            self._stop_global_navigation(cancel_planning=True)

            # ----------------------------------------------------
            # Stop the autonomous control loop first.
            # ----------------------------------------------------

            if self.autonomous_control_timer is not None:

                self.autonomous_control_timer.stop()

            # ----------------------------------------------------
            # Stop any autonomous controller state.
            # ----------------------------------------------------

            self.autonomous_controller.stop()

            # ----------------------------------------------------
            # Stop the robot immediately.
            # ----------------------------------------------------

            if self.communication is not None:

                try:

                    self.communication.stop()

                except Exception:

                    pass

            # ----------------------------------------------------
            # Clear the currently stored path.
            # ----------------------------------------------------

            self.autonomous_world_path = []


            self.autonomous_goal_x = None
            self.autonomous_goal_y = None

            # ----------------------------------------------------
            # Clear the path from the saved-map renderer.
            # ----------------------------------------------------

            if self.map_window is not None:

                self.map_window.clear_autonomous_path()

            # ----------------------------------------------------
            # Return to MANUAL.
            # ----------------------------------------------------

            self.current_mode = "MANUAL"

            self.manual_button.setChecked(True)
            self.mapping_button.setChecked(False)

            if self.manual_controller is not None:

                self.manual_controller.enable()

            self.robot_mode_value.setText(
                "MANUAL"
            )

            # ----------------------------------------------------
            # AUTONOMOUS button is still enabled if the complete
            # waypoint still exists.
            #
            # Therefore it becomes BLUE again.
            # ----------------------------------------------------

            if (
                self.waypoint_x is not None
                and
                self.waypoint_y is not None
                and
                self.waypoint_heading_deg is not None
            ):

                self.autonomous_button.setObjectName(
                    "AutonomousReadyButton"
                )

            else:

                self.autonomous_button.setObjectName(
                    "ModeButton"
                )

            self.autonomous_button.style().unpolish(
                self.autonomous_button
            )

            self.autonomous_button.style().polish(
                self.autonomous_button
            )

            self.autonomous_button.update()

            self.statusBar().showMessage(
                "MANUAL MODE  |  Autonomous navigation stopped"
            )

            self.append_console_line(
                self.system_console,
                (
                    "[CONTROL] Autonomous mode OFF. "
                    "Manual mode enabled."
                ),
            )

            return

        # ========================================================
        # AUTONOMOUS -> ON
        # ========================================================

        # --------------------------------------------------------
        # Verify that a COMPLETE waypoint exists.
        #
        # This is intentionally X + Y + θ.
        # --------------------------------------------------------

        if (not self.home_navigation_requested and self._mission_goal is None
                and self._direct_goal is None
                and self.home_waypoint is not None
                and len(self.normal_waypoints) >= 2
                and self.mission_program is None):
            self.autonomous_button.setChecked(False)
            self._mission_warning('Program the Mission',
                'Open Mission > Program, assign waypoint priorities and stop times, '
                'and save the mission before starting autonomous navigation.')
            self.update_waypoint_button_state()
            return

        if (not self.home_navigation_requested and self._mission_goal is None
                and self._direct_goal is None
                and self.mission_program is not None and not self.mission_manager.active):
            if self.home_waypoint is None or len(self.normal_waypoints) < 2:
                self.autonomous_button.setChecked(False)
                self._mission_warning('Mission Invalid', 'Home and two normal waypoints are required.')
                return
            if not self.localization_active or self.communication is None or not self.communication.is_connected():
                self.autonomous_button.setChecked(False)
                self._mission_warning('Mission Unavailable', 'Localization and live robot telemetry are required.')
                return
            try:
                event = self.mission_manager.start(
                    self._mission_steps(),
                    loop=bool(self.mission_program.get('loop_enabled', False)),
                )
                if self.mission_manager.loop_enabled:
                    self.append_console_line(self.system_console,
                        '[MISSION] Loop enabled - repeating until stopped or Home requested')
            except (ValueError, KeyError) as exc:
                self.autonomous_button.setChecked(False)
                self._mission_warning('Invalid Mission', str(exc))
                return
            self._mission_goal = event[1]

        if self.home_navigation_requested:
            if self.home_waypoint is None:
                self.home_navigation_requested = False
                self.autonomous_button.setChecked(False)
                self.update_waypoint_button_state()
                return
            goal_x = self.home_waypoint["x"]
            goal_y = self.home_waypoint["y"]
            goal_heading = self.home_waypoint["heading_deg"]
            goal_name = "HOME"
        elif self._direct_goal is not None:
            goal_x = self._direct_goal['x']
            goal_y = self._direct_goal['y']
            goal_heading = self._direct_goal['heading_deg']
            goal_name = self._direct_goal['name']
        elif self._mission_goal is not None:
            goal_x = self._mission_goal.x
            goal_y = self._mission_goal.y
            goal_heading = self._mission_goal.heading_deg
            goal_name = f'WAYPOINT {self._mission_goal.waypoint_id}'
        else:
            goal_x = self.waypoint_x
            goal_y = self.waypoint_y
            goal_heading = self.waypoint_heading_deg
            goal_name = "WAYPOINT"
        complete_waypoint = all(value is not None for value in
                                (goal_x, goal_y, goal_heading))

        if not complete_waypoint:

            self.autonomous_button.setChecked(
                False
            )

            self.autonomous_button.setObjectName(
                "ModeButton"
            )

            self.autonomous_button.style().unpolish(
                self.autonomous_button
            )

            self.autonomous_button.style().polish(
                self.autonomous_button
            )

            self.autonomous_button.update()

            self.append_console_line(
                self.system_console,
                (
                    "[AUTO] Cannot start: "
                    "complete waypoint X/Y/θ is required."
                ),
            )

            return

        # ========================================================
        # ENTER AUTONOMOUS MODE
        # ========================================================

        self.current_mode = "AUTONOMOUS"
        self.home_navigation_active = self.home_navigation_requested
        self.home_navigation_requested = False
        self.update_waypoint_button_state()

        # --------------------------------------------------------
        # Ensure no previous autonomous control loop is running
        # while the new path is being planned.
        # --------------------------------------------------------

        if self.autonomous_control_timer is not None:

            self.autonomous_control_timer.stop()

        # --------------------------------------------------------
        # Stop manual control.
        # --------------------------------------------------------

        if self.manual_controller is not None:

            self.manual_controller.disable()

        # --------------------------------------------------------
        # Stop mapping.
        #
        # The saved map remains intact.
        # --------------------------------------------------------

        self._close_manual_mapping()
        self.map_manager.stop_mapping()

        # --------------------------------------------------------
        # Stop the robot before planning.
        #
        # This is the ONLY robot command used in this stage.
        # No movement command will be generated.
        # --------------------------------------------------------

        if self.communication is not None:

            try:

                self.communication.stop()

            except Exception:

                pass

        # ========================================================
        # GREEN = AUTONOMOUS ACTIVE
        # ========================================================

        self.autonomous_button.setObjectName(
            "AutonomousActiveButton"
        )

        self.autonomous_button.style().unpolish(
            self.autonomous_button
        )

        self.autonomous_button.style().polish(
            self.autonomous_button
        )

        self.autonomous_button.update()

        # --------------------------------------------------------
        # Other mode buttons.
        # --------------------------------------------------------

        self.manual_button.setChecked(
            False
        )

        self.mapping_button.setChecked(
            False
        )

        # --------------------------------------------------------
        # Robot mode display.
        # --------------------------------------------------------

        self.robot_mode_value.setText(
            "AUTONOMOUS"
        )

        # ========================================================
        # LOG COMPLETE WAYPOINT
        # ========================================================

        self.append_console_line(
            self.system_console,
            (
                "[CONTROL] Autonomous mode ON | "
                f"GOAL=("
                f"{goal_x:+.3f}, "
                f"{goal_y:+.3f}) | "
                f"θ={goal_heading:+.0f}°"
            ),
        )

        # ========================================================
        # START A* PLANNING
        # ========================================================

        self.statusBar().showMessage(
            "AUTONOMOUS  |  Planning path..."
        )

        planning_started = (
            self.plan_autonomous_waypoint(
                goal_x,
                goal_y,
                goal_heading_deg=goal_heading,
            )
        )

        # ========================================================
        # PLANNING COULD NOT START
        # ========================================================

        if not planning_started:
            self._cancel_mission()
            self.home_navigation_active = False
            self.home_navigation_requested = False

            # ----------------------------------------------------
            # Return button to OFF state.
            # ----------------------------------------------------

            self.autonomous_button.setChecked(
                False
            )

            # ----------------------------------------------------
            # Return to MANUAL.
            # ----------------------------------------------------

            self.current_mode = "MANUAL"

            self.manual_button.setChecked(
                True
            )

            self.mapping_button.setChecked(
                False
            )

            if self.manual_controller is not None:

                self.manual_controller.enable()

            self.robot_mode_value.setText(
                "MANUAL"
            )

            # ----------------------------------------------------
            # Because the waypoint still exists, AUTONOMOUS
            # should be BLUE/READY, not disabled.
            # ----------------------------------------------------

            self.autonomous_button.setObjectName(
                "AutonomousReadyButton"
            )

            self.autonomous_button.style().unpolish(
                self.autonomous_button
            )

            self.autonomous_button.style().polish(
                self.autonomous_button
            )

            self.autonomous_button.update()

            self.statusBar().showMessage(
                "MANUAL MODE  |  Autonomous planning not started"
            )
            self.update_waypoint_button_state()

    def handle_control_key_press(self, key, event):

        if self.manual_controller is None:
            return

        if self.current_mode not in (
            "MANUAL",
            "MAPPING",
        ):
            return

        if self.current_mode == "MAPPING" and self._mapping_phase != "mapping":
            return
        self.phone_manual_drive.cancel()
        self.manual_controller.key_press(key)

        self.statusBar().showMessage(
            f"MANUAL CONTROL  |  KEY {key} PRESSED"
        )

    def handle_control_key_release(
        self,
        key,
        event,
    ):

        if self.manual_controller is None:
            return

        if self.current_mode not in (
            "MANUAL",
            "MAPPING",
        ):
            return

        self.manual_controller.key_release(
            key
        )

    def focusOutEvent(self, event):

        if self.manual_controller is not None:
            self.manual_controller.clear_keys()

        super().focusOutEvent(event)


# ============================================================
# STANDALONE UI TEST
# ============================================================

def run_ui():

    app = QApplication(sys.argv)

    app.setApplicationName("Orion-Nav V2")

    window = OrionNavWindow()
    window.show()

    return app.exec()


if __name__ == "__main__":

    sys.exit(run_ui())








