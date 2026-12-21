"""Read the desktop's active saved map for the paired Android client."""

import base64
import hashlib
import json
import math
import uuid
from pathlib import Path

import numpy as np
from PySide6.QtCore import QBuffer, QIODevice, Qt
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication
from phone_map_layers import PhoneMapLayers
from navigation_plan import pose as validate_pose, validate_plan

MAP_SUFFIX = ".orionmap"


class PhoneMapFeed:
    def __init__(self, window):
        self.window = window
        self.directory = Path(__file__).resolve().parent / "map"
        self.motion_epoch = 0
        self.layers = PhoneMapLayers(window)
        self.invalidate()

    def invalidate(self):
        self._key = None
        self._map = None
        self.layers.invalidate()

    def _saved_path(self, name):
        if (not isinstance(name, str) or len(name) > 255 or any(mark in name for mark in "/\\:")
                or Path(name).suffix.lower() != MAP_SUFFIX):
            raise ValueError("Select a saved Orion-Nav map.")
        path = self.directory / name
        if path.is_symlink() or not path.is_file():
            raise FileNotFoundError("This map is no longer in the ground station's map folder.")
        return path

    def catalog(self):
        if not self.directory.is_dir():
            return []
        return [{"id": path.name, "name": path.stem}
                for path in sorted(self.directory.iterdir(), key=lambda item: item.name.casefold())
                if path.suffix.lower() == MAP_SUFFIX and not path.is_symlink() and path.is_file()]

    def open(self, name):
        path = self._saved_path(name)
        window = self.window
        if window.map_manager.current_map_path:
            if Path(window.map_manager.current_map_path).resolve() == path.resolve():
                window.open_map_window()
                return
        if window.current_mode != "MANUAL" or window.map_manager.mapping_active:
            raise PermissionError("Stop mapping or autonomous navigation on the laptop first.")
        if window.map_manager.has_unsaved_changes:
            raise PermissionError("Save the current map changes on the laptop first.")
        manual = window.manual_controller
        if manual is not None and any((manual.forward_pressed, manual.reverse_pressed,
                                       manual.left_pressed, manual.right_pressed,
                                       manual.current_linear_velocity, manual.current_angular_velocity)):
            raise PermissionError("Release the laptop driving controls first.")
        error = window._open_map_file(str(path), show_error=False)
        if error is not None:
            raise ValueError(f"Could not open the map. {error}")

    def _battery_voltage(self):
        robot = self.window.communication
        if robot is None or not robot.is_connected():
            return None
        voltage = robot.get_telemetry().battery_voltage
        if not isinstance(voltage, (float, int)) or not math.isfinite(voltage) or voltage <= 0:
            return None
        return voltage

    def snapshot(self, known_id, known_revision, sensors=()):
        window = self.window
        battery = self._battery_voltage()
        grid = window.mapping
        path = window.map_manager.current_map_path
        if path is None:
            self.invalidate()
            return {"map": None, "battery_voltage": battery}
        key = (str(path), grid.update_count)
        if self._key != key:
            self._map = self._raster(grid, Path(path).stem)
            self._key = key

        metadata = self._map.copy()
        if known_id == metadata["id"] and known_revision == metadata["revision"]:
            metadata.pop("png")
        robot = None
        if window.localization_active:
            localization = "Localized"
            if window.communication is not None and window.communication.is_connected():
                pose = window.get_visualization_pose()
                if all(math.isfinite(value) for value in (pose.x, pose.y, pose.theta)):
                    robot = {"x": -pose.y, "y": pose.x, "yaw": pose.theta + math.pi / 2}
            if robot is None:
                localization = "Robot pose unavailable"
        elif window.localization_process_active or window._saved_verification_pending is not None:
            localization = "Localizing…"
        elif window.map_mode_label.text() == "LOCALIZATION REJECTED":
            localization = "Localization failed"
        else:
            localization = "Not localized"

        waypoints = [{"x": -point["y"], "y": point["x"], "name": point["name"],
                      "heading_deg": point["heading_deg"]}
                     for point in window.normal_waypoints[:511]]
        if window.home_waypoint is not None:
            home = window.home_waypoint
            waypoints.insert(0, {"x": -home["y"], "y": home["x"], "name": "Home",
                                 "heading_deg": home["heading_deg"], "home": True})
        planning = "Idle"
        if window.planning_active:
            planning = "Planning…"
        elif window.map_window is not None:
            state = window.map_window.planning_status_indicator.state_label.text()
            if state == "REJECTED":
                planning = "Path planning failed"
            elif state == "SUCCESS" or (window.current_mode == "AUTONOMOUS"
                                        and window.autonomous_world_path):
                planning = "Path ready"
        return {"map": metadata, "robot": robot, "waypoints": waypoints, "battery_voltage": battery,
                "localization": localization, "planning": planning,
                "layers": self.layers.snapshot(sensors) if robot is not None else {}}

    def _plan(self):
        window = self.window
        return {"waypoints": window.normal_waypoints, "home": window.home_waypoint,
                "mission": window.mission_program}

    def _plan_revision(self):
        data = json.dumps(self._plan(), sort_keys=True).encode("utf-8")
        return hashlib.sha256(data).hexdigest()

    def _require_idle(self):
        window = self.window
        manual = window.manual_controller
        if QApplication.activeModalWidget() is not None:
            raise PermissionError("Close the open desktop dialog first.")
        if (window.current_mode != "MANUAL" or window.map_manager.mapping_active
                or window.mission_manager.active or window.planning_active):
            raise PermissionError("Stop navigation or mapping on the laptop first.")
        if manual is not None and any((manual.forward_pressed, manual.reverse_pressed,
                                       manual.left_pressed, manual.right_pressed,
                                       manual.current_linear_velocity, manual.current_angular_velocity)):
            raise PermissionError("Release the laptop driving controls first.")

    def action(self, command):
        window = self.window
        operation = command.get("op")
        if operation == "stop":
            if window.manual_controller is not None:
                window.manual_controller.clear_keys()
            sent = window.emergency_stop()
            if window.current_mode == "AUTONOMOUS":
                window.set_manual_mode()
            if not sent:
                raise RuntimeError("Stop command could not be sent to the robot.")
            return {"message": "Stop command sent."}

        active = self.snapshot("", "")["map"]
        if active is None or command.get("map_id") != active["id"]:
            raise PermissionError("The active map changed. Reopen it on your phone.")
        if operation == "edit":
            return {"plan": self._plan(), "plan_revision": self._plan_revision(),
                    "motion_epoch": self.motion_epoch}
        self._require_idle()
        if operation in ("save", "start") and command.get("plan_revision") != self._plan_revision():
            raise PermissionError("Waypoints or mission changed on the laptop. Reopen Edit Map.")
        if operation == "save":
            return self._save_plan(command.get("plan"))
        if window.communication is None or not window.communication.is_connected():
            raise PermissionError("Connect the robot to the laptop first.")
        if operation == "localize":
            if not window.localization_process_active:
                window.localize_robot()
            if not window.localization_process_active:
                raise PermissionError("Localization could not start. Wait for a fresh LiDAR scan.")
            return {"message": "Localization started."}
        if operation == "start":
            if command.get("motion_epoch") != self.motion_epoch:
                raise PermissionError("A stop invalidated this start. Select the destination again.")
            if not window.localization_active or window.localization_process_active:
                raise PermissionError("Localize the robot before starting autonomous navigation.")
            return self._start(command.get("target"))
        raise ValueError("Unknown map action.")

    def _save_plan(self, raw):
        window = self.window
        if not window.localization_active or window.localization_process_active:
            raise PermissionError("Localize the robot before saving waypoint or mission edits.")
        if not isinstance(raw, dict):
            raise ValueError("Invalid map edits.")
        home = validate_pose(raw["home"], window.mapping) if raw.get("home") is not None else None
        mission = raw.get("mission")
        if isinstance(mission, dict):
            # Older APKs still display their voltage input. The desktop setting is authoritative.
            shared = window.battery_threshold
            if mission.get("battery_enabled") and shared <= 0:
                raise ValueError("Set the shared threshold in the main Power panel first.")
            raw = {**raw, "mission": {**mission, "battery_threshold": shared}}
        plan = validate_plan(raw, window.mapping, home)
        before = list(window.normal_waypoints)
        if window.home_waypoint is not None:
            before.append(window.home_waypoint)
        known_positions = {(point["x"], point["y"]) for point in before}
        for point in plan["waypoints"] + ([home] if home is not None else []):
            coordinates = point["x"], point["y"]
            if coordinates not in known_positions and window.mapping.get_world_cell(*coordinates) != 0:
                raise ValueError("Place new waypoints in a free area of the map.")
        manager = window.map_manager
        old_home, old_plan = manager.home_waypoint, manager.navigation_plan
        manager.home_waypoint, manager.navigation_plan = home, plan
        try:
            manager.save()
        except Exception:
            manager.home_waypoint, manager.navigation_plan = old_home, old_plan
            raise
        window.home_waypoint = home
        window.normal_waypoints[:] = plan["waypoints"]
        window.next_normal_waypoint_id = max((p["id"] for p in window.normal_waypoints), default=0) + 1
        window.mission_program = plan["mission"]
        window.waypoint_x = window.waypoint_y = window.waypoint_heading_deg = None
        window.refresh_session_waypoints_on_map()
        window.update_waypoint_button_state()
        window.statusBar().showMessage("MAP SAVED  |  Waypoints and mission updated from phone")
        return {"message": "Waypoints and mission saved to the map."}

    def _require_voice_ready(self, *, interrupt=False):
        window = self.window
        if not (interrupt and window.current_mode == "AUTONOMOUS"):
            self._require_idle()
            if window._direct_goal is not None or window.autonomous_controller.is_active():
                raise PermissionError("Finish or stop the current trip first.")
        if window.phone_manual_drive.gesture is not None:
            raise PermissionError("Release the phone joystick first.")
        if (not window.map_manager.has_map_file or not window.localization_active
                or window.localization_process_active or window._saved_verification_pending is not None):
            raise PermissionError("Open a saved map and localize me first.")
        if window.communication is None or not window.communication.is_connected():
            raise PermissionError("Connect me to the ground station first.")
        if window.manual_controller is None or window.manual_controller.emergency_stopped:
            raise PermissionError("Check the manual controls and reset the stop before driving.")

    def validate_voice_route(self, route):
        if not route or len(route) > 16:
            raise ValueError("Request between one and sixteen stops.")
        for target in route:
            validate_pose(self._waypoint(target), self.window.mapping)

    def validate_voice_mission(self):
        if self.window.mission_program is None:
            raise ValueError("Save a mission before starting it.")
        validate_plan(self._plan(), self.window.mapping, self.window.home_waypoint)

    def start_voice_destination(self, target, *, battery_return=False):
        window = self.window
        if not battery_return and (window._direct_goal or {}).get("battery_return"):
            raise PermissionError("I’m returning Home for charging.")
        self._require_voice_ready(interrupt=not battery_return)
        self.validate_voice_route((target,))
        if window.current_mode == "AUTONOMOUS":
            window.set_manual_mode()
        self._start(target)
        window._direct_goal.update(voice=True, battery_return=battery_return)

    def start_voice_mission(self, repeat, loop):
        self._require_voice_ready()
        self.validate_voice_mission()
        manager = self.window.mission_manager
        event = manager.start(self.window._mission_steps(), loop=loop, repeat_count=repeat or 1)
        manager.voice_started = True
        self.window._mission_dispatch(event)
        if self.window.current_mode != "AUTONOMOUS" or not manager.active:
            raise PermissionError("Autonomous navigation could not start. Check the laptop status.")

    def resume_voice_mission(self, checkpoint):
        from copy import deepcopy
        self._require_voice_ready()
        self.validate_voice_mission()
        manager = self.window.mission_manager
        saved = deepcopy(checkpoint)
        remaining_wait = saved.pop("_assistant_wait_remaining", None)
        manager.__dict__.update(saved)
        manager.voice_started = True
        if manager.state == "WAITING" and remaining_wait is not None:
            manager.wait_until = manager.clock() + remaining_wait
            self.window.current_mode = "AUTONOMOUS"
            self.window.manual_controller.disable()
            self.window.manual_button.setChecked(False)
            self.window.autonomous_button.setChecked(True)
            self.window.robot_mode_value.setText("AUTONOMOUS")
            return
        manager.state = "NAVIGATING"
        self.window._mission_dispatch(("waypoint", manager.steps[manager.index]))
        if self.window.current_mode != "AUTONOMOUS":
            raise PermissionError("Mission planning could not restart.")

    def _waypoint(self, target):
        window = self.window
        point = (window.home_waypoint if target == "home" else
                 next((item for item in window.normal_waypoints if item["id"] == target), None))
        if point is None:
            raise ValueError("Select an available waypoint.")
        return point

    def _start(self, target):
        window = self.window
        if target == "mission":
            if window.mission_program is None:
                raise ValueError("Save a mission before starting it.")
            validate_plan(self._plan(), window.mapping, window.home_waypoint)
        else:
            if target != "home" and type(target) is not int:
                raise ValueError("Select an available waypoint.")
            point = self._waypoint(target)
            validate_pose(point, window.mapping)
            window._direct_goal = {**point, "name": "Home" if target == "home" else point["name"],
                                   "target": target}
        window.autonomous_button.setChecked(True)
        window.set_autonomous_mode()
        if window.current_mode != "AUTONOMOUS":
            if target != "mission":
                window._direct_goal = None
            raise PermissionError("Autonomous navigation could not start. Check the laptop status.")
        return {"message": "Autonomous planning started."}

    @staticmethod
    def _raster(grid, name):
        cells = np.asarray(grid.get_grid_copy(), dtype=np.int16).reshape(grid.height_cells, grid.width_cells)
        yy, xx = np.nonzero(cells != -1)
        x0, y0, x1, y1 = 0, 0, grid.width_cells, grid.height_cells
        if len(xx):
            margin = 8
            x0, x1 = max(0, int(xx.min()) - margin), min(x1, int(xx.max()) + margin + 1)
            y0, y1 = max(0, int(yy.min()) - margin), min(y1, int(yy.max()) + margin + 1)
        # Match the desktop viewer: world +X is up and world +Y is left.
        cropped = cells[y0:y1, x0:x1].T[::-1, ::-1]
        pixels = np.empty((*cropped.shape, 3), dtype=np.uint8)
        pixels[:] = (17, 28, 39)
        pixels[cropped == 0] = (44, 70, 90)
        pixels[cropped == 100] = (250, 250, 250)
        height, width, _ = pixels.shape
        image = QImage(pixels.data, width, height, width * 3, QImage.Format.Format_RGB888)
        if width > 2048 or height > 2048:
            image = image.scaled(2048, 2048, Qt.AspectRatioMode.KeepAspectRatio)
        buffer = QBuffer()
        buffer.open(QIODevice.OpenModeFlag.WriteOnly)
        if not image.save(buffer, "PNG"):
            raise RuntimeError("Could not render the active map.")
        resolution = grid.resolution
        return {
            "id": uuid.uuid4().hex,
            "revision": "1",
            "name": name,
            "min_x": -(grid.origin_y + y1 * resolution),
            "max_x": -(grid.origin_y + y0 * resolution),
            "min_y": grid.origin_x + x0 * resolution,
            "max_y": grid.origin_x + x1 * resolution,
            "png": base64.b64encode(bytes(buffer.data())).decode("ascii"),
        }
