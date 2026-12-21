"""Export the map-space navigation overlays already produced by Orion-Nav."""

import base64
import math
import time
from itertools import islice

import numpy as np
from PySide6.QtGui import QImage
from PySide6.QtCore import QBuffer, QIODevice

from config import LOCAL_COSTMAP_OBSTACLE, RRTX_SCAN_TIMEOUT_S
from rrtx_planner import length, point_at_distance


class PhoneMapLayers:
    def __init__(self, window):
        self.window = window
        self.invalidate()

    def invalidate(self):
        self.scan = None
        self.inflation = None
        self._inflation_payload = None

    def lidar(self, scan_end, points):
        self.scan = (self.window.localization_request_id, scan_end, points)

    def costmap(self, scan_end, costmap, pose, view):
        image = view._local_overlay if view is not None else None
        self.inflation = (self.window.localization_request_id, scan_end, image,
                          costmap, (pose.x, pose.y, pose.theta))
        self._inflation_payload = None

    def snapshot(self, sensors):
        window = self.window
        result = {}
        if window.current_mode == "AUTONOMOUS":
            planned = window.autonomous_world_path
            result["route"] = self._display_points(planned)
            detour = self._active_detour(window.trajectory_manager)
            if detour:
                result["detour"] = self._display_points(detour)
            if window.home_navigation_active:
                result["destination"] = "Home"
            elif window._direct_goal is not None:
                result["destination"] = window._direct_goal["name"]
            elif window._mission_goal is not None:
                waypoint_id = window._mission_goal.waypoint_id
                result["destination"] = next(
                    (p["name"] for p in window.normal_waypoints if p["id"] == waypoint_id),
                    f"Waypoint {waypoint_id}",
                )
            elif planned:
                result["destination"] = "Waypoint"

        now = time.monotonic()

        def fresh(sample):
            return (sample is not None and sample[0] == window.localization_request_id
                    and 0 <= now - sample[1] <= RRTX_SCAN_TIMEOUT_S)

        if "lidar" in sensors and fresh(self.scan):
            points = self.scan[2]
            stride = max(1, math.ceil(len(points) / 600))
            result["lidar"] = [[round(-p["y"], 3), round(p["x"], 3)]
                               for p in islice(points, 0, None, stride)
                               if math.isfinite(p["x"]) and math.isfinite(p["y"])]
        if "inflation" in sensors and fresh(self.inflation):
            if self._inflation_payload is None:
                self._inflation_payload = self._encode_inflation(*self.inflation[2:])
            if self._inflation_payload is not None:
                result["inflation"] = self._inflation_payload
        return result

    @staticmethod
    def _active_detour(manager):
        """Use the accepted controller path only up to its actual rejoin."""
        remaining = manager.rejoin_progress
        if not manager.detour or remaining is None or remaining <= 0:
            return []
        active = manager.active
        for index, (start, end) in enumerate(zip(active, islice(active, 1, None))):
            segment = length(start, end)
            if remaining <= segment:
                return [*active[:index + 1], point_at_distance((start, end), remaining)]
            remaining -= segment
        return active

    @staticmethod
    def _display_points(points):
        # Preserve endpoints and bound the number of displayed vertices.
        stride = max(1, math.ceil(max(0, len(points) - 1) / 2047))
        sampled = list(islice(points, 0, max(0, len(points) - 1), stride))
        if points:
            sampled.append(points[-1])
        return [[round(-y, 3), round(x, 3)] for x, y in sampled
                if math.isfinite(x) and math.isfinite(y)]

    @staticmethod
    def _encode_inflation(image, costmap, pose):
        if image is None:
            # The saved-map window can be closed while a phone is watching.
            # Render the same costmap and colors on demand in that case.
            costs = np.asarray(costmap._grid)
            pixels = np.zeros((*costs.shape, 4), dtype=np.uint8)
            occupied = costs >= LOCAL_COSTMAP_OBSTACLE
            inflated = (costs > 0) & ~occupied
            pixels[occupied] = (239, 73, 75, 190)
            pixels[inflated, :3] = (246, 114, 128)
            pixels[inflated, 3] = 36 + costs[inflated] * .95
            h, w = costs.shape
            image = QImage(pixels.data, w, h, 4 * w, QImage.Format.Format_RGBA8888)
        if image.isNull():
            return None
        buffer = QBuffer()
        buffer.open(QIODevice.OpenModeFlag.WriteOnly)
        if not image.save(buffer, "PNG"):
            return None
        x, y, theta = pose
        return {"png": base64.b64encode(bytes(buffer.data())).decode("ascii"),
                "x": -y, "y": x, "angle_deg": -90 - math.degrees(theta),
                "width_m": costmap.width_m, "height_m": costmap.height_m}
