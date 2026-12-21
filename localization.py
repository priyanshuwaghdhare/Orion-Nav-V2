"""One-shot global pose search and bounded local scan-to-map correction.

No motor, GUI, map mutation, recovery state machine or navigation-health gate.
Points use the existing lidar.py robot frame (+X forward, +Y left).
"""
from dataclasses import dataclass, field
import time
from saved_map_matcher import SavedMapMatcher


@dataclass(frozen=True)
class LocalizationResult:
    x: float
    y: float
    theta: float
    score: float
    matched_points: int
    valid_points: int
    evidence_points: int
    tested_candidates: int
    success: bool
    timestamp: float
    diagnostics: dict = field(default_factory=dict)


class Localization:
    def __init__(self, occupancy_grid):
        self.map = occupancy_grid
        self._saved_matcher = None
        self._last_result = None
        self._localization_count = 0

    def _matcher(self):
        if self._saved_matcher is None:
            self._saved_matcher = SavedMapMatcher(self.map)
        return self._saved_matcher

    def _result(self, points, pose, info):
        q = pose if pose is not None else info.get('pose', (0., 0., 0.))
        result = LocalizationResult(
            float(q[0]), float(q[1]), float(q[2]), float(info.get('score', 0.)),
            round(info.get('ratio', 0.)*len(points)), len(points), len(points),
            int(info.get('tested', 1)), pose is not None, time.monotonic(), dict(info))
        self._last_result = result
        return result

    def localize(self, lidar_points, heading_rad=None):
        # The global heading is searched jointly; IMU yaw is not an absolute prior.
        self._localization_count += 1
        matcher = self._matcher()
        points = matcher.points(lidar_points)
        pose, info = matcher.search(points)
        return self._result(points, pose, info)

    def verify_saved(self, lidar_points, pose, competitors=()):
        matcher = self._matcher()
        points = matcher.points(lidar_points)
        q, info = matcher.verify(points, pose, competitors)
        return self._result(points, q, info)

    def track_local(self, lidar_points, predicted_x, predicted_y, predicted_theta,
                    position_window_m=.25, heading_window_deg=8.):
        # This is local scan matching, not another global search.
        matcher = self._matcher()
        points = matcher.points(lidar_points)
        pose, info = matcher.track(points, (predicted_x, predicted_y, predicted_theta),
                                   position_window_m, heading_window_deg)
        return self._result(points, pose, info)

    def get_last_result(self):
        return self._last_result

    def get_localization_count(self):
        return self._localization_count

    def reset(self):
        self._saved_matcher = None
        self._last_result = None
        self._localization_count = 0


def localize_scan(occupancy_grid, lidar_points, heading_rad=None):
    return Localization(occupancy_grid).localize(lidar_points, heading_rad)
