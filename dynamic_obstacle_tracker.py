"""Associate LiDAR clusters and project motion supported by several scans."""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Track:
    x: float
    y: float
    vx: float = 0.
    vy: float = 0.
    seen: int = 1
    timestamp: float = 0.
    history: tuple = ()


class DynamicObstacleTracker:
    def __init__(self):
        self.reset()

    def reset(self):
        self.tracks = []
        self.last_scan_time = None
        self.confirmed_predictions = []

    @staticmethod
    def _motion(history):
        if len(history) < 4:
            return 0., 0.
        x0, y0, t0 = history[0]
        x, y, t = history[-1]
        dx, dy = x-x0, y-y0
        distance = math.hypot(dx, dy)
        if distance < .055 or not .05 <= distance / (t-t0) <= .6:
            return 0., 0.
        # Require all three successive steps to support the same direction.
        # Compare speed and lateral error to reject centroid jumps.
        for (ax, ay, at), (bx, by, bt) in zip(history, history[1:]):
            sx, sy, dt = bx-ax, by-ay, bt-at
            forward = (sx*dx + sy*dy) / distance
            lateral = abs(sx*dy - sy*dx) / distance
            if not .035 <= forward / dt <= .65 or lateral > max(.008, .35*forward):
                return 0., 0.
            expected = distance * dt / (t-t0)
            if abs(forward - expected) > max(.008, .5*expected):
                return 0., 0.
        return dx/(t-t0), dy/(t-t0)

    def update(self, points, timestamp):
        if self.last_scan_time is not None and timestamp <= self.last_scan_time:
            return self.confirmed_predictions
        bins = {}
        for x, y in points:
            if math.isfinite(x) and math.isfinite(y):
                bins.setdefault((round(x/.13), round(y/.13)), []).append((x, y))
        candidates = [(sum(p[0] for p in pts)/len(pts), sum(p[1] for p in pts)/len(pts))
                      for pts in bins.values() if len(pts) > 1]

        # Mutually nearest matches avoid transferring motion history from a
        # disappearing return to a different surface cluster.
        nearest_old = {}
        nearest_new = {}
        for i, (x, y) in enumerate(candidates):
            for j, track in enumerate(self.tracks):
                if not .04 <= timestamp - track.timestamp <= .40:
                    continue
                d = math.hypot(x-track.x, y-track.y)
                if d >= .13:
                    continue
                if i not in nearest_old or d < nearest_old[i][0]:
                    nearest_old[i] = (d, j)
                if j not in nearest_new or d < nearest_new[j][0]:
                    nearest_new[j] = (d, i)

        updated = []
        predicted = []
        for i, (x, y) in enumerate(candidates):
            sample = (x, y, timestamp)
            history = (sample,)
            if i in nearest_old:
                _, j = nearest_old[i]
                if nearest_new[j][1] == i:
                    history = (*self.tracks[j].history[-3:], sample)
            vx, vy = self._motion(history)
            updated.append(Track(x, y, vx, vy, len(history), timestamp, history))
            if vx != 0. or vy != 0.:
                for horizon in (.25, .5, .75):
                    px, py = x+vx*horizon, y+vy*horizon
                    for dx, dy in ((0, 0), (.04, 0), (-.04, 0), (0, .04), (0, -.04)):
                        predicted.append((px+dx, py+dy))
        self.tracks = updated
        self.last_scan_time = timestamp
        self.confirmed_predictions = predicted
        return predicted
