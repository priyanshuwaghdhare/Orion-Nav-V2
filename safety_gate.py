"""Independent route-threat and sensor-freshness gate for autonomous driving."""
from __future__ import annotations
import math
import time
import numpy as np
from scipy.spatial import cKDTree
from config import (ROBOT_COLLISION_CLEARANCE_M, RRTX_SCAN_TIMEOUT_S,
                    RRTX_SLOW_DISTANCE_M, RRTX_BRAKE_DISTANCE_M,
                    AUTONOMOUS_MAX_LINEAR_VELOCITY)
from trajectory_manager import forward_polyline

class RouteSafetyGate:
    def __init__(self):
        self.last_scan_time=None
        self.raw_points=[]
        self.predicted=[]
        self.tree=None
        self.points=[]
        self.raw_count=0

    def update_scan(self,points,timestamp,predicted=()):
        self.last_scan_time=float(timestamp)
        self.raw_points=[p for p in points if len(p)==2 and all(math.isfinite(v) for v in p)]
        self.predicted=[p for p in predicted if len(p)==2 and all(math.isfinite(v) for v in p)]
        self.points=self.raw_points+self.predicted
        self.raw_count=len(self.raw_points)
        self.tree=cKDTree(np.asarray(self.points,dtype=float)) if self.points else None

    def inspect(self,pose,path,velocity=0.,now=None):
        now=time.monotonic() if now is None else now
        if (self.last_scan_time is None or now-self.last_scan_time>RRTX_SCAN_TIMEOUT_S or
            self.last_scan_time>now+.10 or self.tree is None):
            return {'status':'STOP','distance':0.,'reason':'STALE_OR_EMPTY_LIDAR'}
        if not path or not all(math.isfinite(float(x)) for x in pose):
            return {'status':'STOP','distance':0.,'reason':'INVALID_PATH_OR_POSE'}
        lookahead=RRTX_SLOW_DISTANCE_M+.12
        samples=forward_polyline(path,pose,lookahead,step=.03)
        distances,indices=self.tree.query(np.asarray(samples,dtype=float),workers=1)
        travelled=0.
        obstacle_distance=math.inf
        conflict={}
        for i,(p,d) in enumerate(zip(samples,distances)):
            if i:travelled+=math.dist(samples[i-1],p)
            if d<ROBOT_COLLISION_CLEARANCE_M+.012:
                obstacle_distance=travelled
                index=int(indices[i])
                conflict=dict(blocking_point=tuple(map(float,self.points[index])),
                              blocking_sample=tuple(map(float,p)),
                              obstacle_source="raw" if index<self.raw_count else "predicted")
                break
        if math.isinf(obstacle_distance):
            return {'status':'CLEAR','distance':math.inf,'reason':'CLEAR_CORRIDOR'}
        # Conservatively include response latency and deceleration, not just
        # the robot-radius inflation. A straight gate uses measured speed if
        # available, falling back to the allowed autonomous maximum.
        v=min(AUTONOMOUS_MAX_LINEAR_VELOCITY,max(0.,float(velocity)))
        stopping=v*v/(2*.18)+v*.28+.075
        threshold=max(RRTX_BRAKE_DISTANCE_M,stopping)
        if obstacle_distance <= threshold:
            return {'status':'STOP','distance':obstacle_distance,'reason':'BRAKING_CLEARANCE',**conflict}
        return {'status':'SLOW','distance':obstacle_distance,'reason':'PATH_BLOCKED',**conflict}
