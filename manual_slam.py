"""Local 2-D scan-to-submap matching. No Qt, networking or motor commands.

This is a local mapping front end, not global loop closure. Coordinates use
+X forward, +Y left. The confirmed LiDAR translation is (0, 0).
"""
from collections import deque
import math
import time
import numpy as np
from scipy.spatial import cKDTree


class ScanNotReady(ValueError):
    """Wait for a telemetry sample after the end of this scan."""


def wrap(value):
    return (value + np.pi) % (2*np.pi) - np.pi


def transform(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + pose[:2]


def compose(a, b):
    xy = transform(np.asarray([b[:2]]), a)[0]
    return np.array([xy[0], xy[1], wrap(a[2]+b[2])])


def relative(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0]-a[0], b[1]-a[1]
    return np.array([c*dx+s*dy, -s*dx+c*dy, wrap(b[2]-a[2])])


def voxel(points, size=.035):
    points = np.asarray(points, dtype=float)
    _, indices = np.unique(np.floor(points/size).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(indices)]


def prepare_scan(scan_id, points, history, initial_pose, now, coverage):
    """Validate timing and de-skew into the scan-end robot frame.

    History rows are timestamp,x,y,theta in ODOM, not MAP. No endpoint clamping.
    """
    data = np.asarray([[p['receive_time'], p['x'], p['y']] for p in points], dtype=float)
    poses = np.asarray(history, dtype=float)
    if data.ndim != 2 or len(data) < 80 or data.shape[1] != 3 or not np.isfinite(data).all():
        raise ValueError('insufficient or invalid scan points')
    if poses.ndim != 2 or poses.shape[1] != 4 or len(poses) < 2 or not np.isfinite(poses).all():
        raise ScanNotReady('waiting for odometry history')
    if not np.isfinite(initial_pose).all() or not math.isfinite(now) or not math.isfinite(coverage):
        raise ValueError('invalid pose or scan metadata')
    if np.any(np.diff(poses[:, 0]) <= 0) or np.any(np.diff(data[:, 0]) < 0):
        raise ValueError('nonmonotonic sensor timestamps')
    start, end = data[0, 0], data[-1, 0]
    if not .025 <= end-start <= .35 or coverage < 80:
        raise ValueError('incomplete scan or invalid scan duration')
    if now-end > .65 or end-now > .05:
        raise ValueError('stale or future scan')
    if start < poses[0, 0]:
        raise ValueError('scan predates odometry history')
    if end > poses[-1, 0]:
        raise ScanNotReady('waiting for scan-end odometry')
    left = max(0, np.searchsorted(poses[:, 0], start, side='right')-1)
    right = min(len(poses)-1, np.searchsorted(poses[:, 0], end, side='left'))
    if np.max(np.diff(poses[left:right+1, 0]), initial=0) > .12:
        raise ValueError('odometry gap exceeds 120 ms')
    xy = np.column_stack([np.interp(data[:, 0], poses[:, 0], poses[:, j]) for j in (1,2)])
    theta = np.interp(data[:, 0], poses[:, 0], np.unwrap(poses[:, 3]))
    ref = np.array([xy[-1,0], xy[-1,1], theta[-1]])
    if np.linalg.norm(xy[-1]-xy[0]) > .12 or abs(theta[-1]-theta[0]) > .4:
        raise ValueError('implausible motion during one scan')
    c, s = np.cos(theta), np.sin(theta)
    world = xy + np.column_stack((c*data[:,1]-s*data[:,2], s*data[:,1]+c*data[:,2]))
    inverse = np.array([[math.cos(ref[2]), -math.sin(ref[2])],
                        [math.sin(ref[2]), math.cos(ref[2])]])
    local = (world-ref[:2]) @ inverse
    origins = (xy-ref[:2]) @ inverse
    valid = (np.linalg.norm(data[:,1:],axis=1) >= .12) & (np.linalg.norm(data[:,1:],axis=1) <= 8.)
    if valid.sum() < 80:
        raise ValueError('too few usable ranges')
    return dict(scan_id=int(scan_id), end_time=float(end), odom=ref,
                points=local[valid], origins=origins[valid],
                initial_pose=np.asarray(initial_pose,dtype=float))


class ManualSlam:
    """Bounded rolling keyframe map with conservative point-to-line ICP."""
    def __init__(self):
        self.frames = deque(maxlen=24)
        self.pose = None
        self.odom = None
        self.key_pose = None
        self.tree = None
        self.target = None
        self.normals = None
        self.normal_valid = None
        self.failures = 0

    def _rebuild(self):
        target = voxel(np.concatenate([frame for frame in self.frames]), .035)
        # Bound work even in a large room.
        if len(target) > 16000:
            target = target[np.linspace(0,len(target)-1,16000,dtype=int)]
        self.target = target
        self.tree = cKDTree(target)
        _, indices = self.tree.query(target,k=min(9,len(target)))
        neighbours = target[indices]
        centred = neighbours-neighbours.mean(axis=1,keepdims=True)
        cov = np.einsum('nki,nkj->nij',centred,centred)/neighbours.shape[1]
        values, vectors = np.linalg.eigh(cov)
        self.normals = vectors[:,:,0]
        self.normal_valid = (values[:,0] < .20*np.maximum(values[:,1],1e-9)) & (values[:,1] > 1e-5)

    def _match(self, source, predicted):
        pose = predicted.copy()
        ratio, rmse, conditioning = 0., float('inf'), 0.
        for iteration in range(16):
            world = transform(source,pose)
            distances, ids = self.tree.query(world)
            valid = (distances < .20) & self.normal_valid[ids]
            if valid.sum() < 50:
                return None, dict(reason='too few surface matches')
            q, n = self.target[ids[valid]], self.normals[ids[valid]]
            p = world[valid]
            residual = np.sum(n*(p-q),axis=1)
            weights = np.minimum(1., .035/np.maximum(np.abs(residual),1e-9))
            rotated = p-pose[:2]
            j = np.column_stack((n, -n[:,0]*rotated[:,1]+n[:,1]*rotated[:,0]))
            radius = max(1., float(np.median(np.linalg.norm(rotated,axis=1))))
            scaled = j.copy(); scaled[:,2] /= radius
            eig = np.linalg.eigvalsh(scaled.T @ (scaled*weights[:,None]))
            conditioning = float(eig[0]/max(eig[-1],1e-9))
            if conditioning < .003:
                return None, dict(reason='ambiguous geometry', conditioning=conditioning)
            h = j.T @ (j*weights[:,None])
            delta = np.linalg.solve(h+np.eye(3)*1e-6, -j.T @ (weights*residual))
            if np.linalg.norm(delta[:2]) > .12 or abs(delta[2]) > math.radians(5):
                return None, dict(reason='unstable alignment step')
            pose += delta;pose[2]=wrap(pose[2])
            if np.linalg.norm(delta[:2]) < .0005 and abs(delta[2]) < .0003:
                break
        world = transform(source,pose)
        distances, ids = self.tree.query(world)
        valid = (distances < .12) & self.normal_valid[ids]
        ratio = float(valid.mean())
        if valid.any():
            residual = np.sum(self.normals[ids[valid]]*(world[valid]-self.target[ids[valid]]),axis=1)
            rmse = float(np.sqrt(np.mean(np.minimum(residual**2, .12**2))))
        correction = relative(predicted,pose)
        diagnostics = dict(ratio=ratio, rmse=rmse if math.isfinite(rmse) else None, conditioning=conditioning,
                           correction_m=float(np.linalg.norm(correction[:2])),
                           correction_deg=float(math.degrees(correction[2])))
        if ratio < .55 or rmse > .045 or np.linalg.norm(correction[:2]) > .20 or abs(correction[2]) > math.radians(8):
            return None, dict(diagnostics,reason='alignment confidence below threshold')
        return pose, diagnostics

    def process(self, request, *, defer_commit=False):
        started = time.perf_counter()
        points = np.asarray(request['points'])
        origins = np.asarray(request['origins'])
        odom = np.asarray(request['odom'])
        source = voxel(points,.04)
        result = dict(scan_id=request['scan_id'], end_time=request['end_time'], accepted=False)
        if len(source) < 60 or not np.isfinite(points).all() or not np.isfinite(odom).all():
            return dict(result, reason='insufficient finite geometry')
        if self.pose is None:
            # First valid scan defines the initial local map; no fabricated match score.
            pose = np.asarray(request['initial_pose']).copy()
            diagnostics = dict(reason='initial map seed', ratio=None, rmse=None)
        else:
            motion = relative(self.odom,odom)
            if np.linalg.norm(motion[:2]) > .5 or abs(motion[2]) > math.radians(35):
                return dict(result,reason='tracking lost: stop and start a new mapping session')
            predicted = compose(self.pose,motion)
            pose, diagnostics = self._match(source,predicted)
            if pose is None:
                self.failures += 1
                return dict(result, **diagnostics, failures=self.failures)
        self.failures = 0
        world = transform(points,pose)
        starts = transform(origins,pose)
        result.update(accepted=True, pose=pose, rays=np.column_stack((starts,world)), **diagnostics)
        if not defer_commit:
            self.commit(odom, result)
        result['elapsed_ms'] = (time.perf_counter()-started)*1000
        return result

    def commit(self, odom, result):
        """Advance the tracking pose and keyframes only for a delivered scan."""
        pose = result['pose']
        self.pose, self.odom = pose.copy(), np.asarray(odom).copy()
        key_delta = None if self.key_pose is None else relative(self.key_pose,pose)
        if key_delta is None or np.linalg.norm(key_delta[:2]) >= .06 or abs(key_delta[2]) >= math.radians(3):
            self.frames.append(voxel(result['rays'][:, 2:], .035))
            self.key_pose = pose.copy()
            self._rebuild()


def worker_main(input_queue, output_queue):
    engine = ManualSlam()
    proposal = None
    output_queue.put({'ready': True})
    while True:
        request = input_queue.get()
        if request is None:
            return
        try:
            confirmed = request.get('commit_scan_id')
            if confirmed is not None:
                if proposal is None or proposal[1]['scan_id'] != confirmed:
                    raise ValueError('scan commit does not match the outstanding result')
                engine.commit(*proposal)
            proposal = None
            result = engine.process(request, defer_commit=True)
            if result['accepted']:
                proposal = (request['odom'], result)
        except Exception as exc:
            result = dict(scan_id=request['scan_id'], end_time=request['end_time'],
                          accepted=False, reason=f'worker error: {type(exc).__name__}: {exc}', fatal=True)
        output_queue.put(result)
