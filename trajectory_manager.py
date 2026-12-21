"""Keep original A* and executable detour trajectories separate."""
from __future__ import annotations
import math
import time
from rrtx_planner import closest_on_path,path_suffix,length,point_at_distance


class TrajectoryManager:
    def __init__(self):
        self.reset()

    def reset(self):
        self.original=[]
        self.active=[]
        self.detour=[]
        self.rejoin=None
        self.revision=0
        self.committed_at=0.
        self.last_accepted_request=-1
        self.state='IDLE'
        self.clear_scans=0
        self.blocked_scans=0
        self.last_safety_scan=None
        self.rejoin_progress=None

    def initialize(self,path):
        self.reset()
        self.original=[tuple(map(float,p)) for p in path]
        self.active=list(self.original)
        self.state='GLOBAL_FOLLOW'
        self.revision+=1

    def adopt_detour(self,path,rejoin,request,now=None,executable=None,apply=None):
        if not path or len(path)<2 or request<=self.last_accepted_request:
            return None
        rejoin=tuple(rejoin)
        if length(path[-1],rejoin)>.06:
            return None
        _, projection = closest_on_path(rejoin, self.original)
        if projection is None or length(projection, rejoin) > .02:
            return None
        suffix=path_suffix(self.original,rejoin)
        complete=list(path)+suffix[1:]
        if not all(math.isfinite(x) for p in complete for x in p):
            return None
        if executable is not None:
            executable=[tuple(map(float,p)) for p in executable]
            if (len(executable)<2 or
                length(executable[0],path[0])>.02 or
                length(executable[-1],complete[-1])>.02 or
                not all(math.isfinite(v) for p in executable for v in p)):
                return None
            complete=executable
        if apply is not None and not apply(complete):
            return None
        self.detour=list(path)
        self.active=complete
        self.rejoin=rejoin
        self.revision+=1
        self.committed_at=time.monotonic() if now is None else now
        self.last_accepted_request=request
        self.state='DETOUR_FOLLOW'
        self.rejoin_progress=closest_on_path(rejoin, complete)[0]
        self.reset_safety_evidence()
        return complete

    def reset_safety_evidence(self):
        self.clear_scans = 0
        self.blocked_scans = 0
        self.last_safety_scan = None

    def observe_safety(self, scan_id, blocked):
        # Polling the controller repeatedly must not count one scan twice.
        if scan_id < 0 or scan_id == self.last_safety_scan:
            return
        self.last_safety_scan = scan_id
        self.clear_scans = 0 if blocked else self.clear_scans + 1
        self.blocked_scans = self.blocked_scans + 1 if blocked else 0

    def finish_detour(self, progress):
        if not self.detour or self.rejoin_progress is None or progress < self.rejoin_progress:
            return False
        # The accepted executable already includes the original route suffix.
        # Keep the controller path and its progress across this transition.
        self.detour = []
        self.rejoin = None
        self.rejoin_progress = None
        self.revision += 1
        self.state = "GLOBAL_REJOIN"
        return True

    def remaining_detour(self, progress):
        # The safety gate searches the forward route, allowing the same small
        # backwards pose corrections as the continuous follower.
        remaining = max(0., progress - .055)
        for i, (a, b) in enumerate(zip(self.active, self.active[1:])):
            segment = length(a, b)
            if remaining < segment:
                fraction = remaining / segment
                start = (a[0] + fraction * (b[0] - a[0]),
                         a[1] + fraction * (b[1] - a[1]))
                return [start, *self.active[i+1:]]
            remaining -= segment
        return self.active[-1:]

    def candidate_original(self,pose,max_connector=.15):
        """A curved candidate that approaches the original path tangentially.

        Uses the current accepted path tangent (not just the nearest point) to
        avoid snapping sideways on rejoin. The caller MUST collision-validate
        these new curve segments against static map and the live LiDAR layer.
        """
        if len(self.original)<2:
            return None
        progress,projection=closest_on_path(pose,self.original)
        if length(pose,projection)>max_connector:
            return None
        # Do not stitch to the nearest route point with an immediate 90°
        # corner. Rejoin at least 20cm FORWARD on the global route.
        join=point_at_distance(self.original,progress+.23)
        after=point_at_distance(self.original,progress+.29)
        if join is None or after is None:
            return None
        distance=length(pose,join)
        if distance<.045:
            return [tuple(pose)]+path_suffix(self.original,join)[1:]
        end_dir=(after[0]-join[0],after[1]-join[1])
        end_norm=math.hypot(*end_dir)
        if end_norm<1.e-5:
            # At end of A* route, use last segment bearing.
            prev=self.original[-2]
            end_dir=(join[0]-prev[0],join[1]-prev[1])
            end_norm=math.hypot(*end_dir)
        if end_norm<1.e-5:
            return None
        end_dir=(end_dir[0]/end_norm,end_dir[1]/end_norm)
        start_dir=(join[0]-pose[0],join[1]-pose[1])
        if self.active and len(self.active)>1:
            _,active_projection=closest_on_path(pose,self.active)
            active_progress,_=closest_on_path(active_projection,self.active)
            tangent_target=point_at_distance(self.active,active_progress+.08)
            if tangent_target is not None and length(pose,tangent_target)>.035:
                start_dir=(tangent_target[0]-pose[0],tangent_target[1]-pose[1])
        norm=math.hypot(*start_dir)
        if norm<1.e-6:return None
        start_dir=(start_dir[0]/norm,start_dir[1]/norm)
        # Cubic bridge starts along the current trajectory tangent and ends
        # along the original A* tangent, minimizing heading discontinuity.
        arm=max(.04,min(.13,distance*.33))
        p0=tuple(pose)
        p1=(pose[0]+arm*start_dir[0],pose[1]+arm*start_dir[1])
        p2=(join[0]-arm*end_dir[0],join[1]-arm*end_dir[1])
        arc=[]
        for j in range(9):
            t=j/8;u=1-t
            arc.append((u**3*p0[0]+3*u*u*t*p1[0]+3*u*t*t*p2[0]+t**3*join[0],
                        u**3*p0[1]+3*u*u*t*p1[1]+3*u*t*t*p2[1]+t**3*join[1]))
        return arc+path_suffix(self.original,join)[1:]

    def return_to_global(self,pose,route=None):
        route=list(route) if route is not None else self.candidate_original(pose)
        if not route:
            return None
        self.detour=[]
        self.rejoin=None
        self.active=route
        self.revision+=1
        self.state='GLOBAL_REJOIN'
        self.rejoin_progress=None
        self.reset_safety_evidence()
        return route


def forward_polyline(path,position,distance=.75,step=.035):
    """Return only the next motion corridor starting at current pose."""
    if not path:
        return [tuple(position)]
    _,proj=closest_on_path(position,path)
    suffix=path_suffix(path,proj)
    samples=[tuple(position),tuple(proj)]
    left=distance
    for a,b in zip(suffix,suffix[1:]):
        length_ab=length(a,b)
        count=max(1,math.ceil(min(left,length_ab)/step))
        for k in range(1,count+1):
            t=min(1.,(min(length_ab,left)*k/count)/max(length_ab,1.e-8))
            samples.append((a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])))
        left-=min(left,length_ab)
        if left<=0:break
    return samples


def local_rejoin_candidates(route, current, blocking_sample, tree):
    """Search just beyond the first live conflict for bounded rejoin options."""
    if len(route) < 2 or tree is None:
        return []
    total = sum(length(a, b) for a, b in zip(route, route[1:]))
    progress, _ = closest_on_path(current, route)
    blocked_at = progress
    if blocking_sample is not None:
        blocked_at = max(progress, closest_on_path(blocking_sample, route)[0])

    # Sample forward from the actual threat, with enough space to turn back
    # onto the route. The worker checks map clearance and the connector.
    start = min(total, max(progress + .20, blocked_at))
    end = min(total, start + .85)
    candidates = []
    last_station = -math.inf
    step = .04
    for i in range(math.ceil((end-start)/step) + 1):
        station = min(end, start+i*step)
        point = point_at_distance(route, station)
        ahead = point_at_distance(route, min(total, station+.10))
        if min(tree.query(point)[0], tree.query(ahead)[0]) < .125:
            continue
        if station - last_station < .11 and station < total - 1e-8:
            continue
        candidates.append(point)
        last_station = station
        if len(candidates) == 3:
            break
    return candidates
