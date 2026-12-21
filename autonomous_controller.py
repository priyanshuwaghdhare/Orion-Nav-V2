"""Track validated routes in MAP meters and radians.

Follow straight segments with stop-and-turn, or use continuous steering
for rounded global corners and detours.
The caller must collision-check the path and supply a fresh localized pose.
"""
from __future__ import annotations
import math
import time
from config import AUTONOMOUS_MAX_LINEAR_VELOCITY, MAX_ANGULAR_VELOCITY

STATE_IDLE = 'IDLE'
STATE_TURNING = 'TURNING'
STATE_DRIVING = 'DRIVING'
STATE_FINAL_APPROACH = 'FINAL_APPROACH'
STATE_FINAL_TURN = 'FINAL_TURN'
STATE_GOAL = 'GOAL'
STATE_FAULT = 'FAULT'
HEADING_TOLERANCE_RAD = math.radians(8)
POSITION_TOLERANCE_M = 0.005  # Intermediate corner capture, not goal tolerance.
FINAL_POSITION_TOLERANCE_M = 0.02
FINAL_APPROACH_RADIUS_M = 0.20
HEADING_KP = 0.6  # Taper turn speed over the last ~9.5 degrees.
DRIVING_HEADING_KP = 1.0
LOOKAHEAD_M = 0.05
MAX_PATH_ERROR_M = 0.03  # Stop; do not invent an unvalidated recovery route.
ROUNDED_REPLAN_ERROR_M = 0.020
ROUNDED_REPLAN_CURVE_SPEED_M_S = 0.012
DRIVE_HEADING_TOLERANCE_RAD = math.radians(8)
RETURN_TO_TURN_RAD = math.radians(15)
TURN_SETTLE_SECONDS = 0.60
SETTLE_MAX_YAW_RATE_RAD_S = math.radians(4.0)
MAX_SAMPLE_GAP_SECONDS = 0.75
MAX_START_SHIFT_M = 0.075  # Requires a fresh map collision check; not extra clearance.
START_RECHECK_DISTANCE_M = 0.01
TURN_PREDICTION_SECONDS = 0.35
TURN_BRAKE_BASE_RAD = math.radians(4)
TURN_MAX_BRAKE_RAD = math.radians(18)

class AutonomousController:
    def __init__(self, clock=None):
        # Optional clock permits deterministic offline settling tests.
        self._clock = clock if clock is not None else time.monotonic
        self.stop()

    @staticmethod
    def normalize_angle(angle):
        return (angle + math.pi) % (2 * math.pi) - math.pi

    def stop(self):
        self.path = []
        self.current_index = 0
        self.progress = 0.0
        self.goal_heading = 0.0
        self.state = STATE_IDLE
        self.last_error = None
        self._drive_enabled = False
        self._settle_since = None
        self._last_pose_time = None
        self._last_heading = None
        self._has_driven = False
        self._original_start = None
        self._path_validator = None
        self.path_revision = 0
        self.continuous_mode = False
        self.rounded_global = False
        self._curve_stops = ()
        self._curve_start = 0
        self._curve_origin = 0.0
        self._curve_align = False
        self.speed_limit = AUTONOMOUS_MAX_LINEAR_VELOCITY
        self._command_linear = 0.0
        self._command_angular = 0.0
        self.diagnostics = {}
        self._turn_target = None
        self._turn_phase = "ALIGN"
        self._turn_brake_since = None
        self._turn_last_sign = 0
        self._turn_context = None
        return 0.0, 0.0

    def set_path(self, path, goal_heading, path_validator=None, *, rounded_stops=None):
        """Load finite (x, y) vertices; invalid loads clear any old route."""
        self.stop()
        try:
            heading = float(goal_heading)
            if not math.isfinite(heading) or path is None:
                raise ValueError('Path and finite final heading are required.')
            vertices = []
            for point in path:
                if len(point) != 2:
                    raise ValueError('Each path vertex must contain exactly x and y.')
                x, y = map(float, point)
                if not math.isfinite(x) or not math.isfinite(y):
                    raise ValueError('Path coordinates must be finite.')
                if not vertices or math.dist(vertices[-1], (x, y)) > 1e-9:
                    vertices.append((x, y))
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f'Invalid global path: {exc}') from exc
        if not vertices:
            return False
        if rounded_stops is not None:
            stops = tuple(rounded_stops)
            if (len(vertices) != len(path) or len(vertices) < 2
                    or any(not isinstance(i, int) or not 0 < i < len(vertices) - 1
                           for i in stops)
                    or stops != tuple(sorted(set(stops)))):
                raise ValueError('Invalid rounded route or stop indices')
            self.rounded_global = self.continuous_mode = True
            self._curve_stops = stops
            self._curve_align = True
        self.path = vertices
        self._original_start = vertices[0]
        self._path_validator = path_validator
        self.goal_heading = self.normalize_angle(heading)
        self.state = STATE_TURNING
        return True

    def adopt_continuous_path(self, path, goal_heading=None):
        """Switch or repair the executable curve WITHOUT stopping/resetting.

        The normal set_path() and its tuned stop-at-vertex behavior remain
        unchanged. The original turn/brake final goal routines are reused.
        """
        if len(path)<2:
            return False
        points=[tuple(map(float,p)) for p in path]
        if any(len(p)!=2 or not all(math.isfinite(z) for z in p) for p in points):
            return False
        if not self.is_active():
            return False
        self.path=points
        self.continuous_mode=True
        self.rounded_global=False
        self._curve_stops=()
        self._curve_start=0
        self._curve_origin=0.
        self._curve_align=False
        self.diagnostics.pop('path_error',None)
        self.current_index=0
        self.progress=0.
        self.path_revision+=1
        if goal_heading is not None:
            self.goal_heading=self.normalize_angle(float(goal_heading))
        if self.state==STATE_TURNING and self._has_driven:
            self.state=STATE_DRIVING
        self._reset_turn()
        return True

    def set_speed_limit(self, maximum):
        self.speed_limit=max(0.,min(AUTONOMOUS_MAX_LINEAR_VELOCITY,float(maximum)))

    @staticmethod
    def _point_along(path, distance):
        for a,b in zip(path,path[1:]):
            d=math.dist(a,b)
            if d>=distance and d>0:
                f=distance/d
                return (a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]))
            distance-=d
        return path[-1]

    def _update_continuous(self,x,y,heading,yaw_rate,now,elapsed):
        """Speed-regulated pure pursuit with monotonic along-path progress.

        The old 0.16--0.29m lookahead and minimum 0.010m/s on sharp turns
        caused the robot to drive ahead while yaw was saturated. The new
        follower limits translational motion against curvature AND heading
        misalignment. It also retains arc-length progress between updates so
        bends do not jump backward when pose estimates fluctuate.
        """
        hard_stop = bool(self._curve_stops)
        end = self._curve_stops[0] if hard_stop else len(self.path) - 1
        section = self.path[self._curve_start:end + 1] if self.rounded_global else self.path
        goal=section[-1]
        remaining=math.dist((x,y),goal)
        tolerance = POSITION_TOLERANCE_M if hard_stop else FINAL_POSITION_TOLERANCE_M
        if remaining<=tolerance:
            if hard_stop:
                self._curve_origin += sum(math.dist(a, b) for a, b in zip(section, section[1:]))
                self.progress = self._curve_origin
                self._curve_start = end
                self._curve_stops = self._curve_stops[1:]
                self._curve_align = True
                self._reset_turn()
                self.state = STATE_TURNING
                self._command_linear = self._command_angular = 0.
                self.diagnostics['speed_limit_reason'] = 'CORNER_STOP'
                return 0., 0.
            self.state=STATE_FINAL_TURN
            self._command_linear=0.
            self._command_angular=0.
            aligned,angular=self._turn_command(self.goal_heading,heading,yaw_rate,now,'FINAL')
            if aligned:
                self.state=STATE_GOAL
                return 0.,0.
            return 0.,angular

        best_d=float('inf'); best_s=0.; accumulated=self._curve_origin
        for a,b in zip(section,section[1:]):
            dx,dy=b[0]-a[0],b[1]-a[1]
            seg=math.hypot(dx,dy)
            if seg<1.e-9:continue
            t=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/(seg*seg)))
            projection=(a[0]+t*dx,a[1]+t*dy)
            distance=math.dist((x,y),projection)
            s=accumulated+t*seg
            # Prefer the forward branch of a looping or close-parallel path.
            # Small backwards corrections remain possible for localization.
            if s+0.055>=self.progress and (distance<best_d or
                (abs(distance-best_d)<1.e-6 and s>best_s)):
                best_d=distance;best_s=s
            accumulated+=seg
        if not math.isfinite(best_d):
            return self._fault('No usable forward detour segment')
        self.diagnostics['path_error']=best_d
        self.diagnostics['tracking_mode']='ROUNDED_GLOBAL' if self.rounded_global else 'DETOUR'
        self.diagnostics['progress_m']=best_s
        error_limit = MAX_PATH_ERROR_M if self.rounded_global else .125
        if best_d > error_limit:
            if self.rounded_global and best_d <= .05:
                self.diagnostics['rounded_route_replan'] = True
            return self._fault(f'Continuous cross-track error exceeds {error_limit:.3f} m')
        self.progress=max(self.progress,best_s)

        # Short lookahead is essential for a 60--80cm detour, but the
        # steering command will still enforce the actual curvature limit.
        lookahead=max(.085,min(.145,.095+.55*max(0.,self._command_linear)))
        target=self._point_along(section,self.progress-self._curve_origin+lookahead)
        dx,dy=target[0]-x,target[1]-y
        local_y=-math.sin(heading)*dx+math.cos(heading)*dy
        d2=max(.0025,dx*dx+dy*dy)
        curvature=2.*local_y/d2
        heading_error=self.normalize_angle(math.atan2(dy,dx)-heading)
        self.diagnostics.update(heading_error=heading_error,curvature=curvature,
                                lookahead=lookahead)
        if self._curve_align or not self._has_driven:
            # Initial alignment keeps the firmware-proven brake/settle logic.
            initial=math.atan2(section[1][1]-y,section[1][0]-x)
            aligned,angular=self._turn_command(initial,heading,yaw_rate,now,'INITIAL')
            if not aligned:
                self.state=STATE_TURNING
                self._command_linear=0.
                self._command_angular=angular
                return 0.,angular
            self._has_driven=True
            self._curve_align=False
            self._reset_turn()

        # For large misalignment turn in place. At omega<=0.1rad/s there is
        # no physically possible way to follow a 10cm radius curve at 7.5cm/s.
        # Hysteresis prevents bouncing between DRIVING and TURNING.
        if abs(heading_error)>.65 or (self._turn_context=='DETOUR_CORRECTION'):
            if self._turn_context!='DETOUR_CORRECTION' or abs(heading_error)>.18:
                self.state=STATE_TURNING
                aligned,angular=self._turn_command(
                    math.atan2(dy,dx),heading,yaw_rate,now,'DETOUR_CORRECTION')
                self._command_linear=0.
                self._command_angular=angular
                if not aligned:
                    return 0.,angular
            self._reset_turn()

        # Pure pursuit already steers toward the lookahead point. Reserve
        # yaw authority for the small additional heading correction and
        # fit forward speed to the actual remaining steering budget.
        feedback = .035 * heading_error
        curve_speed = (.98 * MAX_ANGULAR_VELOCITY - abs(feedback)) / max(.20, abs(curvature))
        if (self.rounded_global and best_d >= ROUNDED_REPLAN_ERROR_M
                and curve_speed <= ROUNDED_REPLAN_CURVE_SPEED_M_S):
            self.diagnostics['rounded_route_replan'] = True
            return self._fault('Rounded corner needs a stop-and-turn route')
        approach_distance = max(remaining, accumulated - self.progress)
        approach_scale = min(1., approach_distance / FINAL_APPROACH_RADIUS_M)
        if not self.rounded_global and approach_distance > .06:
            # Recover cruise earlier on a clear detour exit. Keep the old
            # capture speed within the last 6 cm of the actual waypoint.
            approach_scale = min(1., .30 + .70 * (approach_distance - .06) / .10)
        approach_speed = AUTONOMOUS_MAX_LINEAR_VELOCITY * approach_scale
        requested, reason = min((self.speed_limit, 'LIDAR_SLOW' if
                                 self.speed_limit < AUTONOMOUS_MAX_LINEAR_VELOCITY else 'CRUISE'),
                                (curve_speed, 'CURVATURE'), (approach_speed, 'APPROACH'))
        if best_d>.06:
            requested*=max(.18,1.-(best_d-.06)/.065)
            reason = 'CROSS_TRACK'
        dt=max(.015,min(.16,elapsed if elapsed>0 else .05))
        # Slow down immediately for safety; accelerate gradually to reduce
        # the wheel-control jerk on the existing ESP32 firmware.
        v=min(self._command_linear+.16*dt,max(0.,requested))
        v=max(0.,v)
        self.diagnostics['speed_limit_reason'] = reason if v >= requested else 'ACCELERATING'
        desired_w=max(-MAX_ANGULAR_VELOCITY,min(MAX_ANGULAR_VELOCITY,
                      v*curvature+feedback))
        dw=1.1*dt
        w=max(self._command_angular-dw,min(self._command_angular+dw,desired_w))
        self._command_linear=v;self._command_angular=w
        self._has_driven=self._has_driven or v>0
        self.state=STATE_FINAL_APPROACH if remaining<FINAL_APPROACH_RADIUS_M else STATE_DRIVING
        return v,w

    def _fault(self, reason):
        diagnostics = self.diagnostics.copy()
        self.stop()
        self.diagnostics = diagnostics
        self.state = STATE_FAULT
        self.last_error = reason
        return 0.0, 0.0

    def _angular(self, error, gain=HEADING_KP):
        return max(-MAX_ANGULAR_VELOCITY,
                   min(MAX_ANGULAR_VELOCITY, gain * error))

    def _reset_turn(self):
        self._turn_target = None
        self._turn_phase = "ALIGN"
        self._turn_brake_since = None
        self._turn_last_sign = 0
        self._turn_context = None

    def _turn_command(self, target_heading, heading, yaw_rate, now, context):
        """Latched turn target, measured-rate braking and stop-before-reverse.

        Returns (aligned_and_stopped, angular_command). A stop is held for
        at least three firmware speed-update periods (3 x 200 ms). The
        observed yaw rate must also be low; elapsed time alone is insufficient.
        Tiny proportional commands are not assumed to produce tiny turns.
        """
        if self._turn_target is None or self._turn_context != context:
            self._reset_turn()
            self._turn_target = self.normalize_angle(target_heading)
            self._turn_context = context
        error = self.normalize_angle(self._turn_target - heading)
        sign = 1 if error >= 0 else -1
        self.diagnostics.update(heading_error=error, turn_target=self._turn_target,
                                turn_phase=self._turn_phase)
        if self._turn_phase == "BRAKE":
            # Keep commanding a real zero before any opposite turn command.
            self.diagnostics["turn_phase"] = "BRAKE"
            if now - self._turn_brake_since < TURN_SETTLE_SECONDS:
                return False, 0.0
            if not math.isfinite(yaw_rate) or abs(yaw_rate) > SETTLE_MAX_YAW_RATE_RAD_S:
                return False, 0.0
            if abs(error) <= DRIVE_HEADING_TOLERANCE_RAD:
                return True, 0.0
            self._turn_phase = "ALIGN"
            self._turn_last_sign = 0
            # Reassess once after the stopped observation, then correct.
            return False, 0.0

        closing_rate = max(0.0, sign * yaw_rate) if math.isfinite(yaw_rate) else 0.0
        # At a measured 20 deg/s, begin braking ~11 degrees before target.
        # Cap prediction to avoid treating localization jumps as huge inertia.
        brake_angle = min(TURN_MAX_BRAKE_RAD,
                          TURN_BRAKE_BASE_RAD + closing_rate * TURN_PREDICTION_SECONDS)
        crossed_target = self._turn_last_sign not in (0, sign)
        if (abs(error) <= DRIVE_HEADING_TOLERANCE_RAD
                or (closing_rate > SETTLE_MAX_YAW_RATE_RAD_S and abs(error) <= brake_angle)
                or crossed_target):
            self._turn_phase = "BRAKE"
            self._turn_brake_since = now
            self.diagnostics["turn_phase"] = "BRAKE"
            return False, 0.0
        self._turn_last_sign = sign
        self.diagnostics["turn_phase"] = "ALIGN"
        return False, self._angular(error)

    def update(self, x, y, heading):
        if not self.is_active():
            return 0.0, 0.0
        try:
            x, y, heading = float(x), float(y), float(heading)
            if not all(math.isfinite(v) for v in (x, y, heading)):
                raise ValueError('Non-finite pose')
        except (TypeError, ValueError, OverflowError):
            return self._fault('Invalid localized pose')
        now = self._clock()
        elapsed = 0.0
        yaw_rate = float("inf")
        if self._last_pose_time is not None:
            elapsed = now - self._last_pose_time
            if 0.0 < elapsed <= MAX_SAMPLE_GAP_SECONDS:
                yaw_rate = self.normalize_angle(heading - self._last_heading) / elapsed
            else:
                # A GUI scheduling gap is not a new heading error. Keep
                # driving state; telemetry freshness is enforced by the UI.
                # During a turn, do not count missing observations as settled.
                self._settle_since = None
        self._last_pose_time = now
        self._last_heading = heading

        self.diagnostics = {"dt": elapsed, "yaw_rate": yaw_rate,
                            "path_revision": self.path_revision}
        # In-place turns can shift the localized center. Before any forward
        # command, accept a small start adjustment ONLY if the caller validates
        # every resulting segment against the current map and footprint.
        if (not self._has_driven and self.current_index == 0 and len(self.path) > 1
                and math.dist((x, y), self.path[0]) > START_RECHECK_DISTANCE_M
                and self._path_validator is not None):
            shift = math.dist((x, y), self._original_start)
            if shift > MAX_START_SHIFT_M:
                return self._fault(f"Initial turn shifted pose {shift:.3f} m; new plan required")
            candidate = [(x, y)] + self.path[1:]
            try:
                safe = bool(self._path_validator(candidate))
            except Exception:
                safe = False
            if not safe:
                return self._fault("Initial-turn start adjustment failed map clearance check")
            self.path = candidate
            self.path_revision += 1
            self.progress = 0.0
            self._settle_since = None

        if self.continuous_mode:
            return self._update_continuous(x,y,heading,yaw_rate,now,elapsed)

        self._command_linear = 0.0
        final_segment = self.current_index >= len(self.path) - 2
        end = self.path[min(self.current_index + 1, len(self.path) - 1)]
        distance = math.hypot(end[0] - x, end[1] - y)
        tolerance = FINAL_POSITION_TOLERANCE_M if final_segment else POSITION_TOLERANCE_M
        if distance <= tolerance:
            if not final_segment:
                self.current_index += 1
                self.progress = 0.0
                self.state = STATE_TURNING
                self._reset_turn()
                self._drive_enabled = False
                self._settle_since = None
                return 0.0, 0.0
            self.state = STATE_FINAL_TURN
            self._drive_enabled = False
            aligned, angular = self._turn_command(
                self.goal_heading, heading, yaw_rate, now, "FINAL")
            if aligned:
                self.state = STATE_GOAL
                return 0.0, 0.0
            return 0.0, angular

        start = self.path[self.current_index]
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            return self._fault('Single-point path does not match current position')
        along = ((x-start[0])*dx + (y-start[1])*dy) / length
        projection = max(0.0, min(length, along))
        px, py = start[0] + projection*dx/length, start[1] + projection*dy/length
        path_error = math.hypot(x-px, y-py)
        self.diagnostics["path_error"] = path_error
        if path_error > MAX_PATH_ERROR_M:
            return self._fault(f"Path deviation {path_error:.3f} m exceeds 0.030 m on segment {self.current_index}")
        self.progress = max(self.progress, projection)
        # Bounded active-segment lookahead; no search over future segments.
        target_s = min(length, self.progress + LOOKAHEAD_M)
        tx, ty = start[0] + target_s*dx/length, start[1] + target_s*dy/length
        error = self.normalize_angle(math.atan2(ty-y, tx-x) - heading)
        self.diagnostics["heading_error"] = error
        # Hysteresis protects ordinary tracking from stop/start switching.
        if self._drive_enabled and abs(error) > RETURN_TO_TURN_RAD:
            self._drive_enabled = False
            self._reset_turn()
        if not self._drive_enabled:
            self.state = STATE_TURNING
            # Initial/corner alignment uses the active segment endpoint,
            # not a 5 cm lookahead point that moves with localization noise.
            # Recovery during driving retains the active-segment lookahead.
            target_heading = (math.atan2(end[1]-y, end[0]-x)
                              if not self._has_driven or self.progress <= POSITION_TOLERANCE_M
                              else math.atan2(ty-y, tx-x))
            aligned, angular = self._turn_command(
                target_heading, heading, yaw_rate, now, self.current_index)
            if not aligned:
                return 0.0, angular
            # If a validated start adjustment changed path direction materially,
            # align to the new path explicitly rather than jumping into motion.
            if abs(error) > RETURN_TO_TURN_RAD:
                self._reset_turn()
                # Latch a recovery bearing once. Reusing endpoint alignment
                # here would deadlock a robot starting with lateral offset.
                self._turn_target = math.atan2(ty-y, tx-x)
                self._turn_context = self.current_index
                return 0.0, 0.0
            self._drive_enabled = True
            self._reset_turn()
        self.diagnostics["heading_error"] = error
        angular = self._angular(error, DRIVING_HEADING_KP)
        self.state = STATE_FINAL_APPROACH if final_segment and distance < FINAL_APPROACH_RADIUS_M else STATE_DRIVING
        approach = AUTONOMOUS_MAX_LINEAR_VELOCITY * min(1.0, distance / FINAL_APPROACH_RADIUS_M)
        linear = min(self.speed_limit, approach)
        self._command_linear = linear
        self.diagnostics['speed_limit_reason'] = (
            'LIDAR_SLOW' if self.speed_limit < approach else
            ('APPROACH' if distance < FINAL_APPROACH_RADIUS_M else 'CRUISE')
        )
        self._has_driven = linear > 0.0 or self._has_driven
        return linear, angular

    def get_state(self):
        return self.state

    def is_active(self):
        return bool(self.path) and self.state not in (STATE_IDLE, STATE_GOAL, STATE_FAULT)

    def is_finished(self):
        return self.state == STATE_GOAL

