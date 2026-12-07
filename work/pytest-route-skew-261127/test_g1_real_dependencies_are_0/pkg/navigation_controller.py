"""Pure geometry and control logic for WaypointPilot ``navigation_v3`` (S2).

No ROS imports: every function is a pure function of its arguments, so the
sign conventions, saturation and failure codes can be tested offline before any
controller is allowed to publish.

Reference frame: the caller passes the control pose in the frame the targets
live in (currently ``map``) and must use ONE confirmed reference point for both
the path and the pose (plan section 7.1: "C 与 B 重合时直接使用现有 base 位姿").
This module does not know about B/C; it only does the maths.
"""
import math
from dataclasses import dataclass

FAIL_CORRIDOR = 'corridor_exceeded'
FAIL_PAST_GOAL = 'past_goal'
FAIL_BEHIND = 'target_behind'
FAIL_INVALID = 'invalid_pose'
FAIL_UNREACHABLE = 'unreachable_curvature'


def wrap_angle(angle):
    """Wrap to (-pi, pi]."""

    return math.atan2(math.sin(angle), math.cos(angle))


def _finite(*values):
    return all(isinstance(value, (int, float)) and math.isfinite(value)
               for value in values)


@dataclass(frozen=True)
class SegmentConfig:
    lookahead_m: float = 0.25
    epsilon_m: float = 0.02
    max_linear_m_s: float = 0.05
    max_angular_rad_s: float = 0.15
    approach_linear_m_s: float = 0.03
    approach_radius_m: float = 0.30
    corridor_m: float = 0.12
    heading_align_rad: float = 0.06
    #: 1/m.  Candidate bound (0.25 m radius), NOT a measured site value: the
    #: plan forbids reusing the 0.12 m shadow radius.  A normal 5 cm correction
    #: at the 0.25 m lookahead needs about 1.5 1/m, so the default must stay
    #: above that or ordinary corrections would be refused.
    curvature_limit: float = 4.0


@dataclass(frozen=True)
class SegmentCommand:
    linear: float
    angular: float
    along_m: float
    cross_track_m: float
    heading_error_rad: float
    curvature: float
    remaining_m: float
    reachable: bool = True
    reason: str = ''
    #: Along-segment distance of the pursuit point actually used.
    lookahead_s: float = 0.0
    #: Pursuit point in map coordinates.
    lookahead_point: tuple = (0.0, 0.0)

    @property
    def failed(self):
        return not self.reachable


def track_segment(pose, start, goal, config=None):
    """Bounded line-segment pursuit for one edge (plan section 7.1)."""

    config = config or SegmentConfig()
    px, py, yaw = pose[0], pose[1], pose[2]
    ax, ay = start[0], start[1]
    bx, by = goal[0], goal[1]
    if not _finite(px, py, yaw, ax, ay, bx, by):
        return SegmentCommand(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              reachable=False, reason=FAIL_INVALID)

    dx = bx - ax
    dy = by - ay
    length = math.hypot(dx, dy)
    if length < 1e-6:
        return SegmentCommand(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              reachable=False, reason=FAIL_INVALID)
    ux, uy = dx / length, dy / length
    nx, ny = -uy, ux

    rx, ry = px - ax, py - ay
    along = rx * ux + ry * uy
    cross = rx * nx + ry * ny
    remaining = length - along

    # lookahead point, clipped to the segment so we never chase past the goal
    look = min(max(along + config.lookahead_m, 0.0), length)
    qx = ax + ux * look
    qy = ay + uy * look
    lookahead = {'lookahead_s': look, 'lookahead_point': (qx, qy)}

    if abs(cross) > config.corridor_m:
        return SegmentCommand(0.0, 0.0, along, cross, 0.0, 0.0, remaining,
                              reachable=False, reason=FAIL_CORRIDOR,
                              **lookahead)

    vx = qx - px
    vy = qy - py
    distance = math.hypot(vx, vy)
    if distance < 1e-9:
        heading_error = 0.0
        curvature = 0.0
    else:
        alpha = wrap_angle(math.atan2(vy, vx) - yaw)
        heading_error = alpha
        curvature = 2.0 * math.sin(alpha) / max(distance, config.epsilon_m)

    if remaining < -config.lookahead_m:
        return SegmentCommand(0.0, 0.0, along, cross, heading_error, curvature,
                              remaining, reachable=False, reason=FAIL_PAST_GOAL,
                              **lookahead)
    if abs(heading_error) > math.pi / 2.0 and remaining < config.approach_radius_m:
        return SegmentCommand(0.0, 0.0, along, cross, heading_error, curvature,
                              remaining, reachable=False, reason=FAIL_BEHIND,
                              **lookahead)

    speed = config.max_linear_m_s
    if remaining < config.approach_radius_m:
        speed = min(speed, config.approach_linear_m_s)
    # never ask for more angular rate than allowed: trade speed for curvature
    if abs(curvature) > 1e-6:
        allowed = config.max_angular_rad_s / abs(curvature)
        speed = min(speed, allowed)
    if config.curvature_limit > 0.0 and abs(curvature) > config.curvature_limit:
        return SegmentCommand(0.0, 0.0, along, cross, heading_error, curvature,
                              remaining, reachable=False,
                              reason=FAIL_UNREACHABLE, **lookahead)
    speed = max(0.0, speed)
    angular = max(-config.max_angular_rad_s,
                  min(config.max_angular_rad_s, speed * curvature))
    return SegmentCommand(speed, angular, along, cross, heading_error,
                          curvature, remaining, **lookahead)


@dataclass(frozen=True)
class ArrivalTolerance:
    long_m: float = 0.05
    lat_m: float = 0.05
    yaw_rad: float = math.radians(3.0)
    stable_s: float = 0.5
    min_distinct_stamps: int = 5


class ArrivalJudge:
    """Longitudinal / lateral / yaw arrival with a stability window.

    Errors are measured along the approach axis so a vehicle that stops 6 cm
    long but perfectly centred cannot pass as "arrived" (plan section 8.3).
    """

    def __init__(self, tolerance=None):
        self.tolerance = tolerance or ArrivalTolerance()
        self._since = None
        self._stamps = set()

    def reset(self):
        self._since = None
        self._stamps.clear()

    def errors(self, pose, goal, unit):
        """Return (e_long, e_lat, e_yaw) for pose vs goal along unit."""

        px, py, yaw = pose[0], pose[1], pose[2]
        gx, gy = goal[0], goal[1]
        ux, uy = unit
        nx, ny = -uy, ux
        dx, dy = gx - px, gy - py
        return (dx * ux + dy * uy, dx * nx + dy * ny, wrap_angle(goal[2] - yaw))

    def update(self, now, pose, goal, unit, stamp=None):
        tol = self.tolerance
        if not _finite(pose[0], pose[1], pose[2], goal[0], goal[1], goal[2]):
            self.reset()
            return {'satisfied': False, 'e_long': None, 'e_lat': None,
                    'e_yaw': None, 'reason': FAIL_INVALID}
        e_long, e_lat, e_yaw = self.errors(pose, goal, unit)
        inside = (abs(e_long) <= tol.long_m and abs(e_lat) <= tol.lat_m
                  and abs(e_yaw) <= tol.yaw_rad)
        if not inside:
            self.reset()
            return {'satisfied': False, 'e_long': e_long, 'e_lat': e_lat,
                    'e_yaw': e_yaw, 'reason': 'outside_tolerance'}
        if self._since is None:
            self._since = now
            self._stamps.clear()
        if stamp is not None:
            self._stamps.add(stamp)
        held = now - self._since
        enough = (held >= tol.stable_s
                  and len(self._stamps) >= tol.min_distinct_stamps)
        return {'satisfied': bool(enough), 'e_long': e_long, 'e_lat': e_lat,
                'e_yaw': e_yaw,
                'held_s': held, 'stamps': len(self._stamps),
                'reason': 'stable' if enough else 'settling'}


class ProgressWatch:
    """Detect "commands are moving but the robot is not" (plan section 7.2)."""

    def __init__(self, window_s=3.0, min_progress_m=0.02):
        self.window_s = float(window_s)
        self.min_progress_m = float(min_progress_m)
        self._start = None
        self._start_along = None
        self._last_along = None

    def reset(self):
        self._start = None
        self._start_along = None
        self._last_along = None

    def update(self, now, along, commanding):
        if along is not None:
            self._last_along = along
        if not commanding:
            self.reset()
            return {'stalled': False, 'progress_m': 0.0, 'window_s': 0.0}
        if self._start is None or self._start_along is None:
            self._start = now
            self._start_along = along
            return {'stalled': False, 'progress_m': 0.0, 'window_s': 0.0}
        progress = 0.0
        if along is not None and self._start_along is not None:
            progress = along - self._start_along
        held = now - self._start
        if held >= self.window_s:
            if progress < self.min_progress_m:
                self.reset()
                return {'stalled': True, 'progress_m': progress,
                        'window_s': held}
            self._start = now
            self._start_along = along
            held = 0.0
            progress = 0.0
        return {'stalled': False, 'progress_m': progress, 'window_s': held}
