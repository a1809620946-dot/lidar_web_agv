"""navigation_v3 route controller (S2): bounded pursuit with a stop contract.

Why a second controller exists
------------------------------
The V2 pilot (:class:`simple_follower_ros2.waypoint_pilot.WaypointPilot`) drives
a whole segment with a linear speed only and falls back to "stop, rotate, drive
again" as soon as the heading or the cross-track error passes 0.12 rad /
0.12 m.  It therefore cannot track a line and it gives no final-pose guarantee
(report 37 section 5).  Plan section 7 asks for continuous correction with an
explicit, testable boundary.  This module is that boundary and nothing else: it
has no ROS imports, it never publishes, and it returns the same ``PilotOutput``
the existing ``_spin_route`` loop already consumes, so ``station_demo`` stays
the single non-zero velocity exit.

What must exist before S2 may publish (report 39 P1/P2)
-------------------------------------------------------
* Stop contract: inside the arrival tolerance the command is exactly zero and
  stays zero while the stability window (0.5 s *and* >= 5 distinct pose
  stamps) runs.  If the window cannot be proven the segment FAILS with
  ``arrival_unconfirmed``; it never "keeps driving until it looks right".
* Limits: 0.10 m/s^2 and 0.30 rad/s^2 candidate accelerations applied at the
  single 20 Hz exit.  A commanded stop is not smoothed: it is zero immediately.
* Failure codes instead of silent re-alignment: ``corridor_exceeded``,
  ``past_goal``, ``target_behind``, ``unreachable_curvature``, ``stalled``,
  ``segment_timeout``, ``arrival_unconfirmed``, ``arrival_drift``,
  ``invalid_pose`` and ``invalid_route``.  Every one of them outputs zero and
  leaves the stop to the existing ``begin_stop`` path.
* Shadow sampling (:class:`ShadowRun`): the same controller can be stepped next
  to the V2 pilot without publishing, so old and new can be compared on the
  same route (plan section 7).

Defaults are the *candidate* first low-speed values of plan section 7.2, not
measured vehicle parameters.  They are deliberately slower than the V2 values
(0.12 m/s, 0.45 rad/s); raising them is a separate, measured experiment.
"""

import math
from collections import Counter, deque
from dataclasses import dataclass, replace

from simple_follower_ros2.navigation_controller import (
    FAIL_BEHIND,
    FAIL_CORRIDOR,
    FAIL_INVALID,
    FAIL_PAST_GOAL,
    FAIL_UNREACHABLE,
    ArrivalJudge,
    ArrivalTolerance,
    ProgressWatch,
    SegmentConfig,
    track_segment,
)
from simple_follower_ros2.ordinary_arrival import (
    FAIL_DRIFT as ARRIVAL_DRIFT,
    FAIL_FEEDBACK_STALE,
    FAIL_INTERRUPTED,
    FAIL_START_ANCHOR,
    FAIL_STOP_NOT_CONFIRMED,
    FAIL_TIMEOUT as ARRIVAL_TIMEOUT,
    FAIL_TURN_NOT_ALLOWED,
    FAIL_YAW_LIMIT,
    FAIL_YAW_UNCONFIRMED,
    POLICY_INCOMING_HEADING_V1,
    ROLE_ORDINARY_STOP,
    ROLE_START_ANCHOR,
    YAW_SOURCE_INCOMING,
    YAW_SOURCE_NONE,
    OrdinaryStopParams,
    StopWindow,
)
from simple_follower_ros2.waypoint_pilot import (
    PilotOutput,
    PilotState,
    wrap_angle,
)

PILOT_LEGACY = 'legacy'
PILOT_V3 = 'navigation_v3'
PILOT_V3_SHADOW = 'navigation_v3_shadow'
PILOT_MODES = (PILOT_LEGACY, PILOT_V3, PILOT_V3_SHADOW)
#: Board-level interlock for the *driving* navigation_v3 controller.  A mission
#: snapshot may ask for it, but only a deliberate environment switch lets it
#: publish (plan 11.2: only explicitly selected test tasks run).
PILOT_V3_ENABLE_ENV = 'STATION_PILOT_V3_ENABLE'

#: New failure codes (the segment ones come from ``navigation_controller``).
FAIL_STALLED = 'stalled'
FAIL_TIMEOUT = 'segment_timeout'
FAIL_ARRIVAL = 'arrival_unconfirmed'
FAIL_DRIFT = 'arrival_drift'
FAIL_ROUTE = 'invalid_route'

_MODE_ALIASES = {
    '': PILOT_LEGACY,
    'legacy': PILOT_LEGACY,
    'v2': PILOT_LEGACY,
    'default': PILOT_LEGACY,
    'navigation_v3': PILOT_V3,
    'nav_v3': PILOT_V3,
    'v3': PILOT_V3,
    'navigation_v3_shadow': PILOT_V3_SHADOW,
    'nav_v3_shadow': PILOT_V3_SHADOW,
    'v3_shadow': PILOT_V3_SHADOW,
}


def normalize_pilot_mode(value, default=PILOT_LEGACY):
    """Map a mission-snapshot value to a known mode.

    Anything that is not explicitly understood becomes ``default`` (the V2
    pilot).  An unknown string must never enable a new behaviour: the caller
    logs the difference instead (plan section 11.2).
    """

    if value is None:
        return default
    if not isinstance(value, str):
        return default
    return _MODE_ALIASES.get(value.strip().lower(), default)


def pilot_mode_known(value):
    """True when ``value`` names a mode this build implements."""

    if value is None:
        return True
    if not isinstance(value, str):
        return False
    return value.strip().lower() in _MODE_ALIASES


def start_refusal(mode, v3_enabled):
    """Why this route may not start, or ``None`` when it may.

    Kept here (not in the ROS node) so the interlock itself is unit tested: a
    database row or an HTTP client must not be able to enable a new control law
    by itself.
    """

    if mode == PILOT_V3 and not v3_enabled:
        return (
            '任务请求 navigation_v3 控制器，但板端未启用'
            f'（{PILOT_V3_ENABLE_ENV}=1 且影子对比完成后才允许），任务未启动',
            'PILOT_V3_DISABLED')
    return None


def route_failure_reason_code(output):
    """Mission reason code for a terminal pilot output.

    The V2 pilot has no machine-readable reason, so it keeps the historical
    ``ROUTE_FAILED`` / ``ROUTE_CANCELED`` codes; navigation_v3 reports why.
    """

    if output.reason:
        return 'ROUTE_' + output.reason.upper()
    if output.state == PilotState.CANCELED:
        return 'ROUTE_CANCELED'
    return 'ROUTE_FAILED'


def percentile(values, fraction):
    """Nearest-rank percentile of a finite sample; ``None`` when empty."""

    ordered = sorted(value for value in values if value is not None)
    if not ordered:
        return None
    if fraction <= 0.0:
        return ordered[0]
    index = int(round((len(ordered) - 1) * min(fraction, 1.0)))
    return ordered[max(0, min(len(ordered) - 1, index))]


def _finite(*values):
    return all(isinstance(value, (int, float)) and math.isfinite(value)
               for value in values)


def _clamp(value, low, high):
    return max(low, min(high, value))


@dataclass(frozen=True)
class V3Limits:
    """Candidate first-phase bounds (plan section 7.2) plus the 8.3 criteria."""

    max_linear_m_s: float = 0.05
    approach_linear_m_s: float = 0.03
    max_angular_rad_s: float = 0.15
    align_gain: float = 1.8
    align_min_angular_rad_s: float = 0.06
    align_tolerance_rad: float = 0.06
    align_stable_s: float = 0.35
    hold_s: float = 0.25
    max_linear_accel_m_s2: float = 0.10
    max_angular_accel_rad_s2: float = 0.30
    max_dt_s: float = 0.5
    lookahead_m: float = 0.25
    epsilon_m: float = 0.02
    corridor_m: float = 0.12
    approach_radius_m: float = 0.30
    curvature_limit: float = 4.0
    progress_window_s: float = 3.0
    progress_min_m: float = 0.02
    arrival_timeout_s: float = 3.0
    terminal_timeout_s: float = 20.0
    min_segment_timeout_s: float = 45.0
    max_segment_timeout_s: float = 600.0
    segment_timeout_margin: float = 1.5
    arrival_long_m: float = 0.05
    arrival_lat_m: float = 0.05
    arrival_yaw_rad: float = math.radians(3.0)
    arrival_stable_s: float = 0.5
    arrival_min_stamps: int = 5
    #: Trigger band for "stop and start proving arrival".  It is tighter than
    #: the acceptance box on purpose: stopping the first time |e_long| <= 5 cm
    #: would make every coarse arrival a 5 cm error before docking even starts.
    #: ``-arrival_long_m <= e_long <= stop_long_m`` keeps an overshoot inside
    #: the acceptance box acceptable instead of turning it into ``past_goal``.
    stop_long_m: float = 0.02
    stop_lat_m: float = 0.03
    #: Same idea for the final yaw: correct to 1 deg, accept at 3 deg.
    stop_yaw_rad: float = math.radians(1.0)
    terminal_turn_limit_rad: float = math.pi / 2.0

    def segment_config(self):
        return SegmentConfig(
            lookahead_m=self.lookahead_m,
            epsilon_m=self.epsilon_m,
            max_linear_m_s=self.max_linear_m_s,
            max_angular_rad_s=self.max_angular_rad_s,
            approach_linear_m_s=self.approach_linear_m_s,
            approach_radius_m=self.approach_radius_m,
            corridor_m=self.corridor_m,
            heading_align_rad=self.align_tolerance_rad,
            curvature_limit=self.curvature_limit,
        )

    def arrival_tolerance(self):
        return ArrivalTolerance(
            long_m=self.arrival_long_m,
            lat_m=self.arrival_lat_m,
            yaw_rad=self.arrival_yaw_rad,
            stable_s=self.arrival_stable_s,
            min_distinct_stamps=self.arrival_min_stamps,
        )


class CommandLimiter:
    """Bounded rate of change at the controller exit (plan section 7.2).

    ``apply`` returns ``(linear, angular, status)``.  ``status`` is ``''`` for
    a normal command, ``'stop'`` when the requested command is zero and
    ``'invalid_time'`` when the clock did not advance: in that case the caller
    gets zero for this cycle and the limiter keeps its state, because guessing
    a dt would hand the chassis a jump.
    """

    def __init__(self, limits=None):
        self.limits = limits or V3Limits()
        self.linear = 0.0
        self.angular = 0.0
        self.last_time = None

    def reset(self):
        self.linear = 0.0
        self.angular = 0.0
        self.last_time = None

    def apply(self, linear, angular, now):
        limits = self.limits
        if not _finite(linear, angular, now):
            self.reset()
            return 0.0, 0.0, 'invalid_command'
        if linear == 0.0 and angular == 0.0:
            # A stop is a safety command, not a comfort profile: no ramp.
            self.linear = 0.0
            self.angular = 0.0
            self.last_time = now
            return 0.0, 0.0, 'stop'
        if self.last_time is None:
            self.last_time = now
            self.linear = 0.0
            self.angular = 0.0
            return 0.0, 0.0, 'stop'
        dt = now - self.last_time
        if dt <= 0.0:
            return 0.0, 0.0, 'invalid_time'
        dt = min(dt, limits.max_dt_s)
        linear = _clamp(linear, -limits.max_linear_m_s, limits.max_linear_m_s)
        angular = _clamp(angular, -limits.max_angular_rad_s,
                         limits.max_angular_rad_s)
        step = limits.max_linear_accel_m_s2 * dt
        linear = _clamp(linear, self.linear - step, self.linear + step)
        step = limits.max_angular_accel_rad_s2 * dt
        angular = _clamp(angular, self.angular - step, self.angular + step)
        self.linear = max(0.0, linear)
        self.angular = angular
        self.last_time = now
        return self.linear, self.angular, ''


class NavigationPilotV3:
    """Bounded line-segment pursuit for one route, with a hard arrival stop.

    The public surface is deliberately the V2 surface (``points``, ``index``,
    ``state``, ``active``, ``cancel``, ``update``) plus ``snapshot`` and
    ``planned_errors`` for evidence.  ``update`` accepts the pose stamp because
    the arrival window counts *distinct* stamps: a frozen pose (same stamp
    repeated) can never confirm arrival.
    """

    def __init__(self, points, limits=None):
        self.points = tuple(points)
        self.limits = limits or V3Limits()
        self.state = PilotState.ALIGN
        self.index = 0
        self._aligned_since = None
        self._hold_since = None
        self._segment_started_at = None
        self._settle_started = None
        self._terminal_started = None
        self._start_point = None
        self._unit = None
        self._length = None
        self._last = {'along': None, 'cross': None, 'remaining': None,
                      'heading': None, 'curvature': None}
        self._failure = ''
        self._failure_detail = ''
        self._time_steps = 0
        self._stalls = 0
        self._invalid_route = self._route_problem()
        self.judge = ArrivalJudge(self.limits.arrival_tolerance())
        self.watch = ProgressWatch(window_s=self.limits.progress_window_s,
                                   min_progress_m=self.limits.progress_min_m)
        self.limiter = CommandLimiter(self.limits)

    # ------------------------------------------------------------------
    # construction helpers
    # ------------------------------------------------------------------
    def _route_problem(self):
        """Reject routes the plan calls illegal instead of driving them."""

        if len(self.points) < 2:
            return FAIL_ROUTE
        for first, second in zip(self.points, self.points[1:]):
            if math.hypot(second.x - first.x, second.y - first.y) < 1e-6:
                return FAIL_ROUTE
        for point in self.points:
            if not _finite(point.x, point.y):
                return FAIL_ROUTE
            if point.yaw is not None and not math.isfinite(point.yaw):
                return FAIL_ROUTE
        return ''

    @property
    def active(self):
        return self.state in (
            PilotState.ALIGN,
            PilotState.DRIVE,
            PilotState.HOLD,
            PilotState.SETTLING,
            PilotState.TERMINAL_ALIGN,
        )

    # ------------------------------------------------------------------
    # output helpers
    # ------------------------------------------------------------------
    def _output(self, linear=0.0, angular=0.0, event='', message='',
                reason=''):
        return PilotOutput(linear, angular, self.state, self.index,
                           len(self.points), event, message, reason)

    def _fail(self, code, message):
        self.state = PilotState.FAILED
        self._failure = code
        self._failure_detail = message
        self.limiter.reset()
        self.judge.reset()
        self.watch.reset()
        return self._output(event='route_failed',
                            message=f'{message}（{code}）', reason=code)

    def _reach_point(self, now):
        self.state = PilotState.HOLD
        self._hold_since = now
        self.limiter.reset()
        return self._output(
            event='point_reached',
            message=f'到达路径点 {self.index + 1}/{len(self.points)}',
        )

    def cancel(self):
        if self.active:
            self.state = PilotState.CANCELED
            self.limiter.reset()
        return self._output(event='route_canceled')

    def snapshot(self):
        target = (self.points[self.index] if 0 <= self.index < len(self.points)
                  else None)
        return {
            'pilot': PILOT_V3,
            'state': self.state.value,
            'index': self.index,
            'point_count': len(self.points),
            'failure': self._failure,
            'detail': self._failure_detail,
            'along': _round(self._last['along']),
            'cross': _round(self._last['cross']),
            'remaining': _round(self._last['remaining']),
            'heading_error': _round(self._last['heading']),
            'curvature': _round(self._last['curvature']),
            'linear': round(self.limiter.linear, 4),
            'angular': round(self.limiter.angular, 4),
            'time_steps': self._time_steps,
            'stalls': self._stalls,
            'goal': (None if target is None else {
                'x': round(target.x, 4), 'y': round(target.y, 4),
                'yaw': (None if target.yaw is None else round(target.yaw, 5)),
            }),
        }

    def planned_errors(self, pose):
        """Geometry of ``pose`` against the frozen segment (evidence only)."""

        if self._start_point is None or self._unit is None:
            return dict(self._last)
        px, py = pose.x, pose.y
        ax, ay = self._start_point
        ux, uy = self._unit
        rx, ry = px - ax, py - ay
        along = rx * ux + ry * uy
        cross = rx * -uy + ry * ux
        return {'along': along, 'cross': cross,
                'remaining': (None if self._length is None
                              else self._length - along),
                'heading': self._last['heading'],
                'curvature': self._last['curvature']}

    # ------------------------------------------------------------------
    # state machine
    # ------------------------------------------------------------------
    def update(self, pose, now, stamp=None):
        if not self.active:
            return self._output()
        if self._invalid_route:
            return self._fail(FAIL_ROUTE, '路线非法：需要至少两点且相邻点不重合')
        if not _finite(pose.x, pose.y, pose.yaw):
            return self._fail(FAIL_INVALID, '定位位姿不是有限数值')
        if not _finite(now):
            return self._fail('invalid_time', '控制时钟不是有限数值')
        if self._segment_started_at is None:
            self._segment_started_at = now
        if (self.state != PilotState.HOLD
                and now - self._segment_started_at > self._segment_timeout()):
            return self._fail(
                FAIL_TIMEOUT,
                f'路径点 {self.index + 1} 执行超时'
                f'（{self._segment_timeout():.0f}s）')

        target = self.points[self.index]
        if self.state == PilotState.HOLD:
            return self._hold_step(now)
        if self.state == PilotState.ALIGN:
            return self._align_step(pose, target, now)
        if self.state == PilotState.TERMINAL_ALIGN:
            return self._terminal_step(pose, target, now, stamp)
        if self.state == PilotState.SETTLING:
            return self._settle_step(pose, target, now, stamp)
        return self._drive_step(pose, target, now, stamp)

    def _segment_timeout(self):
        if self._length is None or self._length < 1e-6:
            return self.limits.min_segment_timeout_s
        nominal = max(0.5 * self.limits.max_linear_m_s, 0.02)
        timeout = (self._length / nominal
                   * self.limits.segment_timeout_margin + 20.0)
        return _clamp(timeout, self.limits.min_segment_timeout_s,
                      self.limits.max_segment_timeout_s)

    def _hold_step(self, now):
        if now - self._hold_since < self.limits.hold_s:
            return self._output()
        if self.index + 1 < len(self.points):
            self.index += 1
            self._begin_align(now)
            return self._output(
                event='next_point',
                message=f'转向路径点 {self.index + 1}/{len(self.points)}')
        self.state = PilotState.SUCCEEDED
        return self._output(event='route_finished', message='全部路径点完成')

    def _begin_align(self, now):
        self.state = PilotState.ALIGN
        self._aligned_since = None
        self._segment_started_at = now
        self._settle_started = None
        self._terminal_started = None
        self.judge.reset()
        self.watch.reset()

    def _align_bearing(self, pose, target):
        """Bearing to rotate to before a segment starts.

        A target that coincides with the pose has no bearing (``atan2(0, 0)``
        is 0, which would silently demand "face +x").  That happens for the
        first node, which is where the vehicle already is, so the honest answer
        there is the direction of the *next* point.
        """

        dx, dy = target.x - pose.x, target.y - pose.y
        if math.hypot(dx, dy) < 0.02 and self.index + 1 < len(self.points):
            following = self.points[self.index + 1]
            dx, dy = following.x - pose.x, following.y - pose.y
        if math.hypot(dx, dy) < 1e-6:
            return None
        return math.atan2(dy, dx)

    def _align_step(self, pose, target, now):
        bearing = self._align_bearing(pose, target)
        if bearing is None:
            self._begin_drive(pose, now)
            return self._output(event='segment_aligned',
                                message='起点与路径点重合，直接开始跟踪')
        error = wrap_angle(bearing - pose.yaw)
        if abs(error) <= self.limits.align_tolerance_rad:
            if self._aligned_since is None:
                self._aligned_since = now
            if now - self._aligned_since >= self.limits.align_stable_s:
                self._begin_drive(pose, now)
                return self._output(
                    event='segment_aligned',
                    message=f'车头已对准路径点 {self.index + 1}/'
                            f'{len(self.points)}')
            return self._output()
        self._aligned_since = None
        speed = _clamp(abs(error) * self.limits.align_gain,
                       self.limits.align_min_angular_rad_s,
                       self.limits.max_angular_rad_s)
        linear, angular, status = self.limiter.apply(
            0.0, math.copysign(speed, error), now)
        if status == 'invalid_time':
            self._time_steps += 1
        return self._output(linear, angular)

    def _begin_drive(self, pose, now):
        """Freeze A once per segment: A is never "wherever we are now".

        For the first point A is the current pose (the start node is only a
        tolerance away and there is no previous node); for every later point A
        is the *previous node*, so the corridor is checked against the taught
        path instead of against a fresh line through the current offset.
        """

        target = self.points[self.index]
        if self.index == 0:
            ax, ay = pose.x, pose.y
        else:
            previous = self.points[self.index - 1]
            ax, ay = previous.x, previous.y
        self._start_point = (ax, ay)
        self._length = math.hypot(target.x - ax, target.y - ay)
        if self._length > 1e-6:
            self._unit = ((target.x - ax) / self._length,
                          (target.y - ay) / self._length)
        else:
            self._unit = (1.0, 0.0)
        self.state = PilotState.DRIVE
        self._aligned_since = None
        self._segment_started_at = now
        self._settle_started = None
        self._terminal_started = None
        self.judge.reset()
        self.watch.reset()
        self.limiter.reset()

    def _goal_with_yaw(self, target, pose):
        # Plan 8.1: an empty yaw is not zero and is not guessed from the
        # current heading, so it is simply not part of the arrival test.
        yaw = target.yaw if target.yaw is not None else pose.yaw
        return (target.x, target.y, yaw)

    def _position_inside(self, pose, target):
        """Acceptance box: |e_long| <= 5 cm, |e_lat| <= 5 cm (plan 8.3)."""

        goal = self._goal_with_yaw(target, pose)
        e_long, e_lat, _e_yaw = self.judge.errors(
            (pose.x, pose.y, pose.yaw), goal, self._unit)
        return (abs(e_long) <= self.limits.arrival_long_m
                and abs(e_lat) <= self.limits.arrival_lat_m,
                e_long, e_lat)

    def _arrival_trigger(self, pose, target):
        """Stop band: at most 2 cm short, up to 5 cm past, 3 cm lateral."""

        goal = self._goal_with_yaw(target, pose)
        e_long, e_lat, _e_yaw = self.judge.errors(
            (pose.x, pose.y, pose.yaw), goal, self._unit)
        ok = (-self.limits.arrival_long_m <= e_long <= self.limits.stop_long_m
              and abs(e_lat) <= self.limits.stop_lat_m)
        return ok, e_long, e_lat

    def _drive_step(self, pose, target, now, stamp):
        inside, e_long, e_lat = self._arrival_trigger(pose, target)
        if inside:
            return self._arrive_here(pose, target, now, stamp, e_long, e_lat)

        # ``track_segment`` is pure and takes a tuple; the caller hands us the
        # controller's ``Pose2D``.  Converting here keeps that boundary explicit
        # instead of teaching the pure module about ROS-side objects.
        command = track_segment((pose.x, pose.y, pose.yaw), self._start_point,
                                (target.x, target.y),
                                self.limits.segment_config())
        self._last.update({
            'along': command.along_m,
            'cross': command.cross_track_m,
            'remaining': command.remaining_m,
            'heading': command.heading_error_rad,
            'curvature': command.curvature,
        })
        if command.failed:
            if command.reason == FAIL_CORRIDOR:
                detail = (f'路径点 {self.index + 1} 横向偏差'
                          f' {command.cross_track_m:.3f} m 超过走廊'
                          f' {self.limits.corridor_m:.2f} m')
            elif command.reason == FAIL_PAST_GOAL:
                detail = f'已越过路径点 {self.index + 1}'
            elif command.reason == FAIL_BEHIND:
                detail = f'路径点 {self.index + 1} 在车后方，无法前进到达'
            elif command.reason == FAIL_UNREACHABLE:
                detail = (f'路径点 {self.index + 1} 所需曲率'
                          f' {abs(command.curvature):.2f} 1/m 超出上限'
                          f' {self.limits.curvature_limit:.2f}')
            else:
                detail = f'路径点 {self.index + 1} 控制不可达'
            return self._fail(command.reason, detail)

        progress = self.watch.update(now, command.along_m,
                                     commanding=command.linear > 0.0)
        if progress['stalled']:
            self._stalls += 1
            return self._fail(
                FAIL_STALLED,
                f'路径点 {self.index + 1} {progress["window_s"]:.1f}s 内沿段'
                f'进展 {progress["progress_m"] * 100.0:.1f} cm，判定无进展')

        linear, angular, status = self.limiter.apply(
            command.linear, command.angular, now)
        if status == 'invalid_time':
            self._time_steps += 1
        return self._output(linear, angular)

    def _arrive_here(self, pose, target, now, stamp, e_long, e_lat):
        """First stop-band entry: S2's final-pose handling.

        Kept as its own hook so the report 44 ordinary-arrival branch can
        replace "stop and accept the heading" with "stop, prove stillness,
        correct a small angle" without copying the whole pursuit loop.
        """

        e_yaw = (0.0 if target.yaw is None
                 else wrap_angle(target.yaw - pose.yaw))
        if target.yaw is not None and abs(e_yaw) > self.limits.stop_yaw_rad:
            if abs(e_yaw) > self.limits.terminal_turn_limit_rad:
                return self._fail(
                    FAIL_BEHIND,
                    f'终点姿态差 {math.degrees(e_yaw):.1f}° 超过'
                    '允许的原地调整范围，不做大角度回旋')
            self.state = PilotState.TERMINAL_ALIGN
            self._terminal_started = now
            self.limiter.reset()
            return self._output(
                event='terminal_align',
                message=f'位置已到位，调整终点姿态'
                        f'（{math.degrees(e_yaw):.1f}°）')
        self.state = PilotState.SETTLING
        self._settle_started = now
        self.judge.reset()
        self.limiter.reset()
        return self._output(
            event='settling',
            message='进入到位容差，保持零速等待稳定'
                    f'（纵向 {e_long:.3f} m / 横向 {e_lat:.3f} m）')

    def _settle_step(self, pose, target, now, stamp):
        goal = self._goal_with_yaw(target, pose)
        result = self.judge.update(now, (pose.x, pose.y, pose.yaw), goal,
                                   self._unit, stamp=stamp)
        if result['satisfied']:
            return self._reach_point(now)
        if self._settle_started is None:
            self._settle_started = now
        if now - self._settle_started > self.limits.arrival_timeout_s:
            stamps = result.get('stamps')
            return self._fail(
                FAIL_ARRIVAL,
                f'路径点 {self.index + 1} 到位未确认：'
                f'{self.limits.arrival_stable_s:.1f}s 内仅 {stamps} 个'
                f'有效位姿时间戳（需要 {self.limits.arrival_min_stamps} 个）')
        return self._output()

    def _terminal_step(self, pose, target, now, stamp):
        if target.yaw is None:
            return self._fail(FAIL_ROUTE, '终点没有 yaw，却进入了终点姿态调整')
        inside, e_long, e_lat = self._position_inside(pose, target)
        if not inside:
            return self._fail(
                FAIL_DRIFT,
                f'终点姿态调整期间位置漂出容差：纵向 {e_long:.3f} m / '
                f'横向 {e_lat:.3f} m')
        e_yaw = wrap_angle(target.yaw - pose.yaw)
        if abs(e_yaw) <= self.limits.stop_yaw_rad:
            self.state = PilotState.SETTLING
            self._settle_started = now
            self.judge.reset()
            self.limiter.reset()
            return self._output(event='terminal_aligned',
                                message='终点姿态已对准')
        if now - self._terminal_started > self.limits.terminal_timeout_s:
            return self._fail(
                FAIL_ARRIVAL,
                f'终点姿态 {math.degrees(e_yaw):.1f}° 在'
                f' {self.limits.terminal_timeout_s:.0f}s 内未对准')
        speed = _clamp(abs(e_yaw) * self.limits.align_gain,
                       self.limits.align_min_angular_rad_s,
                       self.limits.max_angular_rad_s)
        linear, angular, status = self.limiter.apply(
            0.0, math.copysign(speed, e_yaw), now)
        if status == 'invalid_time':
            self._time_steps += 1
        return self._output(linear, angular)


PHASE_START = 'START_ANCHOR_CHECK'
PHASE_ALIGN = 'ALIGN'
PHASE_DRIVE = 'DRIVE'
PHASE_BRAKE = 'BRAKE_CONFIRM'
PHASE_CORRECT = 'YAW_CORRECT'
PHASE_VERIFY = 'VERIFY_STOP'
PHASE_HOLD = 'HOLD'
PHASE_DONE = 'DONE'
PHASE_FAILED = 'FAILED'

#: Phases in which the node is being stopped/verified.  A failure here is a
#: node-arrival failure (and an obstacle must not be "recovered" back into a
#: confirmed arrival).
_STOP_PHASES = (PHASE_BRAKE, PHASE_CORRECT, PHASE_VERIFY, PHASE_HOLD)


def _derived_limits(base, params):
    """Feed the shared pursuit/limiter with the policy's single parameter set."""

    return replace(
        base,
        max_linear_m_s=params.max_linear_m_s,
        approach_linear_m_s=params.approach_linear_m_s,
        max_angular_rad_s=params.correction_max_rad_s,
        align_gain=params.correction_gain,
        align_min_angular_rad_s=params.correction_min_rad_s,
        max_angular_accel_rad_s2=params.max_angular_accel_rad_s2,
        arrival_long_m=params.arrival_long_m,
        arrival_lat_m=params.arrival_lat_m,
        arrival_yaw_rad=params.accept_yaw_rad,
        arrival_stable_s=params.stable_s,
        arrival_min_stamps=params.stable_min_pose_stamps,
        stop_long_m=params.stop_long_m,
        stop_lat_m=params.stop_lat_m,
        stop_yaw_rad=params.stop_yaw_rad,
    )


class OrdinaryArrivalPilot(NavigationPilotV3):
    """S2 pursuit plus report 44's per-node stop contract.

    One state machine per route::

        START_ANCHOR_CHECK -> ALIGN -> DRIVE -> BRAKE_CONFIRM
                                                   |  |<=1 deg
                                          >1 deg   |   VERIFY_STOP -> HOLD
                                        YAW_CORRECT          |  (<=3 deg, 1 s)
                                                  \\--> retry (bounded) --> BRAKE
                                        HOLD --(index+1)--> ALIGN

    Every phase outputs zero unless it is actively correcting, and the
    correction phase outputs ``linear == 0`` only.  A stop is never reported
    from "the command was zero": it needs a real odom sample inside the
    stillness thresholds whose source stamp actually advances (plan 3.3/6).
    """

    def __init__(self, points, limits=None, arrival_config=None, params=None):
        self.params = (params or OrdinaryStopParams()).validate()
        super().__init__(points, _derived_limits(limits or V3Limits(),
                                                 self.params))
        self.arrival_policy = POLICY_INCOMING_HEADING_V1
        self.arrival_config = dict(arrival_config or {})
        self.arrival_phase = PHASE_START
        self._phase_started = None
        self._node_started = None
        self._correction_entries = 0
        self._correction_seconds = 0.0
        self._correction_at = None
        self._motion = None
        self._last_errors = {}
        self._last_stop = {}
        self._quiet = StopWindow(
            self.params.quiet_s, self.params, min_pose_stamps=0,
            min_odom_stamps=self.params.quiet_min_odom_stamps,
            label='quiet')
        self._stable = StopWindow(
            self.params.stable_s, self.params,
            min_pose_stamps=self.params.stable_min_pose_stamps,
            min_odom_stamps=self.params.stable_min_odom_stamps,
            label='stable')
        self._invalid_route = (self._ordinary_route_problem()
                               or self._invalid_route)

    # ------------------------------------------------------------------
    # construction helpers
    # ------------------------------------------------------------------
    def _ordinary_route_problem(self):
        problem = self._route_problem()
        if problem:
            return problem
        first = self.points[0]
        if (first.stop_role != ROLE_START_ANCHOR
                or first.yaw is not None
                or first.yaw_source != YAW_SOURCE_NONE
                or first.spin_allowed is not True):
            return FAIL_ROUTE
        for point in self.points[1:]:
            if (point.stop_role != ROLE_ORDINARY_STOP
                    or point.yaw_source != YAW_SOURCE_INCOMING
                    or point.yaw is None or not math.isfinite(point.yaw)
                    or point.spin_allowed is not True
                    or not point.node_id):
                return FAIL_ROUTE
        return ''

    # ------------------------------------------------------------------
    # public surface
    # ------------------------------------------------------------------
    def update(self, pose, now, stamp=None, *, motion=None):
        """Step the state machine.

        ``motion`` is mandatory in every phase of this policy: a missing
        sample is a failure, never "assumed stopped" (plan section 6).
        """

        self._motion = motion
        if not self.active:
            return self._output()
        if self._invalid_route:
            return self._fail(
                FAIL_ROUTE,
                '路线非法：普通停车策略需要冻结的逐点驶入朝向与转动许可')
        if not _finite(pose.x, pose.y, pose.yaw):
            return self._fail(FAIL_INVALID, '定位位姿不是有限数值')
        if not _finite(now):
            return self._fail('invalid_time', '控制时钟不是有限数值')
        if self._segment_started_at is None:
            self._segment_started_at = now

        if self.arrival_phase == PHASE_START:
            return self._start_anchor_step(pose, now, stamp)
        if self.state == PilotState.HOLD:
            failure = self._hold_validity(pose, now, stamp)
            if failure is not None:
                return failure
            return self._hold_step(now)
        if self.arrival_phase == PHASE_BRAKE:
            return self._brake_step(pose, now, stamp)
        if self.arrival_phase == PHASE_CORRECT:
            return self._correct_step(pose, now, stamp)
        if self.arrival_phase == PHASE_VERIFY:
            return self._verify_step(pose, now, stamp)

        target = self.points[self.index]
        if self.arrival_phase == PHASE_ALIGN:
            if now - self._segment_started_at > self._segment_timeout():
                return self._fail(
                    FAIL_TIMEOUT,
                    f'路径点 {self.index + 1} 对准超时'
                    f'（{self._segment_timeout():.0f}s）')
            return self._align_step(pose, target, now)
        if now - self._segment_started_at > self._segment_timeout():
            return self._fail(
                FAIL_TIMEOUT,
                f'路径点 {self.index + 1} 执行超时'
                f'（{self._segment_timeout():.0f}s）')
        if (self._node_started is not None
                and now - self._node_started > self.params.node_total_s):
            return self._fail(
                ARRIVAL_TIMEOUT,
                f'节点 {target.node_id} 停车闭环超过'
                f' {self.params.node_total_s:.0f}s 预算')
        return self._drive_step(pose, target, now, stamp)

    def interrupt(self, message):
        """Fail the current node stop (obstacle, operator, data loss)."""

        if self.arrival_phase in _STOP_PHASES:
            return self._fail(FAIL_INTERRUPTED, message)
        return None

    def snapshot(self):
        data = super().snapshot()
        target = (self.points[self.index]
                  if 0 <= self.index < len(self.points) else None)
        motion = self._motion
        data.update({
            'arrival_policy': self.arrival_policy,
            'arrival_phase': self.arrival_phase,
            'config_hash': self.arrival_config.get('config_hash'),
            'config_id': self.arrival_config.get('config_id'),
            'node_id': getattr(target, 'node_id', None),
            'target_yaw': (None if target is None or target.yaw is None
                           else round(target.yaw, 5)),
            'yaw_source': getattr(target, 'yaw_source', None),
            'spin_allowed': bool(getattr(target, 'spin_allowed', False)),
            'e_long': _round(self._last_errors.get('e_long')),
            'e_lat': _round(self._last_errors.get('e_lat')),
            'e_yaw': _round(self._last_errors.get('e_yaw')),
            'e_xy': _round(self._last_errors.get('e_xy')),
            'measured': (None if motion is None else {
                'vx': round(motion.vx, 4), 'vy': round(motion.vy, 4),
                'wz': round(motion.wz, 4),
                'source_stamp': round(motion.source_stamp, 6),
            }),
            'correction_entries': self._correction_entries,
            'correction_seconds': round(self._correction_seconds, 3),
            'quiet': self._quiet.snapshot(),
            'stable': self._stable.snapshot(),
            'last_node_stop': dict(self._last_stop) or None,
        })
        return data

    # ------------------------------------------------------------------
    # phases
    # ------------------------------------------------------------------
    def _start_anchor_step(self, pose, now, stamp):
        params = self.params
        first = self.points[0]
        if self._phase_started is None:
            self._phase_started = now
        distance = math.hypot(pose.x - first.x, pose.y - first.y)
        if distance > params.start_anchor_tolerance_m:
            return self._fail(
                FAIL_START_ANCHOR,
                f'车辆距路线起点 {distance:.3f} m 超过'
                f' {params.start_anchor_tolerance_m:.2f} m 容差，'
                '不自动驶往起点补偿')
        window = self._quiet.update(now, stamp, self._motion)
        if window['reason']:
            return self._fail(window['reason'],
                              window.get('detail', '起点停稳检查失败'))
        if window['ok']:
            # The start is only an anchor: begin the first *edge*, never
            # "align to N0" (plan section 3.2/5.1).
            self.index = 1
            self._begin_align(now)
            self.arrival_phase = PHASE_ALIGN
            self._phase_started = None
            return self._output(
                event='start_anchor_ok',
                message=f'起点锚点已确认（偏差 {distance * 100.0:.1f} cm，'
                        '0.5s 静止），直接开始第一段')
        if now - self._phase_started > params.start_check_timeout_s:
            return self._fail(
                FAIL_STOP_NOT_CONFIRMED,
                '起点停稳未在'
                f' {params.start_check_timeout_s:.0f}s 内确认')
        return self._output()

    def _begin_drive(self, pose, now):
        super()._begin_drive(pose, now)
        self.arrival_phase = PHASE_DRIVE

    def _arrive_here(self, pose, target, now, stamp, e_long, e_lat):
        params = self.params
        if target.yaw is None:
            return self._fail(
                FAIL_ROUTE, f'节点 {target.node_id} 没有冻结的驶入朝向')
        if target.spin_allowed is not True:
            return self._fail(
                FAIL_TURN_NOT_ALLOWED,
                f'节点 {target.node_id} 缺少原地转动许可')
        e_yaw = wrap_angle(target.yaw - pose.yaw)
        if abs(e_yaw) > params.max_correction_yaw_rad:
            return self._fail(
                FAIL_YAW_LIMIT,
                f'节点 {target.node_id} 停车姿态差'
                f' {math.degrees(e_yaw):.1f}° 超过'
                f' {math.degrees(params.max_correction_yaw_rad):.0f}°，'
                '不做大角度回旋')
        if self._motion is None:
            # "No feedback" must fail here, not be read as "already stopped"
            # (plan section 6).
            return self._fail(
                FAIL_FEEDBACK_STALE,
                f'节点 {target.node_id} 到站时缺少底盘 odom 反馈，'
                '不能确认停稳')
        self._enter_brake(now)
        return self._output(
            event='node_stop_begin',
            message=f'节点 {target.node_id} 进入停车确认'
                    f'（纵向 {e_long:.3f} m / 横向 {e_lat:.3f} m / '
                    f'角差 {math.degrees(e_yaw):.1f}°）')

    def _enter_brake(self, now):
        self.state = PilotState.SETTLING
        self.arrival_phase = PHASE_BRAKE
        self._phase_started = now
        if self._node_started is None:
            self._node_started = now
        self._correction_at = None
        self._quiet.reset()
        self._stable.reset()
        self.judge.reset()
        self.limiter.reset()

    def _enter_correction(self, now):
        self.state = PilotState.TERMINAL_ALIGN
        self.arrival_phase = PHASE_CORRECT
        self._phase_started = now
        self._correction_entries += 1
        self._correction_at = now
        self._quiet.reset()
        self.limiter.reset()

    def _enter_verify(self, now):
        self.state = PilotState.SETTLING
        self.arrival_phase = PHASE_VERIFY
        self._phase_started = now
        self._stable.reset()
        self._quiet.reset()
        self.limiter.reset()

    def _brake_step(self, pose, now, stamp):
        target = self.points[self.index]
        failure = self._stop_guards(pose, target, now)
        if failure is not None:
            return failure
        e_yaw = self._last_errors['e_yaw']
        window = self._quiet.update(now, stamp, self._motion)
        if window['reason']:
            return self._fail(window['reason'],
                              window.get('detail', '停车确认期间反馈失效'))
        if window['ok']:
            if abs(e_yaw) > self.params.stop_yaw_rad:
                if not self._correction_allowed():
                    if abs(e_yaw) <= self.params.accept_yaw_rad:
                        # Already inside the wider acceptance window and no
                        # correction budget left: accept instead of failing a
                        # node that is within 3 deg (plan 5.3 hysteresis).
                        self._enter_verify(now)
                        return self._output()
                    return self._fail(
                        FAIL_YAW_UNCONFIRMED,
                        f'节点 {target.node_id} 角差'
                        f' {math.degrees(e_yaw):.1f}° 需要纠偏，'
                        '但本次停车已无纠偏次数或时间预算')
                self._enter_correction(now)
                return self._output(
                    event='node_yaw_correction_begin',
                    message=f'节点 {target.node_id} 已停稳，开始摆正'
                            f'（{math.degrees(e_yaw):.1f}°）')
            self._enter_verify(now)
            return self._output()
        if now - self._phase_started > self.params.brake_timeout_s:
            return self._fail(
                FAIL_STOP_NOT_CONFIRMED,
                f'节点 {target.node_id} 纠偏前未在'
                f' {self.params.brake_timeout_s:.0f}s 内确认停稳'
                f'（静稳 {window["held_s"]:.2f}s / '
                f'{window["odom_stamps"]} 个 odom 时戳）')
        return self._output()

    def _correct_step(self, pose, now, stamp):
        target = self.points[self.index]
        failure = self._stop_guards(pose, target, now)
        if failure is not None:
            return failure
        e_yaw = self._last_errors['e_yaw']
        window = self._quiet.update(now, stamp, self._motion)
        if window['reason']:
            return self._fail(window['reason'],
                              window.get('detail', '摆正期间反馈失效'))
        if self._correction_at is not None:
            delta = now - self._correction_at
            if 0.0 < delta <= self.limits.max_dt_s:
                self._correction_seconds += delta
            self._correction_at = now
        if self._correction_seconds > self.params.correction_total_s:
            return self._fail(
                FAIL_YAW_UNCONFIRMED,
                f'节点 {target.node_id} 累计主动纠偏超过'
                f' {self.params.correction_total_s:.0f}s')
        if abs(e_yaw) <= self.params.stop_yaw_rad:
            self.limiter.reset()
            self._enter_verify(now)
            return self._output(
                event='node_yaw_correction_end',
                message=f'节点 {target.node_id} 已摆正到'
                        f' {math.degrees(e_yaw):+.2f}°，开始稳定复核')
        speed = _clamp(abs(e_yaw) * self.params.correction_gain,
                       self.params.correction_min_rad_s,
                       self.params.correction_max_rad_s)
        linear, angular, status = self.limiter.apply(
            0.0, math.copysign(speed, e_yaw), now)
        if status == 'invalid_time':
            self._time_steps += 1
        return self._output(linear, angular)

    def _verify_step(self, pose, now, stamp):
        target = self.points[self.index]
        failure = self._stop_guards(pose, target, now)
        if failure is not None:
            return failure
        e_yaw = self._last_errors['e_yaw']
        if abs(e_yaw) > self.params.accept_yaw_rad:
            if not self._correction_allowed():
                return self._fail(
                    FAIL_YAW_UNCONFIRMED,
                    f'节点 {target.node_id} 角差'
                    f' {math.degrees(e_yaw):.1f}° 未收敛，'
                    '且纠偏次数或时间预算已用尽')
            self._enter_brake(now)
            return self._output(
                event='node_retry',
                message=f'节点 {target.node_id} 稳定期角差'
                        f' {math.degrees(e_yaw):.1f}°，重新停稳后有限重试')
        window = self._stable.update(now, stamp, self._motion)
        if window['reason']:
            return self._fail(window['reason'],
                              window.get('detail', '稳定复核期间反馈失效'))
        if window['ok']:
            return self._reach_node(now)
        if now - self._phase_started > self.params.verify_timeout_s:
            return self._fail(
                ARRIVAL_TIMEOUT,
                f'节点 {target.node_id} 稳定窗未在'
                f' {self.params.verify_timeout_s:.0f}s 内形成'
                f'（{window["held_s"]:.2f}s / pose '
                f'{window["pose_stamps"]} / odom'
                f' {window["odom_stamps"]} 个时戳）')
        return self._output()

    def _reach_node(self, now):
        target = self.points[self.index]
        self.state = PilotState.HOLD
        self.arrival_phase = PHASE_HOLD
        self._hold_since = now
        self._phase_started = now
        self.limiter.reset()
        errors = dict(self._last_errors)
        self._last_stop = {
            'node_id': target.node_id,
            'point_index': self.index,
            'arrival_phase': PHASE_HOLD,
            'target_yaw': round(target.yaw, 6),
            'actual_map_yaw': round(errors.get('pose_yaw', 0.0), 6),
            'e_long': _round(errors.get('e_long')),
            'e_lat': _round(errors.get('e_lat')),
            'e_yaw': _round(errors.get('e_yaw')),
            'e_xy': _round(errors.get('e_xy')),
            'correction_entries': self._correction_entries,
            'correction_seconds': round(self._correction_seconds, 3),
            'stop_total_seconds': round(
                now - (self._node_started or now), 3),
            'quiet': self._quiet.snapshot(),
            'stable': self._stable.snapshot(),
            'confirmed': True,
            'revoked': False,
            'reason_code': '',
        }
        return self._output(
            event='node_stop_confirmed',
            message=f'节点 {target.node_id} 到站确认'
                    f'（角差 {math.degrees(errors.get("e_yaw", 0.0)):+.2f}°，'
                    f'位置 {errors.get("e_xy", 0.0):.3f} m，'
                    f'纠偏 {self._correction_entries} 次）')

    def _hold_step(self, now):
        if now - self._hold_since < self.limits.hold_s:
            return self._output()
        if self.index + 1 < len(self.points):
            self.index += 1
            self._reset_node_budget()
            self._begin_align(now)
            self.arrival_phase = PHASE_ALIGN
            return self._output(
                event='next_point',
                message=f'转向路径点 {self.index + 1}/{len(self.points)}')
        self.state = PilotState.SUCCEEDED
        self.arrival_phase = PHASE_DONE
        return self._output(event='route_finished', message='全部路径点完成')

    def _reset_node_budget(self):
        self._node_started = None
        self._phase_started = None
        self._correction_entries = 0
        self._correction_seconds = 0.0
        self._correction_at = None
        self._quiet.reset()
        self._stable.reset()

    # ------------------------------------------------------------------
    # shared checks
    # ------------------------------------------------------------------
    def _measure(self, pose, target):
        unit = self._unit or (math.cos(target.yaw), math.sin(target.yaw))
        e_long, e_lat, e_yaw = self.judge.errors(
            (pose.x, pose.y, pose.yaw), (target.x, target.y, target.yaw),
            unit)
        self._last_errors = {
            'e_long': e_long, 'e_lat': e_lat, 'e_yaw': e_yaw,
            'e_xy': math.hypot(pose.x - target.x, pose.y - target.y),
            'pose_yaw': pose.yaw,
        }
        return e_long, e_lat, e_yaw

    def _stop_guards(self, pose, target, now):
        params = self.params
        if (self._node_started is not None
                and now - self._node_started > params.node_total_s):
            return self._fail(
                ARRIVAL_TIMEOUT,
                f'节点 {target.node_id} 停车闭环超过'
                f' {params.node_total_s:.0f}s 总预算')
        e_long, e_lat, e_yaw = self._measure(pose, target)
        if (abs(e_long) > params.arrival_long_m
                or abs(e_lat) > params.arrival_lat_m):
            return self._fail(
                ARRIVAL_DRIFT,
                f'节点 {target.node_id} 位置漂出验收框：纵向'
                f' {e_long:.3f} m / 横向 {e_lat:.3f} m')
        if abs(e_yaw) > params.max_correction_yaw_rad:
            return self._fail(
                FAIL_YAW_LIMIT,
                f'节点 {target.node_id} 停车闭环角差'
                f' {math.degrees(e_yaw):.1f}° 超过'
                f' {math.degrees(params.max_correction_yaw_rad):.0f}°')
        return None

    def _hold_validity(self, pose, now, stamp):
        target = self.points[self.index]
        e_long, e_lat, e_yaw = self._measure(pose, target)
        if (abs(e_long) > self.params.arrival_long_m
                or abs(e_lat) > self.params.arrival_lat_m):
            return self._fail(
                ARRIVAL_DRIFT,
                f'节点 {target.node_id} 到站确认后位置超限：纵向'
                f' {e_long:.3f} m / 横向 {e_lat:.3f} m')
        if abs(e_yaw) > self.params.accept_yaw_rad:
            return self._fail(
                FAIL_INTERRUPTED,
                f'节点 {target.node_id} 到站确认后姿态失效'
                f'（{math.degrees(e_yaw):+.1f}°），撤销本轮到站资格')
        window = self._stable.update(now, stamp, self._motion)
        if window['reason'] or not window['ok']:
            return self._fail(
                FAIL_INTERRUPTED,
                f'节点 {target.node_id} 到站确认后停车证据失效'
                f'（{window["reason"] or "静稳中断"}），撤销本轮到站资格')
        return None

    def _correction_allowed(self):
        return (self._correction_entries < self.params.correction_entries
                and self._correction_seconds
                < self.params.correction_total_s)

    def _fail(self, code, message):
        phase = self.arrival_phase
        in_stop = phase in _STOP_PHASES
        output = super()._fail(code, message)
        if in_stop:
            target = (self.points[self.index]
                      if 0 <= self.index < len(self.points) else None)
            self._last_stop = {
                'node_id': getattr(target, 'node_id', None),
                'point_index': self.index,
                'arrival_phase': phase,
                'confirmed': False,
                'revoked': bool(self._last_stop.get('confirmed')),
                'reason_code': code,
                'message': message,
                'correction_entries': self._correction_entries,
                'correction_seconds': round(self._correction_seconds, 3),
            }
            output = replace(output, event='node_stop_failed')
        self.arrival_phase = PHASE_FAILED
        return output


def _round(value, digits=4):
    if value is None or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(value):
        return None
    return round(value, digits)


class ShadowComparison:
    """A/B numbers for a shadow run (plan section 7.3).

    Only one controller may drive, so this is *not* an efficiency claim: it
    records the V2 command that was published, the navigation_v3 command that
    would have been published, and the observed path error of the driving
    controller.  Dynamic stability still needs the on-vehicle test matrix.
    """

    def __init__(self, capacity=8000):
        self._cross = deque(maxlen=capacity)
        self._along = deque(maxlen=capacity)
        self._v3_linear = deque(maxlen=capacity)
        self._v3_angular = deque(maxlen=capacity)
        self._legacy_linear = deque(maxlen=capacity)
        self._legacy_angular = deque(maxlen=capacity)
        self.states = Counter()
        self.samples = 0
        self.started = None
        self.last = None
        self.v3_failures = 0
        self.v3_first_failure = ''
        self.v3_first_failure_at = None
        self.legacy_realigns = 0

    def add(self, now, geometry, v3_output, legacy_output):
        self.samples += 1
        if self.started is None:
            self.started = now
        self.last = now
        cross = geometry.get('cross') if geometry else None
        if cross is not None and math.isfinite(cross):
            self._cross.append(abs(cross))
        along = geometry.get('along') if geometry else None
        if along is not None and math.isfinite(along):
            self._along.append(along)
        self._v3_linear.append(abs(v3_output.linear))
        self._v3_angular.append(abs(v3_output.angular))
        self._legacy_linear.append(abs(legacy_output.linear))
        self._legacy_angular.append(abs(legacy_output.angular))
        self.states[v3_output.state.value] += 1
        if legacy_output.event == 'realign':
            self.legacy_realigns += 1
        if v3_output.state == PilotState.FAILED:
            self.v3_failures += 1
            if not self.v3_first_failure:
                self.v3_first_failure = v3_output.reason
                self.v3_first_failure_at = now

    def summary(self):
        duration = (None if self.started is None or self.last is None
                    else round(self.last - self.started, 3))
        return {
            'samples': self.samples,
            'duration_s': duration,
            'cross_p50_m': _round(percentile(self._cross, 0.50)),
            'cross_p95_m': _round(percentile(self._cross, 0.95)),
            'cross_max_m': _round(percentile(self._cross, 1.0)),
            'v3_linear_max': _round(percentile(self._v3_linear, 1.0)),
            'v3_angular_max': _round(percentile(self._v3_angular, 1.0)),
            'legacy_linear_max': _round(percentile(self._legacy_linear, 1.0)),
            'legacy_angular_max': _round(percentile(self._legacy_angular, 1.0)),
            'v3_states': dict(self.states),
            'v3_failures': self.v3_failures,
            'v3_first_failure': self.v3_first_failure,
            'legacy_realigns': self.legacy_realigns,
            'note': ('shadow: the V2 pilot drove; compare commands and the '
                     'observed path error only'),
        }


class ShadowRun:
    """Steps a navigation_v3 controller beside the pilot that publishes."""

    def __init__(self, points, limits=None):
        self.pilot = NavigationPilotV3(points, limits)
        self.comparison = ShadowComparison()

    def step(self, pose, now, stamp=None, legacy_output=None):
        output = self.pilot.update(pose, now, stamp)
        self.comparison.add(now, self.pilot.planned_errors(pose), output,
                            legacy_output
                            or PilotOutput(0.0, 0.0, PilotState.ALIGN, 0, 0))
        return output

    def summary(self):
        data = self.comparison.summary()
        data['pilot'] = self.pilot.snapshot()
        return data
