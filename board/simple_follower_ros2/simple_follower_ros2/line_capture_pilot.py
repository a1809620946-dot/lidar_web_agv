"""Plan 50: ``nav_line_stop_v2`` route controller (``line_capture_v1``).

Why this class exists
--------------------
Report 49 proved two separate defects:

1. the S2 pursuit law derives its target from the node centre, so at 10 cm its
   ``atan2(goal - pose)`` asked for 16.7 deg of yaw on a 3 cm offset;
2. the V1 arrival policy only fixed the *last* moment (stop, then rotate), so a
   vehicle that arrived pointing 40 deg off had no bounded way to recover.

This pilot replaces the whole approach with a frozen axis (see
``path_guidance``) plus an explicit hand-over::

    START_ANCHOR_CHECK
      -> DEPARTURE_ALIGN     (align to the *next edge axis*, not to a node)
      -> TRACK_LINE          (bounded axis return)
      -> APPROACH_CAPTURE    (r <= capture_radius)
      -> TERMINAL_STRAIGHT   (latched at r_lock, psi_ref == theta)
      -> BRAKE_CONFIRM       (measured braking envelope -> zero)
      -> [YAW_CORRECT -> BRAKE_CONFIRM]   (<= 15 deg, bounded, once or twice)
      -> VERIFY_STOP         (1 s stillness, 5+5 distinct stamps)
      -> NODE_HOLD           (monitored; revocation is a failure)
      -> next DEPARTURE_ALIGN / SUCCEEDED

Hard rules encoded here (plan sections 1, 5, 6):

* no ``atan2(node - pose)`` anywhere, and TERMINAL_STRAIGHT never falls back to
  TRACK_LINE;
* every phase except the two alignment/correction phases commands a
  non-negative linear speed, and the correction phases command ``linear == 0``
  with a ramp of their own (no limiter that could keep a stale ``v``);
* a zero command is never read as "stopped": each stop needs odom feedback
  inside the stillness thresholds with *advancing* source stamps;
* budgets are frozen per node/segment and cannot be reset by a retry.

Returns the same ``PilotOutput`` the existing ``_spin_route`` loop consumes, so
``station_demo`` keeps being the only non-zero velocity exit.
"""

import math
from collections import deque
from dataclasses import dataclass, replace

from simple_follower_ros2.navigation_controller import (
    FAIL_INVALID,
    ProgressWatch,
)
from simple_follower_ros2.ordinary_arrival import (
    FAIL_APPROACH_NOT_CAPTURED,
    FAIL_CONFIG_INVALID,
    FAIL_DRIFT,
    FAIL_FEEDBACK_STALE,
    FAIL_INTERRUPTED,
    FAIL_POLICY_UNSUPPORTED,
    FAIL_SEGMENT_TOO_SHORT,
    FAIL_START_ANCHOR,
    FAIL_STOP_NOT_CONFIRMED,
    FAIL_STOP_POSITION,
    FAIL_TERMINAL_ENVELOPE,
    FAIL_TIMEOUT,
    FAIL_TURN_NOT_ALLOWED,
    FAIL_YAW_LIMIT,
    FAIL_YAW_REVERSED,
    FAIL_YAW_STALLED,
    FAIL_YAW_UNCONFIRMED,
    GUIDANCE_POLICY_LINE_CAPTURE_V1,
    POLICY_INCOMING_HEADING_V2,
    ROLE_ORDINARY_STOP,
    ROLE_START_ANCHOR,
    ROLE_PASS_THROUGH,
    straight_through,
    YAW_SOURCE_INCOMING,
    YAW_SOURCE_NONE,
    LineStopParams,
    MotionSample,
    StopWindow,
    apply_reference_offset,
    reference_offset,
)
from simple_follower_ros2.path_guidance import (
    EdgeGeometry,
    GuidanceError,
    GuidanceParams,
    brake_bound,
    brake_trigger,
    approach_entry_distance,
    capture_checks,
    line_command,
    segment_capability,
    terminal_command,
    terminal_envelope_ok,
    wrap_angle,
)
from simple_follower_ros2.waypoint_pilot import PilotOutput, PilotState
from simple_follower_ros2.cubic_capture import CubicCapture

FAIL_CORRIDOR = 'GUIDANCE_CORRIDOR_EXCEEDED'
FAIL_BEHIND = 'GUIDANCE_TARGET_BEHIND'
FAIL_DEPARTURE = 'DEPARTURE_ALIGN_FAILED'
FAIL_GUARD_UNKNOWN = 'ARRIVAL_GUARD_UNKNOWN'
FAIL_DEPARTURE_LOCALIZATION = 'DEPARTURE_LOCALIZATION_SHIFT'
DEPARTURE_STATIC_UPDATES = 4
DEPARTURE_SETTLE_TIMEOUT_S = 8.0
PAIRED_POSE_WAIT_S = 0.6
DRIVE_PAIR_LIMIT_S = 0.050
# One 10 Hz TF period plus a control tick. Skewed pairs can only command zero.
DRIVE_PAIR_WAIT_S = 0.150
DRIVE_PAIR_SINGLE_LAG_S = 0.075
DEPARTURE_MAX_REFINEMENTS = 1
RECOVERY_TRACK_LIMIT = .015
CAPTURE_RECOVERY_ENTRIES = 2
CAPTURE_RECOVERY_TOTAL_S = 15.0
CAPTURE_RECOVERY_SETTLE_S = 3.0

PHASE_START = 'START_ANCHOR_CHECK'
PHASE_DEPARTURE = 'DEPARTURE_ALIGN'
PHASE_TRACK = 'TRACK_LINE'
PHASE_APPROACH = 'APPROACH_CAPTURE'
PHASE_RECAPTURE = 'CAPTURE_RECOVERY'
PHASE_TERMINAL = 'TERMINAL_STRAIGHT'
PHASE_REAPPROACH = 'FORWARD_REAPPROACH'
PHASE_BRAKE = 'BRAKE_CONFIRM'
PHASE_CORRECT = 'YAW_CORRECT'
PHASE_VERIFY = 'VERIFY_STOP'
PHASE_HOLD = 'NODE_HOLD'
PHASE_DONE = 'DONE'
PHASE_FAILED = 'FAILED'

ALL_PHASES = (
    PHASE_START, PHASE_DEPARTURE, PHASE_TRACK, PHASE_APPROACH, PHASE_RECAPTURE, PHASE_TERMINAL,
    PHASE_REAPPROACH, PHASE_BRAKE, PHASE_CORRECT, PHASE_VERIFY, PHASE_HOLD, PHASE_DONE,
    PHASE_FAILED,
)
#: Phases in which the vehicle is being stopped/verified: an obstacle here must
#: fail the arrival instead of being "recovered" into a confirmed node.
STOP_PHASES = (PHASE_BRAKE, PHASE_CORRECT, PHASE_VERIFY, PHASE_HOLD)
#: Phases in which ``psi_ref`` is the heading actually fed to the law, so the
#: trace may report a value (plan 54 G3).  In every other phase the field is
#: ``None`` with ``psi_ref_status='phase_not_applicable'`` -- "not used in this
#: phase" must not look like "collection failed".
GUIDANCE_PHASES = (PHASE_TRACK, PHASE_APPROACH, PHASE_RECAPTURE, PHASE_TERMINAL, PHASE_REAPPROACH)

#: Motion caps used while driving (m/s^2, rad/s^2).  Candidate values, same
#: status as the V3 numbers: measured braking lives in the site file.
TRACK_LINEAR_ACCEL = 0.10
TERMINAL_LINEAR_ACCEL = 0.10
CORRECTION_ANGULAR_ACCEL = 0.30


class _SpatialWindow:
    """A fixed-anchor spatial window, independent of velocity stillness.

    Compare with the window's anchor, not only the preceding frame: a slow
    accumulated drift must not acquire a stable verdict. New coordinates with
    a repeated source stamp cannot add evidence.
    """

    def __init__(self, position_m=0.015, yaw_rad=math.radians(1.0)):
        self.position_m, self.yaw_rad = position_m, yaw_rad
        self.reset()

    def reset(self):
        self.anchor = None
        self.since = None
        self.stamps = set()
        self.last_stamp = None
        self.last = {'ok': False, 'held_s': 0.0, 'samples': 0}

    def update(self, pose, now, stamp, duration_s):
        values = (pose.x, pose.y, pose.yaw)
        changed = (self.anchor is None
                   or math.hypot(values[0] - self.anchor[0],
                                 values[1] - self.anchor[1]) > self.position_m
                   or abs(wrap_angle(values[2] - self.anchor[2])) > self.yaw_rad)
        if changed:
            self.anchor, self.since = values, now
            self.stamps.clear()
        if stamp != self.last_stamp:
            self.stamps.add(stamp)
            self.last_stamp = stamp
        held = now - self.since
        self.last = {'ok': held >= duration_s and len(self.stamps) >= 5,
                     'held_s': round(held, 4), 'samples': len(self.stamps),
                     'position_bound_m': self.position_m,
                     'yaw_bound_rad': self.yaw_rad, 'reset': changed}
        return self.last


class _RateLimiter:
    """Symmetric rate limiting with an explicit per-phase acceleration.

    ``apply`` returns ``(linear, angular, status)``.  A zero request is applied
    immediately (a stop is a safety command, not a comfort profile), and a clock
    that did not advance yields one zero cycle without corrupting the state.
    """

    def __init__(self):
        self.linear = 0.0
        self.angular = 0.0
        self.last = None
        self.status = 'idle'

    def reset(self):
        self.linear = 0.0
        self.angular = 0.0
        self.last = None
        self.status = 'idle'

    def apply(self, linear, angular, now, *, linear_accel, angular_accel,
              max_linear, max_angular, max_dt=0.5):
        if not _finite(linear, angular, now):
            self.reset()
            self.status = 'invalid_command'
            return 0.0, 0.0, self.status
        linear = _clamp(float(linear), 0.0, max_linear)
        angular = _clamp(float(angular), -max_angular, max_angular)
        if linear == 0.0 and angular == 0.0:
            self.linear = 0.0
            self.angular = 0.0
            self.last = now
            self.status = 'stop'
            return 0.0, 0.0, self.status
        if self.last is None:
            self.last = now
            self.linear = 0.0
            self.angular = 0.0
            self.status = 'first_cycle'
            return 0.0, 0.0, self.status
        dt = now - self.last
        if dt <= 0.0:
            self.status = 'invalid_time'
            return 0.0, 0.0, self.status
        dt = min(dt, max_dt)
        step = linear_accel * dt
        self.linear = _clamp(linear, self.linear - step, self.linear + step)
        step = angular_accel * dt
        self.angular = _clamp(angular, self.angular - step,
                              self.angular + step)
        self.linear = max(0.0, self.linear)
        self.last = now
        self.status = ''
        return self.linear, self.angular, self.status


def _finite(*values):
    return all(
        isinstance(value, (int, float)) and not isinstance(value, bool)
        and math.isfinite(float(value))
        for value in values)


def _clamp(value, low, high):
    return max(low, min(high, value))


def _round(value, digits=4):
    if value is None or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(value):
        return None
    return round(value, digits)


class _Pose:
    """Minimal pose carrier (x, y, yaw) so a transformed pose stays cheap."""

    __slots__ = ('x', 'y', 'yaw')

    def __init__(self, x, y, yaw):
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)


@dataclass
class _ResponseGuard:
    """Same-direction command/response integral (plan section 6.2).

    It answers one question the V1 policy could not: "did the vehicle refuse to
    turn, or turn the wrong way?"  Without it, a dead wheel would be retried
    until the total budget ran out with no diagnosis.
    """

    window_s: float
    command_rad: float
    response_rad: float
    reverse_rad: float
    _samples: deque = None
    _sign: int = 0
    _last_command: float = 0.0
    _last_measured: float = 0.0

    def __post_init__(self):
        self._samples = deque()

    def reset(self):
        self._samples.clear()
        self._sign = 0
        self._last_command = 0.0
        self._last_measured = 0.0

    def snapshot(self):
        """Observed turn response; this never changes the control policy."""

        return {
            'command_wz_rad_s': round(self._last_command, 6),
            'measured_wz_rad_s': round(self._last_measured, 6),
            'command_integral_deg': round(math.degrees(
                sum(item[1] for item in self._samples)), 6),
            'response_integral_deg': round(math.degrees(
                sum(item[2] for item in self._samples)), 6),
            'integrated_seconds': round(sum(item[3] for item in self._samples), 6),
            'window_limit_s': self.window_s,
            'sample_count': len(self._samples),
        }

    def update(self, now, command, measured, dt):
        """``(code, detail)`` or ``('', '')``."""

        if not _finite(now, command, measured):
            return FAIL_FEEDBACK_STALE, '摆正期间的角速度反馈不是有限数值'
        sign = (1 if command > 0 else -1 if command < 0 else 0)
        if sign != self._sign:
            self._samples.clear()
            self._sign = sign
        step = _clamp(float(dt), 0.0, 0.5)
        self._last_command = float(command)
        self._last_measured = float(measured)
        self._samples.append((now, float(command) * step,
                              float(measured) * step, step))
        while self._samples and now - self._samples[0][0] > self.window_s:
            self._samples.popleft()
        if sign == 0:
            return '', ''
        command_sum = sum(item[1] for item in self._samples)
        response_sum = sum(item[2] for item in self._samples)
        if response_sum * sign <= -self.reverse_rad:
            return (FAIL_YAW_REVERSED,
                    '摆正命令与实测旋转方向相反'
                    f'（指令 {math.degrees(command_sum):+.2f}°，'
                    f'实测 {math.degrees(response_sum):+.2f}°）')
        if (abs(command_sum) >= self.command_rad
                and response_sum * sign < self.response_rad):
            return (FAIL_YAW_STALLED,
                    '摆正命令已积分'
                    f' {math.degrees(abs(command_sum)):.2f}°，实测同向仅'
                    f' {math.degrees(response_sum):+.2f}°；'
                    f'当前指令角速度 {command:+.4f} rad/s，'
                    f'实测 {measured:+.4f} rad/s。'
                    '任务失败停车，需检查底盘低速响应')
        return '', ''


class LineCapturePilot:
    """One route, one frozen axis per segment, bounded stops at every node."""

    def __init__(self, points, guidance_params=None, stop_params=None,
                 arrival_config=None, *, require_local_pose=False,
                 require_localization_settle=False, smooth=False):
        self.points = tuple(points)
        self.smooth = bool(smooth)
        self.segment_start_index = 0
        self.config = dict(arrival_config or {})
        try:
            self.guidance = (guidance_params
                             or self._params_from_config('guidance_params')
                             or GuidanceParams()).validate()
            self.stop = (stop_params
                         or self._params_from_stop_config()
                         or LineStopParams()).validate()
        except GuidanceError as error:
            raise ValueError(error.message) from error
        self.pilot_version = 'navigation_v3'
        self.guidance_policy = GUIDANCE_POLICY_LINE_CAPTURE_V1
        self.arrival_policy = POLICY_INCOMING_HEADING_V2
        self.contract_version = str(self.config.get('contract_version')
                                    or '50.1')
        # Plan 52 R1: apply the measured control-reference offset once, to the
        # pose, and never to any one target only.  Unmeasured => identity.
        self.reference_offset = reference_offset(
            self.config.get('site_measurements') or {})
        self.effective_control = dict(
            self.config.get('effective_control') or {})
        self._check_effective_binding()
        self.state = PilotState.ALIGN
        self.index = 0
        self.phase = PHASE_START
        self._geometry = None
        self._theta = None
        self._seg_started = None
        self._seg_timeout = None
        self._node_started = None
        self._phase_started = None
        self._hold_since = None
        self._correction_entries = 0
        self._correction_seconds = 0.0
        self._correction_at = None
        self._correction_sign = 0
        self._last_cmd = (0.0, 0.0)
        self._last_errors = {}
        self._psi_ref = None
        self._last_stop = {}
        self._capture = {}
        self._terminal_locked = False
        self._brake = None
        self._motion = None
        self._limiter = _RateLimiter()
        self._progress = ProgressWatch(
            window_s=self.guidance.progress_window_s,
            min_progress_m=self.guidance.progress_min_m)
        self._quiet = StopWindow(
            self.stop.quiet_s, self._stop_window_params(),
            min_pose_stamps=0,
            min_odom_stamps=self.stop.quiet_min_odom_stamps,
            label='quiet')
        self._stable = StopWindow(
            self.stop.stable_s, self._stop_window_params(),
            min_pose_stamps=self.stop.stable_min_pose_stamps,
            min_odom_stamps=self.stop.stable_min_odom_stamps,
            label='stable')
        self._feedback = StopWindow(0.0, self._stop_window_params(), label='feedback')
        self._spatial = _SpatialWindow(yaw_rad=self.stop.stop_yaw_rad)
        self._blocked_since = None
        self._reapproach_count = 0
        self._reapproach_at = None
        self._reapproach_origin = None
        self._stop_origin = None
        self._guard = _ResponseGuard(
            window_s=self.stop.yaw_guard_window_s,
            command_rad=self.stop.yaw_guard_command_rad,
            response_rad=self.stop.yaw_guard_response_rad,
            reverse_rad=self.stop.yaw_guard_reverse_rad)
        self._departure_stamps = set()
        self._departure_since = None
        self._departure_origin = None
        # Production requires timestamp-paired chassis odometry. The default
        # preserves the pure controller's historical map-only caller contract.
        self._require_local_pose = bool(require_local_pose)
        self._local_pose = None
        self._paired_pose_wait_since = None
        self._departure_local_origin = None
        self._departure_map_anchor = None
        self._departure_local_frame = None
        self._departure_local_stamp = None
        self._departure_local_advanced = None
        self._departure_ack = (0.0, 0.0)
        self._departure_ack_yaw = 0.0
        self._departure_pause = None
        self._departure_guard = {}
        self._require_localization_settle = bool(require_localization_settle)
        self._departure_settle = None
        self._departure_stage = 'align'
        self._departure_refinement = None
        self._departure_refinement_count = 0
        self._departure_response_hints = {}
        self._departure_update_generation = 0
        self.departure_update_request = None
        self._departure_settle_spatial = _SpatialWindow(
            yaw_rad=self.stop.stop_yaw_rad)
        self._capture_axis_recovery = False
        self._approach_axis = False
        self._recapture = {}
        self._recapture_path = None
        self._recapture_count = 0
        self._recapture_started = None
        self._recapture_seconds = 0.0
        self._drive_pair = None
        self._drive_wait = None
        self._drive_wait_used = False
        self._drive_correction = {}
        self._turn_response = {}
        self._stamps = {'pose': None, 'odom': None}
        self._time_steps = 0
        self._last_pose = None
        self._now = None
        self._dt = 0.0
        self._invalid_route = self._route_problem()

    # ------------------------------------------------------------------
    # construction
    # ------------------------------------------------------------------
    def _control_pose(self, pose):
        """Chassis pose -> the measured control reference point (plan 4)."""

        x, y, yaw = apply_reference_offset(
            (pose.x, pose.y, pose.yaw), self.reference_offset)
        return _Pose(x, y, yaw)

    def _check_effective_binding(self):
        """Plan 52 R1: refuse a snapshot whose frozen numbers disagree.

        ``validate_line_snapshot`` already compares the config hash, so this only
        catches a snapshot that was assembled by hand or by a build that bound a
        different set; the controller must never run parameters other than the
        frozen effective ones.
        """

        effective = self.effective_control
        if not effective:
            return
        checks = (('tau_bound_s', 'tau_bound_s'),
                  ('a_brake_min_m_s2', 'a_brake_min'))
        for key, attribute in checks:
            value = effective.get(key)
            if value is None:
                continue
            if not _finite(value):
                raise ValueError(
                    f'快照的有效控制参数 {key} 不是有限数值')
            if abs(float(value) - float(getattr(self.guidance, attribute))) > 1e-9:
                raise ValueError(
                    '快照的有效控制参数'
                    f' {key}={value!r} 与引导参数'
                    f' {getattr(self.guidance, attribute)!r} 不一致，拒绝执行')

    def _params_from_config(self, key):
        value = self.config.get(key)
        if not isinstance(value, dict):
            return None
        try:
            return GuidanceParams.from_dict(value)
        except GuidanceError as error:
            raise ValueError(error.message) from error

    def _params_from_stop_config(self):
        value = self.config.get('stop_params')
        if not isinstance(value, dict):
            return None
        from simple_follower_ros2.ordinary_arrival import LineStopParams
        return LineStopParams.from_dict(value)

    def _stop_window_params(self):
        """``StopWindow`` needs V1-shaped thresholds; map them, don't invent."""

        from simple_follower_ros2.ordinary_arrival import OrdinaryStopParams
        return OrdinaryStopParams(
            quiet_s=self.stop.quiet_s,
            quiet_min_odom_stamps=self.stop.quiet_min_odom_stamps,
            stable_s=self.stop.stable_s,
            stable_min_pose_stamps=self.stop.stable_min_pose_stamps,
            stable_min_odom_stamps=self.stop.stable_min_odom_stamps,
            motion_linear_m_s=self.stop.motion_linear_m_s,
            motion_angular_rad_s=self.stop.motion_angular_rad_s,
            source_stale_s=self.stop.source_stale_s,
        )

    def _route_problem(self):
        if len(self.points) < 2:
            return FAIL_INVALID
        for point in self.points:
            if not _finite(point.x, point.y):
                return FAIL_INVALID
        first = self.points[0]
        if (getattr(first, 'stop_role', None) != ROLE_START_ANCHOR
                or getattr(first, 'yaw', None) is not None
                or getattr(first, 'yaw_source', None) != YAW_SOURCE_NONE):
            return FAIL_INVALID
        for index, point in enumerate(self.points[1:], start=1):
            previous = self.points[index - 1]
            if math.hypot(point.x - previous.x,
                          point.y - previous.y) < 1e-6:
                return FAIL_INVALID
            role = getattr(point, 'stop_role', None)
            through = (self.smooth and role == ROLE_PASS_THROUGH
                       and index + 1 < len(self.points)
                       and straight_through(previous, point, self.points[index + 1]))
            if ((role != ROLE_ORDINARY_STOP and not through)
                    or getattr(point, 'yaw_source', None)
                    != YAW_SOURCE_INCOMING
                    or getattr(point, 'spin_allowed', False) is not True
                    or not getattr(point, 'node_id', None)):
                return FAIL_INVALID
            yaw = getattr(point, 'yaw', None)
            if not _finite(yaw):
                return FAIL_INVALID
            expected = math.atan2(point.y - previous.y, point.x - previous.x)
            if abs(wrap_angle(yaw - expected)) > 1e-6:
                return FAIL_INVALID
        return ''

    @property
    def active(self):
        return self.state in (
            PilotState.ALIGN,
            PilotState.DRIVE,
            PilotState.SETTLING,
            PilotState.TERMINAL_ALIGN,
            PilotState.HOLD,
        )

    # ------------------------------------------------------------------
    # output helpers
    # ------------------------------------------------------------------
    def _output(self, linear=0.0, angular=0.0, event='', message='',
                reason=''):
        self._last_cmd = (linear, angular)
        return PilotOutput(linear, angular, self.state, self.index,
                           len(self.points), event, message, reason)

    def _fail(self, code, message):
        phase = self.phase
        in_stop = phase in STOP_PHASES
        self.state = PilotState.FAILED
        self.phase = PHASE_FAILED
        self._limiter.reset()
        self._progress.reset()
        target = (self.points[self.index]
                  if 0 <= self.index < len(self.points) else None)
        if in_stop:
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
        output = self._output(event='node_stop_failed' if in_stop
                              else 'route_failed',
                              message=f'{message}（{code}）', reason=code)
        return output

    def cancel(self):
        if self.active:
            self.state = PilotState.CANCELED
            self._limiter.reset()
        return self._output(event='route_canceled')

    def interrupt(self, message):
        """An obstacle/operator event inside a stop phase fails the arrival."""

        if self.phase in STOP_PHASES:
            return self._fail(FAIL_INTERRUPTED, message)
        return None

    # ------------------------------------------------------------------
    # main step
    # ------------------------------------------------------------------
    def update(self, pose, now, stamp=None, *, motion=None, local_pose=None):
        self._motion = motion
        self._local_pose = local_pose
        if not self.active:
            return self._output()
        if self._invalid_route:
            return self._fail(
                FAIL_INVALID,
                '路线非法：V2 需要冻结的逐点驶入朝向、转动许可与节点 ID')
        if not _finite(pose.x, pose.y, pose.yaw):
            return self._fail(FAIL_INVALID, '定位位姿不是有限数值')
        pose = self._control_pose(pose)
        if not _finite(now):
            return self._fail(FAIL_INVALID, '控制时钟不是有限数值')
        feedback = self._feedback.update(now, stamp, motion)
        if feedback.get('reason'):
            return self._fail(feedback['reason'], feedback.get('detail', '运动反馈失效'))
        self._blocked_since = None
        self._last_pose = (float(pose.x), float(pose.y), float(pose.yaw))
        self._dt = 0.0 if self._now is None else max(0.0, now - self._now)
        self._now = now
        self._remember_stamps(stamp, motion)

        if self.phase == PHASE_START:
            return self._start_anchor_step(pose, now, stamp)
        if self.state == PilotState.HOLD or self.phase == PHASE_HOLD:
            return self._hold_step(pose, now, stamp)
        if self._seg_started is not None and (
                now - self._seg_started > self._seg_timeout_window()):
            target = self.points[self.index] if self.index < len(
                self.points) else None
            return self._fail(
                FAIL_TIMEOUT,
                f'路径点 {self.index + 1}'
                f'（{getattr(target, "node_id", "?")}）执行超时'
                f'（{self._seg_timeout_window():.0f}s）')
        if self.phase == PHASE_BRAKE:
            return self._brake_step(pose, now, stamp)
        if self.phase == PHASE_CORRECT:
            return self._correct_step(pose, now, stamp)
        if self.phase == PHASE_VERIFY:
            return self._verify_step(pose, now, stamp)
        if self.phase == PHASE_REAPPROACH:
            return self._reapproach_step(pose, now, stamp)
        if self.phase == PHASE_DEPARTURE:
            return self._departure_step(pose, now, stamp)
        if self._geometry is None:
            return self._fail(FAIL_INVALID, '当前段几何未冻结')
        if self.phase in (PHASE_TRACK, PHASE_APPROACH, PHASE_RECAPTURE, PHASE_TERMINAL):
            return self._drive_step(pose, now, stamp)
        return self._fail(FAIL_INVALID, f'未知运行阶段 {self.phase}')

    def pause(self, now, stamp, *, motion=None):
        """Zero output with live feedback and deadlines, without advancing phases.

        A pause invalidates acceleration/progress/turn evidence. Whole-route and
        departure budgets retain their original origins; repeated obstructions
        cannot reset them.
        """
        if not self.active:
            return self._output()
        feedback = self._feedback.update(now, stamp, motion)
        if feedback.get('reason'):
            return self._fail(feedback['reason'], feedback.get('detail', '暂停反馈失效'))
        if self._drive_wait is not None:
            return self._fail(FAIL_FEEDBACK_STALE, '沿线同步等待被障碍暂停中断')
        self._motion = motion
        if self._blocked_since is None:
            self._blocked_since = now
        if (self.phase == PHASE_DEPARTURE and self._departure_settle is not None
                and now - self._departure_settle['started']
                >= DEPARTURE_SETTLE_TIMEOUT_S):
            return self._fail(FAIL_TIMEOUT,
                              '障碍暂停期间起步前定位等待超过8s，禁止发车')
        expired = (not self._node_budget_left(now)
                   or now - self._blocked_since > self.stop.node_total_s
                   or (self._seg_started is not None
                       and now - self._seg_started > self._seg_timeout_window())
                   or (self._phase_started is not None
                       and self.phase == PHASE_DEPARTURE
                       and now - self._phase_started > self.stop.departure_timeout_s))
        if expired:
            return self._fail(FAIL_TIMEOUT, '粗导航障碍等待超时，已停止并结束任务')
        if (self._recapture_started is not None
                and self._recapture_seconds+now-self._recapture_started >= CAPTURE_RECOVERY_TOTAL_S):
            return self._fail(FAIL_APPROACH_NOT_CAPTURED, '捕获恢复总时限耗尽（含障碍等待）')
        if self.phase == PHASE_RECAPTURE:
            discarded = self._recapture_path is not None
            self._recapture.update(stage='stopping', settle_started=now)
            self._clear_capture_proof()
            self._recapture_path = None
        self._limiter.reset()
        self._progress.reset()
        self._guard.reset()
        self._quiet.reset()
        self._stable.reset()
        self._spatial.reset()
        self._departure_since = None
        self._departure_stamps.clear()
        self._invalidate_departure_updates()
        self._turn_response = {}
        self._now = now
        if self.phase == PHASE_RECAPTURE and discarded:
            return self._output(event='capture_recovery_discarded')
        return self._output()

    def _remember_stamps(self, stamp, motion):
        if _finite(stamp):
            self._stamps['pose'] = float(stamp)
        if motion is not None and _finite(motion.source_stamp):
            self._stamps['odom'] = float(motion.source_stamp)

    # ------------------------------------------------------------------
    # segment lifecycle
    # ------------------------------------------------------------------
    def _node_budget_left(self, now):
        if self._node_started is None:
            return True
        return now - self._node_started <= self.stop.node_total_s

    def _seg_timeout_window(self):
        if self._seg_timeout is not None:
            return self._seg_timeout
        length = self._geometry.length if self._geometry is not None else 0.0
        return max(self.stop.segment_timeout_floor_s,
                   length * self.stop.segment_timeout_per_m_s
                   + self.stop.segment_timeout_margin_s)

    def _next_stop_index(self, index):
        while self.points[index].stop_role == ROLE_PASS_THROUGH:
            index += 1
        return index

    def _begin_segment(self, index, now):
        """Freeze A, B, theta and the per-segment budget for point ``index``."""

        self.segment_start_index = index - 1
        previous = self.points[self.segment_start_index]
        index = self._next_stop_index(index)
        goal = self.points[index]
        self.index = index
        self._geometry = EdgeGeometry.between(
            (previous.x, previous.y), (goal.x, goal.y))
        self._theta = self._geometry.theta
        self._seg_started = now
        self._seg_timeout = max(
            self.stop.segment_timeout_floor_s,
            self._geometry.length * self.stop.segment_timeout_per_m_s
            + self.stop.segment_timeout_margin_s)
        # Preview already refuses a short edge; re-checking here means an old
        # snapshot cannot be executed after the geometry changed underneath it.
        capability = segment_capability(
            self._geometry.length, self.guidance,
            v_enter=self.guidance.approach_v_max)
        if not capability['ok']:
            return self._fail(
                FAIL_SEGMENT_TOO_SHORT,
                f'边 {getattr(previous, "node_id", "?")}->'
                f'{getattr(goal, "node_id", "?")} 长度'
                f' {self._geometry.length:.3f} m 不足以捕获与制动')
        self.phase = PHASE_DEPARTURE
        self.state = PilotState.ALIGN
        self._phase_started = now
        self._terminal_locked = False
        self._capture = {}
        self._brake = None
        self._psi_ref = None
        self._departure_stamps.clear()
        self._departure_since = None
        self._departure_origin = (self._last_pose[:2] if self._last_pose
                                  else (previous.x, previous.y))
        self._departure_local_origin = None
        self._departure_map_anchor = None
        self._departure_local_frame = None
        self._departure_local_stamp = None
        self._departure_local_advanced = None
        self._departure_ack = (0.0, 0.0)
        self._departure_ack_yaw = 0.0
        self._departure_pause = None
        self._departure_guard = {}
        self._departure_settle = None
        self._departure_stage = 'align'
        self._departure_refinement = None
        self._departure_refinement_count = 0
        self._departure_response_hints = {}
        self.departure_update_request = None
        self._departure_update_generation += 1
        self._departure_settle_spatial.reset()
        self._capture_axis_recovery = False
        self._approach_axis = False
        self._recapture = {}
        self._recapture_path = None
        self._recapture_count = 0
        self._recapture_started = None
        self._recapture_seconds = 0.0
        self._drive_pair = None
        self._drive_wait = None
        self._drive_wait_used = False
        self._drive_correction = {}
        self._turn_response = {}
        self._correction_entries = 0
        self._correction_seconds = 0.0
        self._correction_at = None
        self._guard.reset()
        self._progress.reset()
        self._limiter.reset()
        self._quiet.reset()
        self._stable.reset()
        self._node_started = None
        return None

    # ------------------------------------------------------------------
    # START_ANCHOR_CHECK
    # ------------------------------------------------------------------
    def _start_anchor_step(self, pose, now, stamp):
        if self._phase_started is None:
            self._phase_started = now
        first = self.points[0]
        distance = math.hypot(pose.x - first.x, pose.y - first.y)
        if distance > self.stop.start_anchor_tolerance_m:
            return self._fail(
                FAIL_START_ANCHOR,
                f'车辆距路线起点 {distance:.3f} m 超过'
                f' {self.stop.start_anchor_tolerance_m:.2f} m 容差，'
                '不自动驶往起点补偿')
        # Start acceptance is a region, distinct from destination accuracy.
        # Keep the original edge axis: never rotate it towards the current pose.
        first_stop = self.points[self._next_stop_index(1)]
        edge = EdgeGeometry.between(
            (first.x, first.y), (first_stop.x, first_stop.y))
        errors = edge.measure(pose.x, pose.y, pose.yaw)
        if abs(errors['e_cross']) > self.guidance.corridor_m:
            return self._fail(
                FAIL_START_ANCHOR,
                f'起点横向偏差 {errors["e_cross"]:+.3f} m 超出'
                f' {self.guidance.corridor_m:.2f} m 路径走廊；请人工移回走廊')
        required = self.guidance.r_pre_m + brake_bound(
            self.guidance.approach_v_max, self.guidance)
        if edge.length >= required and errors['r'] < required:
            return self._fail(FAIL_START_ANCHOR,
                              '起点已越过目标或剩余距离不足以安全接入')
        window = self._quiet.update(now, stamp, self._motion)
        if window.get('reason'):
            return self._fail(window['reason'],
                              window.get('detail', '起点停稳检查失败'))
        if window['ok']:
            failure = self._begin_segment(1, now)
            if failure is not None:
                return failure
            return self._output(
                event='start_anchor_ok',
                message=f'起点锚点已确认（偏差 {distance * 100.0:.1f} cm，'
                        '0.5s 静止），开始第一段轴线对准')
        if now - self._phase_started > self.stop.start_check_timeout_s:
            return self._fail(
                FAIL_STOP_NOT_CONFIRMED,
                '起点停稳未在'
                f' {self.stop.start_check_timeout_s:.0f}s 内确认')
        return self._output()

    # ------------------------------------------------------------------
    # DEPARTURE_ALIGN
    # ------------------------------------------------------------------
    def _departure_step(self, pose, now, stamp):
        if self._departure_settle and self._departure_settle.get('error'):
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              self._departure_settle['error'])
        if (self._departure_settle is not None
                and now - self._departure_settle['started']
                >= DEPARTURE_SETTLE_TIMEOUT_S):
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              '起步前定位静止更新/稳定等待超过8s，禁止发车')
        previous = self.points[self.segment_start_index]
        origin = self._departure_origin
        local_guard = (self._require_local_pose or self._local_pose is not None
                       or self._departure_local_origin is not None)
        if not local_guard and (origin is None
                or math.hypot(pose.x - origin[0], pose.y - origin[1])
                > self.stop.departure_position_m):
            return self._fail(
                FAIL_DRIFT,
                f'节点 {getattr(previous, "node_id", "?")} 出发旋转相对实际'
                f'起始位置漂移超过 {self.stop.departure_position_m * 100.0:.0f} cm')
        # Plan 52 R4: the departure phase now runs the same feedback contract as
        # the terminal correction.  A missing/stale/frozen odom or pose sample
        # ends the phase with a zero command instead of rotating on a dead
        # signal, and the 30 s budget covers the *whole* phase, including "the
        # angle is reached but the chassis never proves it stands still".
        feedback = self._quiet.update(now, stamp, self._motion)
        if feedback.get('reason'):
            return self._fail(feedback['reason'],
                              feedback.get('detail',
                                           '出发对准期间反馈失效'))
        if now - self._phase_started > self.stop.departure_timeout_s:
            return self._fail(
                FAIL_DEPARTURE,
                f'出发对准未在 {self.stop.departure_timeout_s:.0f}s 内完成'
                f'（当前阶段 {self.phase}）')
        if local_guard:
            guarded = self._departure_position_step(pose, now, stamp, feedback)
            if guarded is not None:
                return guarded
        # A static-update batch is an indivisible zero-command stage. Map yaw
        # crossing the alignment band must not interrupt future-TF/stability
        # confirmation and start chasing a correction that is still arriving.
        if self._departure_stage == 'settle':
            if not feedback['ok']:
                self._invalidate_departure_updates()
                self._departure_settle_spatial.reset()
                self._limiter.reset()
                return self._output(event='departure_still_wait',
                                    message='起步前保持零速，等待底盘重新停稳')
            return self._departure_settle_step(pose, now, stamp)
        if self._departure_stage == 'refine':
            return self._departure_refine_step(pose, now, stamp, feedback)
        error = wrap_angle(self._theta - pose.yaw)
        if abs(error) <= self.stop.departure_tolerance_rad:
            if self._departure_since is None:
                self._departure_since = now
            if _finite(stamp):
                self._departure_stamps.add(float(stamp))
            held = now - self._departure_since
            if (held >= self.stop.departure_stable_s
                    and len(self._departure_stamps)
                    >= self.stop.departure_min_pose_stamps):
                if self._motion is None:
                    return self._fail(
                        FAIL_FEEDBACK_STALE,
                        '出发对准完成但缺少底盘 odom 反馈，不能确认静止')
                if not feedback['ok']:
                    self._invalidate_departure_updates()
                    self._limiter.apply(
                        0.0, 0.0, now, linear_accel=TRACK_LINEAR_ACCEL,
                        angular_accel=self.stop.departure_accel_rad_s2,
                        max_linear=self.guidance.v_max,
                        max_angular=self.stop.departure_max_rad_s)
                    return self._output()
                if self._require_localization_settle:
                    self._start_departure_settle(now)
                    return self._departure_settle_step(pose, now, stamp)
                return self._enter_track(now, stamp)
            self._limiter.apply(
                0.0, 0.0, now, linear_accel=TRACK_LINEAR_ACCEL,
                angular_accel=self.stop.departure_accel_rad_s2,
                max_linear=self.guidance.v_max,
                max_angular=self.stop.departure_max_rad_s)
            return self._output()
        self._departure_since = None
        self._departure_stamps.clear()
        self._invalidate_departure_updates()
        return self._turn_output(error, now, self.stop.departure_max_rad_s,
                                 self.stop.departure_accel_rad_s2)

    def _start_departure_settle(self, now):
        """End a physical turn once; retain hints, never a responding verdict."""
        self._departure_response_hints.update(
            self._turn_response.get('learned_by_sign', {}))
        self._turn_response = {}
        self._guard.reset()
        self._limiter.reset()
        self._departure_stage = 'settle'
        self._invalidate_departure_updates()
        self._departure_settle_spatial.reset()
        # A completed physical turn requires a new static proof. Its window
        # starts when the turn stops, within the original departure deadline.
        self._departure_settle = {'started': now, 'completed': 0}

    def _start_departure_refinement(self, pose, now):
        error = wrap_angle(self._theta - pose.yaw)
        if self._departure_refinement_count >= DEPARTURE_MAX_REFINEMENTS:
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              '起步前补转后定位航向仍超出发车容差，禁止反复补转')
        if abs(error) > self.stop.max_correction_yaw_rad:
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              '定位稳定后的起步补转角超过允许上限，禁止发车')
        local = self._local_pose or {}
        if not local.get('valid') or not _finite(local.get('yaw')):
            return self._fail(FAIL_FEEDBACK_STALE,
                              '起步补转缺少同时间局部里程计航向')
        self._departure_refinement_count += 1
        self._departure_refinement = {
            'started': now, 'map_yaw': pose.yaw,
            'local_yaw': local['yaw'], 'target_delta_rad': error,
            'remaining_rad': error, 'stopping': False}
        self._departure_stage = 'refine'
        self._invalidate_departure_updates()
        self._departure_since = None
        self._departure_stamps.clear()
        self._quiet.reset()
        self._new_departure_response(error, now)
        return self._output(event='departure_refinement_begin',
                            message='定位已稳定，按局部里程计增量完成一次起步补转')

    def _new_departure_response(self, error, now):
        # A learned emitted rate is an observation, not a new deadband floor.
        # Reacquire on fresh feedback within the small-turn cap and deadline.
        sign = 1 if error > 0 else -1
        cap = min(self.stop.departure_max_rad_s, self.stop.correction_max_rad_s)
        self._turn_response = {
            'mode': 'starting', 'sign': sign, 'started': now,
            'deadline': now + cap / self.stop.departure_accel_rad_s2
                        + self.stop.yaw_guard_window_s + self.stop.source_stale_s,
            'observed_hint_rad_s': self._departure_response_hints.get(str(sign)),
            'attempted_signs': [sign],
            'response_stamps': [], 'response_rad': 0.0,
            'last_response_stamp': None, 'cap_since': None}
        self._guard.reset()
        self._limiter.reset()

    def _departure_refine_step(self, pose, now, stamp, feedback):
        refinement = self._departure_refinement
        # _departure_position_step already checks pairing, frames, freshness,
        # continuity and physical drift before this method can run.
        local = self._local_pose or {}
        if not local.get('valid') or not _finite(local.get('yaw')):
            return self._fail(FAIL_FEEDBACK_STALE, '起步补转局部里程计失效')
        delta = wrap_angle(local['yaw'] - refinement['local_yaw'])
        remaining = wrap_angle(refinement['target_delta_rad'] - delta)
        refinement.update(remaining_rad=remaining, local_delta_rad=delta)
        if abs(delta) > self.stop.max_correction_yaw_rad:
            return self._fail(FAIL_YAW_LIMIT, '起步补转的局部旋转量超过允许上限')
        inner = min(math.radians(1.0), self.stop.departure_tolerance_rad / 2.0)
        if (abs(remaining) <= inner
                or remaining * refinement['target_delta_rad'] <= 0
                or (feedback['ok']
                    and abs(remaining) <= self.stop.departure_tolerance_rad
                    and delta * refinement['target_delta_rad'] > 0
                    and abs(delta) >= self.stop.yaw_guard_response_rad)):
            # The inner goal is a margin, not permission to keep hunting a
            # chassis deadband after braking has already stopped inside the
            # unchanged admission band. Reconfirm the map before admitting it.
            refinement['stopping'] = True
        if refinement['stopping']:
            self._limiter.reset()
            if feedback['ok']:
                self._start_departure_settle(now)
                return self._departure_settle_step(pose, now, stamp)
            return self._output(event='departure_refinement_stop',
                                message='起步补转结束，零速等待停稳')
        if not self._turn_response:
            # An obstacle pause ends the old physical turn. Reacquisition only
            # starts after another measured stop; whole transaction deadlines
            # and the one-refinement count are deliberately retained.
            if not feedback['ok']:
                return self._output(event='departure_refinement_resume_wait',
                                    message='起步补转暂停后等待底盘停稳')
            self._new_departure_response(remaining, now)
        return self._turn_output(
            remaining, now,
            min(self.stop.departure_max_rad_s, self.stop.correction_max_rad_s),
            self.stop.departure_accel_rad_s2, acceptance_rad=inner)

    def _invalidate_departure_updates(self):
        if self._departure_settle is not None and (
                self._departure_settle['completed'] or self.departure_update_request):
            self._departure_settle['completed'] = 0
            self._departure_settle.pop('tf_barrier_stamp', None)
            self._departure_settle.pop('update_pose', None)
            self._departure_settle.pop('updates_agree', None)
            self.departure_update_request = None
            self._departure_update_generation += 1
            self._departure_settle_spatial.reset()

    def departure_update_result(self, token, *, ok=True, detail='',
                                tf_stamp=None, amcl_pose=None):
        """Accept only this segment's outstanding, asynchronous AMCL proof."""
        if token != self.departure_update_request or token is None or not self.active:
            return False
        self.departure_update_request = None
        if ok and (not _finite(tf_stamp) or tf_stamp <= 0.0):
            ok, detail = False, '缺少静止更新对应的地图TF时间证明'
        if not ok:
            self._departure_settle['error'] = '起步前定位静止更新失败：' + detail
        else:
            settle = self._departure_settle
            previous_pose = settle.get('update_pose')
            previous_stamp = settle.get('tf_barrier_stamp', 0.)
            if self.smooth:
                settle['updates_agree'] = False
                if amcl_pose is not None and _finite(*amcl_pose):
                    settle['update_pose'] = amcl_pose
                    settle['updates_agree'] = (
                        previous_pose is not None and tf_stamp > previous_stamp
                        and math.dist(amcl_pose[:2], previous_pose[:2]) <= .01
                        and abs(wrap_angle(amcl_pose[2] - previous_pose[2])) <= math.radians(.5))
            settle['completed'] += 1
            self._departure_settle['tf_barrier_stamp'] = max(
                tf_stamp, self._departure_settle.get('tf_barrier_stamp', tf_stamp))
            self._departure_settle_spatial.reset()
        return True

    def _departure_settle_step(self, pose, now, stamp):
        self._limiter.reset()
        self._guard.reset()
        if self._departure_settle is None:
            self._departure_settle = {'started': now, 'completed': 0}
        count = self._departure_settle['completed']
        barrier = self._departure_settle.get('tf_barrier_stamp')
        fast_check = (self.smooth and count == 2
                      and self._departure_settle.get('updates_agree')
                      and self._departure_refinement_count == 0)
        if fast_check and _finite(stamp, barrier) and stamp + 1e-9 >= barrier:
            sample = self._departure_settle['update_pose']
            errors = self._geometry.measure(pose.x, pose.y, pose.yaw)
            fast_check = (math.dist((pose.x, pose.y), sample[:2]) <= .02
                          and abs(wrap_angle(pose.yaw - sample[2])) <= math.radians(1.)
                          and abs(errors['e_cross']) <= self.guidance.capture_cross_m
                          and abs(errors['e_psi']) <= self.stop.departure_tolerance_rad
                          and errors['r'] > self.guidance.capture_radius_m)
        if not fast_check and count < DEPARTURE_STATIC_UPDATES:
            if self.departure_update_request is None:
                self.departure_update_request = (
                    self._departure_update_generation, count + 1)
            return self._output(event='departure_static_update_wait',
                                message=f'起步前零速等待定位静止更新 {count}/4')
        if not _finite(stamp, barrier) or stamp + 1e-9 < barrier:
            # /amcl_pose can arrive before Time(0)'s latest common TF time
            # reaches this correction's future-dated map edge.
            self._departure_settle_spatial.reset()
            return self._output(event='departure_tf_barrier_wait',
                                message=f'定位更新 {count} 次，零速等待控制TF采用最后修正')
        stable = self._departure_settle_spatial.update(
            pose, now, stamp, self.stop.quiet_s)
        if not stable['ok']:
            return self._output(event='departure_static_stable_wait',
                                message=f'定位更新 {count} 次，零速复核位置稳定')
        # Map pose remains authoritative when admitting forward motion.
        errors = self._geometry.measure(pose.x, pose.y, pose.yaw)
        required = self.guidance.r_pre_m + brake_bound(
            self.guidance.approach_v_max, self.guidance)
        if abs(errors['e_cross']) > self.guidance.corridor_m or errors['r'] < required:
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              '静止更新后地图位置超出走廊或起步余量不足，禁止发车')
        error = wrap_angle(self._theta - pose.yaw)
        if abs(error) > self.stop.departure_tolerance_rad:
            return self._start_departure_refinement(pose, now)
        return self._enter_track(now, stamp)

    def _departure_position_step(self, pose, now, stamp, feedback):
        """Separate local physical drift from bounded map corrections.

        The local frame is frozen for this departure. Map corrections can only
        be acknowledged after a zero-command, measured-still, stable-pose wait;
        neither the local origin nor the overall departure budget is reset.
        """
        sample = self._local_pose or {}
        frame = (sample.get('frame_id'), sample.get('child_frame_id'))
        values = (sample.get('x'), sample.get('y'), sample.get('yaw'),
                  sample.get('source_stamp'), sample.get('received_mono'))
        if (not sample.get('valid') or not _finite(*values)
                or frame[0] not in ('odom', 'odom_combined')
                or frame[1] != 'base_footprint'
                or not _finite(stamp)
                or abs(values[3] - stamp) > 0.05 or values[4] > now):
            return self._fail(FAIL_FEEDBACK_STALE,
                              '出发旋转缺少同时间、新鲜且坐标系有效的底盘位姿')
        if self._departure_local_frame not in (None, frame):
            return self._fail(FAIL_FEEDBACK_STALE, '出发旋转期间局部坐标系发生变化')
        if self._departure_local_stamp is not None and values[3] < self._departure_local_stamp:
            return self._fail(FAIL_FEEDBACK_STALE, '出发旋转期间局部位姿时间戳回退')
        if now - values[4] > self.stop.source_stale_s:
            if self._departure_stage == 'settle' and feedback['quiet']:
                self._departure_settle_spatial.reset()
                return self._wait_for_paired_pose(now)
            return self._fail(FAIL_FEEDBACK_STALE, '出发旋转期间同期底盘位姿过期')
        self._paired_pose_wait_since = None
        if values[3] != self._departure_local_stamp:
            self._departure_local_stamp = values[3]
            self._departure_local_advanced = now
        elif now - self._departure_local_advanced > self.stop.source_stale_s:
            return self._fail(FAIL_FEEDBACK_STALE, '出发旋转期间局部位姿停止更新')
        local = self._control_pose(_Pose(*values[:3]))
        if self._departure_local_origin is None:
            self._departure_local_origin = (local.x, local.y, local.yaw)
            self._departure_map_anchor = (pose.x, pose.y, pose.yaw)
            self._departure_local_frame = frame
        lx, ly, lyaw = self._departure_local_origin
        mx, my, myaw = self._departure_map_anchor
        dx, dy = local.x - lx, local.y - ly
        distance = math.hypot(dx, dy)
        heading = myaw - lyaw
        predicted_x = mx + math.cos(heading) * dx - math.sin(heading) * dy
        predicted_y = my + math.sin(heading) * dx + math.cos(heading) * dy
        residual = (pose.x - predicted_x, pose.y - predicted_y)
        shift = math.hypot(*residual)
        yaw_shift = wrap_angle(pose.yaw - local.yaw - heading)
        self._departure_guard.update(
            source='paired_chassis_odom', frame_id=frame[0],
            local_origin=list(self._departure_local_origin),
            local_drift_m=distance, map_correction_m=shift,
            map_yaw_correction_rad=yaw_shift,
            pause_active=self._departure_pause is not None)
        if distance > self.stop.departure_position_m:
            return self._fail(FAIL_DRIFT, '出发旋转的局部车体位移超过'
                              f' {self.stop.departure_position_m * 100:.0f} cm')
        # During rotation measure physical corridor occupancy at the frozen
        # map anchor + odom increment. Recheck the actual map before driving.
        errors = self._geometry.measure(predicted_x, predicted_y, pose.yaw)
        self._departure_guard.update(
            corridor_source='turn_anchor_plus_odom_delta',
            predicted_map_xy=[predicted_x, predicted_y],
            corridor_cross_m=errors['e_cross'])
        required = self.guidance.r_pre_m + brake_bound(
            self.guidance.approach_v_max, self.guidance)
        violations = []
        if shift > self.guidance.corridor_m:
            violations.append(f'地图位置修正 {shift * 100:.2f} cm > '
                              f'{self.guidance.corridor_m * 100:.2f} cm')
        if abs(yaw_shift) > self.stop.max_correction_yaw_rad:
            violations.append(f'地图角度修正 {math.degrees(abs(yaw_shift)):.2f}° > '
                              f'{math.degrees(self.stop.max_correction_yaw_rad):.2f}°')
        if abs(errors['e_cross']) > self.guidance.corridor_m:
            violations.append(f'横向偏差 {abs(errors["e_cross"]) * 100:.2f} cm > '
                              f'{self.guidance.corridor_m * 100:.2f} cm')
        if errors['r'] < required:
            violations.append(f'接入余量 {errors["r"]:.3f} m < {required:.3f} m')
        if violations:
            self._departure_guard['violations'] = violations
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              '出发旋转定位检查未通过：' + '；'.join(violations))
        changed = math.hypot(residual[0] - self._departure_ack[0],
                             residual[1] - self._departure_ack[1])
        yaw_changed = abs(wrap_angle(yaw_shift - self._departure_ack_yaw))
        if (self._departure_pause is None
                and changed <= self.stop.departure_position_m
                and yaw_changed <= self.stop.departure_map_yaw_pause_rad):
            return None
        if self._departure_pause is None:
            self._departure_pause = {'started': now, 'stable_since': None,
                                     'residual': residual, 'yaw': yaw_shift}
            self._departure_settle_spatial.reset()
            self._departure_guard['pause_count'] = self._departure_guard.get('pause_count', 0) + 1
            self._departure_since = None
            self._departure_stamps.clear()
            self._quiet.reset()
        pause = self._departure_pause
        self._departure_guard['pause_active'] = True
        self._limiter.reset()
        self._guard.reset()
        if now - pause['started'] > self.stop.start_check_timeout_s:
            return self._fail(FAIL_DEPARTURE_LOCALIZATION,
                              '出发旋转定位修正后未在限定时间内停稳并稳定')
        stable = (math.hypot(residual[0] - pause['residual'][0],
                             residual[1] - pause['residual'][1])
                  <= self.guidance.distance_reserve_m
                  and abs(wrap_angle(yaw_shift - pause['yaw'])) <= self.stop.stop_yaw_rad)
        if not stable or not feedback['ok']:
            pause.update(stable_since=None, residual=residual, yaw=yaw_shift)
        elif pause['stable_since'] is None:
            pause['stable_since'] = now
        elif now - pause['stable_since'] >= self.stop.quiet_s:
            self._departure_ack = residual
            self._departure_ack_yaw = yaw_shift
            self._departure_pause = None
            self._departure_guard['pause_active'] = False
            self._departure_guard['acknowledged_correction_m'] = shift
            if self._departure_stage == 'refine':
                self._new_departure_response(
                    self._departure_refinement['remaining_rad'], now)
            else:
                self._turn_response = {}
            return self._output(event='departure_localization_stable',
                                message='出发旋转定位修正已停稳确认，恢复对准')
        return self._output(event='departure_localization_wait',
                            message='出发旋转检测到定位修正，零速等待停稳与定位稳定')

    def _enter_track(self, now, stamp):
        self.state = PilotState.DRIVE
        self._quiet.reset()
        self._progress.reset()
        self._limiter.reset()
        errors = self._measure(self.points[self.index])
        # A short segment may already be inside the terminal corridor.  This is
        # the only legal way to skip TRACK_LINE (plan section 5.3).
        if errors['r'] <= self.guidance.r_lock_m:
            checks = capture_checks(errors['e_cross'], errors['e_psi'],
                                    errors['r'], self.guidance)
            if checks['ok']:
                return self._latch_terminal(now, checks)
            self.phase = PHASE_APPROACH
            return self._capture_axis_step(now, errors, checks)
        self.phase = PHASE_TRACK
        self._phase_started = now
        return self._output(
            event='departure_aligned',
            message=f'已对准边轴线 {math.degrees(self._theta):+.1f}°，'
                    f'开始沿线行驶（剩余 {errors["r"]:.2f} m）')

    # ------------------------------------------------------------------
    # TRACK / APPROACH / TERMINAL
    # ------------------------------------------------------------------
    def _drive_step(self, pose, now, stamp):
        target = self.points[self.index]
        node_id = getattr(target, 'node_id', '?')
        errors = self._measure(target)
        paired_problem = self._observe_drive_pair(pose, now, stamp, errors)
        if paired_problem:
            return paired_problem
        if abs(errors['e_cross']) > self.guidance.corridor_m:
            return self._fail(
                FAIL_CORRIDOR,
                f'节点 {node_id} 横向偏差'
                f' {errors["e_cross"] * 100.0:+.1f} cm 超过走廊'
                f' {self.guidance.corridor_m * 100.0:.0f} cm')
        if (errors['r'] < self.guidance.capture_radius_m
                and abs(errors['e_psi']) > math.pi / 2.0):
            return self._fail(
                FAIL_BEHIND,
                f'节点 {node_id} 已接近但仍朝向后方'
                f'（{math.degrees(errors["e_psi"]):+.1f}°），不前进')
        v_eff, d_bound = self._brake_state(errors)
        if self.phase == PHASE_RECAPTURE:
            return self._recapture_step(pose, now, stamp, errors, v_eff)
        # Capture entry and terminal running have distinct existing envelopes.
        # After handover keep the terminal envelope and physical stop checks;
        # requiring the tighter entry gate again would reject safe late noise.
        if self.phase == PHASE_TERMINAL:
            return self._terminal_step(pose, now, stamp, errors, v_eff,
                                       d_bound)
        stop_now, _bound = brake_trigger(errors['r'], v_eff, self.guidance)
        if stop_now:
            # Braking takes priority over planning. The stopped-node verifier
            # still enforces position, heading and permitted yaw correction.
            return self._enter_brake(now, errors, v_eff, d_bound,
                                     cause='brake_envelope')
        checks = capture_checks(errors['e_cross'], errors['e_psi'], errors['r'], self.guidance)
        if self._approach_axis and not checks['cross_ok']:
            return self._begin_recapture(now, errors, checks)
        if errors['r'] <= self.guidance.capture_radius_m:
            checks = capture_checks(errors['e_cross'], errors['e_psi'],
                                    errors['r'], self.guidance)
            self._capture = dict(checks,
                                 e_cross=_round(errors['e_cross']),
                                 e_psi=_round(errors['e_psi']),
                                 r=_round(errors['r']))
            if checks['ok']:
                # Already captured: hold the edge heading immediately instead
                # of steering back towards the centre until r_lock.
                return self._latch_terminal(now, self._capture, pose=pose, stamp=stamp)
            if errors['r'] <= self.guidance.r_lock_m:
                return self._capture_axis_step(now, errors, checks)
            if self._capture_axis_recovery:
                return self._capture_axis_step(now, errors, checks)
        approach_entry = approach_entry_distance(self.guidance, TRACK_LINEAR_ACCEL)
        if errors['r'] <= approach_entry:
            if self.phase != PHASE_APPROACH:
                self.phase = PHASE_APPROACH
                self._phase_started = now
            # Once lateral capture is available, spend the remaining approach
            # on heading convergence. Do not keep steering at the centre line.
            if abs(errors['e_cross']) <= self.guidance.capture_cross_m:
                self._approach_axis = True
        speed_limit = None
        if self.smooth:
            params = self.guidance
            acceleration = TRACK_LINEAR_ACCEL
            transition = (params.v_max ** 2 - params.approach_v_max ** 2) / (2 * acceleration)
            slow_end = approach_entry - transition
            speed_limit = min(
                math.sqrt(params.approach_v_max ** 2 + 2 * acceleration
                          * max(0., errors['r'] - slow_end)),
                math.sqrt(params.terminal_v_max ** 2 + 2 * acceleration
                          * max(0., errors['r'] - params.capture_radius_m)))
        command = line_command(
            errors['e_cross'], errors['e_psi'], errors['r'], self._theta,
            pose.yaw, self.guidance, v_limit=speed_limit,
            phase=('APPROACH_CAPTURE' if self.phase == PHASE_APPROACH
                   and not self.smooth else 'TRACK_LINE'),
            axis_only=self._approach_axis)
        output = self._apply_line_command(command, now, errors, target, pose)
        if self._drive_wait is not None and not output.reason:
            elapsed = now - self._drive_wait['started']
            self._drive_correction['wait_s'] = elapsed
            self._drive_wait = None
            # The reset limiter makes this first, fully checked cycle zero.
            return replace(output, event='drive_pair_recovered',
                           message=f'沿线 TF 与里程计已重新同步，等待 {elapsed*1000:.0f} ms')
        return output

    def _capture_axis_step(self, now, errors, checks):
        # A small heading residual may continue converging to the edge axis
        # within the existing terminal running envelope. The 3-degree latch
        # gate stays intact. No in-place rotation away from a permitted node.
        if (not checks['cross_ok']
                or not checks['envelope_ok']
                or not terminal_envelope_ok(errors['e_cross'],
                                            errors['e_psi'], self.guidance)):
            return self._begin_recapture(now, errors, checks)
        self._capture_axis_recovery = True
        self.phase = PHASE_APPROACH
        self.state = PilotState.DRIVE
        command = terminal_command(errors['e_psi'], errors['r'], self.guidance)
        return self._apply_line_command(command, now, errors,
                                        self.points[self.index], None)

    def _drive_pair_timing(self, now, stamp, errors, skew, age):
        """One bounded zero-output hold per segment, outside the approach."""
        wait = self._drive_wait
        old = self._drive_pair
        sample = self._local_pose
        source = sample['source_stamp']
        detail = f'控制 TF 与里程计时间差 {skew:+.3f}s'
        speed, bound = self._brake_state(errors)
        entry = approach_entry_distance(self.guidance, TRACK_LINEAR_ACCEL)
        reserve = max(entry, self.guidance.r_pre_m + bound) + speed * DRIVE_PAIR_WAIT_S
        clear = (self.phase == PHASE_TRACK and errors['r'] > reserve
                 and abs(errors['e_cross']) <= self.guidance.corridor_m)
        if wait is not None:
            elapsed = now - wait['started']
            self._drive_correction['wait_s'] = elapsed
            if not 0 <= elapsed < DRIVE_PAIR_WAIT_S:
                detail = f'等待新配对超时（{elapsed*1000:.0f} ms）'
            elif not clear:
                detail = '等待新配对期间已离开沿线安全余量范围'
            elif (stamp == wait['pose_stamp'] and source >= wait['odom_stamp']
                  and skew <= DRIVE_PAIR_LIMIT_S):
                # The matching odom may arrive first. Still require TF progress.
                self._drive_correction['status'] = 'waiting_for_pair'
                return self._output()
            elif (stamp > wait['pose_stamp'] and abs(skew) <= DRIVE_PAIR_LIMIT_S
                  and wait['odom_stamp'] < source <= self._motion.source_stamp
                  and sample['received_mono'] > wait['started']):
                return None
            elif abs(skew) <= DRIVE_PAIR_LIMIT_S:
                detail = '等待期间未取得时间戳推进的新配对'
        elif (clear and self._require_local_pose and old and not self._drive_wait_used
              and -DRIVE_PAIR_SINGLE_LAG_S <= skew < -DRIVE_PAIR_LIMIT_S
              and age <= DRIVE_PAIR_LIMIT_S and source == self._motion.source_stamp
              and source > old['wheel_stamp'] and stamp > old['pose_stamp']):
            self._drive_wait_used = True
            self._drive_wait = {'started': now, 'pose_stamp': stamp,
                                'odom_stamp': source, 'speed': speed}
            self._drive_correction['status'] = 'waiting_for_pair'
            self._limiter.reset()
            return self._output(event='drive_pair_wait',
                                message=f'{detail}，沿线保持零速等待新配对')
        return self._fail(FAIL_FEEDBACK_STALE, f'沿线运行反馈失效：{detail}')

    def _observe_drive_pair(self, pose, now, stamp, errors):
        """Same-time map minus local-odom change; never mix in latest odom."""
        sample = self._local_pose or {}
        if not self._require_local_pose and not sample:
            self._drive_correction = {'status': 'paired_odom_unavailable'}
            return None
        vals = [sample.get(k) for k in ('x', 'y', 'yaw', 'source_stamp', 'received_mono')]
        frame = (sample.get('frame_id'), sample.get('child_frame_id'))
        age = now - vals[4] if _finite(now, vals[4]) else None
        skew = vals[3] - stamp if _finite(vals[3], stamp) else None
        old = self._drive_pair
        valid = (sample.get('valid') and _finite(*vals, stamp)
                 and frame[0] in ('odom', 'odom_combined') and frame[1] == 'base_footprint'
                 and 0 <= age <= self.stop.source_stale_s)
        check_timing = self._drive_wait is not None or (valid and abs(skew) > DRIVE_PAIR_LIMIT_S)
        if not valid or check_timing:
            self._drive_correction = {
                'status': 'invalid_pair', 'pose_stamp': stamp,
                'odom_stamp': vals[3], 'paired_age_s': age, 'stamp_delta_s': skew,
                'pair_reason': sample.get('reason'),
            }
        if not valid:
            detail = '缺少有效的同期局部里程计或坐标系不符'
            if sample.get('valid') and age is not None and age > self.stop.source_stale_s:
                detail = f'控制 TF 对应的里程计样本已 {age:.3f}s 未更新'
            return self._fail(FAIL_FEEDBACK_STALE, f'沿线运行反馈失效：{detail}')
        if old and (frame != old['frame'] or vals[3] < old['stamp']):
            return self._fail(FAIL_FEEDBACK_STALE, '沿线运行局部里程计坐标系变化或时间戳回退')
        if check_timing:
            result = self._drive_pair_timing(now, stamp, errors, skew, age)
            if result is not None:
                return result
        local = self._control_pose(_Pose(*vals[:3]))
        if old:
            angle = old['map'][2]-old['local'][2]
            dx, dy = local.x-old['local'][0], local.y-old['local'][1]
            shift = (pose.x-old['map'][0]-math.cos(angle)*dx+math.sin(angle)*dy,
                     pose.y-old['map'][1]-math.sin(angle)*dx-math.cos(angle)*dy)
            self._drive_correction = {
                'status': 'paired', 'translation_m': math.hypot(*shift),
                'cross_m': -math.sin(self._theta)*shift[0]+math.cos(self._theta)*shift[1],
                'yaw_rad': wrap_angle(pose.yaw-old['map'][2]-local.yaw+old['local'][2]),
                'pose_stamp': stamp, 'odom_stamp': vals[3]}
            if self._drive_wait is not None and not self._correction_within_recheck_bounds():
                return self._fail(FAIL_FEEDBACK_STALE, '沿线重新同步时地图与局部里程计位姿变化不一致')
        self._drive_pair = {'frame': frame, 'stamp': vals[3], 'pose_stamp': stamp,
                            'wheel_stamp': self._motion.source_stamp,
                            'map': (pose.x, pose.y, pose.yaw),
                            'local': (local.x, local.y, local.yaw)}
        return None

    @staticmethod
    def _capture_violations(checks):
        return [label for key, label in (('cross_ok', '横向超限'),
                ('psi_ok', '航向超限'), ('envelope_ok', '投影包络超限'),
                ('heading_usable', '朝向不可用')) if not checks.get(key)]

    def _clear_capture_proof(self):
        self._recapture.update(capture_since=None, capture_stamp=None, capture_frames=0)

    def _recapture_fail(self, errors, checks, reason):
        self._recapture['failure'] = reason
        self._recapture['failure_phase'] = self.phase
        self._recapture['failure_checks'] = dict(checks)
        details = '；'.join([*self._capture_violations(checks), reason])
        return self._fail(FAIL_APPROACH_NOT_CAPTURED,
            f'末端捕获失败：{details}；主路径横向 {errors["e_cross"]:+.3f} m，'
            f'角差 {math.degrees(errors["e_psi"]):+.2f}°，剩余 {errors["r"]:.3f} m')

    def _begin_recapture(self, now, errors, checks):
        self._capture = dict(checks, r=errors['r'], e_cross=errors['e_cross'], e_psi=errors['e_psi'])
        self._approach_axis = False
        self._capture_axis_recovery = False
        self._terminal_locked = False
        self._recapture_count += 1
        if self._recapture_started is None:
            self._recapture_started = now
        self._recapture = {'stage': 'stopping', 'settle_started': now,
                           'violations': self._capture_violations(checks),
                           'entry_correction': dict(self._drive_correction)}
        self._recapture_path = None
        if (self._recapture_count > CAPTURE_RECOVERY_ENTRIES
                or self._recapture_seconds+now-self._recapture_started >= CAPTURE_RECOVERY_TOTAL_S):
            return self._recapture_fail(errors, checks, '恢复次数或总时限耗尽')
        if not terminal_envelope_ok(errors['e_cross'], errors['e_psi'], self.guidance):
            return self._recapture_fail(errors, checks, '超出末段运行界限，禁止追线')
        _, bound = self._brake_state(errors)
        if errors['r'] <= self.guidance.r_pre_m+bound+.06:
            return self._recapture_fail(errors, checks, '制动后没有足够恢复距离')
        self.phase = PHASE_RECAPTURE
        self._phase_started = now
        self._quiet.reset()
        self._spatial.reset()
        self._limiter.reset()
        self._progress.reset()
        return self._output(event='capture_invalidated', message='捕获条件失效，先停稳再检查恢复可达性')

    def _strict_capture(self, checks, errors):
        return (checks['ok'] and abs(errors['e_cross']) <= self.guidance.capture_cross_m*.9
                and abs(errors['e_psi']) <= self.guidance.capture_psi_rad*.9)

    def _recovery_proven(self, checks, errors, now, stamp):
        if self._strict_capture(checks, errors):
            if self._recapture.get('capture_since') is None:
                self._recapture.update(capture_since=now, capture_frames=0, capture_stamp=None)
            if stamp != self._recapture['capture_stamp']:
                self._recapture['capture_stamp'] = stamp
                self._recapture['capture_frames'] += 1
            if (self._recapture['capture_frames'] >= 3
                    and now-self._recapture['capture_since'] >= .15):
                return True
        else:
            self._clear_capture_proof()
        return False

    def _complete_recapture(self, now, checks):
        self._recapture.update(stage='recovered', completed_at=now)
        self._recapture_seconds += now-self._recapture_started
        self._recapture_started = None
        return self._latch_terminal(now, checks)

    def _correction_within_recheck_bounds(self):
        correction = self._drive_correction
        return (abs(correction['cross_m']) <= RECOVERY_TRACK_LIMIT
                and correction['translation_m'] <= self.guidance.terminal_cross_m
                and abs(correction['yaw_rad']) <= self.guidance.capture_psi_rad)

    def _paired_shift_explains_error(self, path_error, stamp):
        correction = self._drive_correction
        if correction.get('status') != 'paired' or correction.get('pose_stamp') != stamp:
            return False
        cross = correction['cross_m']
        return (abs(path_error-cross) <= RECOVERY_TRACK_LIMIT
                and RECOVERY_TRACK_LIMIT <= abs(cross) <= self.guidance.capture_cross_m
                and correction['translation_m'] <= self.guidance.terminal_cross_m
                and abs(correction['yaw_rad']) <= self.guidance.capture_psi_rad)

    def _recapture_step(self, pose, now, stamp, errors, v_eff):
        p = self.guidance
        checks = capture_checks(errors['e_cross'], errors['e_psi'], errors['r'], p)
        if self._recapture_seconds+now-self._recapture_started >= CAPTURE_RECOVERY_TOTAL_S:
            return self._recapture_fail(errors, checks, '恢复总时限耗尽')
        if not terminal_envelope_ok(errors['e_cross'], errors['e_psi'], p):
            return self._recapture_fail(errors, checks, '恢复期间超出末段运行界限')
        if self._recapture['stage'] == 'stopping':
            if now-self._recapture['settle_started'] >= CAPTURE_RECOVERY_SETTLE_S:
                return self._recapture_fail(errors, checks, '定位稳定或停稳等待超时')
            quiet = self._quiet.update(now, stamp, self._motion)
            spatial = self._spatial.update(pose, now, stamp, .3)
            if self._recapture.get('recheck'):
                correction = self._drive_correction
                if correction.get('status') != 'paired' or correction.get('pose_stamp') != stamp:
                    return self._fail(FAIL_FEEDBACK_STALE, '停车重评缺少同期配对定位')
                if not self._correction_within_recheck_bounds():
                    return self._recapture_fail(errors, checks, '停车重评期间定位再次跳变')
                if errors['r'] <= p.r_pre_m+brake_bound(v_eff, p)+.06:
                    return self._recapture_fail(errors, checks, '停车重评制动余量不足')
            if not quiet['ok'] or not spatial['ok']:
                self._clear_capture_proof()
                return self._output(event='capture_recovery_wait')
            if self._recapture.get('recheck') and self._strict_capture(checks, errors):
                if self._recovery_proven(checks, errors, now, stamp):
                    return self._complete_recapture(now, checks)
                return self._output(event='capture_recovery_wait')
            reserve = max(.08, p.r_pre_m+brake_bound(min(.04, p.terminal_v_max), p)+.04)
            length = errors['r']-reserve
            end_cross = math.copysign(min(.020, p.capture_cross_m*.65), errors['e_cross'])
            path = CubicCapture.between(length, errors['e_cross'], errors['e_psi'], end_cross, 0.)
            if path is None or not path.feasible(curvature=p.curvature_max,
                    heading=p.terminal_psi_rad, lateral=min(p.corridor_m, p.terminal_cross_m)):
                return self._recapture_fail(errors, checks, '剩余空间内没有满足曲率、航向与走廊的前进路径')
            self._recapture_path = path
            self._clear_capture_proof()
            self._recapture.update(stage='moving', start_s=errors['s'], length_m=length,
                                   reserve_m=reserve, end_cross_m=end_cross,
                                   start_cross_m=errors['e_cross'], start_heading_rad=errors['e_psi'])
            self._progress.reset()
            return self._output(event='capture_recovery_ready')
        travelled = errors['s']-self._recapture['start_s']
        path = self._recapture_path
        y, heading, curvature = path.at(travelled)
        if travelled > path.length+.005:
            self._recapture.update(failure_detail='distance_exhausted', travelled_m=travelled)
            return self._recapture_fail(errors, checks,
                f'恢复行程 {travelled:.3f} m 超过可用长度 {path.length+.005:.3f} m')
        path_error = errors['e_cross'] - y
        if abs(path_error) > RECOVERY_TRACK_LIMIT:
            if (self._recapture_count < CAPTURE_RECOVERY_ENTRIES
                    and self._paired_shift_explains_error(path_error, stamp)):
                output = self._begin_recapture(now, errors, checks)
                if output.event == 'capture_invalidated':
                    self._recapture.update(recheck=True, discarded_path_error_m=path_error)
                    return replace(output, event='capture_recovery_recheck',
                                   message='定位修正使恢复曲线失效，停车复核捕获条件')
                return output
            self._recapture.update(failure_detail='path_deviation', path_error_m=path_error,
                                   path_limit_m=RECOVERY_TRACK_LIMIT, travelled_m=travelled)
            return self._recapture_fail(errors, checks,
                f'偏离恢复曲线 {path_error*1000:+.2f} mm（限 15 mm）')
        if errors['r'] <= p.r_pre_m+brake_bound(v_eff, p):
            return self._recapture_fail(errors, checks, '恢复未完成已进入制动范围')
        if self._recovery_proven(checks, errors, now, stamp):
            return self._complete_recapture(now, checks)
        desired = heading-math.atan(p.k_cross*(errors['e_cross']-y))
        v = min(.04, p.approach_v_max, p.terminal_v_max)
        w = v*curvature+p.k_heading*wrap_angle(desired-errors['e_psi'])
        base = line_command(errors['e_cross'], errors['e_psi'], errors['r'],
                            self._theta, pose.yaw, p, v_limit=v)
        command = replace(base, angular=_clamp(w, -min(p.w_max, v*p.curvature_max),
                                min(p.w_max, v*p.curvature_max)), psi_ref=self._theta+desired)
        return self._apply_line_command(command, now, errors, self.points[self.index], pose)

    def _apply_line_command(self, command, now, errors, target, pose):
        # Plan 54 G3: record the heading the law actually fed back.  In
        # TERMINAL_STRAIGHT the law holds the latched axis (``theta`` == target
        # yaw) and ``terminal_command`` returns 0.0 as a local sentinel; writing
        # that sentinel into the trace would falsely say "target heading 0".
        if ((self.phase in (PHASE_TERMINAL, PHASE_REAPPROACH) or self._capture_axis_recovery)
                and getattr(target, 'yaw', None) is not None):
            self._psi_ref = wrap_angle(float(target.yaw))
        else:
            self._psi_ref = float(command.psi_ref)
        progress = self._progress.update(
            now, errors['s'], commanding=command.linear > 0.0)
        if progress['stalled']:
            return self._fail(
                FAIL_TIMEOUT,
                f'节点 {getattr(target, "node_id", "?")} 持续命令前进但'
                f' {progress["window_s"]:.1f}s 内沿轴进展'
                f' {progress["progress_m"] * 100.0:.1f} cm，判定无进展')
        linear, angular, status = self._limiter.apply(
            command.linear, command.angular, now,
            linear_accel=TRACK_LINEAR_ACCEL,
            angular_accel=self.stop.max_angular_accel_rad_s2,
            max_linear=self.guidance.v_max,
            max_angular=self.guidance.w_max)
        if status == 'invalid_time':
            self._time_steps += 1
        if self.phase == PHASE_RECAPTURE:
            angular = _clamp(angular, -linear*self.guidance.curvature_max,
                             linear*self.guidance.curvature_max)
        return self._output(linear, angular)

    def _latch_terminal(self, now, checks, *, pose=None, stamp=None):
        self.phase = PHASE_TERMINAL
        self.state = PilotState.DRIVE
        self._terminal_locked = True
        self._phase_started = now
        self._capture = dict(checks)
        self._progress.reset()
        message = ('满足捕获条件，末段锁存为轴向直行'
                   f'（横向包络 {checks["envelope_m"]} m）')
        if self.smooth and pose is not None:
            errors = self._last_errors
            v_eff, d_bound = self._brake_state(errors)
            output = self._terminal_step(pose, now, stamp,
                                         errors, v_eff, d_bound)
            return output if output.event else replace(
                output, event='terminal_locked', message=message)
        return self._output(event='terminal_locked', message=message)

    def _terminal_step(self, pose, now, stamp, errors, v_eff, d_bound):
        node_id = getattr(self.points[self.index], 'node_id', '?')
        stop_now, _bound = brake_trigger(errors['r'], v_eff, self.guidance)
        if stop_now:
            return self._enter_brake(now, errors, v_eff, d_bound,
                                     cause='terminal_brake')
        if not terminal_envelope_ok(errors['e_cross'], errors['e_psi'],
                                    self.guidance):
            return self._fail(
                FAIL_TERMINAL_ENVELOPE,
                f'节点 {node_id} 末段超出运行界限：横向'
                f' {errors["e_cross"] * 100.0:+.1f} cm'
                f'（限 {self.guidance.terminal_cross_m * 100.0:.1f}）'
                f' / 朝向 {math.degrees(errors["e_psi"]):+.1f}°'
                f'（限 {math.degrees(self.guidance.terminal_psi_rad):.0f}）')
        command = terminal_command(errors['e_psi'], errors['r'],
                                   self.guidance)
        return self._apply_line_command(command, now, errors,
                                        self.points[self.index], pose)

    # ------------------------------------------------------------------
    # BRAKE_CONFIRM
    # ------------------------------------------------------------------
    def _brake_state(self, errors):
        """``(v_eff, d_bound)``: measured speed plus the last commanded one."""

        del errors
        measured = 0.0
        motion = self._motion
        if motion is not None and _finite(motion.vx):
            # The chassis twist is body-frame, so ``|vx|`` is an upper bound of
            # the along-axis component: the envelope must never be built from a
            # speed smaller than the true forward speed.
            measured = max(0.0, abs(float(motion.vx)))
        commanded = max(0.0, float(self._last_cmd[0]),
                        float(self._limiter.linear))
        if self._drive_wait is not None:
            commanded = max(commanded, self._drive_wait['speed'])
        v_eff = max(measured, commanded)
        return v_eff, brake_bound(v_eff, self.guidance)

    def _enter_brake(self, now, errors, v_eff, d_bound, cause):
        self.phase = PHASE_BRAKE
        self.state = PilotState.SETTLING
        self._phase_started = now
        if self._node_started is None:
            self._node_started = now
        self._quiet.reset()
        self._stable.reset()
        self._spatial.reset()
        self._progress.reset()
        self._limiter.reset()
        self._brake = {
            'cause': cause,
            'r0': float(errors['r']),
            'v_eff0': float(v_eff),
            'd_bound0': float(d_bound),
            'expected_stop_r': float(errors['r'] - d_bound),
            'entered_at': now,
        }
        return self._output(
            event='node_stop_begin',
            message=f'节点 {getattr(self.points[self.index], "node_id", "?")}'
                    f' 进入制动确认（剩余 {errors["r"]:.3f} m，'
                    f'v_eff {v_eff:.3f} m/s，制动包络 {d_bound:.3f} m）')

    def _wait_for_paired_pose(self, now):
        if self._paired_pose_wait_since is None:
            self._paired_pose_wait_since = now
        if now - self._paired_pose_wait_since >= PAIRED_POSE_WAIT_S:
            return self._fail(FAIL_FEEDBACK_STALE, '零速等待期间同期底盘位姿未恢复')
        if self.phase != PHASE_DEPARTURE:
            self._quiet.reset()
            self._stable.reset()
            self._spatial.reset()
        self._limiter.reset()
        return self._output(event='paired_pose_wait', message='保持零速，等待新鲜的同期底盘位姿')

    def _stop_local_guard(self):
        """Bound map corrections during a stop against same-time chassis odom."""
        if not self._require_local_pose:
            return None
        sample = self._local_pose or {}
        vals = [sample.get(k) for k in ('x', 'y', 'yaw', 'source_stamp', 'received_mono')]
        if (not sample.get('valid') or not _finite(*vals)
                or sample.get('frame_id') not in ('odom', 'odom_combined')
                or sample.get('child_frame_id') != 'base_footprint'
                or abs(vals[3] - self._stamps['pose']) > .05 or vals[4] > self._now):
            return self._fail(FAIL_FEEDBACK_STALE, '停车缺少新鲜、同时间且坐标系有效的底盘位姿')
        frame = (sample['frame_id'], sample['child_frame_id'])
        if self._stop_origin is not None and frame != self._stop_origin[2]:
            return self._fail(FAIL_FEEDBACK_STALE, '停车期间局部坐标系变化')
        if self._now - vals[4] > self.stop.source_stale_s:
            if self.phase in (PHASE_BRAKE, PHASE_VERIFY):
                return self._wait_for_paired_pose(self._now)
            return self._fail(FAIL_FEEDBACK_STALE, '停车期间同期底盘位姿过期')
        self._paired_pose_wait_since = None
        local = self._control_pose(_Pose(*vals[:3]))
        pose = self._last_pose
        if self._stop_origin is None:
            self._stop_origin = (pose, (local.x, local.y, local.yaw), frame)
        origin, previous, _ = self._stop_origin
        heading = origin[2] - previous[2]
        dx, dy = local.x - previous[0], local.y - previous[1]
        px = origin[0] + math.cos(heading)*dx - math.sin(heading)*dy
        py = origin[1] + math.sin(heading)*dx + math.cos(heading)*dy
        correction = math.hypot(pose[0]-px, pose[1]-py)
        yaw_shift = abs(wrap_angle(pose[2]-local.yaw-heading))
        if correction > self.guidance.corridor_m or yaw_shift > self.stop.max_correction_yaw_rad:
            return self._fail(FAIL_STOP_POSITION, '停车期间地图定位修正过大，拒绝继续接近')
        return None

    def _start_reapproach(self, now, errors):
        # One forward-only recovery, within the existing capture/terminal
        # envelopes. No retry can reset the node or segment deadline.
        if (self._reapproach_count or not .05 < errors['r'] <= .10
                or abs(errors['e_cross']) > self.guidance.capture_cross_m
                or abs(errors['e_yaw']) > self.stop.accept_yaw_rad):
            return None
        self._reapproach_count += 1
        self._reapproach_at = now
        self._reapproach_origin = self._last_pose
        self.phase = PHASE_REAPPROACH
        self.state = PilotState.DRIVE
        self._phase_started = now
        self._limiter.reset()
        self._quiet.reset()
        self._stable.reset()
        self._spatial.reset()
        self._progress.reset()
        return self._output(event='node_forward_retry',
                            message='定位与停车已稳定，执行一次有界低速前向再接近')

    def _reapproach_step(self, pose, now, stamp):
        errors = self._measure(self.points[self.index])
        if (not self._node_budget_left(now) or now-self._reapproach_at > 8.0
                or math.hypot(pose.x-self._reapproach_origin[0],
                              pose.y-self._reapproach_origin[1]) > .10):
            return self._fail(FAIL_TIMEOUT, '一次前向再接近超过时间或距离预算')
        guarded = self._stop_local_guard()
        if guarded is not None:
            return guarded
        if (not terminal_envelope_ok(errors['e_cross'], errors['e_psi'], self.guidance)
                or abs(errors['e_cross']) > self.guidance.capture_cross_m):
            return self._fail(FAIL_TERMINAL_ENVELOPE, '前向再接近超出捕获走廊')
        speed, bound = self._brake_state(errors)
        if brake_trigger(errors['r'], speed, self.guidance)[0]:
            return self._enter_brake(now, errors, speed, bound, 'forward_retry_brake')
        command = terminal_command(errors['e_psi'], errors['r'],
                                   replace(self.guidance, terminal_v_max=min(.02, self.guidance.terminal_v_max)))
        return self._apply_line_command(command, now, errors, self.points[self.index], pose)

    def _brake_step(self, pose, now, stamp):
        target = self.points[self.index]
        node_id = getattr(target, 'node_id', '?')
        if not self._node_budget_left(now):
            return self._fail(
                FAIL_TIMEOUT,
                f'节点 {node_id} 停车闭环超过'
                f' {self.stop.node_total_s:.0f}s 总预算')
        errors = self._measure(target)
        motion = self._motion
        guarded = self._stop_local_guard()
        if guarded is not None:
            return guarded
        if motion is None:
            return self._fail(FAIL_FEEDBACK_STALE,
                              f'节点 {node_id} 停车确认缺少底盘 odom 反馈')
        measured = max(0.0, abs(float(motion.vx)))
        predicted = errors['r'] - brake_bound(measured, self.guidance)
        if predicted < -self.guidance.terminal_cross_m:
            return self._fail(
                FAIL_STOP_POSITION,
                f'节点 {node_id} 按当前速度将越过停车区'
                f'（预测剩余 {predicted:.3f} m），不再继续行驶')
        if abs(errors['e_cross']) > self.guidance.terminal_cross_m:
            return self._fail(
                FAIL_STOP_POSITION,
                f'节点 {node_id} 制动期间横向超差'
                f' {errors["e_cross"] * 100.0:+.1f} cm')
        window = self._quiet.update(now, stamp, motion)
        if window.get('reason'):
            return self._fail(window['reason'],
                              window.get('detail', '停车确认期间反馈失效'))
        spatial = self._spatial.update(pose, now, stamp, self.stop.quiet_s)
        if not window.get('quiet'):
            self._spatial.reset()
        if window['ok'] and spatial['ok']:
            if abs(errors['e_long']) > 0.05 or abs(errors['e_lat']) > 0.05:
                retry = self._start_reapproach(now, errors)
                if retry is not None:
                    return retry
                return self._fail(
                    FAIL_STOP_POSITION,
                    f'节点 {node_id} 已停稳但位置超差：纵向'
                    f' {errors["e_long"]:+.3f} m / 横向'
                    f' {errors["e_lat"]:+.3f} m（限 0.050 m）')
            e_yaw = errors['e_yaw']
            # Plan 52 R7 (plan 6.2): inside 3 deg the node is accepted as is;
            # only a larger error starts a correction.  Using stop_yaw_rad (1
            # deg) here made every 2 deg stop rotate once more -- the "already
            # aligned but it turns again at the node" complaint.
            if abs(e_yaw) > self.stop.accept_yaw_rad:
                if not self._correction_allowed():
                    return self._fail(
                        FAIL_YAW_UNCONFIRMED,
                        f'节点 {node_id} 角差 {math.degrees(e_yaw):+.1f}° '
                        '需要纠偏，但纠偏次数或时间预算已用尽')
                if abs(e_yaw) > self.stop.max_correction_yaw_rad:
                    return self._fail(
                        FAIL_YAW_LIMIT,
                        f'节点 {node_id} 停车角差'
                        f' {math.degrees(e_yaw):+.1f}° 超过'
                        f' {math.degrees(self.stop.max_correction_yaw_rad):.0f}°'
                        '，不做大角度回旋')
                return self._enter_correction(now, e_yaw)
            return self._enter_verify(now)
        if now - self._phase_started > self.stop.brake_timeout_s:
            return self._fail(
                FAIL_STOP_NOT_CONFIRMED,
                f'节点 {node_id} 未在 {self.stop.brake_timeout_s:.0f}s 内'
                f'确认停稳（静稳 {window["held_s"]:.2f}s /'
                f' {window["odom_stamps"]} 个 odom 时戳）')
        return self._output()

    # ------------------------------------------------------------------
    # YAW_CORRECT
    # ------------------------------------------------------------------
    def _enter_correction(self, now, e_yaw):
        self.phase = PHASE_CORRECT
        self.state = PilotState.TERMINAL_ALIGN
        self._phase_started = now
        self._correction_entries += 1
        self._correction_at = now
        self._correction_sign = 1 if e_yaw > 0 else -1
        self._guard.reset()
        self._quiet.reset()
        self._limiter.reset()
        self._turn_response = {}
        return self._output(
            event='node_yaw_correction_begin',
            message=f'节点 {getattr(self.points[self.index], "node_id", "?")}'
                    f' 已停稳，开始摆正（{math.degrees(e_yaw):+.1f}°）')

    def _correct_step(self, pose, now, stamp):
        target = self.points[self.index]
        node_id = getattr(target, 'node_id', '?')
        if not self._node_budget_left(now):
            return self._fail(
                FAIL_TIMEOUT,
                f'节点 {node_id} 停车闭环超过'
                f' {self.stop.node_total_s:.0f}s 总预算')
        errors = self._measure(target)
        if abs(errors['e_long']) > 0.05 or abs(errors['e_lat']) > 0.05:
            return self._fail(
                FAIL_DRIFT,
                f'节点 {node_id} 摆正期间位置漂出停车区：纵向'
                f' {errors["e_long"]:+.3f} m / 横向 {errors["e_lat"]:+.3f} m')
        if abs(errors['e_yaw']) > self.stop.max_correction_yaw_rad:
            return self._fail(
                FAIL_YAW_LIMIT,
                f'节点 {node_id} 摆正期间角差增大到'
                f' {math.degrees(errors["e_yaw"]):+.1f}°，超过'
                f' {math.degrees(self.stop.max_correction_yaw_rad):.0f}°')
        motion = self._motion
        if motion is None:
            return self._fail(FAIL_FEEDBACK_STALE,
                              f'节点 {node_id} 摆正缺少角速度反馈')
        window = self._quiet.update(now, stamp, motion)
        if window.get('reason'):
            return self._fail(window['reason'],
                              window.get('detail', '摆正期间反馈失效'))
        if self._correction_at is not None:
            delta = now - self._correction_at
            if 0.0 < delta <= 0.5:
                self._correction_seconds += delta
            self._correction_at = now
        if self._correction_seconds > self.stop.correction_total_s:
            return self._fail(
                FAIL_YAW_UNCONFIRMED,
                f'节点 {node_id} 累计主动纠偏超过'
                f' {self.stop.correction_total_s:.0f}s')
        if abs(errors['e_yaw']) <= self.stop.stop_yaw_rad:
            self._limiter.reset()
            self._enter_brake(now, errors, 0.0,
                              brake_bound(0.0, self.guidance),
                              cause='after_correction')
            return self._output(
                event='node_yaw_correction_end',
                message=f'节点 {node_id} 已摆正到'
                        f' {math.degrees(errors["e_yaw"]):+.2f}°，'
                        '重新确认停稳')
        return self._turn_output(errors['e_yaw'], now,
                                 self.stop.correction_max_rad_s,
                                 CORRECTION_ANGULAR_ACCEL)

    # ------------------------------------------------------------------
    # VERIFY_STOP / NODE_HOLD
    # ------------------------------------------------------------------
    def _enter_verify(self, now):
        self.phase = PHASE_VERIFY
        self._spatial.reset()
        self.state = PilotState.SETTLING
        self._phase_started = now
        self._stable.reset()
        self._quiet.reset()
        self._limiter.reset()
        return self._output(
            event='node_verify_begin',
            message=f'节点 {getattr(self.points[self.index], "node_id", "?")}'
                    ' 进入稳定复核')

    def _verify_step(self, pose, now, stamp):
        target = self.points[self.index]
        node_id = getattr(target, 'node_id', '?')
        if not self._node_budget_left(now):
            return self._fail(
                FAIL_TIMEOUT,
                f'节点 {node_id} 停车闭环超过'
                f' {self.stop.node_total_s:.0f}s 总预算')
        guarded = self._stop_local_guard()
        if guarded is not None:
            return guarded
        errors = self._measure(target)
        if abs(errors['e_long']) > 0.05 or abs(errors['e_lat']) > 0.05:
            return self._fail(
                FAIL_STOP_POSITION,
                f'节点 {node_id} 稳定复核位置超差：纵向'
                f' {errors["e_long"]:+.3f} m / 横向 {errors["e_lat"]:+.3f} m')
        if abs(errors['e_yaw']) > self.stop.accept_yaw_rad:
            if not self._correction_allowed():
                return self._fail(
                    FAIL_YAW_UNCONFIRMED,
                    f'节点 {node_id} 角差'
                    f' {math.degrees(errors["e_yaw"]):+.1f}° 未收敛，'
                    '且纠偏预算已用尽')
            self._enter_brake(now, errors, 0.0,
                              brake_bound(0.0, self.guidance),
                              cause='yaw_rebounce')
            return self._output(
                event='node_retry',
                message=f'节点 {node_id} 稳定期角差'
                        f' {math.degrees(errors["e_yaw"]):+.1f}°，'
                        '重新停稳后有限重试')
        spatial = self._spatial.update(pose, now, stamp, self.stop.stable_s)
        if spatial['reset']:
            self._stable.reset()
        window = self._stable.update(now, stamp, self._motion)
        if window.get('reason'):
            return self._fail(window['reason'],
                              window.get('detail', '稳定复核期间反馈失效'))
        if window['ok'] and spatial['ok']:
            return self._reach_node(now, errors)
        if now - self._phase_started > self.stop.verify_timeout_s:
            return self._fail(
                FAIL_TIMEOUT,
                f'节点 {node_id} 稳定窗未在'
                f' {self.stop.verify_timeout_s:.0f}s 内形成'
                f'（{window["held_s"]:.2f}s / pose'
                f' {window["pose_stamps"]} / odom'
                f' {window["odom_stamps"]} 个时戳）')
        return self._output()

    def _reach_node(self, now, errors):
        target = self.points[self.index]
        self.phase = PHASE_HOLD
        self.state = PilotState.HOLD
        self._hold_since = now
        self._phase_started = now
        self._limiter.reset()
        self._last_stop = {
            'node_id': getattr(target, 'node_id', None),
            'point_index': self.index,
            'arrival_phase': PHASE_HOLD,
            'target_yaw': round(float(target.yaw), 9),
            'actual_map_yaw': round(float(errors['pose_yaw']), 9),
            'target_yaw_deg': round(math.degrees(target.yaw), 6),
            'actual_map_yaw_deg': round(math.degrees(errors['pose_yaw']), 6),
            'e_long': _round(errors['e_long']),
            'e_lat': _round(errors['e_lat']),
            'e_yaw': _round(errors['e_yaw']),
            'e_cross': _round(errors['e_cross']),
            'e_psi': _round(errors['e_psi']),
            'e_yaw_deg': round(math.degrees(errors['e_yaw']), 6),
            'correction_entries': self._correction_entries,
            'correction_seconds': round(self._correction_seconds, 3),
            'stop_total_seconds': round(
                now - (self._node_started or now), 3),
            'capture': dict(self._capture),
            'brake': dict(self._brake or {}),
            'quiet': self._quiet.snapshot(),
            'stable': self._stable.snapshot(),
            'confirmed': True,
            'revoked': False,
            'reason_code': '',
            'guidance_policy': self.guidance_policy,
            'arrival_policy': self.arrival_policy,
        }
        return self._output(
            event='node_stop_confirmed',
            message=f'节点 {getattr(target, "node_id", "?")} 到站确认'
                    f'（角差 {math.degrees(errors["e_yaw"]):+.2f}°，'
                    f'位置 {math.hypot(errors["e_long"], errors["e_lat"]):.3f}'
                    f' m，纠偏 {self._correction_entries} 次）')

    def _hold_step(self, pose, now, stamp):
        target = self.points[self.index]
        node_id = getattr(target, 'node_id', '?')
        guarded = self._stop_local_guard()
        if guarded is not None:
            return guarded
        errors = self._measure(target)
        if abs(errors['e_long']) > 0.05 or abs(errors['e_lat']) > 0.05:
            return self._fail(
                FAIL_DRIFT,
                f'节点 {node_id} 到站确认后位置超限：纵向'
                f' {errors["e_long"]:+.3f} m / 横向 {errors["e_lat"]:+.3f} m')
        if abs(errors['e_yaw']) > self.stop.accept_yaw_rad:
            return self._fail(
                FAIL_INTERRUPTED,
                f'节点 {node_id} 到站确认后姿态失效'
                f'（{math.degrees(errors["e_yaw"]):+.1f}°），撤销本轮到站资格')
        window = self._stable.update(now, stamp, self._motion)
        spatial = self._spatial.update(pose, now, stamp, self.stop.stable_s)
        if window.get('reason') or not window['ok'] or not spatial['ok']:
            return self._fail(
                FAIL_INTERRUPTED,
                f'节点 {node_id} 到站确认后停车证据失效'
                f'（{window.get("reason") or "静稳中断"}），撤销本轮到站资格')
        if now - self._hold_since < 0.25:
            return self._output()
        if self.index + 1 < len(self.points):
            next_index = self.index + 1
            self._reset_node_budget()
            failure = self._begin_segment(next_index, now)
            if failure is not None:
                return failure
            return self._output(
                event='next_point',
                message=f'转向路径点 {next_index + 1}/{len(self.points)}'
                        '，先对准下一段轴线')
        self.state = PilotState.SUCCEEDED
        self.phase = PHASE_DONE
        return self._output(event='route_finished', message='全部路径点完成')

    def _reset_node_budget(self):
        self._stop_origin = None
        self._reapproach_count = 0
        self._reapproach_at = None
        self._reapproach_origin = None
        self._spatial.reset()
        self._node_started = None
        self._correction_entries = 0
        self._correction_seconds = 0.0
        self._correction_at = None
        self._guard.reset()
        self._quiet.reset()
        self._stable.reset()

    # ------------------------------------------------------------------
    # measurement / evidence
    # ------------------------------------------------------------------
    def _measure(self, target):
        if self._geometry is None:
            raise GuidanceError(
                'INVALID_POSE', '当前段几何未冻结')
        pose = self._last_pose
        errors = self._geometry.measure(pose[0], pose[1], pose[2])
        errors['pose_yaw'] = float(pose[2])
        errors['pose_x'] = float(pose[0])
        errors['pose_y'] = float(pose[1])
        errors['node_id'] = getattr(target, 'node_id', None)
        errors['target_yaw'] = float(target.yaw)
        self._last_errors = errors
        return errors

    def _correction_allowed(self):
        return (self._correction_entries < self.stop.correction_entries
                and self._correction_seconds < self.stop.correction_total_s)

    def _turn_rate(self, error, limit):
        """Proportional turn rate with an explicit, optional deadband floor.

        Plan 52 R7: the old candidate floor of 0.06 rad/s was always applied,
        so a 1.2 deg error still commanded the same rate as a 10 deg one and the
        1 deg exit window was crossed by momentum.  Now the rate scales to zero
        with the error; only a site that *measured* a chassis deadband may set a
        floor, and the response guard turns a floor that still cannot move the
        wheels into a bounded ``YAW_RESPONSE_STALLED`` failure.
        """

        magnitude = abs(float(error)) * self.stop.correction_gain
        floor = float(self.stop.correction_min_rad_s or 0.0)
        if floor > 0.0:
            magnitude = max(magnitude, floor)
        return min(magnitude, float(limit))

    def _turn_output(self, error, now, limit, acceleration, *, acceptance_rad=None):
        """One bounded response search, within the existing turn speed cap.

        A 2-degree commanded integral during acceleration is not proof that
        the chassis has received an effective turn rate. On the first stall,
        ramp (with the same limiter) towards the existing phase cap, observing
        actual odometry. Retain the first responding *emitted* rate for this
        phase only; never write an inferred deadband into site calibration.
        A full guard window at the cap without response fails. Wrong-way,
        stale feedback, drift and whole-phase budgets remain unconditional.
        """
        response = self._turn_response
        sign = 1 if error > 0 else -1
        attempted_signs = response.setdefault('attempted_signs', [])
        learned_by_sign = response.setdefault('learned_by_sign', {})
        if response.get('sign') not in (None, sign):
            # Stop residual rotation before requesting the opposite direction.
            # Each direction has its own response threshold; a chassis may
            # have asymmetric deadbands in clockwise and counter-clockwise.
            if abs(float(self._motion.wz)) > self.stop.motion_angular_rad_s:
                self._limiter.reset()
                self._guard.reset()
                return self._output()
            learned = float(learned_by_sign.get(str(sign), 0.0))
            response['mode'] = (
                'reacquire' if learned > 0 else 'ramping')
            response['learned_rad_s'] = learned
            if sign not in attempted_signs:
                attempted_signs.append(sign)
            response['cap_since'] = None
            self._guard.reset()
        response['sign'] = sign
        speed = self._turn_rate(error, limit)
        mode = response.get('mode', 'proportional')
        if mode == 'starting':
            measured = float(self._motion.wz) * sign
            source = float(self._motion.source_stamp)
            last = response.get('last_response_stamp')
            if last is None or source > last:
                step = 0.0 if last is None else min(source-last, self.stop.source_stale_s)
                if measured > self.stop.motion_angular_rad_s:
                    response['response_stamps'] = (
                        response['response_stamps'] + [source])[-3:]
                    response['response_rad'] += measured * step
                else:
                    response['response_stamps'] = []
                    response['response_rad'] = 0.0
                response['last_response_stamp'] = source
            if (len(response['response_stamps']) >= 3
                    and response['response_rad'] >= self.stop.yaw_guard_response_rad):
                response.update(mode='responding',
                                learned_rad_s=min(limit, abs(self._last_cmd[1])))
                learned_by_sign[str(sign)] = response['learned_rad_s']
                mode = 'responding'
                self._guard.reset()
            else:
                speed = limit
        response_limit = (min(limit, response['learned_rad_s'])
                          if mode == 'reacquire' else limit)
        if mode in ('ramping', 'reacquire'):
            measured = float(self._motion.wz) * sign
            if measured > self.stop.motion_angular_rad_s:
                response['mode'] = mode = 'responding'
                response['learned_rad_s'] = abs(self._last_cmd[1])
                learned_by_sign[str(sign)] = response['learned_rad_s']
                self._guard.reset()
            else:
                speed = response_limit
        if mode == 'responding':
            speed = max(speed, response.get('learned_rad_s', 0.0))
        if (self.phase == PHASE_DEPARTURE
                and abs(float(self._motion.wz)) > self.stop.motion_angular_rad_s):
            # Start braking before the acceptance band. A learned response
            # floor must not force a moving chassis through the target angle.
            # Keep bounded deadband acquisition available while truly still.
            reaction = min(.2, max(.05, self._dt))
            tolerance = (self.stop.departure_tolerance_rad
                         if acceptance_rad is None else acceptance_rad)
            remaining = max(0.0, abs(error) - tolerance
                            - abs(float(self._motion.wz)) * reaction)
            braking_cap = math.sqrt(2.0 * acceleration * remaining)
            speed = min(speed, braking_cap)
            response['braking_cap_rad_s'] = braking_cap
        _, angular, status = self._limiter.apply(
            0.0, math.copysign(min(speed, limit), error), now,
            linear_accel=TRACK_LINEAR_ACCEL, angular_accel=acceleration,
            max_linear=0.0, max_angular=limit)
        if status == 'invalid_time':
            self._time_steps += 1
        code, message = self._guard.update(
            now, angular, float(self._motion.wz), self._dt)
        if mode == 'starting':
            if code == FAIL_YAW_STALLED:
                code = ''
            if not code and now >= response['deadline']:
                code, message = FAIL_YAW_STALLED, '起步补转在限定时间内未获得持续同向响应'
        elif mode in ('ramping', 'reacquire'):
            if abs(angular) >= response_limit - 1e-9:
                if response.get('cap_since') is None:
                    response['cap_since'] = now
            else:
                response['cap_since'] = None
            # Suppress only a premature stall during this single search.
            # Reversed response is never suppressed.
            cap_since = response.get('cap_since')
            if code == FAIL_YAW_STALLED and (
                    cap_since is None
                    or now - cap_since < self.stop.yaw_guard_window_s):
                code = ''
        elif code == FAIL_YAW_STALLED and sign not in attempted_signs:
            attempted_signs.append(sign)
            response.update(attempted=True, mode='ramping', started=now,
                            learned_rad_s=0.0, cap_since=None)
            self._guard.reset()
            code = ''
        if code:
            return self._fail(code, message)
        return self._output(0.0, angular)

    def snapshot(self):
        target = (self.points[self.index]
                  if 0 <= self.index < len(self.points) else None)
        motion = self._motion
        errors = self._last_errors or {}
        return {
            'pilot': 'navigation_v3',
            'pilot_version': self.pilot_version,
            'guidance_policy': self.guidance_policy,
            'arrival_policy': self.arrival_policy,
            'contract_version': self.contract_version,
            'state': self.state.value,
            'arrival_phase': self.phase,
            'spatial_stability': dict(self._spatial.last),
            'forward_retry_count': self._reapproach_count,
            'blocked_since': self._blocked_since,
            'index': self.index,
            'point_count': len(self.points),
            'node_id': getattr(target, 'node_id', None),
            'point_index': self.index,
            'target_yaw': (None if target is None or target.yaw is None
                           else round(float(target.yaw), 9)),
            'target_yaw_deg': (None if target is None or target.yaw is None
                               else round(math.degrees(target.yaw), 6)),
            'yaw_source': getattr(target, 'yaw_source', None),
            'spin_allowed': bool(getattr(target, 'spin_allowed', False)),
            'theta': _round(self._theta, 9),
            'psi_ref': (None if self._psi_ref is None
                        else round(float(self._psi_ref), 9)),
            'psi_ref_status': (
                'value' if self.phase in GUIDANCE_PHASES
                and self._psi_ref is not None
                else 'phase_not_applicable' if self.phase not in GUIDANCE_PHASES
                else 'unavailable'),
            'control_pose': (None if self._last_pose is None else {
                'x': round(float(self._last_pose[0]), 9),
                'y': round(float(self._last_pose[1]), 9),
                'yaw': round(float(self._last_pose[2]), 9),
            }),
            's': _round(errors.get('s')),
            'r': _round(errors.get('r')),
            'e_cross': _round(errors.get('e_cross')),
            'e_psi': _round(errors.get('e_psi')),
            'e_long': _round(errors.get('e_long')),
            'e_lat': _round(errors.get('e_lat')),
            'e_yaw': _round(errors.get('e_yaw')),
            'e_yaw_deg': (None if errors.get('e_yaw') is None
                          else round(math.degrees(errors['e_yaw']), 6)),
            'v_cmd': round(self._last_cmd[0], 6),
            'w_cmd': round(self._last_cmd[1], 6),
            'limiter': {
                'linear': round(self._limiter.linear, 6),
                'angular': round(self._limiter.angular, 6),
                'status': self._limiter.status,
            },
            'capture': dict(self._capture or {}),
            'terminal_locked': bool(self._terminal_locked),
            'brake': dict(self._brake or {}) or None,
            'measured': (None if motion is None else {
                'vx': round(motion.vx, 6), 'vy': round(motion.vy, 6),
                'wz': round(motion.wz, 6),
                'source_stamp': round(motion.source_stamp, 6),
            }),
            'yaw_response': self._guard.snapshot(),
            'turn_response_recovery': dict(self._turn_response),
            'departure_origin': self._departure_origin,
            'departure_guard': dict(self._departure_guard),
            'departure_static_updates': dict(self._departure_settle or {}),
            'departure_workflow': {
                'stage': self._departure_stage,
                'refinement_count': self._departure_refinement_count,
                'max_refinements': DEPARTURE_MAX_REFINEMENTS,
                'map_heading_error_rad': (None if self._theta is None
                    or self._last_pose is None else wrap_angle(
                        self._theta - self._last_pose[2])),
                'refinement': dict(self._departure_refinement or {}),
                'response_hints': dict(self._departure_response_hints)},
            'departure_update_request': self.departure_update_request,
            'capture_axis_recovery': self._capture_axis_recovery,
            'approach_axis': self._approach_axis,
            'capture_recovery': dict(self._recapture, entries=self._recapture_count,
                elapsed_s=self._recapture_seconds+(0. if self._recapture_started is None or self._now is None
                           else self._now-self._recapture_started),
                max_entries=CAPTURE_RECOVERY_ENTRIES, total_s=CAPTURE_RECOVERY_TOTAL_S),
            'drive_localization_correction': dict(self._drive_correction),
            'approach_entry_m': approach_entry_distance(self.guidance, TRACK_LINEAR_ACCEL),
            'stamps': dict(self._stamps),
            'correction_entries': self._correction_entries,
            'correction_seconds': round(self._correction_seconds, 3),
            'quiet': self._quiet.snapshot(),
            'stable': self._stable.snapshot(),
            'budgets': {
                'node_total_s': self.stop.node_total_s,
                'node_elapsed_s': (None if self._node_started is None
                                   or self._now is None
                                   else round(self._now - self._node_started,
                                              3)),
                'segment_timeout_s': _round(self._seg_timeout),
                'segment_elapsed_s': (None if self._seg_started is None
                                      or self._now is None
                                      else round(self._now - self._seg_started,
                                                 3)),
                'correction_total_s': self.stop.correction_total_s,
                'correction_entries': self.stop.correction_entries,
            },
            'last_node_stop': dict(self._last_stop) or None,
            'time_steps': self._time_steps,
            'guidance_params': self.guidance.to_dict(),
            'effective_control': dict(self.effective_control),
            'reference_point_offset_m': (None if self.reference_offset is None
                                         else list(self.reference_offset)),
        }

    # ------------------------------------------------------------------
    # helpers used by the station node
    # ------------------------------------------------------------------
    def note_pose(self, pose):
        """Remember the pose a later ``update`` call will measure."""

        control = self._control_pose(pose)
        self._last_pose = (control.x, control.y, control.yaw)
