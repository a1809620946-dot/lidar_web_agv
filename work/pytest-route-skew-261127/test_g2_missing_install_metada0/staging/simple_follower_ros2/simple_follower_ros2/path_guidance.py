"""Plan 50: frozen path-axis guidance (``line_capture_v1``), pure functions.

What this module fixes
---------------------
Record 49: with 10 cm left, a 3 cm lateral offset and a level heading, the S2
pursuit law still asked for 16.7 deg of yaw because its lookahead target is the
node centre.  Near the node that is ``atan2(goal - pose)``: a tiny distance
denominator turns a centimetre of residual into a large heading command.  The
fix is not a better terminal rotation, it is a guidance *law* that never derives
its target from the node centre:

* the direction reference is the frozen directed edge angle ``theta``;
* lateral error maps to a bounded *angle* (not to an angle divided by
  remaining distance), so it cannot diverge as ``r -> 0``;
* the terminal phase latches ``psi_ref = theta`` and cannot fall back.

Sign convention (plan section 4), fixed here and tested in
``test_path_guidance.py``::

    u       = (B - A) / L
    n       = (-u_y, u_x)            left normal
    s       = dot(p - A, u)          along-edge progress
    r       = L - s                  remaining distance (positive = short)
    e_cross = dot(p - A, n)          left of the path is positive
    e_psi   = wrap(yaw - theta)      heading left of the axis is positive
    e_long  = dot(B - p, u) = r      identical to ArrivalJudge
    e_lat   = dot(B - p, n) = -e_cross
    e_yaw   = wrap(theta - yaw) = -e_psi

``ArrivalJudge.errors`` returns ``(e_long, e_lat, e_yaw)`` in the *target-pose*
direction, so ``e_lat``/``e_yaw`` are the negation of this module's
``e_cross``/``e_psi``.  Mixing the two up would silently invert every
correction, so :meth:`EdgeGeometry.measure` returns both spellings and the
tests pin the relation.

Everything here is a pure function of its arguments: no ROS, no clock, no I/O.
"""

import math
from dataclasses import dataclass, fields

GUIDANCE_LINE_CAPTURE_V1 = 'line_capture_v1'
GUIDANCE_POLICIES = (GUIDANCE_LINE_CAPTURE_V1,)

#: Stable failure codes (plan section 6.4).  They are API values: the mission
#: row, the trace, the page and the export all use these exact strings.
FAIL_GUIDANCE_UNSUPPORTED = 'GUIDANCE_POLICY_UNSUPPORTED'
FAIL_GEOMETRY = 'INVALID_EDGE_GEOMETRY'
FAIL_POSE = 'INVALID_POSE'
FAIL_TERMINAL_ENVELOPE = 'TERMINAL_ENVELOPE_EXCEEDED'
FAIL_CAPTURE = 'APPROACH_NOT_CAPTURED'
FAIL_SEGMENT_TOO_SHORT = 'SEGMENT_TOO_SHORT'
FAIL_STOP_POSITION = 'STOP_POSITION_OUTSIDE'
FAIL_SATURATED = 'GUIDANCE_SATURATED'
FAIL_PROGRESS = 'SEGMENT_NO_PROGRESS'

TWO_PI = 2.0 * math.pi


class GuidanceError(ValueError):
    """A geometry/parameter violation with a stable code."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code
        self.message = message


def wrap_angle(angle):
    """Wrap to ``(-pi, pi]``; ``NaN`` stays ``NaN`` (never a silent 0)."""

    if not isinstance(angle, (int, float)) or not math.isfinite(angle):
        return float('nan')
    wrapped = math.fmod(float(angle) + math.pi, TWO_PI)
    if wrapped <= 0.0:
        wrapped += TWO_PI
    return wrapped - math.pi


def as_radians(value):
    """Degrees in, radians out; anything not finite is refused."""

    if not _finite(value):
        raise GuidanceError(FAIL_GEOMETRY, f'角度必须是有限数值（收到 {value!r}）')
    return math.radians(float(value))


def as_degrees(radians):
    if radians is None or not _finite(radians):
        return None
    return round(math.degrees(float(radians)), 6)


def _finite(*values):
    return all(
        isinstance(value, (int, float)) and not isinstance(value, bool)
        and math.isfinite(float(value))
        for value in values)


def _clamp(value, low, high):
    return max(low, min(high, value))


# ----------------------------------------------------------------------
# parameters
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class GuidanceParams:
    """Candidate guidance numbers (plan sections 5.2/5.3/5.4).

    They are *candidates* for software tests, not measured vehicle values.  A
    site file may replace them; the resulting ``config_hash`` then changes and
    an old mission snapshot can no longer run against the new numbers.
    """

    # TRACK_LINE
    k_cross: float = 4.0
    delta_max_rad: float = math.radians(12.0)
    k_heading: float = 1.2
    v_max: float = 0.05
    w_max: float = 0.15
    curvature_max: float = 4.0
    corridor_m: float = 0.12
    # APPROACH_CAPTURE
    capture_radius_m: float = 0.40
    approach_v_max: float = 0.03
    capture_cross_m: float = 0.03
    capture_psi_rad: float = math.radians(3.0)
    capture_envelope_m: float = 0.05
    lateral_reserve_m: float = 0.005
    r_lock_m: float = 0.25
    # TERMINAL_STRAIGHT
    k_terminal: float = 1.2
    terminal_v_max: float = 0.03
    w_terminal_max: float = 0.06
    terminal_deadband_rad: float = math.radians(0.5)
    terminal_cross_m: float = 0.045
    terminal_psi_rad: float = math.radians(5.0)
    # BRAKE
    r_pre_m: float = 0.01
    distance_reserve_m: float = 0.005
    tau_bound_s: float = 0.20
    a_brake_min: float = 0.10
    # progress / timeout guards
    progress_window_s: float = 5.0
    progress_min_m: float = 0.01
    cross_soft_m: float = 0.03

    def to_dict(self):
        return {
            item.name: round(float(getattr(self, item.name)), 9)
            for item in fields(self)
        }

    def validate(self):
        for item in fields(self):
            value = getattr(self, item.name)
            if not _finite(value) or value <= 0.0:
                raise GuidanceError(
                    FAIL_GEOMETRY,
                    f'引导参数 {item.name} 必须是正有限数值（收到 {value!r}）')
        if self.capture_cross_m >= self.terminal_cross_m:
            raise GuidanceError(
                FAIL_GEOMETRY,
                '捕获横向阈值必须小于末段运行横向界限，否则末段没有余量')
        if self.r_lock_m >= self.capture_radius_m:
            raise GuidanceError(
                FAIL_GEOMETRY, '末段交接距离必须小于捕获进入距离')
        if self.terminal_v_max > self.approach_v_max:
            raise GuidanceError(
                FAIL_GEOMETRY, '末段速度不得超过接近速度')
        if self.approach_v_max > self.v_max:
            raise GuidanceError(FAIL_GEOMETRY, '接近速度不得超过巡航速度')
        if self.r_pre_m >= self.r_lock_m:
            raise GuidanceError(
                FAIL_GEOMETRY, '名义停车点必须位于末段交接之前')
        return self

    @classmethod
    def from_dict(cls, data):
        """Build from a mapping, refusing unknown keys instead of ignoring."""

        if data is None:
            return cls()
        if not isinstance(data, dict):
            raise GuidanceError(FAIL_GEOMETRY, '引导参数必须是对象')
        known = {item.name for item in fields(cls)}
        unknown = sorted(set(data) - known)
        if unknown:
            raise GuidanceError(
                FAIL_GEOMETRY, '引导参数包含未知字段: ' + ', '.join(unknown))
        values = {}
        for name in known:
            if name in data:
                value = data[name]
                if not _finite(value):
                    raise GuidanceError(
                        FAIL_GEOMETRY,
                        f'引导参数 {name} 必须是有限数值（收到 {value!r}）')
                values[name] = float(value)
        return cls(**values)


# ----------------------------------------------------------------------
# edge geometry
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class EdgeGeometry:
    """One frozen directed edge ``A -> B`` and the errors of a pose against it."""

    ax: float
    ay: float
    bx: float
    by: float

    def __post_init__(self):
        if not _finite(self.ax, self.ay, self.bx, self.by):
            raise GuidanceError(FAIL_GEOMETRY, '边端点必须是有限数值')
        length = math.hypot(self.bx - self.ax, self.by - self.ay)
        if length < 1e-6:
            raise GuidanceError(
                FAIL_GEOMETRY, '边的两个端点重合，无法定义方向')

    @classmethod
    def between(cls, start, goal):
        return cls(float(start[0]), float(start[1]),
                   float(goal[0]), float(goal[1]))

    @property
    def length(self):
        return math.hypot(self.bx - self.ax, self.by - self.ay)

    @property
    def unit(self):
        length = self.length
        return ((self.bx - self.ax) / length, (self.by - self.ay) / length)

    @property
    def normal(self):
        ux, uy = self.unit
        return (-uy, ux)

    @property
    def theta(self):
        return math.atan2(self.by - self.ay, self.bx - self.ax)

    def project(self, x, y):
        """``(s, r, e_cross)``: progress, remaining distance, left offset."""

        if not _finite(x, y):
            raise GuidanceError(FAIL_POSE, '位姿不是有限数值')
        ux, uy = self.unit
        nx, ny = (-uy, ux)
        dx, dy = float(x) - self.ax, float(y) - self.ay
        s = dx * ux + dy * uy
        e_cross = dx * nx + dy * ny
        return s, self.length - s, e_cross

    def measure(self, x, y, yaw):
        """All errors of one pose, in both sign spellings, as a dict."""

        if not _finite(yaw):
            raise GuidanceError(FAIL_POSE, '车头朝向不是有限数值')
        s, r, e_cross = self.project(x, y)
        e_psi = wrap_angle(float(yaw) - self.theta)
        return {
            's': s,
            'r': r,
            'e_cross': e_cross,
            'e_psi': e_psi,
            'theta': self.theta,
            # ArrivalJudge-compatible spellings (target-pose direction).
            'e_long': r,
            'e_lat': -e_cross,
            'e_yaw': -e_psi,
        }

    def braking_cap(self, r, params, v_eff=0.0):
        """Kinematic speed cap for the distance that is still usable."""

        return braking_cap(r, params, v_eff)


def braking_cap(r, params, v_eff=0.0):
    """Largest speed from which the brake envelope can still stop in ``r``.

    ``sqrt(2 a r)`` is the kinematic limit; using it as a cap keeps a too-fast
    state from ever being entered.  It is *not* the trigger -- the trigger uses
    :func:`brake_bound`, which also carries the measured delay.
    """

    del v_eff  # distance based; the delay term lives in brake_bound()
    usable = max(0.0, float(r) - params.r_pre_m)
    return math.sqrt(max(0.0, 2.0 * params.a_brake_min * usable))


def brake_bound(v_eff, params):
    """Conservative stopping distance ``d_bound`` for the current speed."""

    speed = max(0.0, float(v_eff))
    return (speed * params.tau_bound_s
            + speed * speed / (2.0 * params.a_brake_min)
            + params.distance_reserve_m)


def brake_trigger(r, v_eff, params):
    """``(should_stop, d_bound)`` -- one definition used by preview and run."""

    bound = brake_bound(v_eff, params)
    return (float(r) <= params.r_pre_m + bound), bound


# ----------------------------------------------------------------------
# guidance law
# ----------------------------------------------------------------------
@dataclass(frozen=True)
class GuidanceCommand:
    linear: float
    angular: float
    psi_ref: float
    delta: float
    w_raw: float
    saturated: bool = False
    v_capped_by_braking: bool = False
    reason: str = ''

    def to_dict(self):
        return {
            'v_cmd': round(self.linear, 6),
            'w_cmd': round(self.angular, 6),
            'psi_ref': round(self.psi_ref, 9),
            'delta': round(self.delta, 9),
            'w_raw': round(self.w_raw, 9),
            'saturated': bool(self.saturated),
            'v_capped_by_braking': bool(self.v_capped_by_braking),
            'reason': self.reason,
        }


def approach_entry_distance(params, linear_accel):
    """Start slowing before capture, including response and heading time.

    The 40 cm capture test is geometric; it must not also be the first point
    at which a 20 cm/s command starts decelerating. One heading time constant
    is reserved after the kinematic speed transition and response allowance.
    """
    if not _finite(linear_accel) or linear_accel <= 0.0:
        raise GuidanceError(FAIL_GEOMETRY, '接近减速度必须为正有限数值')
    decel = max(0.0, params.v_max ** 2 - params.approach_v_max ** 2) / (2 * linear_accel)
    return (params.capture_radius_m + decel
            + params.v_max * params.tau_bound_s
            + params.approach_v_max / params.k_heading
            + params.distance_reserve_m)


def line_command(e_cross, e_psi, r, theta, yaw, params=None, *,
                 v_limit=None, v_eff=0.0, phase='TRACK_LINE', axis_only=False,
                 cross_gain_scale=1.0):
    """The bounded axis-return law of plan section 5.2.

    ``delta = clamp(atan(k_cross * e_cross), +-delta_max)`` and
    ``psi_ref = theta - delta``; the sign is chosen so a positive ``e_cross``
    (vehicle left of the line) produces a *negative* (right) turn when the
    vehicle is already parallel to the axis.  The full heading error is fed
    back, so a large ``e_psi`` cannot be "corrected" by the lateral sign alone.
    """

    params = params or GuidanceParams()
    if not _finite(e_cross, e_psi, r, theta, yaw):
        raise GuidanceError(FAIL_POSE, '引导输入不是有限数值')
    delta = _clamp(math.atan(params.k_cross * cross_gain_scale * float(e_cross)),
                   -params.delta_max_rad, params.delta_max_rad)
    if axis_only:
        delta = 0.0
    psi_ref = wrap_angle(float(theta) - delta)
    w_raw = params.k_heading * wrap_angle(psi_ref - float(yaw))

    limit = params.v_max if phase == 'TRACK_LINE' else params.approach_v_max
    if v_limit is not None:
        limit = min(limit, float(v_limit))
    # Slow *proportionally* for a large lateral error.  An earlier candidate
    # halved the speed whenever |e_psi| > 3 deg, which deadlocked the law: the
    # heading offset is exactly what nulls the cross error, so the slower speed
    # also slowed the convergence that would have removed it.
    corridor_span = max(1e-6, params.corridor_m - params.cross_soft_m)
    excess = max(0.0, abs(float(e_cross)) - params.cross_soft_m)
    factor = _clamp(1.0 - 0.5 * (excess / corridor_span), 0.5, 1.0)
    if abs(float(e_psi)) > math.radians(45.0):
        factor *= 0.5
    limit = max(0.0, limit * factor)
    capped = False
    cap = braking_cap(float(r), params, v_eff)
    if limit > cap:
        limit = cap
        capped = True
    v = max(0.0, limit)
    w_bound = min(params.w_max, params.curvature_max * v)
    w = _clamp(w_raw, -w_bound, w_bound)
    saturated = abs(w_raw) > w_bound + 1e-9
    return GuidanceCommand(
        linear=v, angular=w, psi_ref=psi_ref, delta=delta, w_raw=w_raw,
        saturated=saturated, v_capped_by_braking=capped,
        reason=FAIL_SATURATED if saturated else '')


def terminal_command(e_psi, r, params=None, v_limit=None, v_eff=0.0):
    """TERMINAL_STRAIGHT: hold ``psi_ref = theta``, never chase the centre.

    ``e_psi`` is ``yaw - theta`` (positive = heading left of the axis), so the
    corrective rate is ``-k_terminal * e_psi``: a vehicle pointing left of the
    axis must turn clockwise.  Using ``+e_psi`` here would be positive
    feedback -- a small offset would grow until the terminal envelope tripped.
    """

    params = params or GuidanceParams()
    if not _finite(e_psi, r):
        raise GuidanceError(FAIL_POSE, '末段引导输入不是有限数值')
    w_raw = -params.k_terminal * float(e_psi)
    if abs(float(e_psi)) <= params.terminal_deadband_rad:
        w_raw = 0.0
    limit = params.terminal_v_max
    if v_limit is not None:
        limit = min(limit, float(v_limit))
    cap = braking_cap(float(r), params, v_eff)
    capped = limit > cap
    v = max(0.0, min(limit, cap))
    w = _clamp(w_raw, -params.w_terminal_max, params.w_terminal_max)
    saturated = abs(w_raw) > params.w_terminal_max + 1e-9
    return GuidanceCommand(
        linear=v, angular=w, psi_ref=0.0, delta=0.0, w_raw=w_raw,
        saturated=saturated, v_capped_by_braking=capped,
        reason=FAIL_SATURATED if saturated else '')


# ----------------------------------------------------------------------
# capture / terminal envelopes
# ----------------------------------------------------------------------
def capture_checks(e_cross, e_psi, r, params=None):
    """The hand-over gates of plan section 5.3, individually reported."""

    params = params or GuidanceParams()
    if not _finite(e_cross, e_psi, r):
        return {
            'ok': False, 'reason': FAIL_POSE,
            'cross_ok': False, 'psi_ok': False, 'envelope_ok': False,
            'heading_usable': False, 'envelope_m': None,
        }
    cross_ok = abs(e_cross) <= params.capture_cross_m
    psi_ok = abs(e_psi) <= params.capture_psi_rad
    heading_usable = abs(e_psi) < math.pi / 2.0
    envelope = (abs(e_cross) + max(float(r), 0.0) * math.sin(abs(e_psi))
                + params.lateral_reserve_m)
    envelope_ok = envelope <= params.capture_envelope_m
    ok = bool(cross_ok and psi_ok and envelope_ok and heading_usable)
    return {
        'ok': ok, 'reason': '' if ok else FAIL_CAPTURE,
        'cross_ok': bool(cross_ok), 'psi_ok': bool(psi_ok),
        'envelope_ok': bool(envelope_ok),
        'heading_usable': bool(heading_usable),
        'envelope_m': round(envelope, 6),
    }


def terminal_envelope_ok(e_cross, e_psi, params=None):
    """TERMINAL_STRAIGHT running bounds: 4.5 cm lateral, 5 deg heading."""

    params = params or GuidanceParams()
    if not _finite(e_cross, e_psi):
        return False
    return (abs(e_cross) <= params.terminal_cross_m
            and abs(e_psi) <= params.terminal_psi_rad)


def segment_capability(length, params=None, v_enter=0.0):
    """Can this edge support capture + braking at all (plan section 5.3)?

    A short edge is refused at preview time with ``SEGMENT_TOO_SHORT`` rather
    than "discovered" mid-motion.  Two cases are legal:

    * ``length`` covers ``r_lock`` plus the brake envelope at the entry speed;
    * the robot can start inside the terminal corridor (``length`` shorter than
      ``r_lock`` but longer than the brake envelope).
    """

    params = params or GuidanceParams()
    if not _finite(length) or length <= 0.0:
        raise GuidanceError(FAIL_GEOMETRY, '段长度必须是正有限数值')
    needed_stop = brake_bound(max(0.0, float(v_enter)),
                              params) + params.r_pre_m
    full = params.r_lock_m + needed_stop
    ok = length >= full or length >= needed_stop
    return {
        'length_m': round(float(length), 6),
        'needed_full_m': round(full, 6),
        'needed_short_m': round(needed_stop, 6),
        'ok': bool(ok),
        'direct_terminal': bool(length < full and length >= needed_stop),
        'reason': '' if ok else FAIL_SEGMENT_TOO_SHORT,
    }


def stop_position_ok(e_long, e_lat, limit=0.05):
    """The 5 cm per-axis acceptance box (NOT radial)."""

    if not _finite(e_long, e_lat):
        return False
    return abs(e_long) <= limit and abs(e_lat) <= limit


def yaw_accept_ok(e_yaw, limit_rad):
    return _finite(e_yaw) and abs(e_yaw) <= limit_rad
