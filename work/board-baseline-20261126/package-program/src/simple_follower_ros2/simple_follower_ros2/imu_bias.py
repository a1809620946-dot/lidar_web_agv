"""IMU gyro-z bias calibration V2, residual tracking and health checks.

This module has no ROS imports.  ``imu_bias_filter.py`` only wires topics,
services and clocks to the logic here, and ``motion_supervisor.py`` owns the
operator/permit side, so every safety-critical decision stays testable on a PC
with an injected clock.

V2 contract (see ``lidar_web/docs/22_新版运动逻辑与IMU去偏V2_AI执行方案``):

* calibration needs an explicit operator "stationary" confirmation carried by
  a :class:`CalibrationGrant` that the supervisor re-issues with a short TTL;
  a stale/absent grant aborts the attempt instead of starting a new one;
* the first attempt waits for a conservative warm-up, then collects one
  continuous window, then verifies the candidate on a *separate* window;
* the attempt has a hard wall-clock budget that window restarts never extend;
* motion evidence (odom rate, cumulative odom travel, non-zero ``cmd_vel``)
  discards the window, it does not silently reduce the sample set;
* a successful calibration freezes the bias.  The only thing that keeps moving
  is the small stationary residual, and only while the supervisor explicitly
  permits learning -- otherwise it is frozen, never zeroed.

The raw gyro is never gate-clamped here: a real rotation must pass through.
"""

import copy
import math
import statistics
import time
from dataclasses import dataclass
from enum import Enum


# 2026-11-11: measured stationary residual demand reached 7.14e-4 rad/s.
# Keep a finite budget above that observation; motion/permission gates and the
# 20 s learning time constant still apply. Recalibrate if this budget saturates.
DEFAULT_RESIDUAL_LIMIT = 1.0e-3
DEFAULT_BIAS_UNCERTAINTY = 5.0e-4
DEFAULT_RGZ_FLOOR = 1.0e-8
DEFAULT_RGZ_CEILING = 1.0e-4
HEARTBEAT_TIMEOUT_SECONDS = 2.0
IMU_DATA_TIMEOUT_SECONDS = 0.5
DEFAULT_GRANT_TTL_SECONDS = 5.0

# Parameter names from V1 that must not keep their old dual meaning.  The value
# is the V2 parameter that replaces them; the mapping is applied by
# ``config_from_parameters`` with an explicit deprecation notice.
LEGACY_PARAMETER_ALIASES = {
    'gyro_motion_limit': 'residual_still_rate_limit',
}


class ConfigError(ValueError):
    """Raised for a configuration that cannot be used safely."""


class BiasState(Enum):
    """Operator-visible calibration state (V2)."""

    UNARMED = 'UNARMED'
    WAIT_STILL = 'WAIT_STILL'
    COLLECTING = 'COLLECTING'
    VERIFYING = 'VERIFYING'
    READY = 'READY'
    REJECTED = 'REJECTED'
    FAULT = 'FAULT'


@dataclass(frozen=True)
class BiasConfig:
    """All numeric limits in one place so tests and the node agree.

    V2 splits what V1 called ``window_seconds``/``min_samples`` into a
    collection window and an independent verification window, and adds the
    warm-up, attempt budget, cumulative-odom and initial raw guard limits.
    """

    warmup_seconds: float = 60.0
    quiet_seconds: float = 2.0
    collection_seconds: float = 5.0
    collection_min_samples: int = 90
    verification_seconds: float = 2.0
    verification_min_samples: int = 30
    attempt_timeout: float = 30.0
    imu_max_age: float = 0.20
    odom_max_age: float = 0.20
    odom_linear_limit: float = 0.01
    odom_angular_limit: float = 0.01
    odom_window_translation: float = 0.005
    odom_window_rotation: float = 0.005
    initial_raw_guard: float = 0.02
    bias_limit: float = 0.01
    mad_limit: float = 0.001
    verification_mean_limit: float = 0.0005
    residual_still_rate_limit: float = 0.005
    residual_tau: float = 20.0
    residual_limit: float = DEFAULT_RESIDUAL_LIMIT
    residual_still_streak: float = 3.0
    residual_enabled: bool = True
    bias_uncertainty: float = DEFAULT_BIAS_UNCERTAINTY
    rgz_floor: float = DEFAULT_RGZ_FLOOR
    rgz_ceiling: float = DEFAULT_RGZ_CEILING
    cmd_epsilon: float = 1.0e-6
    future_stamp_limit: float = 0.5
    grant_ttl: float = DEFAULT_GRANT_TTL_SECONDS

    def validate(self):
        """Return ``self`` or raise :class:`ConfigError`.

        Values that only make the state machine slower are still rejected when
        they are not finite or not positive, because a silently adopted default
        would hide a broken parameter file.
        """

        positive = (
            'collection_seconds',
            'verification_seconds', 'attempt_timeout', 'imu_max_age',
            'odom_max_age', 'odom_linear_limit', 'odom_angular_limit',
            'odom_window_translation', 'odom_window_rotation',
            'initial_raw_guard', 'bias_limit', 'mad_limit',
            'verification_mean_limit', 'residual_still_rate_limit',
            'residual_tau', 'residual_limit', 'residual_still_streak',
            'bias_uncertainty', 'rgz_floor', 'rgz_ceiling', 'cmd_epsilon',
            'future_stamp_limit', 'grant_ttl',
        )
        for name in positive:
            value = getattr(self, name)
            if not _finite_number(value) or float(value) <= 0.0:
                raise ConfigError(f'{name} 必须是正的有限数值: {value!r}')
        if not _finite_number(self.warmup_seconds) or self.warmup_seconds < 0.0:
            raise ConfigError(
                f'warmup_seconds 必须是非负有限数值: {self.warmup_seconds!r}')
        if not _finite_number(self.quiet_seconds) or self.quiet_seconds < 0.0:
            raise ConfigError(
                f'quiet_seconds 必须是非负有限数值: {self.quiet_seconds!r}')
        for name in ('collection_min_samples', 'verification_min_samples'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int):
                raise ConfigError(f'{name} 必须是整数: {value!r}')
            if value <= 0:
                raise ConfigError(f'{name} 必须为正: {value!r}')
        if self.initial_raw_guard < self.bias_limit:
            raise ConfigError(
                'initial_raw_guard 不能小于 bias_limit，否则允许的偏置永远'
                f'采不到样本: {self.initial_raw_guard} < {self.bias_limit}')
        if self.rgz_floor >= self.rgz_ceiling:
            raise ConfigError('rgz_floor 必须小于 rgz_ceiling')
        if self.bias_uncertainty <= 0.0:
            raise ConfigError('bias_uncertainty 必须为正')
        if self.residual_limit > self.bias_limit:
            raise ConfigError('residual_limit 不能大于 bias_limit')
        return self


def config_from_parameters(values):
    """Build a :class:`BiasConfig` from ROS parameters.

    ``values`` is a plain mapping (``{name: value}``).  Legacy names are
    mapped once, with a deprecation note; setting a legacy name and its V2
    replacement to different values is a configuration error rather than a
    silent pick.
    """

    fields = BiasConfig.__dataclass_fields__
    kwargs = {}
    notes = []
    legacy_seen = {}
    for name, value in dict(values).items():
        if name in fields:
            kwargs[name] = value
            continue
        replacement = LEGACY_PARAMETER_ALIASES.get(name)
        if replacement is None:
            continue
        legacy_seen[name] = value
        if replacement in values:
            if float(values[replacement]) != float(value):
                raise ConfigError(
                    f'{name} 已废弃并与 {replacement} 冲突: '
                    f'{value!r} != {values[replacement]!r}；请只设置 '
                    f'{replacement}')
            notes.append(f'{name} 已废弃，等价于 {replacement}，请改用新名')
        else:
            kwargs[replacement] = value
            notes.append(
                f'{name} 已废弃，按 {replacement}={value} 处理；'
                f'该旧值不代表 initial_raw_guard，initial_raw_guard 使用 '
                f'{BiasConfig.initial_raw_guard}')
    config = BiasConfig(**kwargs).validate()
    return config, tuple(notes)


def _finite_number(value):
    if isinstance(value, bool):
        return False
    try:
        number = float(value)
    except (TypeError, ValueError):
        return False
    return math.isfinite(number)


def finite(*values):
    """Return True only when every value is a finite real number."""

    return all(_finite_number(value) for value in values)


def clamp(value, low, high):
    """Clamp ``value`` into ``[low, high]``."""

    return max(low, min(high, value))


def wrap_angle(angle):
    """Wrap an angle into ``(-pi, pi]``."""

    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def robust_bias(samples, uncertainty=DEFAULT_BIAS_UNCERTAINTY,
                floor=DEFAULT_RGZ_FLOOR, ceiling=DEFAULT_RGZ_CEILING):
    """Return ``(bias, variance, mad)`` for one calibration window.

    ``variance`` is the observed noise of this window plus an explicit
    residual-bias uncertainty.  It must never be copied from the vendor's
    hard-coded ``1e-6``.
    """

    values = [float(item) for item in samples]
    if not values:
        raise ValueError('no samples')
    bias = statistics.median(values)
    residuals = [item - bias for item in values]
    mad = statistics.median([abs(item) for item in residuals])
    noise_sigma = 1.4826 * mad
    noise_var = noise_sigma * noise_sigma
    median_var = noise_var / len(values)
    variance = clamp(
        noise_var + median_var + float(uncertainty) ** 2, floor, ceiling)
    return bias, variance, mad


def apply_bias_to_imu(message, bias, variance):
    """Return a deep copy of ``message`` with only gyro-z corrected.

    ``header``, ``frame_id``, orientation, the other angular axes and the
    linear acceleration are preserved at the field level.
    ``angular_velocity_covariance[8]`` is replaced with ``variance``.  The
    corrected rate is *not* clamped: a real rotation must pass through
    unchanged.
    """

    if not finite(bias, variance):
        raise ValueError('bias and variance must be finite')
    raw = message.angular_velocity.z
    if not finite(raw):
        raise ValueError('raw angular_velocity.z is not finite')
    corrected = copy.deepcopy(message)
    corrected.angular_velocity.z = float(raw) - float(bias)
    corrected.angular_velocity_covariance[8] = float(variance)
    return corrected


@dataclass(frozen=True)
class CalibrationGrant:
    """One operator-authorised calibration attempt.

    The grant is deliberately short-lived: the supervisor re-issues the policy
    at 5 Hz and the filter rebuilds the grant from every fresh message, so a
    revoked authorisation stops the attempt within one message lifetime.
    """

    request_id: str
    session: str
    stationary_confirmed: bool
    issued_at: float
    ttl: float = DEFAULT_GRANT_TTL_SECONDS

    def fresh(self, now):
        if not self.request_id or not self.session:
            return False
        if not self.stationary_confirmed:
            return False
        if not _finite_number(now) or not _finite_number(self.issued_at):
            return False
        if self.issued_at > float(now) + self.ttl:
            return False
        return float(now) - float(self.issued_at) <= float(self.ttl)


@dataclass(frozen=True)
class CalibrationSample:
    """One IMU sample plus the health context the calibrator needs.

    ``now`` is the receive time on the node's monotonic clock, ``stamp`` the
    ROS message stamp in seconds and ``ros_now`` the current ROS time.  The two
    clocks are never subtracted from each other.
    """

    now: float
    ros_now: float
    stamp: float
    gyro_z: float
    imu_age: float
    odom_age: float
    odom_x: float = 0.0
    odom_y: float = 0.0
    odom_yaw: float = 0.0
    odom_valid: bool = True
    cmd_nonzero: bool = False
    grant_fresh: bool = True


@dataclass(frozen=True)
class CalibrationResult:
    """Result of one completed calibration attempt."""

    bias: float
    r_gz: float
    samples: int
    mad: float
    verification_samples: int
    verification_mean: float
    epoch: int


class ImuBiasCalibrator:
    """Explicitly triggered, warm-up gated, two-window gyro-z calibrator.

    The state machine is intentionally conservative:

    * ``arm`` only opens an attempt; it never calibrates on its own;
    * a non-zero ``/cmd_vel``, a lost grant or a cancel rejects the whole
      attempt instead of restarting it quietly;
    * stale data, odometry motion, cumulative odom travel, NaN/Inf, bad stamps
      and excessive noise discard the current window and return to
      ``WAIT_STILL``; the attempt budget is not extended;
    * on success the bias is frozen and only a new explicit ``arm`` can start
      another attempt; a failed recalibration keeps the previous bias.
    """

    def __init__(self, config=None, clock=None):
        self.config = (config or BiasConfig()).validate()
        self._clock = clock or time.monotonic
        self._bias = None
        self._r_gz = None
        self._epoch = 0
        self._attempt_id = None
        self._state = BiasState.UNARMED
        self._armed = False
        self._armed_at = None
        self._grant = None
        self._deadline = None
        self._first_valid_at = None
        self._warmup_done_at = None
        self._last_cmd_nonzero_at = None
        self._quiet_until = None
        self._collect = []
        self._collect_start = None
        self._collect_odom = None
        self._collect_distance = 0.0
        self._collect_rotation = 0.0
        self._candidate = None
        self._candidate_variance = None
        self._candidate_mad = 0.0
        self._verify = []
        self._verify_start = None
        self._verify_odom = None
        self._verify_distance = 0.0
        self._verify_rotation = 0.0
        self._last_now = None
        self._prev_now = None
        self._last_stamp = None
        self._last_reason = ''
        self._last_result = None
        self._discards = 0

    # ------------------------------------------------------------------
    # Read-only state
    # ------------------------------------------------------------------
    @property
    def ready(self):
        return self._bias is not None

    @property
    def calibrating(self):
        return self._state in (
            BiasState.WAIT_STILL, BiasState.COLLECTING, BiasState.VERIFYING)

    @property
    def bias(self):
        return self._bias

    @property
    def r_gz(self):
        return self._r_gz

    @property
    def epoch(self):
        return self._epoch

    @property
    def samples(self):
        return len(self._collect)

    @property
    def last_reason(self):
        return self._last_reason

    @property
    def last_result(self):
        return self._last_result

    @property
    def discards(self):
        """How many windows were thrown away in this session."""

        return self._discards

    @property
    def state(self):
        return self._state

    @property
    def grant_request_id(self):
        return self._grant.request_id if self._grant else None

    @property
    def attempt_id(self):
        """Request id of the most recent attempt (kept after it ends).

        The supervisor needs it to tell "my attempt just finished" from "the
        previous attempt's result is still the last published one".
        """

        return self._attempt_id

    @property
    def attempted_at(self):
        return self._armed_at

    # ------------------------------------------------------------------
    # Warm-up and grants
    # ------------------------------------------------------------------
    def note_valid_data(self, now):
        """Record the first valid raw IMU frame for the warm-up countdown."""

        if self._first_valid_at is None:
            self._first_valid_at = float(now)

    def note_cmd_vel(self, nonzero, now=None):
        """Record one ``/cmd_vel`` message.

        A non-zero command is proof that the operator (or another node) is
        driving, so any running attempt is rejected, not restarted.
        """

        now = self._clock() if now is None else float(now)
        if not nonzero:
            return
        self._last_cmd_nonzero_at = now
        self._quiet_until = now + self.config.quiet_seconds
        if self.calibrating:
            self._reject('cmd_vel_nonzero')

    def arm(self, grant, now=None):
        """Start one explicit calibration attempt.

        Returns ``False`` when an attempt is already running or the grant is
        not usable.  An existing bias stays active while a new window is
        collected.
        """

        now = self._clock() if now is None else float(now)
        if self.calibrating:
            return False
        if not isinstance(grant, CalibrationGrant) or not grant.fresh(now):
            self._last_reason = 'grant_required'
            return False
        self._armed = True
        self._armed_at = now
        self._grant = grant
        self._attempt_id = grant.request_id
        self._state = BiasState.WAIT_STILL
        self._deadline = None
        self._reset_windows()
        self._last_reason = 'waiting_still'
        self._quiet_until = None
        if self._last_cmd_nonzero_at is not None:
            self._quiet_until = (
                self._last_cmd_nonzero_at + self.config.quiet_seconds)
        if self._warmup_done_at is not None:
            self._deadline = now + self.config.attempt_timeout
        return True

    def cancel(self, reason='operator_cancel', now=None):
        """Abort the current attempt immediately."""

        if not self.calibrating:
            self._last_reason = reason
            return False
        self._reject(reason)
        return True

    def report_fault(self, reason):
        """Mark the session untrusted; autonomous motion must stay blocked."""

        self._state = BiasState.FAULT
        self._armed = False
        self._last_reason = str(reason)
        self._reset_windows()

    def clear_fault(self):
        if self._state is BiasState.FAULT:
            self._state = (
                BiasState.READY if self._bias is not None
                else BiasState.UNARMED)
            self._last_reason = ''

    # ------------------------------------------------------------------
    # Main update
    # ------------------------------------------------------------------
    def update(self, sample):
        """Feed one IMU sample; return a result when an attempt completes."""

        if not self._armed:
            return None
        if self._state in (
                BiasState.REJECTED, BiasState.FAULT, BiasState.READY):
            return None
        now = float(sample.now)
        if not _finite_number(now):
            return None
        self.note_valid_data(now)
        self._prev_now = self._last_now
        self._last_now = now

        if self._deadline is not None and now > self._deadline:
            self._reject('attempt_timeout')
            return None
        if not self._warmup_done():
            self._state = BiasState.WAIT_STILL
            self._last_reason = 'warmup'
            return None
        if not sample.grant_fresh:
            self._reject('grant_lost')
            return None
        if sample.cmd_nonzero:
            self._reject('cmd_vel_nonzero')
            return None
        if not self._sample_valid(sample):
            return None

        if self._state is BiasState.WAIT_STILL:
            if self._quiet_until is not None and now < self._quiet_until:
                self._last_reason = 'waiting_quiet'
                return None
            self._begin_collect(sample)
            return None
        if self._state is BiasState.COLLECTING:
            return self._collect_sample(sample)
        if self._state is BiasState.VERIFYING:
            return self._verify_sample(sample)
        return None

    def tick(self, now, data_age):
        """Watchdog: expire windows even when no new frame arrives.

        The node calls this from its own timer so a silent IMU stream cannot
        leave a window half-open forever.
        """

        if not self.calibrating:
            return self._state
        now = float(now)
        if self._deadline is not None and now > self._deadline:
            self._reject('attempt_timeout')
            return self._state
        if not _finite_number(data_age):
            return self._state
        if data_age > max(self.config.imu_max_age, 0.5):
            self._discard('data_stalled')
        return self._state

    # ------------------------------------------------------------------
    # Window helpers
    # ------------------------------------------------------------------
    def _warmup_done(self):
        if self._warmup_done_at is not None:
            return True
        if self._first_valid_at is None:
            return False
        if self._last_now is None:
            return False
        if self._last_now - self._first_valid_at < self.config.warmup_seconds:
            return False
        self._warmup_done_at = self._last_now
        base = self._armed_at if self._armed_at is not None else self._last_now
        base = max(base, self._warmup_done_at)
        self._deadline = base + self.config.attempt_timeout
        return True

    def _sample_valid(self, sample):
        """Return True when the sample may join the current window."""

        values = (sample.gyro_z, sample.stamp, sample.ros_now)
        if not finite(*values):
            self._discard('non_finite')
            return False
        if sample.stamp <= 0.0:
            self._discard('bad_stamp')
            return False
        if sample.stamp - sample.ros_now > self.config.future_stamp_limit:
            self._discard('stamp_in_future')
            return False
        if self._last_stamp is not None:
            if sample.stamp <= self._last_stamp:
                self._discard('stamp_not_increasing')
                return False
            if (self._prev_now is not None
                    and sample.now - self._prev_now
                    > self.config.imu_max_age * 2.0):
                self._discard('sample_gap')
                return False
        if not _finite_number(sample.imu_age) or (
                sample.imu_age > self.config.imu_max_age):
            self._discard('imu_stale')
            return False
        if not _finite_number(sample.odom_age) or (
                sample.odom_age > self.config.odom_max_age):
            self._discard('odom_stale')
            return False
        if not sample.odom_valid:
            self._discard('odom_invalid')
            return False
        if not finite(sample.odom_x, sample.odom_y, sample.odom_yaw):
            self._discard('odom_non_finite')
            return False
        if abs(sample.gyro_z) > self.config.initial_raw_guard:
            self._discard('raw_guard')
            return False
        # Remember the stamp only once the sample is accepted, so a burst of
        # invalid stamps cannot move the monotonic reference.
        self._last_stamp = sample.stamp
        return True

    def _begin_collect(self, sample):
        self._state = BiasState.COLLECTING
        self._last_reason = 'collecting'
        self._collect = []
        self._collect_start = float(sample.now)
        self._collect_odom = (sample.odom_x, sample.odom_y, sample.odom_yaw)
        self._collect_distance = 0.0
        self._collect_rotation = 0.0
        self._collect.append(float(sample.gyro_z))

    def _accumulate_odom(self, sample, start, distance, rotation, phase):
        """Add one odom step; return ``(distance, rotation, failure)``."""

        x, y, yaw = start
        step = math.hypot(sample.odom_x - x, sample.odom_y - y)
        turn = abs(wrap_angle(sample.odom_yaw - yaw))
        distance += step
        rotation += turn
        if distance > self.config.odom_window_translation:
            self._discard(f'odom_window_translation_{phase}')
            return distance, rotation, True
        if rotation > self.config.odom_window_rotation:
            self._discard(f'odom_window_rotation_{phase}')
            return distance, rotation, True
        return distance, rotation, False

    def _collect_sample(self, sample):
        # The per-sample odom rate is checked in ``_sample_valid``; the
        # cumulative check below catches slow creep that a rate check can hide.
        self._collect_distance, self._collect_rotation, failed = (
            self._accumulate_odom(
                sample, self._collect_odom, self._collect_distance,
                self._collect_rotation, 'collect'))
        if failed:
            return None
        self._collect.append(float(sample.gyro_z))
        duration = sample.now - self._collect_start
        if (len(self._collect) < self.config.collection_min_samples
                or duration < self.config.collection_seconds):
            return None
        bias, variance, mad = robust_bias(
            self._collect,
            uncertainty=self.config.bias_uncertainty,
            floor=self.config.rgz_floor,
            ceiling=self.config.rgz_ceiling)
        if mad > self.config.mad_limit:
            self._discard('mad_exceeded')
            return None
        if abs(bias) > self.config.bias_limit:
            self._reject('bias_out_of_range')
            return None
        self._candidate = bias
        self._candidate_variance = variance
        self._candidate_mad = mad
        self._state = BiasState.VERIFYING
        self._last_reason = 'verifying'
        self._verify = []
        self._verify_start = float(sample.now)
        self._verify_odom = (sample.odom_x, sample.odom_y, sample.odom_yaw)
        self._verify_distance = 0.0
        self._verify_rotation = 0.0
        return None

    def _verify_sample(self, sample):
        self._verify_distance, self._verify_rotation, failed = (
            self._accumulate_odom(
                sample, self._verify_odom, self._verify_distance,
                self._verify_rotation, 'verify'))
        if failed:
            return None
        self._verify.append(float(sample.gyro_z))
        duration = sample.now - self._verify_start
        if (len(self._verify) < self.config.verification_min_samples
                or duration < self.config.verification_seconds):
            return None
        offsets = [value - self._candidate for value in self._verify]
        mean = statistics.fmean(offsets)
        mad = statistics.median([abs(value - mean) for value in offsets])
        if mad > self.config.mad_limit:
            self._discard('verification_noise')
            return None
        if abs(mean) > self.config.verification_mean_limit:
            self._discard('verification_offset')
            return None
        return self._commit(mean)

    def _commit(self, verification_mean):
        self._bias = float(self._candidate)
        self._r_gz = float(self._candidate_variance)
        self._epoch += 1
        result = CalibrationResult(
            bias=self._bias,
            r_gz=self._r_gz,
            samples=len(self._collect),
            mad=float(self._candidate_mad),
            verification_samples=len(self._verify),
            verification_mean=float(verification_mean),
            epoch=self._epoch)
        self._state = BiasState.READY
        self._armed = False
        self._grant = None
        self._deadline = None
        self._last_reason = ''
        self._last_result = result
        self._reset_windows()
        return result

    def _discard(self, reason):
        """Throw the window away but keep the attempt and its deadline."""

        self._reset_windows()
        self._state = BiasState.WAIT_STILL
        self._last_reason = reason
        self._discards += 1
        if self._last_cmd_nonzero_at is not None:
            self._quiet_until = max(
                self._quiet_until or 0.0,
                self._last_cmd_nonzero_at + self.config.quiet_seconds)

    def _reject(self, reason):
        """Terminate the attempt; an existing bias survives untouched."""

        self._reset_windows()
        self._state = BiasState.REJECTED
        self._armed = False
        self._grant = None
        self._deadline = None
        self._last_reason = reason

    def _reset_windows(self):
        self._collect = []
        self._collect_start = None
        self._collect_odom = None
        self._collect_distance = 0.0
        self._collect_rotation = 0.0
        self._candidate = None
        self._candidate_variance = None
        self._candidate_mad = 0.0
        self._verify = []
        self._verify_start = None
        self._verify_odom = None
        self._verify_distance = 0.0
        self._verify_rotation = 0.0

    # ------------------------------------------------------------------
    # Reporting
    # ------------------------------------------------------------------
    def warmup_remaining(self, now):
        if self._warmup_done_at is not None:
            return 0.0
        if self._first_valid_at is None or not _finite_number(now):
            return float(self.config.warmup_seconds)
        return max(0.0, self.config.warmup_seconds
                   - (float(now) - self._first_valid_at))

    def attempt_remaining(self, now):
        if self._deadline is None or not _finite_number(now):
            return None
        return max(0.0, self._deadline - float(now))

    def window_progress(self, now):
        """Return ``(phase, samples, elapsed_seconds)`` for the UI."""

        if self._state is BiasState.COLLECTING:
            elapsed = (float(now) - self._collect_start
                       if self._collect_start is not None else 0.0)
            return 'COLLECTING', len(self._collect), max(0.0, elapsed)
        if self._state is BiasState.VERIFYING:
            elapsed = (float(now) - self._verify_start
                       if self._verify_start is not None else 0.0)
            return 'VERIFYING', len(self._verify), max(0.0, elapsed)
        return '', 0, 0.0

    def snapshot(self, now=None):
        """Return a JSON-friendly status dictionary."""

        now = self._clock() if now is None else now
        phase, samples, elapsed = self.window_progress(now)
        return {
            'state': self._state.value,
            'ready': self.ready,
            'calibrating': self.calibrating,
            'bias_z': self._bias,
            'r_gz': self._r_gz,
            'bias_epoch': self._epoch,
            'window_phase': phase,
            'window_samples': samples,
            'window_elapsed': round(elapsed, 3),
            'warmup_remaining': round(self.warmup_remaining(now), 1),
            'attempt_remaining': (None if self._deadline is None
                                  else round(self.attempt_remaining(now), 1)),
            'last_reason': self._last_reason,
            'discards': self._discards,
            'attempt_request_id': self._attempt_id,
            'grant_request_id': self.grant_request_id,
            'frozen': self.ready and not self.calibrating,
        }


class StationaryResidualTracker:
    """Track the leftover gyro-z mean while the robot is verifiably still.

    The tracker is a first-order (exponential) average of the *already
    corrected* rate.  ``observe`` must only be called with ``still=True`` when
    the caller has proven that the wheels, ``/cmd_vel`` and the raw gyro all
    agree the robot is not moving.

    Freezing is explicit: :meth:`freeze` (and a policy that disables learning)
    hold the last value and stop the stillness timer, while the residual is
    kept as the output offset.  Only a successful new calibration resets it.
    V1 cleared the residual when learning was disabled, which produced a step
    in the corrected stream during motion.
    """

    def __init__(self, tau=20.0, limit=DEFAULT_RESIDUAL_LIMIT, enabled=True, still_streak=3.0,
                 clock=None):
        self.tau = max(1.0e-3, float(tau))
        self.limit = abs(float(limit))
        self.enabled = bool(enabled)
        self.still_streak = max(0.0, float(still_streak))
        self._clock = clock or time.monotonic
        self._residual = 0.0
        self._still_since = None
        self._last = None
        self._frozen = False

    @property
    def residual(self):
        return self._residual

    @property
    def frozen(self):
        return self._frozen

    @property
    def tracking(self):
        return self.enabled and not self._frozen and self._still_since is not None

    def reset(self):
        """Drop the tracked residual (the bias was re-estimated)."""

        self._residual = 0.0
        self._still_since = None
        self._last = None

    def freeze(self):
        """Hold the current residual and stop learning until resumed."""

        self._frozen = True
        self._still_since = None
        self._last = None

    def resume(self):
        self._frozen = False

    def observe(self, now, corrected_z, still, enabled=None):
        """Feed one sample; return the residual to subtract from now on.

        ``corrected_z`` is the rate after the frozen bias (and the *current*
        residual) have been removed.  A perfect estimate drives this to zero.
        """

        if enabled is not None:
            self.enabled = bool(enabled)
        if not self.enabled or self._frozen:
            # Freeze, do not clear: the output offset must not step.
            self._still_since = None
            self._last = None
            return self._residual
        now = float(now)
        if not finite(corrected_z) or not still:
            self._still_since = None
            self._last = None
            return self._residual
        if self._still_since is None:
            self._still_since = now
            self._last = now
            return self._residual
        if now - self._still_since < self.still_streak:
            self._last = now
            return self._residual
        delta = 0.0 if self._last is None else max(0.0, now - self._last)
        self._last = now
        if delta <= 0.0:
            return self._residual
        alpha = 1.0 - math.exp(-delta / self.tau)
        self._residual += alpha * float(corrected_z)
        self._residual = clamp(self._residual, -self.limit, self.limit)
        return self._residual

    def snapshot(self):
        return {
            'enabled': self.enabled,
            'frozen': self._frozen,
            'residual_z': self._residual,
            'limit': self.limit,
            'tracking': self.tracking,
        }

    def saturation(self, near=0.95):
        """How close the compensation is to its clamp (plan 63 B).

        The 2026-11-05 field data showed ``residual_z`` pinned exactly at
        ``residual_limit`` while the corrected gyro still had about
        ``+5.2e-4 rad/s`` left, i.e. the closed loop could not remove the
        remainder any more.  A pinned clamp must be diagnosable, not silently
        look like "READY".
        """

        limit = abs(float(self.limit))
        ratio = abs(self._residual) / limit if limit > 0.0 else 0.0
        if ratio >= 0.999:
            state = 'at_limit'
        elif ratio >= float(near):
            state = 'near_limit'
        else:
            state = 'ok'
        return {
            'limit': limit,
            'ratio': ratio,
            'state': state,
            'saturated': state == 'at_limit',
        }


@dataclass(frozen=True)
class BiasHealth:
    """Point-in-time health used by the mission gate."""

    heartbeat_fresh: bool
    imu_fresh: bool
    ready: bool
    heartbeat_age: float
    imu_age: float

    @property
    def task_healthy(self):
        return self.heartbeat_fresh and self.imu_fresh


class BiasHealthMonitor:
    """Track heartbeat and corrected-IMU freshness on a monotonic clock."""

    def __init__(self, heartbeat_timeout=HEARTBEAT_TIMEOUT_SECONDS,
                 imu_timeout=IMU_DATA_TIMEOUT_SECONDS, clock=None):
        self.heartbeat_timeout = float(heartbeat_timeout)
        self.imu_timeout = float(imu_timeout)
        self._clock = clock or time.monotonic
        self._heartbeat_at = None
        self._imu_at = None
        self._ready = False

    def on_heartbeat(self, ready, now=None):
        now = self._clock() if now is None else float(now)
        self._heartbeat_at = now
        self._ready = bool(ready)

    def on_imu(self, now=None):
        now = self._clock() if now is None else float(now)
        self._imu_at = now

    def snapshot(self, now=None):
        now = self._clock() if now is None else float(now)
        heartbeat_age = self._age(self._heartbeat_at, now)
        imu_age = self._age(self._imu_at, now)
        heartbeat_fresh = (
            self._heartbeat_at is not None
            and heartbeat_age <= self.heartbeat_timeout
            and self._ready)
        imu_fresh = (
            self._imu_at is not None
            and imu_age <= self.imu_timeout)
        return BiasHealth(
            heartbeat_fresh=heartbeat_fresh,
            imu_fresh=imu_fresh,
            ready=self._ready,
            heartbeat_age=heartbeat_age,
            imu_age=imu_age)

    @staticmethod
    def _age(timestamp, now):
        if timestamp is None:
            return float('inf')
        return max(0.0, now - timestamp)

    def describe(self, now=None):
        """Human-readable reason used by mission-start failures."""

        health = self.snapshot(now)
        if health.task_healthy:
            return 'IMU 去偏数据正常'
        if not health.ready:
            return ('IMU 去偏未就绪：请保持车辆静止并在工作台执行 IMU 校准'
                    '（motion_supervisor 授权后调用 /imu_bias/calibrate）')
        if not health.heartbeat_fresh:
            return 'IMU 去偏心跳已过期，请检查 imu_bias_filter'
        return '修正后的 /imu/data_ekf 已断流，请检查 imu_bias_filter'
