"""IMU bias calibration state machine, robust statistics and health checks.

This module deliberately has no ROS imports.  The ROS node in
``imu_bias_filter.py`` only wires topics/services to the logic here, so the
safety-critical decisions (when calibration is allowed, when it is thrown
away, and how long a bias stays frozen) can be unit-tested on a PC.

Design constraints from the remediation plan:

* calibration only starts after an explicit operator trigger;
* a calibration window must be continuous -- invalid samples discard the
  whole window instead of stitching samples across motion;
* after the first success the bias is frozen; only the small stationary
  residual (see below) keeps moving;
* a failed recalibration keeps the previous bias, a failed first calibration
  leaves the node not-ready (and therefore publishes no corrected IMU).

The one-shot bias is not enough for a 10 min static acceptance: the measured
gyro-z mean wanders by several ``1e-5 rad/s`` over minutes (thermal drift and
the IMU's own internal estimate).  A 0.5 deg / 10 min target allows at most
``1.45e-5 rad/s`` of residual, so the remainder has to be tracked while the
robot is provably still.  :class:`StationaryResidualTracker` does exactly
that: a slow average of the corrected rate, only while the wheels, ``cmd_vel``
and the raw gyro all agree that the robot is not moving.  It freezes the
instant stillness is lost and is clamped to a small band, so it can never
absorb a commanded rotation.
"""

import copy
import math
import statistics
import time
from dataclasses import dataclass
from enum import Enum


DEFAULT_BIAS_UNCERTAINTY = 5.0e-4
DEFAULT_RGZ_FLOOR = 1.0e-8
DEFAULT_RGZ_CEILING = 1.0e-4
HEARTBEAT_TIMEOUT_SECONDS = 2.0
IMU_DATA_TIMEOUT_SECONDS = 0.5


class BiasState(Enum):
    """Operator-visible calibration state."""

    UNARMED = 'UNARMED'
    CALIBRATING = 'CALIBRATING'
    READY = 'READY'
    CALIBRATION_REJECTED = 'CALIBRATION_REJECTED'


@dataclass(frozen=True)
class BiasConfig:
    """All numeric limits in one place so tests and the node agree."""

    window_seconds: float = 5.0
    min_samples: int = 90
    imu_max_age: float = 0.20
    odom_max_age: float = 0.20
    cmd_quiet_seconds: float = 2.0
    odom_linear_limit: float = 0.01
    odom_angular_limit: float = 0.01
    gyro_motion_limit: float = 0.005
    mad_limit: float = 0.001
    bias_limit: float = 0.01
    bias_uncertainty: float = DEFAULT_BIAS_UNCERTAINTY
    rgz_floor: float = DEFAULT_RGZ_FLOOR
    rgz_ceiling: float = DEFAULT_RGZ_CEILING
    cmd_epsilon: float = 1.0e-6
    residual_enabled: bool = True
    residual_tau: float = 20.0
    residual_limit: float = 3.0e-4
    residual_still_streak: float = 3.0


@dataclass(frozen=True)
class CalibrationResult:
    """Result of one completed calibration window."""

    bias: float
    r_gz: float
    samples: int
    mad: float


def finite(*values):
    """Return True only when every value is a finite real number."""

    for value in values:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(number):
            return False
    return True


def clamp(value, low, high):
    """Clamp ``value`` into ``[low, high]``."""

    return max(low, min(high, value))


def robust_bias(samples, uncertainty=DEFAULT_BIAS_UNCERTAINTY,
                floor=DEFAULT_RGZ_FLOOR, ceiling=DEFAULT_RGZ_CEILING):
    """Return ``(bias, r_gz, mad)`` for one calibration window.

    ``r_gz`` is derived from the observed noise of this window plus an
    explicit residual-bias uncertainty.  It must never be copied from the
    vendor's hard-coded ``1e-6``.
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
    linear acceleration are preserved byte-for-byte at the field level.
    ``angular_velocity_covariance[8]`` is replaced with ``variance``.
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


class ImuBiasCalibrator:
    """Explicitly triggered, continuous-window gyro-z bias calibrator.

    The state machine is intentionally conservative:

    * ``arm`` only opens a calibration attempt; it never calibrates on its
      own, no matter how long the robot has been still;
    * a non-zero ``/cmd_vel`` during an attempt aborts it immediately.  A
      first attempt ends in ``CALIBRATION_REJECTED``; a recalibration keeps
      the old bias and returns to ``READY``;
    * stale data, odometry motion, excessive gyro rate, NaN/Inf and a noisy
      MAD discard the current window and wait for a fresh continuous one;
    * on success the bias is frozen.  There is no background re-learning.
    """

    def __init__(self, config=None, clock=None):
        self.config = config or BiasConfig()
        self._clock = clock or time.monotonic
        self._bias = None
        self._r_gz = None
        self._samples = []
        self._window_start = None
        self._calibrating = False
        self._failed = False
        self._last_cmd_nonzero_at = None
        self._last_reason = ''
        self._armed_at = 0.0
        self._last_result = None

    # ------------------------------------------------------------------
    # Read-only state
    # ------------------------------------------------------------------
    @property
    def ready(self):
        return self._bias is not None

    @property
    def calibrating(self):
        return self._calibrating

    @property
    def bias(self):
        return self._bias

    @property
    def r_gz(self):
        return self._r_gz

    @property
    def samples(self):
        return len(self._samples)

    @property
    def last_reason(self):
        return self._last_reason

    @property
    def last_result(self):
        return self._last_result

    @property
    def state(self):
        if self._bias is not None:
            return BiasState.READY
        if self._calibrating:
            return BiasState.CALIBRATING
        if self._failed:
            return BiasState.CALIBRATION_REJECTED
        return BiasState.UNARMED

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def arm(self, now=None):
        """Start one explicit calibration attempt.

        Returns False when an attempt is already running.  An existing bias
        stays active while the new window is collected.
        """

        now = self._clock() if now is None else float(now)
        if self._calibrating:
            return False
        self._calibrating = True
        self._failed = False
        self._samples = []
        self._window_start = None
        self._armed_at = now
        self._last_reason = ''
        return True

    def note_cmd_vel(self, nonzero, now=None):
        """Record one ``/cmd_vel`` message.

        A non-zero command is treated as proof that the operator is driving,
        so any running calibration is aborted instead of restarted.
        """

        now = self._clock() if now is None else float(now)
        if not nonzero:
            return
        self._last_cmd_nonzero_at = now
        if self._calibrating:
            self._abort('cmd_vel_nonzero')

    def update(self, now, gyro_z, imu_age, odom_age, odom_vx, odom_vy,
               odom_wz):
        """Feed one IMU sample and the matching odometry state.

        Returns a :class:`CalibrationResult` on the sample that completes a
        valid window, otherwise ``None``.
        """

        if not self._calibrating:
            return None
        now = float(now)

        if not finite(gyro_z, imu_age, odom_age, odom_vx, odom_vy, odom_wz):
            self._discard_window('non_finite')
            return None
        if imu_age > self.config.imu_max_age:
            self._discard_window('imu_stale')
            return None
        if odom_age > self.config.odom_max_age:
            self._discard_window('odom_stale')
            return None
        if (abs(odom_vx) > self.config.odom_linear_limit
                or abs(odom_vy) > self.config.odom_linear_limit):
            self._discard_window('odom_linear_motion')
            return None
        if abs(odom_wz) > self.config.odom_angular_limit:
            self._discard_window('odom_angular_motion')
            return None
        if abs(gyro_z) > self.config.gyro_motion_limit:
            self._discard_window('gyro_motion')
            return None

        if self._window_start is None:
            start = now
            if self._last_cmd_nonzero_at is not None:
                start = max(
                    start,
                    self._last_cmd_nonzero_at + self.config.cmd_quiet_seconds)
            self._window_start = start
        if now < self._window_start:
            return None

        self._samples.append(float(gyro_z))
        duration = now - self._window_start
        if (len(self._samples) < self.config.min_samples
                or duration < self.config.window_seconds):
            return None

        bias, variance, mad = robust_bias(
            self._samples,
            uncertainty=self.config.bias_uncertainty,
            floor=self.config.rgz_floor,
            ceiling=self.config.rgz_ceiling)
        if mad > self.config.mad_limit:
            self._discard_window('mad_exceeded')
            return None
        if abs(bias) > self.config.bias_limit:
            self._abort('bias_out_of_range')
            return None

        result = CalibrationResult(
            bias=bias, r_gz=variance, samples=len(self._samples), mad=mad)
        self._bias = bias
        self._r_gz = variance
        self._last_result = result
        self._calibrating = False
        self._failed = False
        self._samples = []
        self._window_start = None
        self._last_reason = ''
        return result

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    def _discard_window(self, reason):
        self._samples = []
        self._window_start = None
        self._last_reason = reason

    def _abort(self, reason):
        self._calibrating = False
        self._samples = []
        self._window_start = None
        self._last_reason = reason
        if self._bias is None:
            self._failed = True

    def snapshot(self):
        """Return a JSON-friendly status dictionary."""

        return {
            'state': self.state.value,
            'ready': self.ready,
            'calibrating': self.calibrating,
            'bias_z': self._bias,
            'r_gz': self._r_gz,
            'window_samples': len(self._samples),
            'last_reason': self._last_reason,
            'frozen': self.ready and not self.calibrating,
        }


class StationaryResidualTracker:
    """Track the leftover gyro-z mean while the robot is verifiably still.

    The tracker is a first-order (exponential) average of the *already
    corrected* rate.  ``observe`` must only be called with ``still=True`` when
    the caller has proven that the wheels, ``/cmd_vel`` and the raw gyro all
    agree the robot is not moving.  Any other sample freezes the estimate, so
    a commanded rotation can never be learned as bias.

    The output is clamped to ``limit`` so that even a long, wrong stillness
    verdict can only remove a small rate; the corrected stream stays sane.
    """

    def __init__(self, tau=20.0, limit=3.0e-4, enabled=True, still_streak=3.0,
                 clock=None):
        self.tau = max(1.0e-3, float(tau))
        self.limit = abs(float(limit))
        self.enabled = bool(enabled)
        self.still_streak = max(0.0, float(still_streak))
        self._clock = clock or time.monotonic
        self._residual = 0.0
        self._still_since = None
        self._last = None

    @property
    def residual(self):
        return self._residual

    @property
    def tracking(self):
        return self.enabled and self._still_since is not None

    def reset(self):
        """Drop the tracked residual (the bias was re-estimated)."""

        self._residual = 0.0
        self._still_since = None
        self._last = None

    def observe(self, now, corrected_z, still, enabled=None):
        """Feed one sample; return the residual to subtract from now on.

        ``corrected_z`` is the rate after the frozen bias (and the *current*
        residual) have been removed.  A perfect estimate drives this to zero.
        """

        if enabled is not None:
            self.enabled = bool(enabled)
        if not self.enabled:
            self._residual = 0.0
            self._still_since = None
            self._last = None
            return 0.0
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
            'residual_z': self._residual,
            'limit': self.limit,
            'tracking': self.tracking,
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
            return ('IMU 去偏未就绪：请保持车辆静止并调用 '
                    '/imu_bias/calibrate（或检查 imu_bias_filter）')
        if not health.heartbeat_fresh:
            return 'IMU 去偏心跳已过期，请检查 imu_bias_filter'
        return '修正后的 /imu/data_ekf 已断流，请检查 imu_bias_filter'
