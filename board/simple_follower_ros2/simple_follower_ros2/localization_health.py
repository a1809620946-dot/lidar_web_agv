"""Pure localization-health model for the S100 V2.1 localization work.

The module deliberately has **no ROS dependency**.  The controller builds an
immutable observation from the values it actually used for control and asks one
question: is this localization session healthy right now?  The same verdict is
used by the readiness card, the PREPARING window and the running route, so the
three checks cannot disagree (plan section 5.1).

Three ages are kept apart because they fail differently::

    source_age        = ros_now - message_stamp        # the data may be old
    callback_silence  = mono_now - last_callback_mono  # the publisher stopped
    progress_silence  = mono_now - last_new_stamp_mono # it repeats one stamp

Repeated frames must never refresh ``progress_silence``: a publisher that
replays an old transform at 100 Hz is still stale.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import time


# Error codes are part of the API: the Web page, mission rows and logs use the
# same strings, so a code must never be renamed silently.
OK = 'OK'
TF_UNAVAILABLE = 'TF_UNAVAILABLE'
TF_STALE = 'TF_STALE'
TF_FUTURE = 'TF_FUTURE'
TF_NO_PROGRESS = 'TF_NO_PROGRESS'
TF_INVALID_POSE = 'TF_INVALID_POSE'
EDGE_STALE = 'EDGE_STALE'
EDGE_MISSING = 'EDGE_MISSING'
CLOCK_JUMP = 'CLOCK_JUMP'
SESSION_INVALID = 'SESSION_INVALID'
UNKNOWN = 'UNKNOWN'          # not enough evidence yet (startup)


@dataclass(frozen=True)
class Thresholds:
    """All limits in one place, with units, so a value is never guessed.

    ``combined_*`` reproduce the historical ``-0.25s <= age <= 0.75s`` window
    used by ``_spin_route``; they are a fault boundary, not a performance
    target.  ``amcl_future_tolerance`` mirrors AMCL's ``transform_tolerance``:
    AMCL stamps ``map->odom`` in the future on purpose, so the raw
    ``source_age`` of that edge is negative by design.
    """

    combined_min_age: float = -0.25
    combined_max_age: float = 1.0
    edge_max_silence: float = 1.0
    progress_max_silence: float = 1.0
    amcl_future_tolerance: float = 1.0
    clock_jump_limit: float = 0.10
    snapshot_max_age: float = 0.5
    prepare_min_new_stamps: int = 5

    def as_dict(self):
        return {
            'combined_min_age_s': self.combined_min_age,
            'combined_max_age_s': self.combined_max_age,
            'edge_max_silence_s': self.edge_max_silence,
            'progress_max_silence_s': self.progress_max_silence,
            'amcl_future_tolerance_s': self.amcl_future_tolerance,
            'clock_jump_limit_s': self.clock_jump_limit,
            'snapshot_max_age_s': self.snapshot_max_age,
            'prepare_min_new_stamps': self.prepare_min_new_stamps,
        }


@dataclass
class EdgeState:
    """Latest observation of one TF edge.

    ``count`` counts callbacks, ``new`` counts accepted new stamps.  The
    counters make "the node is alive but only replaying" visible instead of
    looking identical to a healthy stream.
    """

    frame_id: str
    child_frame_id: str
    stamp: float | None = None
    recv_mono: float | None = None
    first_mono: float | None = None
    count: int = 0
    new: int = 0
    duplicate: int = 0
    backward: int = 0
    invalid: int = 0
    last_new_mono: float | None = None
    source: str = ''

    def key(self):
        return f'{self.frame_id}->{self.child_frame_id}'

    def silence(self, now_mono):
        if self.recv_mono is None:
            return float('inf')
        return max(0.0, now_mono - self.recv_mono)

    def progress_silence(self, now_mono):
        if self.last_new_mono is None:
            return float('inf')
        return max(0.0, now_mono - self.last_new_mono)

    def as_dict(self):
        return {
            'edge': self.key(),
            'stamp': _round(self.stamp),
            'source': self.source or None,
            'count': self.count,
            'new': self.new,
            'duplicate': self.duplicate,
            'backward': self.backward,
            'invalid': self.invalid,
        }


@dataclass(frozen=True)
class HealthResult:
    healthy: bool
    code: str
    detail: str
    observed_at_mono: float
    observed_at_ros: float
    session: str
    metrics: dict = field(default_factory=dict)

    def as_dict(self):
        return {
            'healthy': self.healthy,
            'code': self.code,
            'detail': self.detail,
            'observed_at_mono': _round(self.observed_at_mono),
            'observed_at_ros': _round(self.observed_at_ros),
            'session': self.session,
            'metrics': self.metrics,
        }


def _round(value):
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return round(number, 4) if math.isfinite(number) else None


def stamp_to_seconds(value):
    """Normalise a ROS time (message, nanoseconds, or seconds) to seconds.

    Accepting all three shapes prevents the class of bug found on 2026-11-02,
    where a ``builtin_interfaces/Time`` message turned into ``NaN`` through
    ``float()`` and every lookup was reported as "no valid timestamp".
    """

    if value is None:
        return None
    for attribute in ('sec', 'nanosec'):
        if hasattr(value, attribute):
            try:
                return (float(getattr(value, 'sec'))
                        + float(getattr(value, 'nanosec')) / 1e9)
            except (TypeError, ValueError):
                return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if number > 1e12:          # nanoseconds
        return number / 1e9
    return number


def pose_is_finite(pose):
    """``pose`` is ``(x, y, yaw)`` or ``None``."""

    if pose is None:
        return False
    try:
        values = [float(item) for item in pose]
    except (TypeError, ValueError):
        return False
    return len(values) == 3 and all(math.isfinite(item) for item in values)


def classify_tf_error(text):
    """Map a tf2 exception string onto a stable code.

    tf2 messages are human prose; matching them is the only information the
    public API exposes, so the mapping is kept in one place and tested.
    """

    lowered = str(text or '').lower()
    if not lowered:
        return TF_UNAVAILABLE
    if 'extrapolation into the future' in lowered:
        return TF_FUTURE
    if 'does not exist' in lowered or 'does not contain' in lowered:
        return TF_UNAVAILABLE
    if 'frame' in lowered and 'not' in lowered:
        return TF_UNAVAILABLE
    if 'timeout' in lowered or 'timed out' in lowered:
        return TF_STALE
    return TF_UNAVAILABLE


def fresh(now_mono, last_mono, limit):
    """Return ``(is_fresh, age)`` for a callback or progress timestamp."""

    if last_mono is None or last_mono <= 0.0:
        return False, float('inf')
    age = max(0.0, now_mono - last_mono)
    return age <= limit, age


class LocalizationTracker:
    """Collect the observations of one localization session and judge it.

    Only the control thread mutates a tracker.  ``evaluate`` is therefore free
    of locks; the snapshot handed to the Web backend is a plain dict copy.
    """

    def __init__(self, thresholds=None, session='', required_edges=(),
                 clock=None):
        self.thresholds = thresholds or Thresholds()
        self.session = str(session or '')
        self.required_edges = tuple(required_edges)
        self._clock = clock or time.monotonic
        self.edges = {}
        for frame_id, child_frame_id in self.required_edges:
            self.edges[(frame_id, child_frame_id)] = EdgeState(
                frame_id=frame_id, child_frame_id=child_frame_id)
        self._stamps = deque(maxlen=128)
        self._combined_stamp = None
        self._combined_mono = None
        self._combined_pose = None
        self._combined_ok = None
        self._combined_error = ''
        self._combined_code = UNKNOWN
        self._last_new_stamp_mono = None
        self._last_query_mono = None
        self._last_lookup_s = 0.0
        self._query_count = 0
        self._query_errors = 0
        self._timeout_count = 0
        self._offset = None
        self._offset_delta = 0.0
        self._jump_detected = False
        self._last_result = None

    # -- ingestion -----------------------------------------------------
    def on_edge(self, frame_id, child_frame_id, stamp, recv_mono, source=''):
        """Record one TF callback for a required edge.

        Returns ``'new'``, ``'duplicate'``, ``'backward'``, ``'invalid'`` or
        ``None`` when the edge is not one of the required ones.
        """

        key = (frame_id, child_frame_id)
        edge = self.edges.get(key)
        if edge is None:
            return None
        edge.count += 1
        edge.recv_mono = float(recv_mono)
        if edge.first_mono is None:
            edge.first_mono = float(recv_mono)
        if source:
            edge.source = str(source)
        try:
            stamp = float(stamp)
        except (TypeError, ValueError):
            edge.invalid += 1
            return 'invalid'
        if not math.isfinite(stamp) or stamp <= 0.0:
            edge.invalid += 1
            return 'invalid'
        previous = edge.stamp
        if previous is not None:
            # A tiny tolerance absorbs float -> int nanosecond formatting
            # without letting a real replay count as progress.
            if abs(stamp - previous) <= 1e-9:
                edge.duplicate += 1
                return 'duplicate'
            if stamp < previous:
                edge.backward += 1
                # A backward stamp is either a dropped/duplicated DDS sample or
                # a real session change; either way it must not count as
                # progress, and the newer value is kept for age computation.
                return 'backward'
        edge.stamp = stamp
        edge.new += 1
        edge.last_new_mono = float(recv_mono)
        return 'new'

    def on_query(self, now_ros, now_mono, stamp=None, pose=None, ok=True,
                 error='', elapsed=0.0):
        """Record the *same* lookup the controller uses for control."""

        self._query_count += 1
        self._last_query_mono = float(now_mono)
        self._last_lookup_s = float(elapsed)
        self._combined_ok = bool(ok)
        self._combined_pose = tuple(float(item) for item in pose) if ok and pose else None
        if not ok:
            self._query_errors += 1
            self._combined_error = str(error or '')
            self._combined_code = classify_tf_error(self._combined_error)
            if self._combined_code == TF_STALE:
                self._timeout_count += 1
            return
        self._combined_error = ''
        self._combined_code = OK
        stamp_value = stamp_to_seconds(stamp)
        if stamp_value is None:
            stamp_value = float('nan')
        previous = self._combined_stamp
        self._combined_stamp = stamp_value
        self._combined_mono = float(now_mono)
        if math.isfinite(stamp_value) and stamp_value > 0.0:
            self._note_new_stamp(now_mono, stamp_value, previous)

    def _note_new_stamp(self, now_mono, stamp, previous=None):
        if previous is None or stamp > previous + 1e-9:
            self._last_new_stamp_mono = float(now_mono)
        self._stamps.append((float(now_mono), float(stamp)))

    def note_session(self, session):
        if str(session) != self.session:
            self.session = str(session)
            self._reset_progress()

    def _reset_progress(self):
        self._combined_stamp = None
        self._combined_pose = None
        self._combined_ok = None
        self._last_new_stamp_mono = None
        self._offset = None
        self._jump_detected = False

    # -- evaluation ----------------------------------------------------
    def evaluate(self, now_ros, now_mono):
        now_ros = float(now_ros)
        now_mono = float(now_mono)
        thresholds = self.thresholds
        metrics = {
            'combined_age_s': None,
            'combined_ok': self._combined_ok,
            'lookup_ms': round(self._last_lookup_s * 1000.0, 3),
            'query_errors': self._query_errors,
            'query_count': self._query_count,
            'progress_silence_s': None,
            'clock_delta_s': None,
            'clock_jump': False,
            'edges': {edge.key(): edge.as_dict()
                      for edge in self.edges.values()},
        }
        # Report the stall metric even when the age check is what fires first:
        # the evidence package must show both, and a later change to the age
        # window must not be able to hide it.
        if self._last_new_stamp_mono is not None:
            metrics['progress_silence_s'] = round(
                max(0.0, now_mono - self._last_new_stamp_mono), 4)

        # Clock: ROS now must advance with the monotonic clock.  The first
        # sample only establishes the baseline; a later sample that moves by
        # more than the limit means the wall clock was stepped (NTP/chrony) and
        # every age computed from timestamps is invalid until re-validated.
        offset = now_ros - now_mono
        if self._offset is None:
            self._offset = offset
        else:
            delta = offset - self._offset
            metrics['clock_delta_s'] = round(delta, 4)
            if abs(delta) > thresholds.clock_jump_limit:
                self._jump_detected = True
                self._offset_delta = delta
                self._offset = offset
        metrics['clock_jump'] = bool(self._jump_detected)
        if self._jump_detected:
            self._jump_detected = False
            return self._result(
                False, CLOCK_JUMP,
                f'ROS 时钟跳变 {self._offset_delta:+.3f}s，定位会话已失效',
                now_ros, now_mono, metrics)

        # Combined chain must have produced at least one successful lookup.
        if self._combined_ok is None:
            return self._result(
                False, UNKNOWN, '尚未取得定位链，等待 map→base_footprint',
                now_ros, now_mono, metrics)
        if not self._combined_ok:
            return self._result(
                False, self._combined_code,
                f'定位查询失败: {self._combined_error}',
                now_ros, now_mono, metrics)

        if not pose_is_finite(self._combined_pose):
            return self._result(
                False, TF_INVALID_POSE, '定位位姿非有限值',
                now_ros, now_mono, metrics)

        stamp = self._combined_stamp
        if stamp is None or not math.isfinite(stamp) or stamp <= 0.0:
            return self._result(
                False, TF_UNAVAILABLE, '组合 TF 没有有效时间戳',
                now_ros, now_mono, metrics)

        age = now_ros - stamp
        metrics['combined_age_s'] = round(age, 4)
        if age > thresholds.combined_max_age:
            return self._result(
                False, TF_STALE,
                f'定位时间戳过期 {age:.3f}s（上限 {thresholds.combined_max_age:.2f}s）',
                now_ros, now_mono, metrics)
        if age < thresholds.combined_min_age:
            return self._result(
                False, TF_FUTURE,
                f'定位时间戳在未来 {-age:.3f}s（下限 {thresholds.combined_min_age:.2f}s）',
                now_ros, now_mono, metrics)

        if self._last_new_stamp_mono is None:
            return self._result(
                False, TF_NO_PROGRESS, '尚未收到有效的新定位时间戳',
                now_ros, now_mono, metrics)
        progress = now_mono - self._last_new_stamp_mono
        metrics['progress_silence_s'] = round(progress, 4)
        if progress > thresholds.progress_max_silence:
            return self._result(
                False, TF_NO_PROGRESS,
                f'{progress:.3f}s 没有新的定位时间戳（疑似重复旧帧）',
                now_ros, now_mono, metrics)

        # Dynamic edges: a node can keep the combined chain alive through
        # interpolation while one publisher has already stopped.
        for edge in self.edges.values():
            if edge.recv_mono is None:
                return self._result(
                    False, EDGE_MISSING, f'{edge.key()} 从未收到',
                    now_ros, now_mono, metrics)
            silence = edge.silence(now_mono)
            if silence > thresholds.edge_max_silence:
                return self._result(
                    False, EDGE_STALE,
                    f'{edge.key()} {silence:.3f}s 未更新（上限 '
                    f'{thresholds.edge_max_silence:.2f}s）',
                    now_ros, now_mono, metrics)

        return self._result(True, OK, '定位正常', now_ros, now_mono, metrics)

    def _result(self, healthy, code, detail, now_ros, now_mono, metrics):
        result = HealthResult(
            healthy=bool(healthy), code=code, detail=detail,
            observed_at_mono=now_mono, observed_at_ros=now_ros,
            session=self.session, metrics=metrics)
        self._last_result = result
        return result

    # -- preparation window --------------------------------------------
    def distinct_stamps_since(self, since_mono):
        """Count distinct combined stamps accepted at/after ``since_mono``.

        Re-querying the same frame must not accumulate: the PREPARING window
        needs several *different* stamps to prove the chain is progressing.
        """

        seen = set()
        for mono, stamp in self._stamps:
            if mono >= since_mono:
                seen.add(round(stamp, 6))
        return len(seen)

    # -- reporting -----------------------------------------------------
    @property
    def last_result(self):
        return self._last_result

    def snapshot(self):
        """Cheap dict for the status payload and the trace."""

        result = self._last_result
        edges = {edge.key(): edge.as_dict() for edge in self.edges.values()}
        return {
            'map_pose': self._combined_pose if self._combined_ok else None,
            'pose_query_mono': self._last_query_mono,
            'healthy': None if result is None else result.healthy,
            'code': UNKNOWN if result is None else result.code,
            'detail': '' if result is None else result.detail,
            'session': self.session,
            'combined_age_s': (
                None if result is None else result.metrics.get('combined_age_s')),
            'progress_silence_s': (
                None if result is None
                else result.metrics.get('progress_silence_s')),
            'lookup_ms': round(self._last_lookup_s * 1000.0, 3),
            'query_errors': self._query_errors,
            'query_count': self._query_count,
            'edges': edges,
        }
