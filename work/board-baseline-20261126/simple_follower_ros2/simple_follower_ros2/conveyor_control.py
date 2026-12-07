"""Interlocked output control for the RDK X5 conveyor IO board."""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Callable
from math import hypot, isfinite
from threading import RLock

from simple_follower_ros2.conveyor_manual import (
    MANUAL_DEFAULT_SECONDS, MANUAL_MAX_SECONDS, MANUAL_MIN_SECONDS,
)


OUTPUT_COUNT = 8
DO_TASK_GREEN = 4
DO_TASK_RED = 5
DO_BACKWARD = 6
DO_FORWARD = 7
MAX_ACTIVE_OUTPUTS = OUTPUT_COUNT - 1

#: Manual conveyor operation states.  ``received`` is what the API returned a
#: 202 for; ``rejected``/``failed`` are verdicts only the control thread can
#: know, so the page must never treat the enqueue itself as success.
OPERATION_STATES = ('received', 'running', 'done', 'rejected', 'failed')
OPERATION_TERMINAL_STATES = frozenset(('done', 'rejected', 'failed'))
OPERATION_HISTORY = 12


class InterlockedOutputs:
    """Guard output writes and provide mutually exclusive conveyor motion."""

    def __init__(
        self,
        write_output: Callable[[int, bool], None],
        switch_dead_time_s: float = 0.1,
        sleep: Callable[[float], None] = time.sleep,
        outputs_permitted: Callable[[], bool] = lambda: False,
        work_permit: WorkPermit | None = None,
    ) -> None:
        if switch_dead_time_s < 0:
            raise ValueError("switch dead time must be non-negative")
        self._write_output = write_output
        self._switch_dead_time_s = switch_dead_time_s
        self._sleep = sleep
        self._outputs_permitted = outputs_permitted
        self._work_permit = work_permit
        self._lock = RLock()
        self.states = {channel: False for channel in range(OUTPUT_COUNT)}
        self._direction_off_at = {}

    def set_output(self, channel: int, enabled: bool) -> None:
        self._validate_channel(channel)
        with self._lock:
            if enabled and channel in (DO_BACKWARD, DO_FORWARD):
                self._require_work_permit()
            if enabled and not self._outputs_permitted():
                raise RuntimeError("chassis motion interlock is active")
            if self.states[channel] == enabled:
                return

            if enabled and channel in (DO_BACKWARD, DO_FORWARD):
                self._set_direction(channel)
                return

            if enabled and sum(self.states.values()) >= MAX_ACTIVE_OUTPUTS:
                raise RuntimeError("refusing to enable all 8 outputs at once")
            self._write(channel, enabled)

    def conveyor_backward(self) -> None:
        self.set_output(DO_BACKWARD, True)

    def conveyor_forward(self) -> None:
        self.set_output(DO_FORWARD, True)

    def conveyor_stop(self) -> None:
        with self._lock:
            self._turn_off_pair(DO_BACKWARD, DO_FORWARD)

    def all_off(self) -> None:
        with self._lock:
            first_error = None
            for channel in self.states:
                try:
                    self._write(channel, False)
                except Exception as exc:
                    if first_error is None:
                        first_error = exc
            if first_error is not None:
                raise first_error

    def enforce_permission(self) -> None:
        with self._lock:
            if (not self._outputs_permitted()
                    and any(self.states.values())):
                self.all_off()

    def _set_direction(self, channel: int) -> None:
        opposite = DO_FORWARD if channel == DO_BACKWARD else DO_BACKWARD
        if self.states[opposite]:
            self._write(opposite, False)
            self._sleep(self._switch_dead_time_s)
        elif opposite in self._direction_off_at:
            remaining = self._switch_dead_time_s - (
                time.monotonic() - self._direction_off_at[opposite])
            if remaining > 0:
                self._sleep(remaining)

        if sum(self.states.values()) >= MAX_ACTIVE_OUTPUTS:
            raise RuntimeError("refusing to enable all 8 outputs at once")
        self._write(channel, True)

    def _turn_off_pair(self, first: int, second: int) -> None:
        first_error = None
        for channel in (first, second):
            try:
                self._write(channel, False)
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error

    def _write(self, channel: int, enabled: bool) -> None:
        if enabled and not self._outputs_permitted():
            raise RuntimeError('chassis motion interlock is active')
        if enabled and channel in (DO_BACKWARD, DO_FORWARD):
            self._require_work_permit()
        self._write_output(channel, enabled)
        if not enabled and self.states[channel] and channel in (DO_BACKWARD, DO_FORWARD):
            self._direction_off_at[channel] = time.monotonic()
        self.states[channel] = enabled

    def _require_work_permit(self) -> None:
        """Block motion only; callers must already hold the interlock lock."""
        if self._work_permit is None:
            return
        granted, reason = self._work_permit.check(None)
        if not granted:
            raise RuntimeError(reason or "work permit is not granted")

    @staticmethod
    def _validate_channel(channel: int) -> None:
        if not isinstance(channel, int) or not 0 <= channel < OUTPUT_COUNT:
            raise ValueError(f"output channel must be 0..{OUTPUT_COUNT - 1}")


class ChassisMotionGuard:
    """Fail-closed gate driven by fresh odometry and velocity commands."""

    def __init__(
        self,
        odom_timeout_s: float = 0.5,
        stationary_dwell_s: float = 0.8,
        command_hold_s: float = 0.6,
        linear_threshold_mps: float = 0.01,
        angular_threshold_rps: float = 0.02,
        command_threshold: float = 0.001,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.odom_timeout_s = odom_timeout_s
        self.stationary_dwell_s = stationary_dwell_s
        self.command_hold_s = command_hold_s
        self.linear_threshold_mps = linear_threshold_mps
        self.angular_threshold_rps = angular_threshold_rps
        self.command_threshold = command_threshold
        self._clock = clock
        self._lock = RLock()
        self._last_odom_at = None
        self._stationary_since = None
        self._odom_moving = False
        self._odom_valid = False
        self._last_motion_command_at = None

    def observe_odometry(
        self, linear_x: float, linear_y: float, angular_z: float,
        now: float | None = None,
    ) -> None:
        now = self._clock() if now is None else now
        values = (linear_x, linear_y, angular_z)
        with self._lock:
            if (self._last_odom_at is not None
                    and now - self._last_odom_at > self.odom_timeout_s):
                self._stationary_since = None
            self._last_odom_at = now
            self._odom_valid = all(isfinite(value) for value in values)
            self._odom_moving = (
                not self._odom_valid
                or hypot(linear_x, linear_y) > self.linear_threshold_mps
                or abs(angular_z) > self.angular_threshold_rps
            )
            if self._odom_moving:
                self._stationary_since = None
            elif self._stationary_since is None:
                self._stationary_since = now

    def observe_command(
        self, linear_x: float, linear_y: float, angular_z: float,
        now: float | None = None,
    ) -> None:
        now = self._clock() if now is None else now
        values = (linear_x, linear_y, angular_z)
        with self._lock:
            if (not all(isfinite(value) for value in values)
                    or max(abs(value) for value in values)
                    > self.command_threshold):
                self._last_motion_command_at = now
                self._stationary_since = None

    def blocked_reason(self, now: float | None = None) -> str | None:
        now = self._clock() if now is None else now
        with self._lock:
            if self._last_odom_at is None:
                return "waiting for /odom"
            if now - self._last_odom_at > self.odom_timeout_s:
                return "stale /odom"
            if not self._odom_valid:
                return "invalid /odom"
            if self._odom_moving:
                return "chassis moving"
            if (self._stationary_since is None
                    or now - self._stationary_since < self.stationary_dwell_s):
                return "waiting for stationary dwell"
            command_recent = (
                self._last_motion_command_at is not None
                and now - self._last_motion_command_at < self.command_hold_s
            )
            if command_recent:
                return "recent non-zero /cmd_vel"
            return None

    def permitted(self) -> bool:
        return self.blocked_reason() is None


DOCKING_COMPLETED_STAGE = "docking_completed"
EXPIRED_PERMIT_REASON = "作业许可已过期"


class WorkPermit:
    """Time-limited permission to run the vehicle conveyor after docking.

    A permit is a higher-level gate above the conveyor IO interlock: a
    stationary chassis with fresh odometry is not by itself permission to run
    the conveyor. Only a completed docking task (``stage ==
    'docking_completed'``) grants a permit. Permits expire after ``ttl_s`` on
    the injected monotonic clock; waiting or cancellation revokes them. The
    class is thread-safe.
    """

    def __init__(
        self,
        ttl_s: float = 60.0,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if ttl_s <= 0:
            raise ValueError("work permit ttl must be positive")
        self._ttl_s = float(ttl_s)
        self._clock = clock
        self._lock = RLock()
        self._granted = False
        self._task_id: str | None = None
        self._stage: str | None = None
        self._granted_at: float | None = None
        self._revoke_reason = ""
        self._active_ttl_s = self._ttl_s

    def grant(self, task_id: str, stage: str) -> bool:
        """Grant a permit only for a completed docking task."""
        with self._lock:
            if stage != DOCKING_COMPLETED_STAGE:
                return False
            if not isinstance(task_id, str) or not task_id.strip():
                return False
            self._granted = True
            self._task_id = task_id
            self._stage = stage
            self._granted_at = self._clock()
            self._active_ttl_s = self._ttl_s
            self._revoke_reason = ""
            return True

    def grant_manual(self, task_id: str, ttl_s: float = MANUAL_DEFAULT_SECONDS) -> bool:
        """Grant a timed operator run after the caller's safety checks."""
        if (isinstance(ttl_s, bool) or not isinstance(ttl_s, (int, float))
                or not MANUAL_MIN_SECONDS <= ttl_s <= MANUAL_MAX_SECONDS):
            return False
        if not isinstance(task_id, str) or not task_id.strip():
            return False
        with self._lock:
            self._granted = True
            self._task_id = task_id
            self._stage = 'manual_conveyor'
            self._granted_at = self._clock()
            self._active_ttl_s = float(ttl_s)
            self._revoke_reason = ''
            return True

    def revoke(self, reason: str = "") -> None:
        """Clear any permit; idempotent and remembers the last reason."""
        with self._lock:
            self._clear()
            self._revoke_reason = reason

    def check(self, task_id: str | None = None) -> tuple[bool, str]:
        """Return whether a permit is usable, with a Chinese refusal reason."""
        with self._lock:
            self._expire_if_needed(self._clock())
            if not self._granted:
                return False, self._denied_reason()
            if task_id is not None and task_id != self._task_id:
                return False, f"作业许可不属于任务 {task_id}"
            return True, ""

    def snapshot(self) -> dict:
        """Describe the current permit for display and logging."""
        with self._lock:
            now = self._clock()
            self._expire_if_needed(now)
            expires_in_s = 0.0
            if self._granted and self._granted_at is not None:
                expires_in_s = max(0.0, self._active_ttl_s - (now - self._granted_at))
            return {
                "granted": self._granted,
                "task_id": self._task_id,
                "stage": self._stage,
                "expires_in_s": expires_in_s,
                "revoke_reason": self._revoke_reason,
            }

    def _expire_if_needed(self, now: float) -> None:
        if not self._granted or self._granted_at is None:
            return
        if now - self._granted_at >= self._active_ttl_s:
            self._clear()
            self._revoke_reason = EXPIRED_PERMIT_REASON

    def _clear(self) -> None:
        self._granted = False
        self._task_id = None
        self._stage = None
        self._granted_at = None
        self._active_ttl_s = self._ttl_s

    def _denied_reason(self) -> str:
        if self._revoke_reason == EXPIRED_PERMIT_REASON:
            return EXPIRED_PERMIT_REASON
        if self._revoke_reason:
            return f"作业许可已撤销：{self._revoke_reason}"
        return "尚未获得整车作业许可"


class ConveyorOperationLog:
    """Bounded, thread-safe verdicts for recent manual conveyor requests.

    Enqueuing a manual pulse is not the same as running it: the control thread
    may still refuse it (busy vehicle, failed interlock, GPIO fault) one tick
    later.  Those verdicts are recorded against the ``operation_id`` the HTTP
    layer already returned, so the page can report "rejected because ..."
    instead of showing the 202 as if the belt had moved.

    The log is written by the control thread and read by the HTTP/status path,
    so every access takes the same lock.  Ages are computed on the injected
    clock at snapshot time; records never carry a wall-clock timestamp that
    could disagree with the page's clock.
    """

    def __init__(self, limit: int = OPERATION_HISTORY,
                 clock: Callable[[], float] = time.monotonic) -> None:
        if isinstance(limit, bool) or not isinstance(limit, int) or limit <= 0:
            raise ValueError("operation log limit must be a positive integer")
        self._limit = limit
        self._clock = clock
        self._lock = RLock()
        self._records = deque()
        self._by_id = {}
        self._seq = 0

    def note(self, operation_id, action, state, message="", seconds=None):
        """Record/advance one operation; later updates never reopen a verdict."""

        if state not in OPERATION_STATES:
            raise ValueError(f'unknown conveyor operation state: {state}')
        if not isinstance(operation_id, str) or not operation_id:
            return None
        with self._lock:
            now = self._clock()
            record = self._by_id.get(operation_id)
            if record is None:
                if action not in ('forward', 'backward', 'stop'):
                    action = str(action)
                self._seq += 1
                record = {
                    'operation_id': operation_id,
                    'action': action,
                    'seconds': (None if seconds is None
                                else round(float(seconds), 3)),
                    'state': 'received',
                    'message': '',
                    'seq': self._seq,
                    'created_at': now,
                    'updated_at': now,
                }
                self._records.append(record)
                self._by_id[operation_id] = record
                self._prune()
            if record['state'] not in OPERATION_TERMINAL_STATES:
                record['state'] = state
                record['message'] = str(message or '')
                if seconds is not None:
                    record['seconds'] = round(float(seconds), 3)
                record['updated_at'] = now
            return self._copy(record, now)

    def get(self, operation_id):
        with self._lock:
            record = self._by_id.get(operation_id)
            return None if record is None else self._copy(record, self._clock())

    def latest(self):
        with self._lock:
            if not self._records:
                return None
            return self._copy(self._records[-1], self._clock())

    def snapshot(self, limit=None):
        """Newest-first records for the status snapshot."""

        with self._lock:
            now = self._clock()
            count = self._limit if limit is None else max(0, int(limit))
            records = list(self._records)[-count:] if count else []
            return [self._copy(record, now) for record in reversed(records)]

    def clear(self):
        with self._lock:
            self._records.clear()
            self._by_id.clear()

    def _prune(self):
        while len(self._records) > self._limit:
            evicted = self._records.popleft()
            if self._by_id.get(evicted['operation_id']) is evicted:
                self._by_id.pop(evicted['operation_id'], None)

    def _copy(self, record, now):
        return {
            'operation_id': record['operation_id'],
            'action': record['action'],
            'seconds': record['seconds'],
            'state': record['state'],
            'message': record['message'],
            'seq': record['seq'],
            'age_s': round(max(0.0, now - record['updated_at']), 3),
        }
