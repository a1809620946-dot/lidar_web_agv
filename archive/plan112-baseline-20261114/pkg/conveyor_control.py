"""Interlocked output control for the RDK X5 conveyor IO board."""

from __future__ import annotations

import time
from collections.abc import Callable
from math import hypot, isfinite
from threading import RLock


OUTPUT_COUNT = 8
DO_BACKWARD = 4
DO_FORWARD = 5
MAX_ACTIVE_OUTPUTS = OUTPUT_COUNT - 1


class InterlockedOutputs:
    """Guard output writes and provide mutually exclusive conveyor motion."""

    def __init__(
        self,
        write_output: Callable[[int, bool], None],
        switch_dead_time_s: float = 0.1,
        sleep: Callable[[float], None] = time.sleep,
        outputs_permitted: Callable[[], bool] = lambda: False,
    ) -> None:
        if switch_dead_time_s < 0:
            raise ValueError("switch dead time must be non-negative")
        self._write_output = write_output
        self._switch_dead_time_s = switch_dead_time_s
        self._sleep = sleep
        self._outputs_permitted = outputs_permitted
        self._lock = RLock()
        self.states = {channel: False for channel in range(OUTPUT_COUNT)}

    def set_output(self, channel: int, enabled: bool) -> None:
        self._validate_channel(channel)
        with self._lock:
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
        self._write_output(channel, enabled)
        self.states[channel] = enabled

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
    ) -> None:
        self.odom_timeout_s = odom_timeout_s
        self.stationary_dwell_s = stationary_dwell_s
        self.command_hold_s = command_hold_s
        self.linear_threshold_mps = linear_threshold_mps
        self.angular_threshold_rps = angular_threshold_rps
        self.command_threshold = command_threshold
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
        now = time.monotonic() if now is None else now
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
        now = time.monotonic() if now is None else now
        values = (linear_x, linear_y, angular_z)
        with self._lock:
            if (not all(isfinite(value) for value in values)
                    or max(abs(value) for value in values)
                    > self.command_threshold):
                self._last_motion_command_at = now
                self._stationary_since = None

    def blocked_reason(self, now: float | None = None) -> str | None:
        now = time.monotonic() if now is None else now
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
