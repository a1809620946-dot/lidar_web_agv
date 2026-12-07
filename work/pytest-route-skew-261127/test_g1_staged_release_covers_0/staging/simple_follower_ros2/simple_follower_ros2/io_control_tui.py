#!/usr/bin/env python3
"""Keyboard TUI for the RDK X5 8-channel 24 V digital output board."""

from __future__ import annotations

import argparse
import signal
from dataclasses import dataclass
from threading import Event, Thread
from typing import Protocol

from simple_follower_ros2.conveyor_control import (
    ChassisMotionGuard, DO_BACKWARD, DO_FORWARD, DO_TASK_GREEN, DO_TASK_RED,
    InterlockedOutputs,
)


@dataclass(frozen=True)
class OutputChannel:
    channel: int
    board_pin: int
    connector: str
    connector_pin: int
    led: str
    role: str = ""


OUTPUTS = (
    OutputChannel(0, 15, "X2", 2, "D5"),
    OutputChannel(1, 19, "X2", 4, "D6"),
    OutputChannel(2, 21, "X2", 6, "D7"),
    OutputChannel(3, 23, "X2", 8, "D8"),
    OutputChannel(DO_TASK_GREEN, 35, "X1", 2, "D1", "green lamp"),
    OutputChannel(DO_TASK_RED, 37, "X1", 4, "D2", "red lamp"),
    OutputChannel(DO_BACKWARD, 40, "X1", 6, "D3", "conveyor reverse"),
    OutputChannel(DO_FORWARD, 38, "X1", 8, "D4", "conveyor forward"),
)


class OutputBackend(Protocol):
    def write_output(self, channel: int, enabled: bool) -> None: ...

    def close(self) -> None: ...


class HobotGPIOBackend:
    """Translate logical ON/OFF to the board's active-low GPIO outputs."""

    def __init__(self) -> None:
        try:
            import Hobot.GPIO as GPIO
        except ImportError as exc:
            raise RuntimeError(
                "Hobot.GPIO is unavailable; run this on the RDK X5 board "
                "or use --dry-run."
            ) from exc

        self._gpio = GPIO
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        try:
            for item in OUTPUTS:
                GPIO.setup(item.board_pin, GPIO.OUT, initial=GPIO.HIGH)
        except Exception:
            try:
                self.all_off()
            except Exception:
                pass
            GPIO.cleanup()
            raise

    def write_output(self, channel: int, enabled: bool) -> None:
        item = self._channel(channel)
        level = self._gpio.LOW if enabled else self._gpio.HIGH
        self._gpio.output(item.board_pin, level)

    def all_off(self) -> None:
        first_error = None
        for item in OUTPUTS:
            try:
                self._gpio.output(item.board_pin, self._gpio.HIGH)
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error

    def close(self) -> None:
        try:
            self.all_off()
        finally:
            self._gpio.cleanup()

    @staticmethod
    def _channel(channel: int) -> OutputChannel:
        if not 0 <= channel < len(OUTPUTS):
            raise ValueError(f"output channel must be 0..{len(OUTPUTS) - 1}")
        return OUTPUTS[channel]


class DryRunBackend:
    def write_output(self, channel: int, enabled: bool) -> None:
        pass

    def close(self) -> None:
        pass


class RosMotionMonitor:
    def __init__(
        self,
        guard: ChassisMotionGuard,
        outputs: InterlockedOutputs,
        health_callback,
    ) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self._rclpy = rclpy
        self.guard = guard
        self.outputs = outputs
        self.health_callback = health_callback
        self.last_fault = ""
        self.healthy = False
        self._stop = Event()
        self.node = Node("conveyor_io_motion_interlock")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self._subscriptions = (
            self.node.create_subscription(
                Odometry, "/odom", self._on_odometry, qos
            ),
            self.node.create_subscription(
                Twist, "/cmd_vel", self._on_command, qos
            ),
        )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = Thread(
            target=self._spin,
            name="conveyor-motion-monitor",
            daemon=True,
        )
        self.thread.start()
        self.watchdog = Thread(
            target=self._watch,
            name="conveyor-io-watchdog",
            daemon=True,
        )
        self.watchdog.start()

    def _spin(self) -> None:
        self.healthy = True
        self.health_callback(True)
        try:
            self.executor.spin()
        except Exception as exc:
            self.last_fault = f"ROS monitor failed: {exc}"
        finally:
            self.healthy = False
            self.health_callback(False)
            self.enforce()

    def _watch(self) -> None:
        while not self._stop.wait(0.05):
            self.enforce()

    def _on_odometry(self, message) -> None:
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1000000000 + stamp.nanosec
        age_s = (self.node.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns <= 0 or age_s > 0.5 or age_s < -0.1:
            self.guard.observe_odometry(float("nan"), 0.0, 0.0)
            self.enforce()
            return
        twist = message.twist.twist
        self.guard.observe_odometry(
            twist.linear.x,
            twist.linear.y,
            twist.angular.z,
        )
        self.enforce()

    def _on_command(self, message) -> None:
        self.guard.observe_command(
            message.linear.x,
            message.linear.y,
            message.angular.z,
        )
        self.enforce()

    def enforce(self) -> None:
        reason = self.guard.blocked_reason()
        if self.healthy and reason is None:
            return
        try:
            self.outputs.enforce_permission()
        except Exception as exc:
            self.healthy = False
            self.health_callback(False)
            self.last_fault = f"IO shutdown failed: {exc}"

    def status(self) -> tuple[str | None, str]:
        reason = self.guard.blocked_reason()
        if not self.healthy:
            reason = "ROS monitor unavailable or IO fault"
        return reason, self.last_fault

    def close(self) -> None:
        self.healthy = False
        self.health_callback(False)
        self.enforce()
        self._stop.set()
        self.executor.shutdown(timeout_sec=2.0)
        self.thread.join(timeout=2.0)
        self.watchdog.join(timeout=2.0)
        self.node.destroy_node()


def _draw(
    stdscr,
    outputs: InterlockedOutputs,
    monitor: RosMotionMonitor,
    message: str = "",
    map_test: bool = False,
) -> None:
    import curses

    stdscr.erase()
    height, width = stdscr.getmaxyx()

    def line(row: int, value: str, attr: int = curses.A_NORMAL) -> None:
        if 0 <= row < height and width > 1:
            try:
                stdscr.addnstr(row, 0, value, width - 1, attr)
            except curses.error:
                pass

    line(0, "RDK X5 24V IO board - digital outputs", curses.A_BOLD)
    line(1, "ON = DO outputs +24V; OFF = output disconnected")
    line(2, "")
    for index, item in enumerate(OUTPUTS):
        enabled = outputs.states[item.channel]
        state = "ON " if enabled else "OFF"
        role = f"  {item.role}" if item.role and not map_test else ""
        label = (
            f"  {item.channel + 1}. DO{item.channel}  {state}   "
            f"{item.connector}-Pin{item.connector_pin}  {item.led}  "
            f"(RDK BOARD pin {item.board_pin}){role}"
        )
        attr = curses.A_REVERSE if enabled else curses.A_NORMAL
        line(3 + index, label, attr)

    line(12, "")
    if map_test:
        line(13, "1-8: select    Enter: toggle    X: all OFF    Q: quit")
    else:
        line(13, "1-8: toggle    X: all OFF    Q: quit")
    if message:
        line(15, message, curses.A_BOLD)
    blocked, fault = monitor.status()
    state = f"LOCKED: {blocked}" if blocked else "STOPPED: IO control enabled"
    line(16, f"Chassis interlock: {state}", curses.A_BOLD)
    if fault:
        line(17, fault, curses.A_BOLD)
    if map_test:
        line(18, "IO mapping test: one output at a time.")
    else:
        line(18, f"DO{DO_BACKWARD}/DO{DO_FORWARD}: conveyor (interlocked).")
    limit = "" if map_test else " Max 7 ON."
    line(19, "Moving chassis locks all outputs." + limit)
    line(20, "DO3 / D8 may turn on during boot until GPIO initialization.")
    stdscr.refresh()


def _run_tui(
    stdscr,
    outputs: InterlockedOutputs,
    monitor: RosMotionMonitor,
    map_test: bool = False,
) -> None:
    import curses

    curses.curs_set(0)
    stdscr.keypad(True)
    stdscr.timeout(100)
    message = "All outputs initialized OFF."
    selected = None
    while True:
        monitor.enforce()
        _draw(stdscr, outputs, monitor, message, map_test)
        if not map_test:
            message = ""
        key = stdscr.getch()
        if key in (ord("q"), ord("Q"), 27):
            return
        if key in (ord("x"), ord("X")):
            outputs.all_off()
            selected = None
            message = "All outputs OFF."
        elif map_test:
            if ord("1") <= key <= ord("8"):
                selected = key - ord("1")
                message = f"DO{selected} selected. Press Enter to toggle."
            elif selected is not None and key in (
                ord("\n"), ord("\r"), curses.KEY_ENTER
            ):
                channel = selected
                selected = None
                enable = not outputs.states[channel]
                if enable and any(outputs.states.values()):
                    message = "Press X to turn off the active output before switching."
                    continue
                try:
                    outputs.set_output(channel, enable)
                    state = "ON" if outputs.states[channel] else "OFF"
                    message = f"DO{channel} is {state}."
                except RuntimeError as exc:
                    message = str(exc)
        elif ord("1") <= key <= ord("8"):
            channel = key - ord("1")
            try:
                outputs.set_output(channel, not outputs.states[channel])
                state = "ON" if outputs.states[channel] else "OFF"
                message = f"DO{channel} is {state}."
            except RuntimeError as exc:
                message = str(exc)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="show the TUI without importing or changing hardware GPIO",
    )
    parser.add_argument(
        "--map-test",
        action="store_true",
        help="select and manually toggle one DO at a time to verify wiring",
    )
    args = parser.parse_args()

    def on_exit_signal(signum, _frame):
        raise SystemExit(f"received signal {signum}; shutting outputs down")

    for signum in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, on_exit_signal)

    owner_lock = None
    if not args.dry_run:
        import fcntl
        import os

        lock_path = "/run/lock/s100-conveyor-io.lock"
        flags = os.O_RDWR | os.O_NOFOLLOW
        # Linux rejects O_CREAT on another user's file in sticky /run/lock.
        try:
            descriptor = os.open(lock_path, flags)
        except FileNotFoundError:
            try:
                descriptor = os.open(
                    lock_path, flags | os.O_CREAT | os.O_EXCL, 0o600
                )
            except FileExistsError:
                descriptor = os.open(lock_path, flags)
            else:
                if os.geteuid() == 0 and "SUDO_UID" in os.environ:
                    os.fchown(
                        descriptor, int(os.environ["SUDO_UID"]),
                        int(os.environ["SUDO_GID"])
                    )
        owner_lock = os.fdopen(descriptor, "w")
        try:
            fcntl.flock(owner_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            owner_lock.close()
            raise SystemExit("another IO controller owns the GPIO lock")

    import rclpy

    rclpy.init(args=None)
    backend = None
    outputs = None
    monitor = None
    try:
        if args.dry_run:
            backend: OutputBackend = DryRunBackend()
        else:
            backend = HobotGPIOBackend()
        guard = ChassisMotionGuard()
        monitor_state = {"healthy": False}
        outputs = InterlockedOutputs(
            backend.write_output,
            outputs_permitted=lambda: (
                monitor_state["healthy"] and guard.permitted()
            ),
        )
        monitor = RosMotionMonitor(
            guard, outputs,
            lambda healthy: monitor_state.__setitem__("healthy", healthy),
        )
        import curses

        curses.wrapper(_run_tui, outputs, monitor, args.map_test)
    finally:
        try:
            if monitor is not None:
                monitor.close()
        finally:
            try:
                if outputs is not None:
                    outputs.all_off()
            finally:
                try:
                    if backend is not None:
                        backend.close()
                finally:
                    try:
                        if rclpy.ok():
                            rclpy.shutdown()
                    finally:
                        if owner_lock is not None:
                            owner_lock.close()


if __name__ == "__main__":
    main()
