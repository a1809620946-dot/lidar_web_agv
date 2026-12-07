#!/usr/bin/env python3
"""Input feedback and keyboard output diagnostics for the RDK X5 IO board."""

from __future__ import annotations

import argparse
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
import errno
from functools import partial
import math
import mmap
from pathlib import Path
import re
import signal
import struct
from threading import Event, Thread
import time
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
    gpio: int = 0


OUTPUTS = (
    OutputChannel(0, 15, "X2", 2, "D5", gpio=388),
    OutputChannel(1, 19, "X2", 4, "D6", gpio=398),
    OutputChannel(2, 21, "X2", 6, "D7", gpio=397),
    OutputChannel(3, 23, "X2", 8, "D8", gpio=395),
    OutputChannel(DO_TASK_GREEN, 35, "X1", 2, "D1", "green lamp", gpio=422),
    OutputChannel(DO_TASK_RED, 37, "X1", 4, "D2", "red lamp", gpio=401),
    OutputChannel(DO_BACKWARD, 40, "X1", 6, "D3", "conveyor reverse", gpio=424),
    OutputChannel(DO_FORWARD, 38, "X1", 8, "D4", "conveyor forward", gpio=423),
)


@dataclass(frozen=True)
class InputChannel:
    channel: int
    board_pin: int
    gpio: int
    connector: str
    connector_pin: int
    led: str
    pull_up: bool = False


INPUTS = (
    InputChannel(0, 3, 390, "X2", 1, "D9", pull_up=True),
    InputChannel(1, 5, 389, "X2", 3, "D10", pull_up=True),
    InputChannel(2, 7, 420, "X2", 5, "D11"),
    InputChannel(3, 11, 380, "X2", 7, "D12"),
    InputChannel(4, 27, 355, "X1", 1, "D13", pull_up=True),
    InputChannel(5, 29, 399, "X1", 3, "D14"),
    InputChannel(6, 31, 400, "X1", 5, "D15"),
    InputChannel(7, 33, 357, "X1", 7, "D16", pull_up=True),
)
FRONT_SENSOR, REAR_SENSOR = INPUTS[5:7]
SENSOR_POLL_S = 0.025
SENSOR_CONFIRM_S = 0.05
SENSOR_PAUSE_S = 2.0
SENSOR_TRAVEL_TIMEOUT_S = 15.0


@contextmanager
def open_input_reader(root: Path, channels=INPUTS):
    """Read DI pins through the RDK X5 sysfs GPIO interface."""
    exported = []
    setup_errors = {}
    try:
        for item in channels:
            directory = root / f"gpio{item.gpio}"
            try:
                if not directory.exists():
                    try:
                        (root / "export").write_text(str(item.gpio), encoding="ascii")
                    except OSError as error:
                        if error.errno != errno.EBUSY:
                            raise
                    else:
                        exported.append(item.gpio)
                    deadline = time.monotonic() + 0.25
                    while not (directory / "direction").exists() and time.monotonic() < deadline:
                        time.sleep(0.01)
                if (directory / "direction").read_text(encoding="ascii").strip() != "in":
                    setup_errors[item.channel] = "pin is not configured as input"
            except OSError as error:
                setup_errors[item.channel] = error.strerror or str(error)

        def read(item: InputChannel) -> tuple[str, str]:
            if item.channel in setup_errors:
                return "?", setup_errors[item.channel]
            try:
                directory = root / f"gpio{item.gpio}"
                if (directory / "direction").read_text(encoding="ascii").strip() != "in":
                    return "?", "pin direction changed"
                value = (directory / "value").read_text(encoding="ascii").strip()
                active_low = (directory / "active_low").read_text(encoding="ascii").strip()
            except OSError as error:
                return "?", error.strerror or str(error)
            if value not in ("0", "1") or active_low not in ("0", "1"):
                return "?", "unexpected GPIO value"
            return str(int(value) ^ int(active_low)), ""

        yield read
    finally:
        for pin in exported:
            try:
                (root / "unexport").write_text(str(pin), encoding="ascii")
            except OSError:
                pass


@contextmanager
def open_output_sampler():
    """Read the RDK X5 DesignWare GPIO port-A external sampler only."""
    with ExitStack() as stack:
        mappings = {}
        try:
            model = Path("/proc/device-tree/model").read_bytes().rstrip(b"\0")
            if model == b"D-Robotics RDK X5 V1.0":
                memory = stack.enter_context(open("/dev/mem", "rb", buffering=0))
                for first_gpio, count, address in ((379, 32, 0x34120000), (411, 23, 0x32150000)):
                    node = Path(f"/sys/bus/platform/devices/{address:x}.gpio/of_node")
                    if (node / "compatible").read_bytes() != b"snps,dw-apb-gpio\0":
                        continue
                    if (node / "reg").read_bytes() != struct.pack(">II", address, 0x10000):
                        continue
                    offset = address % mmap.PAGESIZE
                    registers = stack.enter_context(mmap.mmap(
                        memory.fileno(), offset + 0x54, flags=mmap.MAP_SHARED,
                        prot=mmap.PROT_READ, offset=address - offset))
                    mappings[first_gpio] = registers, offset, count
        except OSError:
            pass

        def sample() -> dict[int, str]:
            result = {}
            for first_gpio, (registers, offset, count) in mappings.items():
                # GPIO_EXT_PORTA is the sampled input, not the output latch.
                value, = struct.unpack_from("<I", registers, offset + 0x50)
                for item in OUTPUTS:
                    if first_gpio <= item.gpio < first_gpio + count:
                        result[item.gpio] = str((value >> (item.gpio - first_gpio)) & 1)
            return result

        yield sample


def read_outputs(root: Path, debug_gpio: Path, sample) -> list[tuple[str, str]]:
    """Observe existing GPIO lines without requesting, exporting or driving a DO."""
    try:
        report = debug_gpio.read_text(encoding="ascii", errors="replace")
    except OSError:
        report = ""
    levels = {
        int(pin): ("1" if level == "hi" else "0")
        for pin, level in re.findall(r"^\s*gpio-(\d+)\s+\([^\n]*\)\s+out\s+(hi|lo)\b",
                                     report, re.MULTILINE)
    }
    raw = sample()
    readings = []
    for item in OUTPUTS:
        directory = root / f"gpio{item.gpio}"
        try:
            direction = (directory / "direction").read_text(encoding="ascii").strip()
            if direction == "in":
                readings.append((raw.get(item.gpio, "?"), "GPIO is input"))
                continue
            if direction == "out":
                value = (directory / "value").read_text(encoding="ascii").strip()
                active_low = (directory / "active_low").read_text(encoding="ascii").strip()
                if value in ("0", "1") and active_low in ("0", "1"):
                    readings.append((str(int(value) ^ int(active_low)), ""))
                    continue
        except OSError:
            pass
        level = levels.get(item.gpio)
        if level is not None:
            readings.append((level, ""))
        elif item.gpio in raw:
            readings.append((raw[item.gpio], "raw GPIO sample"))
        else:
            readings.append(("?", "no GPIO readback"))
    return readings


def pin_row(prefix: str, item, value: str, detail: str) -> str:
    row = (f"{prefix}{item.channel} {value}  {item.connector}-{item.connector_pin}"
           f"  {item.led:<3}  Pin {item.board_pin:<2}")
    if detail:
        return f"{row}  [{detail}]"
    return row


def monitor_rows(read_input, read_output) -> list[tuple[str, str]]:
    inputs = [
        pin_row("DI", item, value, detail or ("pull-up" if item.pull_up else ""))
        for item in INPUTS for value, detail in (read_input(item),)
    ]
    outputs = [pin_row("DO", item, *state) for item, state in zip(OUTPUTS, read_output())]
    return list(zip(inputs, outputs))


def _run_input_tui(stdscr, read_input, read_output, dry_run: bool) -> None:
    import curses

    curses.curs_set(0)
    stdscr.timeout(100)
    while True:
        stdscr.erase()
        height, width = stdscr.getmaxyx()
        heading = "RDK X5 IO levels (simulation)" if dry_run else "RDK X5 IO levels (read-only)"
        rows = [heading, "GPIO: 0 = low, 1 = high, ? = unavailable   Q = quit"]
        paired = monitor_rows(read_input, read_output)
        if width >= 80:
            rows.extend(f"{left:<37}  {right}" for left, right in paired)
        else:
            rows.extend(row for column in zip(*paired) for row in column)
        rows.append("DO: active low, GPIO readback only")
        for index, text in enumerate(rows[:height]):
            if width > 1:
                try:
                    stdscr.addnstr(index, 0, text, width - 1)
                except curses.error:
                    pass
        stdscr.refresh()
        key = stdscr.getch()
        if key in (ord("q"), ord("Q"), 27):
            return


def run_io_monitor(read_input, read_output, *, dry_run: bool, once: bool) -> None:
    if once:
        for column in zip(*monitor_rows(read_input, read_output)):
            print(*column, sep="\n")
        return
    import curses

    curses.wrapper(_run_input_tui, read_input, read_output, dry_run)


class OutputBackend(Protocol):
    def write_output(self, channel: int, enabled: bool) -> None: ...

    def close(self) -> None: ...


class HobotGPIOBackend:
    """Translate logical ON/OFF to the board's active-low GPIO outputs."""

    def __init__(self, channels=range(len(OUTPUTS))) -> None:
        try:
            import Hobot.GPIO as GPIO
        except ImportError as exc:
            raise RuntimeError(
                "Hobot.GPIO is unavailable; run this on the RDK X5 board "
                "or use --dry-run."
            ) from exc

        self._gpio = GPIO
        self._channels = tuple(channels)
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        try:
            for channel in self._channels:
                GPIO.setup(OUTPUTS[channel].board_pin, GPIO.OUT, initial=GPIO.HIGH)
        except Exception:
            try:
                self.all_off()
            except Exception:
                pass
            GPIO.cleanup()
            raise

    def write_output(self, channel: int, enabled: bool) -> None:
        item = self._channel(channel)
        if channel not in self._channels:
            if enabled:
                raise RuntimeError(f"DO{channel} is outside this test")
            return
        level = self._gpio.LOW if enabled else self._gpio.HIGH
        self._gpio.output(item.board_pin, level)

    def all_off(self) -> None:
        first_error = None
        for channel in self._channels:
            try:
                self._gpio.output(OUTPUTS[channel].board_pin, self._gpio.HIGH)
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


def run_sensor_cycle(read, outputs, *, travel_timeout, log=print,
                     clock=time.monotonic, sleep=time.sleep):
    """Run one DI5 -> DI6 -> DI5 conveyor cycle."""
    def sample():
        levels = []
        for item in (FRONT_SENSOR, REAR_SENSOR):
            value, detail = read(item)
            if value not in ("0", "1"):
                raise RuntimeError(f"DI{item.channel} 读取失败：{detail or value}")
            levels.append(value == "1")
        return levels

    def wait_high(sensor_index, description, timeout=None):
        deadline = None if timeout is None else clock() + timeout
        high_since = None
        while True:
            levels = sample()
            now = clock()
            if deadline is not None and now >= deadline:
                raise RuntimeError(f"等待{description}超时")
            if levels[sensor_index]:
                if high_since is None:
                    high_since = now
                if now - high_since >= SENSOR_CONFIRM_S:
                    return levels
            else:
                high_since = None
            sleep(SENSOR_POLL_S)

    try:
        log("等待前置传感器 DI5=1。Ctrl+C 可结束。")
        _, rear = wait_high(0, "前置传感器 DI5")
        if rear:
            raise RuntimeError("启动时 DI6 已为 1。请确认后置传感器已释放再重试")
        outputs.conveyor_backward()
        log("DI5=1，DO6 反转，等待 DI6")
        wait_high(1, "后置传感器 DI6", travel_timeout)
        outputs.conveyor_stop()
        log("DI6=1，已停止，等待 2 秒")
        resume_at = clock() + SENSOR_PAUSE_S
        while clock() < resume_at:
            sample()
            sleep(min(SENSOR_POLL_S, max(0.0, resume_at - clock())))
        front, _ = sample()
        if front:
            raise RuntimeError("正转前 DI5 仍为 1，无法确认工件重新到达前端")
        outputs.conveyor_forward()
        log("DO7 正转，等待 DI5")
        wait_high(0, "前置传感器 DI5", travel_timeout)
    finally:
        outputs.conveyor_stop()
    log("DI5=1，已停止，单次流程完成")


def simulate_sensor_cycle(travel_timeout):
    now = 0.0
    reverse_at = forward_at = None

    def sleep(seconds):
        nonlocal now
        now += seconds

    def read(sensor):
        if sensor.channel == FRONT_SENSOR.channel:
            high = reverse_at is None or (
                forward_at is not None and now - forward_at >= 0.25)
        else:
            high = reverse_at is not None and forward_at is None and now - reverse_at >= 0.25
        return str(int(high)), ""

    def write(channel, enabled):
        nonlocal reverse_at, forward_at
        if enabled and channel == DO_BACKWARD:
            reverse_at = now
        elif enabled and channel == DO_FORWARD:
            forward_at = now

    outputs = InterlockedOutputs(write, outputs_permitted=lambda: True)
    run_sensor_cycle(read, outputs, travel_timeout=travel_timeout,
                     clock=lambda: now, sleep=sleep,
                     log=lambda message: print(f"[模拟 {now:.3f}s] {message}", flush=True))


def run_sensor_demo(travel_timeout):
    with open_input_reader(Path("/sys/class/gpio"), (FRONT_SENSOR, REAR_SENSOR)) as read:
        backend = HobotGPIOBackend((DO_BACKWARD, DO_FORWARD))
        try:
            outputs = InterlockedOutputs(backend.write_output, outputs_permitted=lambda: True)
            run_sensor_cycle(read, outputs, travel_timeout=travel_timeout,
                             log=partial(print, flush=True))
        finally:
            backend.close()


def run_plc_conveyor_test(outputs, permitted, travel_timeout):
    """Simulate station events while exercising the production sensor sequence."""
    from simple_follower_ros2.plc_conveyor_sequence import PlcConveyorSequence

    flow = PlcConveyorSequence(outputs, travel_timeout)
    with open_input_reader(Path("/sys/class/gpio"), (FRONT_SENSOR, REAR_SENSOR)) as read:
        try:
            input("确认车体停稳、已可接料后按回车，模拟首站传送带运行：")
            station_running = True
            second_station_parked = False
            while True:
                previous = flow.phase
                levels = []
                for sensor in (FRONT_SENSOR, REAR_SENSOR):
                    level, error = read(sensor)
                    if error or level not in ("0", "1"):
                        raise RuntimeError(f"DI{sensor.channel} 读取失败：{error or level}")
                    levels.append(int(level))
                phase = flow.tick(time.monotonic(), *levels, permitted=permitted(),
                                  station_running=station_running,
                                  second_station_parked=second_station_parked)
                station_running = False
                if phase != previous:
                    print(phase, flush=True)
                if phase == "LOADED":
                    input("确认工件已到后置，按回车模拟二站停稳：")
                    second_station_parked = True
                if phase == "UNLOADED":
                    return
                time.sleep(SENSOR_POLL_S)
        finally:
            outputs.conveyor_stop()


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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--outputs",
        action="store_true",
        help="toggle DO directly with keys 1-8 (requires exclusive output access)",
    )
    mode.add_argument(
        "--map-test",
        action="store_true",
        help="select and manually toggle one DO at a time to verify wiring",
    )
    mode.add_argument(
        "--sensor-demo", action="store_true",
        help="run one conveyor cycle using front DI5 and rear DI6",
    )
    mode.add_argument(
        "--plc-conveyor-test", action="store_true",
        help="test PLC conveyor motion with physical GPIO and simulated station events",
    )
    parser.add_argument(
        "--travel-timeout", type=float, default=SENSOR_TRAVEL_TIMEOUT_S, metavar="SECONDS",
        help="maximum time per conveyor direction in sensor demo (default: 15)",
    )
    parser.add_argument(
        "--once", action="store_true",
        help="print one DI/DO level snapshot and exit",
    )
    args = parser.parse_args()
    if args.once and (args.outputs or args.map_test or args.sensor_demo or args.plc_conveyor_test):
        parser.error("--once is only available for the read-only IO monitor")
    if (args.sensor_demo or args.plc_conveyor_test) and (
            not math.isfinite(args.travel_timeout) or not 1 <= args.travel_timeout <= 60):
        parser.error("--travel-timeout must be between 1 and 60 seconds")
    if args.plc_conveyor_test and args.dry_run:
        parser.error("--plc-conveyor-test requires physical GPIO")

    def on_exit_signal(signum, _frame):
        raise SystemExit(f"received signal {signum}; closing IO diagnostics")

    signal.signal(signal.SIGTERM, on_exit_signal)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, on_exit_signal)

    if args.sensor_demo and args.dry_run:
        simulate_sensor_cycle(args.travel_timeout)
        return

    if not (args.outputs or args.map_test or args.sensor_demo or args.plc_conveyor_test):
        if args.dry_run:
            run_io_monitor(lambda _item: ("0", ""), lambda: [("1", "")] * len(OUTPUTS),
                           dry_run=True, once=args.once)
        else:
            gpio_root = Path("/sys/class/gpio")
            with open_input_reader(gpio_root) as read, open_output_sampler() as sample:
                run_io_monitor(
                    read, lambda: read_outputs(gpio_root, Path("/sys/kernel/debug/gpio"), sample),
                    dry_run=False, once=args.once)
        return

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

    if args.sensor_demo:
        try:
            run_sensor_demo(args.travel_timeout)
        except (OSError, RuntimeError) as error:
            raise SystemExit(f"传送带传感器调试失败：{error}") from error
        except KeyboardInterrupt:
            raise SystemExit("手动中止传送带传感器调试") from None
        finally:
            owner_lock.close()
        return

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
        if args.plc_conveyor_test:
            run_plc_conveyor_test(outputs, lambda: monitor_state["healthy"] and guard.permitted(),
                                  args.travel_timeout)
            return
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
