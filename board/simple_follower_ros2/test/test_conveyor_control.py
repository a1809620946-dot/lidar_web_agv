import pytest

from simple_follower_ros2.conveyor_control import (
    ChassisMotionGuard,
    DO_BACKWARD,
    DO_FORWARD,
    InterlockedOutputs,
)
from simple_follower_ros2.conveyor_hardware import ConveyorGPIOBackend, ConveyorHardware
from simple_follower_ros2 import io_control_tui
from simple_follower_ros2.io_control_tui import RosMotionMonitor
from types import SimpleNamespace


def run_demo_fixture(front, rear, timeout=1.0):
    now = [0.0]
    commands = []
    readings = (front, rear)

    def read(item):
        value = readings[item.channel - 5](now[0])
        return value, ""

    def write(channel, enabled):
        commands.append((now[0], channel, enabled))

    outputs = InterlockedOutputs(write, outputs_permitted=lambda: True)
    io_control_tui.run_sensor_cycle(
        read, outputs, travel_timeout=timeout,
        log=lambda _message: None, clock=lambda: now[0],
        sleep=lambda seconds: now.__setitem__(0, now[0] + seconds))
    return commands, outputs


def test_sensor_demo_returns_to_front_after_two_second_stop():
    commands, outputs = run_demo_fixture(
        lambda t: '1' if 0.1 <= t < 0.25 or t >= 2.65 else '0',
        lambda t: '1' if 0.45 <= t < 2.6 else '0')
    active = [entry for entry in commands if entry[2]]
    assert [entry[1] for entry in active] == [DO_BACKWARD, DO_FORWARD]
    back_stop = next(t for t, channel, enabled in commands
                     if not enabled and channel == DO_BACKWARD)
    assert back_stop >= 0.50
    assert active[1][0] - back_stop == pytest.approx(2.0)
    assert commands[-1][0] >= 2.70
    assert not any(outputs.states.values())


@pytest.mark.parametrize('rear,reason', [
    (lambda _t: '0', 'DI6超时'),
    (lambda t: '0' if t < 0.3 else '?', 'DI6 读取失败'),
    (lambda _t: '1', '启动时 DI6'),
])
def test_sensor_demo_fault_stops_both_directions(rear, reason):
    now = [0.0]
    states = []
    outputs = InterlockedOutputs(
        lambda channel, enabled: states.append((channel, enabled)),
        outputs_permitted=lambda: True)
    with pytest.raises(RuntimeError, match=reason):
        io_control_tui.run_sensor_cycle(
            lambda item: ('1' if item.channel == 5 else rear(now[0]), ''),
            outputs, travel_timeout=1,
            log=lambda _message: None, clock=lambda: now[0],
            sleep=lambda seconds: now.__setitem__(0, now[0] + seconds))
    assert states[-2:] == [(DO_BACKWARD, False), (DO_FORWARD, False)]
    assert (DO_FORWARD, True) not in states


def test_io_debug_defaults_to_input_only(monkeypatch, capsys):
    import sys

    def forbidden(_root):
        pytest.fail('simulated input debug touched GPIO')

    monkeypatch.setattr(io_control_tui, 'open_input_reader', forbidden)
    monkeypatch.setattr(io_control_tui.signal, 'signal', lambda *_: None)
    monkeypatch.setattr(sys, 'argv', ['io_control_tui.py', '--dry-run', '--once'])
    monkeypatch.setitem(sys.modules, 'rclpy', None)
    io_control_tui.main()
    rows = capsys.readouterr().out.splitlines()
    assert [row.split()[:2] for row in rows] == (
        [[f'DI{i}', '0'] for i in range(8)] + [[f'DO{i}', '1'] for i in range(8)])
    assert [i for i, row in enumerate(rows) if 'pull-up' in row] == [0, 1, 4, 7]


def test_di_reader_preserves_existing_pin_directions_and_reads_changes(tmp_path):
    for item in io_control_tui.INPUTS:
        line = tmp_path / f'gpio{item.gpio}'
        line.mkdir()
        (line / 'direction').write_text('out' if item.channel == 3 else 'in')
        (line / 'value').write_text('0')
        (line / 'active_low').write_text('0')
    di2 = io_control_tui.INPUTS[2]
    with io_control_tui.open_input_reader(tmp_path) as read:
        assert read(di2) == ('0', '')
        (tmp_path / f'gpio{di2.gpio}' / 'value').write_text('1')
        assert read(di2) == ('1', '')
        assert read(io_control_tui.INPUTS[3]) == ('?', 'pin is not configured as input')
    assert not (tmp_path / 'export').exists()
    assert not (tmp_path / 'unexport').exists()
    assert (tmp_path / 'gpio380' / 'direction').read_text() == 'out'


def test_do_monitor_reads_existing_lines_without_exporting_outputs(tmp_path):
    output = tmp_path / 'gpio388'
    output.mkdir()
    (output / 'direction').write_text('out')
    (output / 'value').write_text('1')
    (output / 'active_low').write_text('1')
    report = tmp_path / 'debug-gpio'
    report.write_text(' gpio-398 (                    |driver              ) out hi ACTIVE LOW\n')
    levels = io_control_tui.read_outputs(tmp_path, report, lambda: {397: '0'})
    assert levels[:4] == [
        ('0', ''), ('1', ''), ('0', 'raw GPIO sample'), ('?', 'no GPIO readback')]
    assert {path.name for path in tmp_path.iterdir()} == {'gpio388', 'debug-gpio'}
    assert (output / 'value').read_text() == '1'


def test_task_lamps_and_conveyor_use_independent_gpio_outputs():
    assert ConveyorGPIOBackend.PINS == {4: 35, 5: 37, 6: 40, 7: 38}
    writes = []
    hardware = ConveyorHardware.__new__(ConveyorHardware)
    hardware._task_indicator = 'off'
    hardware.backend = SimpleNamespace(
        write_output=lambda ch, enabled: writes.append((ch, enabled)))

    hardware.set_task_indicator('green')
    outputs = InterlockedOutputs(hardware.write_output,
                                 outputs_permitted=lambda: False)
    with pytest.raises(RuntimeError, match='motion interlock'):
        outputs.conveyor_forward()
    outputs.all_off()
    hardware.set_task_indicator('green')
    hardware.set_task_indicator('red')
    hardware.set_task_indicator('off')
    assert writes == [
        (5, False), (4, True), (6, False), (7, False),
        (4, False), (5, True), (4, False), (5, False),
    ]


def test_recent_direction_stop_preserves_break_before_make(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr('simple_follower_ros2.conveyor_control.time.monotonic',
                        lambda: clock[0])
    delays = []
    outputs = InterlockedOutputs(lambda ch, enabled: None, sleep=delays.append,
                                 outputs_permitted=lambda: True)
    outputs.conveyor_backward()
    outputs.conveyor_stop()
    clock[0] += 0.025
    outputs.conveyor_forward()
    assert delays == [pytest.approx(0.075)]


def test_direction_change_is_break_before_make():
    writes = []
    delays = []
    outputs = InterlockedOutputs(
        lambda channel, on: writes.append((channel, on)),
        sleep=delays.append,
        outputs_permitted=lambda: True,
    )
    outputs.conveyor_backward()
    outputs.conveyor_forward()

    assert writes == [(DO_BACKWARD, True), (DO_BACKWARD, False), (DO_FORWARD, True)]
    assert delays == [0.1]
    assert not (outputs.states[DO_BACKWARD] and outputs.states[DO_FORWARD])


def test_all_outputs_on_is_never_reached_during_direction_switch():
    writes = []
    outputs = InterlockedOutputs(
        lambda channel, on: writes.append((channel, on)),
        outputs_permitted=lambda: True,
    )
    for channel in (0, 1, 2, 3, 4, 5, DO_BACKWARD):
        outputs.set_output(channel, True)

    outputs.set_output(DO_FORWARD, True)

    assert outputs.states[DO_FORWARD]
    assert not outputs.states[DO_BACKWARD]
    assert sum(outputs.states.values()) == 7
    observed = {}
    active_counts = []
    for channel, enabled in writes:
        observed[channel] = enabled
        active_counts.append(sum(observed.values()))
    assert max(active_counts) <= 7


def test_all_off_stops_both_directions_and_other_outputs():
    writes = []
    outputs = InterlockedOutputs(
        lambda channel, on: writes.append((channel, on)),
        outputs_permitted=lambda: True,
    )
    outputs.set_output(0, True)
    outputs.conveyor_backward()

    outputs.all_off()

    assert not any(outputs.states.values())
    assert writes[-8:] == [(channel, False) for channel in range(8)]


def test_failed_direction_off_does_not_start_opposite_direction():
    writes = []

    def write(channel, enabled):
        writes.append((channel, enabled))
        if channel == DO_BACKWARD and not enabled:
            raise OSError("output write failed")

    outputs = InterlockedOutputs(
        write,
        sleep=lambda _: None,
        outputs_permitted=lambda: True,
    )
    outputs.conveyor_backward()

    with pytest.raises(OSError, match="output write failed"):
        outputs.conveyor_forward()

    assert writes == [(DO_BACKWARD, True), (DO_BACKWARD, False)]
    assert outputs.states[DO_BACKWARD]
    assert not outputs.states[DO_FORWARD]


def test_motion_guard_fails_closed_until_fresh_stable_odometry():
    guard = ChassisMotionGuard()

    assert guard.blocked_reason(now=10.0) == "waiting for /odom"
    guard.observe_odometry(0.0, 0.0, 0.0, now=10.0)
    guard.observe_odometry(0.0, 0.0, 0.0, now=10.4)
    assert guard.blocked_reason(now=10.79) == "waiting for stationary dwell"
    guard.observe_odometry(0.0, 0.0, 0.0, now=10.8)
    assert guard.blocked_reason(now=10.8) is None

    guard.observe_odometry(0.02, 0.0, 0.0, now=10.9)
    assert guard.blocked_reason(now=10.9) == "chassis moving"
    guard.observe_odometry(0.0, 0.0, 0.0, now=11.0)
    guard.observe_odometry(0.0, 0.0, 0.0, now=11.4)
    assert guard.blocked_reason(now=11.79) == "waiting for stationary dwell"
    guard.observe_odometry(0.0, 0.0, 0.0, now=11.8)
    assert guard.blocked_reason(now=11.8) is None


def test_nonzero_command_and_stale_odom_lock_outputs():
    guard = ChassisMotionGuard()
    guard.observe_odometry(0.0, 0.0, 0.0, now=20.0)
    guard.observe_odometry(0.0, 0.0, 0.0, now=20.4)
    guard.observe_odometry(0.0, 0.0, 0.0, now=20.8)
    guard.observe_odometry(0.0, 0.0, 0.0, now=20.9)
    guard.observe_command(0.1, 0.0, 0.0, now=20.9)
    assert guard.blocked_reason(now=20.9) is not None
    assert guard.blocked_reason(now=21.51) == "stale /odom"


def test_motion_clearance_is_required_for_every_output():
    writes = []
    outputs = InterlockedOutputs(
        lambda channel, on: writes.append((channel, on)),
        outputs_permitted=lambda: False,
    )

    with pytest.raises(RuntimeError, match="motion interlock"):
        outputs.set_output(0, True)
    assert writes == []

    outputs.all_off()
    assert writes == [(channel, False) for channel in range(8)]


def test_motion_interlock_turns_off_outputs_that_are_already_on():
    writes = []
    permitted = True
    outputs = InterlockedOutputs(
        lambda channel, on: writes.append((channel, on)),
        outputs_permitted=lambda: permitted,
    )
    outputs.set_output(0, True)
    outputs.conveyor_forward()

    permitted = False
    outputs.enforce_permission()

    assert not any(outputs.states.values())
    assert writes[-8:] == [(channel, False) for channel in range(8)]


def test_permission_is_rechecked_after_direction_switch_delay():
    writes = []
    permission = {"enabled": True}

    def delay(_):
        permission["enabled"] = False

    outputs = InterlockedOutputs(
        lambda channel, enabled: writes.append((channel, enabled)),
        outputs_permitted=lambda: permission["enabled"],
        sleep=delay,
    )
    outputs.conveyor_backward()
    with pytest.raises(RuntimeError, match="motion interlock"):
        outputs.conveyor_forward()
    assert writes == [(DO_BACKWARD, True), (DO_BACKWARD, False)]
    assert not any(outputs.states.values())


def test_odom_gap_requires_another_continuous_stationary_dwell():
    guard = ChassisMotionGuard()
    for now in (10.0, 10.4, 10.81):
        guard.observe_odometry(0.0, 0.0, 0.0, now=now)
    assert guard.blocked_reason(now=10.81) is None
    guard.observe_odometry(0.0, 0.0, 0.0, now=11.5)
    assert guard.blocked_reason(now=11.5) == "waiting for stationary dwell"
    for now in (11.9, 12.31):
        guard.observe_odometry(0.0, 0.0, 0.0, now=now)
    assert guard.blocked_reason(now=12.31) is None


@pytest.mark.parametrize("velocity", [
    (0.0, 0.02, 0.0), (0.0, 0.0, 0.03),
    (float("nan"), 0.0, 0.0), (0.0, 0.0, float("inf")),
])
def test_moving_or_invalid_odom_blocks(velocity):
    guard = ChassisMotionGuard()
    guard.observe_odometry(*velocity, now=10.0)
    assert guard.blocked_reason(now=10.0) is not None


def test_monitor_thread_failure_turns_all_outputs_off():
    health = {"enabled": True}
    writes = []
    outputs = InterlockedOutputs(
        lambda channel, enabled: writes.append((channel, enabled)),
        outputs_permitted=lambda: health["enabled"],
    )
    outputs.conveyor_forward()

    class BrokenExecutor:
        def spin(self):
            raise RuntimeError("injected executor failure")

    monitor = RosMotionMonitor.__new__(RosMotionMonitor)
    monitor.executor = BrokenExecutor()
    monitor.outputs = outputs
    monitor.guard = ChassisMotionGuard()
    monitor.last_fault = ""
    monitor.health_callback = lambda value: health.update(enabled=value)
    monitor._spin()
    assert not health["enabled"]
    assert not monitor.healthy
    assert "injected executor failure" in monitor.last_fault
    assert not any(outputs.states.values())
    assert writes[-8:] == [(channel, False) for channel in range(8)]


def test_watchdog_enforces_without_tui_input():
    monitor = RosMotionMonitor.__new__(RosMotionMonitor)
    calls = []

    class OneTick:
        def wait(self, timeout):
            calls.append(timeout)
            return len(calls) > 1

    monitor._stop = OneTick()
    enforced = []
    monitor.enforce = lambda: enforced.append(True)
    monitor._watch()
    assert enforced == [True]
    assert calls == [0.05, 0.05]


@pytest.mark.parametrize('stamp_ns', [0, 9_000_000_000, 11_000_000_000])
def test_old_missing_or_future_odom_timestamp_blocks(stamp_ns):
    monitor = RosMotionMonitor.__new__(RosMotionMonitor)
    monitor.guard = ChassisMotionGuard()
    monitor.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=10_000_000_000)))
    enforced = []
    monitor.enforce = lambda: enforced.append(True)
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
        sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)))
    monitor._on_odometry(message)
    assert monitor.guard.blocked_reason() == 'invalid /odom'
    assert enforced == [True]
