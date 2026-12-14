"""Plan 123 C08: conveyor stop semantics inside the real dock mission chain.

Everything here drives the production ``StationController`` on the stubbed ROS
harness: real command bus, real mission chain, real interlock and permit code.
The only replaced boundary is the output writer, which records writes in memory.
"""

import json
from pathlib import Path
import pytest

from simple_follower_ros2.conveyor_control import DO_BACKWARD, DO_FORWARD
from simple_follower_ros2.conveyor_tasks import ConveyorTaskStore
from simple_follower_ros2.docking_debug import DEFAULTS, LINE_STRATEGY
from simple_follower_ros2.web_backend.commands import CommandBus
from test_dock_mission_chain import DockStack, read_trace


class OutputRecorder:
    def __init__(self):
        self.events = []
        self.states = {channel: False for channel in range(8)}

    def write(self, channel, enabled):
        self.events.append((channel, enabled))
        self.states[channel] = bool(enabled)

    def all_off(self):
        return not any(self.states.values())


def _make_stack(tmp_path, steps, **dock_options):
    stack = DockStack(tmp_path, **dock_options)
    recorder = OutputRecorder()
    store = ConveyorTaskStore(Path(tmp_path) / 'conveyor-task.json')
    if steps is not None:
        store.save({'steps': steps})
    stack.harness.controller.configure_conveyor(recorder.write, store)
    bus = CommandBus()
    stack.harness.configure(bus)
    return stack, recorder, bus


@pytest.mark.parametrize('dwell_timeout', [False, True])
def test_external_belt_waits_for_dwell_and_fault_requires_a_new_stop(tmp_path, dwell_timeout):
    stack, recorder, bus = _make_stack(tmp_path, [], forward_strategy=LINE_STRATEGY)
    controller = stack.harness.controller
    try:
        ident = stack.start(plc_handoff=True)['id']
        assert stack.run_until(lambda: controller._active_plc_handoff(ident))
        controller._external_plc = True
        controller._plc_handoff['external'] = {'phase': 'WAIT_DIRECTION'}
        controller._plc_read = lambda channel: ('0', '')
        guard = controller.conveyor_guard
        guard.observe_command(.05, 0, 0)
        guard.observe_odometry(0, 0, 0)
        bus.submit('external_transfer', ident + ':forward')
        stack.step()
        assert controller._plc_handoff['external']['phase'] == 'STARTING'
        assert recorder.all_off()
        if dwell_timeout:
            # A longer interlock must end the operation with both outputs off.
            guard.stationary_dwell_s = 3.
            assert stack.run_until_settled(max_seconds=4)
            assert not any(enabled for _, enabled in recorder.events)
            assert controller.state == 'IDLE'
            row = stack.store.get_mission(ident)
            assert row['reason_code'] == 'CONVEYOR_TASK_FAILED'
            assert row['root_cause'] == 'waiting for stationary dwell'
            return
        assert stack.run_until(lambda: recorder.states[DO_FORWARD], max_seconds=1.5)

        # Suppress odometry while the timer keeps running.
        for _ in range(60):
            stack.harness.clock.advance(.05)
            controller._control_tick()
        row = stack.store.get_mission(ident)
        assert row['reason_code'] == 'STOP_NOT_CONFIRMED'
        assert row['trigger_code'] == 'CONVEYOR_TASK_FAILED'
        assert row['root_cause'] == 'stale /odom'
        assert controller._last_failure['feedback']['odom_age_s'] > 2.
        assert controller.state == 'FAULT' and recorder.all_off()
        bus.submit('recheck_stop')
        controller._control_tick()
        assert controller.state == 'FAULT'
        bus.submit('cancel')
        stack.step()
        assert controller.state == 'FAULT'
        bus.submit('recheck_stop')
        stack.step()
        assert controller.state == 'STOPPING'
        bus.submit('estop')
        stack.step()
        assert controller.state == 'ESTOP'
        bus.submit('reset_estop')
        stack.step()
        assert controller.state == 'FAULT'
        bus.submit('recheck_stop')
        for _ in range(45):
            stack.harness.plant.v = .03
            stack.step()
        assert controller.state == 'FAULT' and recorder.all_off()
        assert controller._last_failure['root_cause'] == 'stale /odom'
        bus.submit('recheck_stop')
        assert stack.run_until(lambda: controller.state == 'IDLE', max_seconds=3)
        assert recorder.all_off() and controller.mission_id is None
        assert stack.store.get_mission(ident)['state'] == 'FAILED'
        assert not any(state == 'RETURN' for state, _, _ in stack.history)
    finally:
        stack.close()


@pytest.mark.parametrize('finish', [True, False])
def test_plc_handoff_holds_vehicle_until_confirmed_stop(tmp_path, finish):
    stack, recorder, bus = _make_stack(tmp_path, [{'action': 'forward', 'value': 0.2}])
    controller = stack.harness.controller
    try:
        mission = stack.start(plc_handoff=True)
        mission_id = mission['id']
        assert stack.run_until(lambda: controller._active_plc_handoff(mission_id))
        row = stack.store.get_mission(mission_id)
        assert row['state'] == 'RUNNING' and row['phase'] == 'PLC_HANDOFF'
        assert controller.pilot is None or not controller.pilot.active
        assert not controller.docking.snapshot()['active']
        assert stack.run_until(lambda: controller.conveyor_guard.permitted(), max_seconds=3)
        start = len(stack.history)
        assert not stack.run_until(lambda: False, max_seconds=1)
        assert all(v == w == 0 for _, v, w in stack.history[start:])
        assert not recorder.states[DO_FORWARD]
        assert not recorder.states[DO_BACKWARD]
        command = bus.submit('plc_handoff_belt', json.dumps({
            'mission_id': mission_id, 'pulse': 'backward:0.5',
        }))
        assert stack.run_until(lambda: recorder.states[DO_BACKWARD], max_seconds=2)
        if finish:
            assert stack.run_until(
                lambda: controller.conveyor_operations.get(command.operation_id)['state'] == 'done',
                max_seconds=2)
            assert controller._active_plc_handoff(mission_id)
            assert controller._plc_handoff['deadline'] is None
            assert not stack.run_until(lambda: controller.state != 'CONVEYOR_TASK', max_seconds=2)
            bus.submit('plc_handoff_finish', mission_id)
        else:
            bus.submit('plc_handoff_abort', mission_id)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission_id)
        assert row['state'] == ('SUCCEEDED' if finish else 'FAILED'), row
        assert any(state in ('RETURN', 'RETREAT_VISUAL') for state, _, _ in stack.history) == finish
        check, = stack.store.mission_evidence(mission_id)['summary']['dock_pose_checks']
        if finish:
            assert row['phase'] == 'AT_DOCK'
            assert check['points']['before_reverse']['transfer'] == 'plc'
            assert check['transfer']['odom']['distance_m'] == pytest.approx(0.)
        else:
            assert set(check['points']) == {'handover', 'docked'}
            assert check['transfer'] is None and check['reverse'] is None
        assert not any(channel == DO_FORWARD and on for channel, on in recorder.events)
        assert recorder.all_off()
    finally:
        stack.close()


@pytest.mark.parametrize('execution_profile, cruise_speed', [
    (None, .03), ('nav_line_stop_v2', .20), ('nav_line_stop_v25', .20),
])
def test_dock_task_finishes_before_reverse_return(
        tmp_path, monkeypatch, execution_profile, cruise_speed):
    if execution_profile is not None:
        monkeypatch.setenv('STATION_PILOT_V3_ENABLE', '1')
        monkeypatch.setenv('STATION_LINE_STOP_V2_ACTIVATE', '1')
    stack, recorder, _bus = _make_stack(tmp_path, [
        {'action': 'backward', 'value': 0.2},
        {'action': 'stop', 'value': 0.2},
        {'action': 'forward', 'value': 0.2},
    ], forward_strategy=LINE_STRATEGY,
        docking_overrides={'v2_return_speed': cruise_speed})
    try:
        mission = stack.start(execution_profile=execution_profile)
        controller = stack.harness.controller
        assert controller.task_indicator() == 'green'
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', (
            row.get('reason_code'), row.get('reason_message'),
            row.get('root_cause'), row.get('phase'))
        assert stack.runtime._record['forward_strategy'] == LINE_STRATEGY
        assert recorder.events.index((DO_BACKWARD, True)) < recorder.events.index((DO_FORWARD, True))
        task_index = next(i for i, item in enumerate(stack.history)
                          if item[0] == 'CONVEYOR_TASK')
        return_index = next(i for i, item in enumerate(stack.history)
                            if item[0] == 'RETURN')
        assert task_index < return_index
        reverse_speeds = [v for state, v, _w in stack.history if state == 'RETURN' and v]
        assert reverse_speeds
        near_speed = DEFAULTS['v2_return_speed']
        if cruise_speed > near_speed:
            # This fixture's short retreat must slow down before the near zone.
            assert near_speed < -min(reverse_speeds) < cruise_speed
        assert reverse_speeds[-1] == pytest.approx(-near_speed)
        assert all(-cruise_speed <= v < 0. for v in reverse_speeds)
        controller._stop_trace()
        begin = [item for item in read_trace(stack.root / 'trace')
                 if item['kind'] == 'dock_return_begin']
        assert [item['mode'] for item in begin] == [LINE_STRATEGY]
        check, = stack.store.mission_evidence(mission['id'])['summary']['dock_pose_checks']
        assert check['points']['before_reverse']['transfer'] == 'conveyor'
        assert check['transfer']['marker']['distance_m'] == pytest.approx(0.)
        entry_marker = check['points']['handover']['marker']
        returned_marker = check['points']['returned']['marker']
        assert check['round_trip']['marker']['lateral_m'] == pytest.approx(
            returned_marker['lateral_m'] - entry_marker['lateral_m'])
        assert check['return_vs_taught']['distance_m'] != check['round_trip']['map']['distance_m']
        points = [item for item in read_trace(stack.root / 'trace')
                  if item['kind'] == 'dock_pose_checkpoint']
        assert [item['stage'] for item in points] == [
            'handover', 'docked', 'before_reverse', 'returned']
        assert all(point['map_stamp_ros'] == point['odom_stamp_ros'] for point in points)
        assert recorder.events[-1] == (DO_FORWARD, False)
        assert recorder.all_off()
        assert controller.task_indicator() == 'off'
    finally:
        stack.close()


def test_empty_conveyor_task_skips_the_stage_and_still_reverses(tmp_path):
    # A zero-step task is a valid configuration: it means "skip the belt".
    stack, recorder, _bus = _make_stack(tmp_path, None)
    try:
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', (
            row.get('reason_code'), row.get('reason_message'))
        states = [item[0] for item in stack.history]
        assert 'CONVEYOR_TASK' not in states
        assert 'RETURN' in states
        assert not any(enabled for _channel, enabled in recorder.events)
    finally:
        stack.close()


def test_operator_stop_aborts_conveyor_stage_and_forbids_reverse(tmp_path):
    stack, recorder, bus = _make_stack(tmp_path, [
        {'action': 'backward', 'value': 4},
        {'action': 'stop', 'value': 4},
        {'action': 'forward', 'value': 4},
    ])
    controller = stack.harness.controller
    try:
        mission = stack.start()
        assert stack.run_until(
            lambda: controller.state == 'CONVEYOR_TASK', max_seconds=180), (
                controller.state, stack.history[-1] if stack.history else None)
        # The runner may be given a short interlock grace period, so the first
        # direction write can land one tick after the state becomes
        # CONVEYOR_TASK.
        assert stack.run_until(
            lambda: recorder.states[DO_BACKWARD], max_seconds=5.0), recorder.events[-8:]
        assert (DO_BACKWARD, True) in recorder.events
        assert controller.conveyor_runner is not None
        assert controller.conveyor_runner.active

        # A manual start must be refused while the mission owns the conveyor,
        # and the refusal must be filed against its operation id.
        manual = bus.submit('conveyor_manual', 'forward')
        stack.step()
        manual_record = controller.conveyor_operations.get(manual.operation_id)
        assert manual_record['state'] == 'rejected'
        assert '忙碌' in manual_record['message']

        stop_index = len(stack.history)
        stop = bus.submit('conveyor_stop')
        assert stack.run_until_settled()
        assert controller.conveyor_runner is None or not controller.conveyor_runner.active
        assert controller.conveyor_operations.get(stop.operation_id)['state'] == 'done'

        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'CONVEYOR_TASK_FAILED', row.get('reason_code')
        assert row['root_cause'] == 'OPERATOR_STOP', row.get('root_cause')
        assert controller.task_indicator() == 'red'
        # No automatic reverse may start after the operator stopped the belt.
        after = stack.history[stop_index:]
        assert all(state != 'RETURN' for state, _linear, _angular in after)
        assert all(linear >= 0 for _state, linear, _angular in after)
        # The old queued direction must not revive either.
        stop_marker = len(recorder.events)
        stack.harness.run_until(lambda: False, max_seconds=3.0)
        assert all(not enabled for _channel, enabled
                   in recorder.events[stop_marker:])
        assert recorder.all_off()
    finally:
        stack.close()


def test_stop_pressed_before_drain_never_starts_the_belt(tmp_path):
    stack, recorder, bus = _make_stack(tmp_path, None)
    controller = stack.harness.controller
    try:
        assert stack.harness.run_until(
            lambda: controller.conveyor_guard.permitted(), max_seconds=10)
        start = bus.submit('conveyor_manual', 'forward:3')
        stop = bus.submit('conveyor_stop')

        recorded = len(recorder.events)
        stack.harness.step()

        # The queued start was discarded by the bus: only the stop ran.
        assert all(not enabled for _channel, enabled
                   in recorder.events[recorded:])
        assert controller.conveyor_operations.get(start.operation_id) is None
        assert controller.conveyor_operations.get(stop.operation_id)['state'] == 'done'
        assert recorder.all_off()
    finally:
        stack.close()


def test_manual_pulse_is_recorded_and_stop_files_both_verdicts(tmp_path):
    stack, recorder, bus = _make_stack(tmp_path, None)
    controller = stack.harness.controller
    try:
        assert stack.harness.run_until(
            lambda: controller.conveyor_guard.permitted(), max_seconds=10)
        start = bus.submit('conveyor_manual', 'backward:2')
        stack.harness.step()
        running = controller.conveyor_operations.get(start.operation_id)
        assert running['state'] == 'running'
        assert running['action'] == 'backward'
        assert running['seconds'] == 2.0
        assert recorder.states[DO_BACKWARD] is True

        stop = bus.submit('conveyor_stop')
        stack.harness.step()

        assert controller.conveyor_operations.get(start.operation_id)['state'] == 'done'
        assert controller.conveyor_operations.get(stop.operation_id)['state'] == 'done'
        assert recorder.all_off()

        # The status snapshot is what the page polls: the verdicts must be in
        # it under the same operation ids the API returned.  The harness stub
        # clock cannot build a full snapshot (no ROS clock arithmetic), so the
        # conveyor block itself is asserted through its own source of truth.
        conveyor = controller.conveyor_operations.snapshot()
        operation_ids = [item['operation_id'] for item in conveyor]
        assert stop.operation_id in operation_ids
        assert conveyor[0]['state'] == 'done'
    finally:
        stack.close()


def test_static_deploy_reason_is_reported_and_no_output_is_written(tmp_path):
    """A deployment that disables the belt GPIO must stay fully unbound."""

    stack = DockStack(tmp_path)
    recorder = OutputRecorder()
    store = ConveyorTaskStore(Path(tmp_path) / 'conveyor-task.json')
    controller = stack.harness.controller
    reason = '静态部署：传送带 GPIO 已禁用（存在 conveyor_io_disabled）'
    assert controller.configure_conveyor(None, store, reason) is False
    assert controller.conveyor_outputs is None
    assert controller.conveyor_runner is None
    bus = CommandBus()
    stack.harness.configure(bus)
    try:
        start = bus.submit('conveyor_manual', 'forward')
        stack.harness.step()
        record = controller.conveyor_operations.get(start.operation_id)
        assert record['state'] == 'rejected'
        assert reason in record['message']
        # Stop is still accepted (it is a safety action) and writes nothing.
        stop = bus.submit('conveyor_stop')
        stack.harness.step()
        assert controller.conveyor_operations.get(stop.operation_id)['state'] == 'done'
        assert recorder.events == []
        assert recorder.all_off()
    finally:
        stack.close()


def test_manual_pulse_honours_the_requested_duration(tmp_path):
    stack, recorder, bus = _make_stack(tmp_path, None)
    controller = stack.harness.controller
    try:
        assert stack.harness.run_until(
            lambda: controller.conveyor_guard.permitted(), max_seconds=10)
        start = bus.submit('conveyor_manual', 'forward:60')
        stack.harness.step()
        assert recorder.states[DO_FORWARD] is True
        deadline = controller._conveyor_manual_deadline
        assert 59.9 < deadline - stack.harness.clock.now_s <= 60.
        assert stack.harness.run_until(
            lambda: stack.harness.clock.now_s >= deadline - .2, max_seconds=60.)
        assert recorder.states[DO_FORWARD] is True
        assert stack.harness.run_until(
            lambda: not controller.conveyor_outputs.states[DO_FORWARD], max_seconds=1.)
        record = controller.conveyor_operations.get(start.operation_id)
        assert record['state'] == 'done'
        assert record['message'] == '手动动作到时'
        assert recorder.all_off()
    finally:
        stack.close()
