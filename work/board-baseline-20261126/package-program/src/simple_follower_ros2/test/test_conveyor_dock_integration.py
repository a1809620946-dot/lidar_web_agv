"""Plan 123 C08: conveyor stop semantics inside the real dock mission chain.

Everything here drives the production ``StationController`` on the stubbed ROS
harness: real command bus, real mission chain, real interlock and permit code.
The only replaced boundary is the output writer, which records writes in memory.
"""

from pathlib import Path

from simple_follower_ros2.conveyor_control import DO_BACKWARD, DO_FORWARD
from simple_follower_ros2.conveyor_tasks import ConveyorTaskStore
from simple_follower_ros2.web_backend.commands import CommandBus
from test_dock_mission_chain import DockStack


class OutputRecorder:
    def __init__(self):
        self.events = []
        self.states = {channel: False for channel in range(8)}

    def write(self, channel, enabled):
        self.events.append((channel, enabled))
        self.states[channel] = bool(enabled)

    def all_off(self):
        return not any(self.states.values())


def _make_stack(tmp_path, steps):
    stack = DockStack(tmp_path)
    recorder = OutputRecorder()
    store = ConveyorTaskStore(Path(tmp_path) / 'conveyor-task.json')
    if steps is not None:
        store.save({'steps': steps})
    stack.harness.controller.configure_conveyor(recorder.write, store)
    bus = CommandBus()
    stack.harness.configure(bus)
    return stack, recorder, bus


def test_dock_task_finishes_before_reverse_return(tmp_path):
    stack, recorder, _bus = _make_stack(tmp_path, [
        {'action': 'backward', 'value': 0.2},
        {'action': 'stop', 'value': 0.2},
        {'action': 'forward', 'value': 0.2},
    ])
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert controller.task_indicator() == 'green'
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', (
            row.get('reason_code'), row.get('reason_message'),
            row.get('root_cause'), row.get('phase'))
        assert recorder.events.index((DO_BACKWARD, True)) < recorder.events.index((DO_FORWARD, True))
        task_index = next(i for i, item in enumerate(stack.history)
                          if item[0] == 'CONVEYOR_TASK')
        return_index = next(i for i, item in enumerate(stack.history)
                            if item[0] == 'RETURN')
        assert task_index < return_index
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
