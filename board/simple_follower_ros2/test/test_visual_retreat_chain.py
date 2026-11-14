"""Plan 79: the visual reverse experiment through the *real* controller.

The chain is the production one, only the sensor boundaries are simulated:

``start_mission`` -> coarse pilot -> internal stop -> gate alignment ->
``WAIT_MARKER`` (freeze the handover visual reference) -> one docking run ->
dock stop confirmation -> ``DockMission.begin_visual_retreat`` ->
``DockingRuntime.start_retreat_for_mission`` -> ``VISUAL_RETREAT`` (v <= 0,
never in-place rotation) -> retreat stop + position proof -> optional
handover-area turn -> ``SUCCEEDED / AT_DOCK``.

The harness feeds the same marker observation to both segments from the plant
pose, so a retreat that only centres the tag but does not return to the handover
position cannot pass.
"""

import math

import pytest

from test_dock_mission_chain import DockStack, read_trace

VISUAL_POLICY = {
    'mode': 'visual_reverse_experiment',
    'scene': 'lab_clear_corridor',
    'rotation_policy': 'lab_taught_clear_area',
    'speed_m_s': 0.01,
    'near_speed_m_s': 0.005,
    'max_angular_rad_s': 0.08,
    'visual_distance_tolerance_m': 0.03,
    'visual_lateral_tolerance_m': 0.03,
    'visual_yaw_tolerance_deg': 5.0,
    'max_distance_m': 2.0,
    'timeout_s': 300.0,
    'turn_rate_rad_s': 0.10,
    'turn_timeout_s': 90.0,
}


def visual_stack(tmp_path, **overrides):
    policy = dict(VISUAL_POLICY)
    policy.update(overrides)
    # The real 582 tag is wall-mounted: its normal is fixed in the world, so the
    # observation carries the camera yaw change the retreat controller needs.
    return DockStack(tmp_path, speed=0.01, return_policy=policy,
                     fixed_marker_normal=True)


@pytest.fixture
def stack(tmp_path):
    built = visual_stack(tmp_path)
    try:
        yield built
    finally:
        built.close()


@pytest.mark.parametrize('visual', [False, True])
def test_v2_dock_task_starts_and_completes_the_real_return_chain(
        tmp_path, visual, monkeypatch):
    monkeypatch.setenv('STATION_PILOT_V3_ENABLE', '1')
    monkeypatch.setenv('STATION_LINE_STOP_V2_ACTIVATE', '1')
    stack = (visual_stack(tmp_path) if visual else DockStack(tmp_path))
    try:
        mission = stack.start(execution_profile='nav_line_stop_v2')
        controller = stack.harness.controller
        assert stack.run_until(
            lambda: controller.active_profile == 'nav_line_stop_v2'), \
            stack.store.get_mission(mission['id'])
        assert stack.run_until(lambda: controller.state == 'DOCKING'), \
            stack.store.get_mission(mission['id'])
        return_state = 'RETREAT_VISUAL' if visual else 'RETURN'
        assert stack.run_until(lambda: controller.state == return_state)
        assert stack.store.get_mission(mission['id'])['state'] == 'RUNNING'
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row
        assert row['phase'] == 'AT_DOCK'
        assert row['stop_confirmed'] == 1
        assert stack.start_count == 1
        assert stack.store.active_activity() is None
    finally:
        stack.close()


def test_v2_dock_task_still_rejects_a_tampered_dock_snapshot(tmp_path):
    stack = visual_stack(tmp_path)
    try:
        stack.snapshot['snapshot_hash'] = 'tampered'
        mission = stack.create_mission(execution_profile='nav_line_stop_v2')
        stack.step()
        assert not stack.harness.controller.start_mission(mission['id'])
        row = stack.store.get_mission(mission['id'])
        assert row['reason_code'] == 'DOCK_SNAPSHOT_INVALID', row
        assert stack.start_count == 0
        assert all(abs(v) < 1e-9 and abs(w) < 1e-9
                   for _, v, w in stack.history)
    finally:
        stack.close()


def test_visual_retreat_returns_to_handover_and_only_then_succeeds(stack):
    mission = stack.start()
    controller = stack.harness.controller

    assert stack.run_until(lambda: controller.state == 'DOCK_WAIT'), \
        controller.state
    # The reference is frozen from fresh distinct frames *before* the approach.
    assert stack.run_until(
        lambda: controller.dock_mission is not None
        and controller.dock_mission.visual_reference is not None), \
        'handover visual reference was never frozen'
    reference = controller.dock_mission.visual_reference
    assert reference['source'] == 'handover'
    assert reference['distance'] > 0.40
    assert reference['stamp_str']

    assert stack.run_until(lambda: controller.state == 'DOCKING')
    assert stack.start_count == 1
    assert stack.run_until(lambda: controller.state == 'RETREAT_VISUAL'), \
        controller.state
    # Docking success is not mission success: the slot is still owned.
    row = stack.store.get_mission(mission['id'])
    assert row['state'] == 'RUNNING'
    assert row['phase'] == 'VISUAL_RETREAT'
    # The frozen reference never follows a later frame.
    assert controller.dock_mission.visual_reference is reference

    assert stack.run_until_settled()
    row = stack.store.get_mission(mission['id'])
    assert row['state'] == 'SUCCEEDED', row
    assert row['phase'] == 'AT_DOCK'
    assert row['stop_confirmed'] == 1
    assert controller.state == 'DOCKED'
    assert controller.mission_id is None and controller.dock_mission is None
    # One docking run and one retreat run in the same mission.
    assert stack.start_count == 1

    # Reverse-only: no positive linear command, no rotation at standstill.
    retreat_rows = [item for item in stack.history
                    if item[0] == 'RETREAT_VISUAL']
    assert retreat_rows, 'no retreat segment observed'
    for _state, linear, angular in retreat_rows:
        assert linear <= 1e-9
        if abs(linear) <= 1e-9:
            assert abs(angular) <= 1e-9
    assert any(linear < -1e-6 for _state, linear, _ang in retreat_rows)
    # The turn was not configured: no in-place rotation happened.
    turn_rows = [item for item in stack.history if item[0] == 'RETURN_TURN']
    assert not turn_rows

    # The vehicle is really back at the handover, not merely tag-centred.
    assert abs(stack.harness.plant.x - 1.2) <= 0.12, stack.harness.plant.x
    assert abs(stack.harness.plant.y) <= 0.06, stack.harness.plant.y
    assert abs(math.atan2(math.sin(stack.harness.plant.yaw),
                          math.cos(stack.harness.plant.yaw))) <= \
        math.radians(6.0)

    controller._stop_trace()
    trace = read_trace(stack.root / 'trace')
    kinds = [row.get('kind') for row in trace]
    assert 'dock_visual_reference_frozen' in kinds
    assert 'dock_retreat_begin' in kinds
    # The experiment does not run the rear-gated return precheck.
    assert 'dock_return_precheck' not in kinds
    assert 'dock_visual_precheck' in kinds
    began = [row for row in trace if row.get('kind') == 'dock_retreat_begin']
    assert began and began[0]['mode'] == 'visual_reverse'
    assert began[0]['return_policy']['scene'] == 'lab_clear_corridor'
    verify = [row for row in trace if row.get('kind') == 'dock_retreat_verify']
    assert verify and verify[-1]['ok'] is True
    assert verify[-1]['turn_configured'] is False
    success = [row for row in trace
               if row.get('kind') == 'dock_mission_success']
    assert len(success) == 1
    assert success[0]['rear_observation_available'] is False
    assert success[0]['retreat_distance_m'] > 0.20


def test_configured_turn_runs_only_after_the_retreat_stop(tmp_path):
    stack = visual_stack(tmp_path, turn_yaw=math.pi)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETREAT_VISUAL'), \
            controller.state
        assert not [item for item in stack.history
                    if item[0] == 'RETURN_TURN']
        assert stack.run_until(lambda: controller.state == 'RETURN_TURN'), \
            controller.state
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'RUNNING'
        assert row['phase'] == 'RETURN_TURN'
        assert stack.run_until_settled(max_seconds=300.0)
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row
        assert row['phase'] == 'AT_DOCK'
        turn_rows = [item for item in stack.history
                     if item[0] == 'RETURN_TURN']
        assert turn_rows
        # A bounded in-place turn: zero linear, non-zero angular, never above
        # the configured 0.10 rad/s plus plant lag allowance.
        assert all(abs(linear) <= 1e-9 for _s, linear, _w in turn_rows)
        assert any(angular > 0.0 for _s, _l, angular in turn_rows)
        final_yaw = abs(math.atan2(math.sin(stack.harness.plant.yaw),
                                   math.cos(stack.harness.plant.yaw)))
        assert abs(final_yaw - math.pi) <= math.radians(6.0), final_yaw
        # Position is still the handover area after the turn.
        assert abs(stack.harness.plant.x - 1.2) <= 0.12

        controller._stop_trace()
        trace = read_trace(stack.root / 'trace')
        began = [row for row in trace if row.get('kind') == 'dock_turn_begin']
        assert len(began) == 1
        assert began[0]['rear_observation_available'] is False
        assert began[0]['rotation_policy'] == 'lab_taught_clear_area'
        verify = [row for row in trace if row.get('kind') == 'dock_turn_verify']
        assert verify and verify[-1]['ok'] is True
        assert abs(verify[-1]['target_yaw_deg'] - 180.0) < 0.5
    finally:
        stack.close()


def test_a_persistently_blocked_turn_times_out_and_releases_the_slot(tmp_path):
    """Plan 81 P2: waiting for clearance must not suspend the turn's bound."""

    # 0.5 rad at 0.10 rad/s keeps the bound short (max(5, 12.5) = 12.5 s) while
    # still exercising the real dispatcher: retreat -> RETURN_TURN -> blocked.
    stack = visual_stack(tmp_path, turn_yaw=0.5, turn_timeout_s=5.0)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETURN_TURN'), \
            controller.state
        dock_mission = controller.dock_mission
        assert dock_mission is not None and dock_mission.turn_target == 0.5
        bound = dock_mission.turn_remaining_s(stack.harness.clock.now_s)
        assert bound is not None and bound > 0.0

        # An obstacle right next to the chassis never clears: the turn must
        # still end by its own deadline instead of waiting forever.
        stack.harness.scan.ranges = [0.12] * len(stack.harness.scan.ranges)
        cut = len(stack.history)
        assert stack.run_until_settled(max_seconds=90.0), \
            'a blocked turn waited forever'

        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_TURN_BLOCKED', row
        assert row['phase'] == 'RETURN_TURN', row
        assert controller.state in ('IDLE', 'FAULT')
        assert stack.store.active_activity() is None

        # Zero throughout the wait: a blocked turn never rotates.
        wait_rows = stack.history[cut:]
        assert wait_rows
        assert all(abs(linear) <= 1e-9 and abs(angular) <= 1e-9
                   for _state, linear, angular in wait_rows)
        assert not any(item[0] == 'RETURN_TURN' and abs(item[2]) > 1e-9
                       for item in wait_rows)

        controller._stop_trace()
        trace = read_trace(stack.root / 'trace')
        blocked = [item for item in trace
                   if item.get('kind') == 'dock_turn_blocked']
        assert blocked, [item.get('kind') for item in trace]
        assert blocked[-1]['reason']
        assert blocked[-1]['waiting_s'] > 0.0
        failed = [item for item in trace
                  if item.get('kind') == 'dock_mission_failed']
        assert failed and failed[-1]['code'] == 'RETURN_TURN_BLOCKED'
        assert failed[-1]['phase'] == 'RETURN_TURN'
    finally:
        stack.close()


def test_marker_loss_during_retreat_stops_and_fails(tmp_path):
    stack = visual_stack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETREAT_VISUAL')
        # The tag disappears from the camera's forward view while reversing:
        # the retreat must stop and fail, never drive blind for a fixed time.
        stack.marker_x, stack.marker_y = -50.0, 0.0
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] in ('RETREAT_MARKER_LOST',
                                      'RETREAT_TIMEOUT',
                                      'RETREAT_STALLED'), row
        assert controller.state in ('IDLE', 'FAULT')
        tail = [item for item in stack.history if item[0] == 'RETREAT_VISUAL']
        assert tail
        assert all(linear <= 1e-9 for _s, linear, _w in tail)
    finally:
        stack.close()


def test_camera_absent_reports_primary_cause_before_docking(stack):
    mission = stack.start()
    controller = stack.harness.controller
    assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
    # A camera module that never delivers CameraInfo cannot start the detector.
    stack.runtime.camera = {}
    stack.runtime.sample = None
    stack.feed_sensors = lambda: None
    cut = len(stack.history)
    assert stack.run_until_settled(max_seconds=15.)
    row = stack.store.get_mission(mission['id'])
    assert row['reason_code'] == 'RETREAT_REFERENCE_MISSING'
    assert row['phase'] == 'WAIT_MARKER'
    assert 'CAMERA_NOT_READY' in row['reason_message']
    assert '相机' in row['reason_message']
    assert row['stop_confirmed'] == 1
    assert stack.start_count == 0
    assert all(abs(v) < 1e-9 and abs(w) < 1e-9
               for _state, v, w in stack.history[cut:])
    controller._stop_trace()
    waits = [r for r in read_trace(stack.root / 'trace')
             if r.get('kind') == 'dock_visual_reference_wait']
    assert waits and waits[-1]['code'] == 'CAMERA_NOT_READY'


def test_camera_ready_without_tag_is_distinguished_from_camera_absent(stack):
    mission = stack.start()
    controller = stack.harness.controller
    assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
    stack.runtime.sample = None
    stack.marker_x = -50.
    assert stack.run_until_settled(max_seconds=15.)
    row = stack.store.get_mission(mission['id'])
    assert row['reason_code'] == 'RETREAT_REFERENCE_MISSING'
    assert 'TARGET_NOT_SEEN' in row['reason_message']
    assert 'CAMERA_NOT_READY' not in row['reason_message']
    assert stack.start_count == 0


def test_cancel_during_retreat_releases_the_slot(tmp_path):
    stack = visual_stack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETREAT_VISUAL')
        cut = len(stack.harness.commands)
        assert controller.cancel_current_task(mission['id'])
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'CANCELED'
        assert row['reason_code'] == 'OPERATOR_CANCEL'
        tail = stack.harness.commands[cut:]
        assert tail
        assert all(abs(item[1]) <= 1e-9 and abs(item[2]) <= 1e-9
                   for item in tail)
        assert stack.store.active_activity() is None
    finally:
        stack.close()
