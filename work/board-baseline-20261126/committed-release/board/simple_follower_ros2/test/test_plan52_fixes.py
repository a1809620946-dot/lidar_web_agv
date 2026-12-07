"""Plan 52 (R1-R9): regression tests for the acceptance-review blocking items.

Each test names the review item it closes.  Production paths are exercised where
the review found a gap (dispatch gates, live permission, continuous trace); pure
config/geometry checks stay pure.
"""

import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time
import uuid

import pytest

from simple_follower_ros2 import implementation_id as runtime_identity
from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.line_capture_pilot import (
    PHASE_CORRECT,
    PHASE_DEPARTURE,
    PHASE_VERIFY,
    LineCapturePilot,
)
from simple_follower_ros2.ordinary_arrival import (
    FAIL_BRAKING_UNVERIFIED,
    FAIL_CONFIG_INVALID,
    FAIL_CONFIG_STALE,
    FAIL_FEEDBACK_STALE,
    FAIL_IMPLEMENTATION_INCOMPLETE,
    FAIL_POLICY_UNSUPPORTED,
    FAIL_TURN_NOT_ALLOWED,
    FAIL_YAW_REVERSED,
    FAIL_YAW_STALLED,
    MotionSample,
    apply_reference_offset,
    effective_control_parameters,
    line_stop_config_from_dict,
    line_stop_software_readiness,
)
from simple_follower_ros2.path_guidance import brake_bound
from simple_follower_ros2.topology import Edge, GraphSnapshot, Node
from simple_follower_ros2.waypoint_pilot import PilotState
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.control import (
    ControlArbiter, ModeManager)
from simple_follower_ros2.web_backend.pose_gate import PoseGate
from simple_follower_ros2.web_backend.site_service import (
    ApiError, SiteService)
from simple_follower_ros2.web_backend.state import SharedStatus

from line_stop_ui_fixture import Gateway, measured_config, write_map
from test_line_capture_pilot import feed, straight

ACTIVATE = 'STATION_LINE_STOP_V2_ACTIVATE'
V3_ENABLE = 'STATION_PILOT_V3_ENABLE'
TEST_EVIDENCE = 'STATION_LINE_STOP_V2_TEST_EVIDENCE'
ISOLATED_ENV = (ACTIVATE, V3_ENABLE, TEST_EVIDENCE, 'S100_TRACE_ROOT',
                'STATION_ORDINARY_STOP_CONFIG', 'S100_TRACE')


@pytest.fixture(autouse=True)
def _isolate_process_state():
    """These tests own board switches and the controller's clock for a moment.

    Both are process-wide (the controller reads ``os.environ`` and the harness
    replaces ``station_demo.time``), so leaving them behind would silently change
    every later test.  Restore the environment and the real clock afterwards.
    """

    saved = {key: os.environ.get(key) for key in ISOLATED_ENV}
    saved_clock = None
    try:
        import station_harness
        module = station_harness.load_station_module()
        saved_clock = module.time
    except Exception:  # noqa: BLE001 - stub setup only
        module = None
    yield
    for key, value in saved.items():
        if value is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = value
    if module is not None and saved_clock is not None:
        module.time = saved_clock


# ----------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------
def config_with(**measurements):
    """Measured fixture config with specific site measurements.

    The evidence is *not* test-only here: these tests are about parameter
    binding, so ``site_ready`` must be reachable without the isolated-instance
    override.
    """

    data = measured_config('warehouse', 1, 1)
    data['evidence']['test_only'] = False
    data['site_measurements'].update(measurements)
    return data


def parse(data):
    return line_stop_config_from_dict(data)


def pilot_from(config):
    return LineCapturePilot(straight(), arrival_config=config.to_snapshot())


def harness_stack(tmp_path, *, activate=True, v3=True, test_evidence=True,
                  seed=7, start_pose=(-2.0, 0.0, 0.0), names=('n1', 'n2', 'n3')):
    """Real store + service + controller harness sharing one command bus."""

    from station_harness import StationHarness

    root = Path(tmp_path)
    store = SiteStore(root / 'data')
    map_record = store.import_map(write_map(root), name='warehouse')
    store.activate_map(map_record['id'], map_record['revision'])
    graph = GraphSnapshot(
        map_record['id'], map_record['revision'], 0,
        (Node('n1', 'station', 'N1', -2.0, 0.0),
         Node('n2', 'station', 'N2', 0.04, 0.0),
         Node('n3', 'station', 'N3', 0.04, 2.0)),
        (Edge('e12', 'n1', 'n2'), Edge('e23', 'n2', 'n3'),
         Edge('e32', 'n3', 'n2')),
    )
    saved = store.save_graph(graph, 0)
    config_path = root / 'line_stop_v2.json'
    config_path.write_text(
        json.dumps(measured_config(map_record['id'], map_record['revision'],
                                   saved.graph_revision), ensure_ascii=False),
        encoding='utf-8')
    status = SharedStatus({
        'state': 'IDLE', 'mode': 'TOPOLOGY', 'status_mono': time.monotonic(),
        'base_available': True, 'lidar_available': True,
        'amcl_available': True, 'imu_bias_ready': True,
        'imu_bias_fresh': True, 'imu_data_fresh': True,
        'tf_fresh': True, 'scan_fresh': True, 'base_fresh': True,
        'pose_required': False, 'pose_confirmed': True,
        'active_map_id': map_record['id'],
        'active_map_revision': map_record['revision'],
    })
    bus = CommandBus()
    # The switches are read when the service and the controller are built, so
    # they must be set before either exists.
    os.environ[ACTIVATE] = '1' if activate else '0'
    os.environ[V3_ENABLE] = '1' if v3 else '0'
    os.environ[TEST_EVIDENCE] = '1' if test_evidence else '0'
    service = SiteService(
        store, Gateway(), ModeManager(), ControlArbiter(), PoseGate(), bus,
        status, ordinary_config_path=str(config_path),
        allow_test_evidence=test_evidence)
    harness = StationHarness(store, config_path, start_pose=start_pose,
                             seed=seed, station_names=names,
                             trace_root=str(root / 'trace'))
    harness.configure(bus)
    return {
        'store': store, 'service': service, 'bus': bus, 'harness': harness,
        'config_path': config_path, 'map': map_record,
        'graph': graph, 'harness_dir': root,
        'trace_root': root / 'trace',
    }


def place_at_start(harness, store, mission_id):
    mission = store.get_mission(mission_id)
    points = mission['route']['points']
    x, y = float(points[0]['x']), float(points[0]['y'])
    yaw = math.atan2(float(points[1]['y']) - y, float(points[1]['x']) - x)
    harness.plant.place(x, y, yaw)


def create_mission(stack, profile='nav_line_stop_v2', start='n1', goal='n3'):
    payload = {'start_node': start, 'goal_node': goal, 'kind': 'NAV_ONLY',
               'execution_profile': profile,
               # The real HTTP page always sends a request id; the trace must
               # carry it (plan 54 G3), so the production-path test does too.
               'request_id': 'req-' + uuid.uuid4().hex[:12]}
    preview = stack['service'].plan_route(payload)
    payload['preview_route_hash'] = preview['preview_route_hash']
    return stack['service'].create_mission(payload)


def run_stream(harness, step_fn, max_steps=4000, dt=0.05):
    """Step the production tick while calling ``step_fn(index)`` each cycle."""

    for index in range(max_steps):
        harness.step(dt)
        if step_fn(index):
            return True
    return False


# ======================================================================
# R1: measured braking data must be the parameters the controller uses
# ======================================================================
def test_r1_measured_values_become_the_control_parameters():
    config = parse(config_with(tau_bound_s=2.0, a_brake_min_m_s2=0.02))
    assert config.effective['bound'] is True
    assert config.effective['source'] == 'site_measurement'
    assert config.guidance.tau_bound_s == pytest.approx(2.0)
    assert config.guidance.a_brake_min == pytest.approx(0.02)
    # The braking envelope is now the measured one, not the candidate one.
    assert brake_bound(0.03, config.guidance) == pytest.approx(
        0.03 * 2.0 + 0.03 ** 2 / (2 * 0.02) + 0.005)
    assert brake_bound(0.03, config.guidance) > 0.08


def test_r1_snapshot_preview_and_controller_share_one_set_of_numbers():
    config = parse(config_with(tau_bound_s=2.0, a_brake_min_m_s2=0.02))
    snapshot = config.to_snapshot()
    pilot = LineCapturePilot(straight(), arrival_config=snapshot)
    assert pilot.guidance.tau_bound_s == pytest.approx(config.guidance.tau_bound_s)
    assert pilot.guidance.a_brake_min == pytest.approx(config.guidance.a_brake_min)
    assert snapshot['effective_control']['tau_bound_s'] == pytest.approx(2.0)
    # The frozen snapshot carries the same effective block the pilot exposes.
    assert pilot.snapshot()['effective_control'] == snapshot['effective_control']


def test_r1_hash_changes_when_the_measurement_changes():
    first = parse(config_with(tau_bound_s=0.20, a_brake_min_m_s2=0.10))
    second = parse(config_with(tau_bound_s=2.0, a_brake_min_m_s2=0.02))
    assert first.config_hash() != second.config_hash()
    assert first.guidance.tau_bound_s != second.guidance.tau_bound_s


def test_r1_non_conservative_override_is_refused():
    data = config_with(tau_bound_s=2.0, a_brake_min_m_s2=0.02)
    data['control_binding'] = {'tau_bound_s': 0.5, 'a_brake_min_m_s2': None}
    with pytest.raises(Exception) as error:
        parse(data)
    assert getattr(error.value, 'code', '') == FAIL_BRAKING_UNVERIFIED

    data['control_binding'] = {'tau_bound_s': None, 'a_brake_min_m_s2': 0.5}
    with pytest.raises(Exception) as error:
        parse(data)
    assert getattr(error.value, 'code', '') == FAIL_BRAKING_UNVERIFIED


def test_r1_conservative_override_is_used_and_reported():
    data = config_with(tau_bound_s=2.0, a_brake_min_m_s2=0.02)
    data['control_binding'] = {'tau_bound_s': 3.0, 'a_brake_min_m_s2': 0.01}
    config = parse(data)
    assert config.effective['source'] == 'conservative_override'
    assert config.effective['conservative'] is True
    assert config.guidance.tau_bound_s == pytest.approx(3.0)
    assert config.guidance.a_brake_min == pytest.approx(0.01)
    assert config.site_ready() is True


def test_r1_unmeasured_site_keeps_candidates_and_is_not_ready():
    data = config_with()
    for key in ('tau_bound_s', 'a_brake_min_m_s2'):
        data['site_measurements'][key] = None
    config = parse(data)
    assert config.effective['bound'] is False
    assert config.effective['source'] == 'candidate_unmeasured'
    assert config.site_ready() is False


def test_r1_tampered_snapshot_is_refused_by_the_controller():
    config = parse(config_with(tau_bound_s=2.0, a_brake_min_m_s2=0.02))
    snapshot = config.to_snapshot()
    snapshot['guidance_params']['tau_bound_s'] = 0.2
    with pytest.raises(ValueError) as error:
        LineCapturePilot(straight(), arrival_config=snapshot)
    assert '不一致' in str(error.value)


def test_r1_reference_point_offset_is_applied_to_the_pose_only():
    x, y, yaw = apply_reference_offset((1.0, 2.0, math.pi / 2.0),
                                       (0.5, 0.0, 0.0))
    assert x == pytest.approx(1.0)
    assert y == pytest.approx(2.5)
    assert yaw == pytest.approx(math.pi / 2.0)
    # Identity when unmeasured.
    assert apply_reference_offset((1.0, 2.0, 0.3), None) == (1.0, 2.0, 0.3)


def test_r1_configured_reference_offset_shifts_the_measured_pose():
    data = config_with(reference_point_offset_m=[0.1, 0.0, 0.0])
    config = parse(data)
    pilot = LineCapturePilot(straight(), arrival_config=config.to_snapshot())
    # A chassis pose 10 cm behind the control point is exactly on the axis.
    result = feed(pilot, -0.1, 0.0, 0.0, 0.0, 0.0)
    assert result.state != PilotState.FAILED
    assert pilot._last_pose[0] == pytest.approx(0.0)


def test_r1_inconsistent_body_geometry_blocks_the_site():
    data = config_with(robot_radius_m=0.30, clearance_margin_m=0.10,
                       spin_envelope_radius_m=0.35)
    config = parse(data)
    codes = [code for code, _message in config.blockers()]
    assert FAIL_CONFIG_INVALID in codes
    assert config.site_ready() is False


# ======================================================================
# R7: 3 deg acceptance, 1 deg exit, no fixed minimum turn rate
# ======================================================================
def _stopped_pilot():
    pilot = LineCapturePilot(straight())
    pilot._begin_segment(1, 1.0)
    pilot._enter_brake(1.0, {'r': 0.02}, 0.0, 0.005, 'test')
    return pilot


def test_r7_two_degrees_is_accepted_without_another_rotation():
    pilot = _stopped_pilot()
    result = None
    for step in range(1, 12):
        result = feed(pilot, 2.02, 0.0, math.radians(2.0),
                      1.0 + step / 10.0, 101.0 + step / 10.0)
        if result.event == 'node_yaw_correction_begin':
            break
    assert result.event != 'node_yaw_correction_begin'
    assert pilot.phase == PHASE_VERIFY


def test_r7_more_than_three_degrees_still_starts_a_correction():
    pilot = _stopped_pilot()
    result = None
    for step in range(1, 12):
        result = feed(pilot, 2.02, 0.0, math.radians(3.6),
                      1.0 + step / 10.0, 101.0 + step / 10.0)
        if result.event == 'node_yaw_correction_begin':
            break
    assert result.event == 'node_yaw_correction_begin'
    assert pilot.phase == PHASE_CORRECT


def test_r7_no_fixed_minimum_turn_rate_by_default():
    pilot = LineCapturePilot(straight())
    assert pilot.stop.correction_min_rad_s == 0.0
    # Proportional: a smaller error commands a smaller rate.
    small = pilot._turn_rate(math.radians(1.5), 0.1)
    large = pilot._turn_rate(math.radians(6.0), 0.1)
    assert 0.0 < small < large <= 0.1
    assert small == pytest.approx(math.radians(1.5) * 1.8)


# ======================================================================
# R4: departure alignment needs the response guard and a phase budget
# ======================================================================
def _departure_pilot(**params):
    pilot = LineCapturePilot(straight())
    pilot._begin_segment(1, 1.0)
    return pilot


def test_r4_departure_stall_is_a_bounded_failure():
    pilot = _departure_pilot()
    events = []
    result = None
    for step in range(1, 121):
        now = 1.0 + step / 10.0
        result = feed(pilot, 0.0, 0.0, math.radians(5.0), now, 100.0 + now,
                      wz=0.0)
        events.append((now, result.reason))
        if result.state == PilotState.FAILED:
            break
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_YAW_STALLED
    assert result.linear == 0.0 and result.angular == 0.0
    assert result.message


def test_r4_departure_reversed_response_fails_fast():
    pilot = _departure_pilot()
    result = None
    now = 1.0
    for step in range(1, 121):
        now = 1.0 + step / 10.0
        # Heading -5 deg means the axis is +5 deg to the left, so the command is
        # positive; the chassis reports a negative rate: reversed response.
        result = feed(pilot, 0.0, 0.0, -math.radians(5.0), now, 100.0 + now,
                      wz=-0.03)
        if result.state == PilotState.FAILED:
            break
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_YAW_REVERSED
    assert now < 26.0, 'must fail before the 30 s phase budget'


def test_r4_departure_without_feedback_never_commands_motion():
    pilot = _departure_pilot()
    pose = type('Pose', (), {'x': 0.0, 'y': 0.0, 'yaw': math.radians(5.0)})()
    result = pilot.update(pose, 1.1, 101.1, motion=None)
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_FEEDBACK_STALE
    assert result.linear == 0.0 and result.angular == 0.0


def test_r4_budget_covers_reaching_the_angle_but_never_stopping():
    pilot = _departure_pilot()
    result = None
    now = 1.0
    for step in range(1, 400):
        now = 1.0 + step / 10.0
        result = feed(pilot, 0.0, 0.0, 0.0, now, 100.0 + now, wz=0.02)
        if result.state == PilotState.FAILED:
            break
    assert result.state == PilotState.FAILED
    assert now <= 1.0 + 30.5, 'the 30 s departure budget must not be bypassed'


# ======================================================================
# R9: a broken site file must not break the readiness endpoint
# ======================================================================
def test_r9_broken_config_returns_a_structured_not_ready_block():
    service = SiteService.__new__(SiteService)
    service.allow_test_evidence = False
    service.line_stop_activated = False
    service.line_stop_checkpoint = None

    def broken():
        raise ApiError('synthetic malformed configuration',
                       code=FAIL_CONFIG_INVALID)

    service.ordinary_config = broken
    block = service._line_stop_block()
    assert block['site_ready'] is False
    assert block['ready'] is False
    assert block['blockers']
    assert any(item['code'] == FAIL_CONFIG_INVALID
               for item in block['blockers'])


def test_r9_generic_parse_error_also_returns_not_ready():
    service = SiteService.__new__(SiteService)
    service.allow_test_evidence = False
    service.line_stop_activated = False
    service.line_stop_checkpoint = None

    def broken():
        raise RuntimeError('disk on fire')

    service.ordinary_config = broken
    block = service._line_stop_block()
    assert block['site_ready'] is False
    assert block['ready'] is False


# ======================================================================
# R6: the implementation identity covers the real release
# ======================================================================
def test_r6_editing_the_control_node_changes_the_identity(tmp_path):
    package = runtime_identity.package_dir()
    missing = runtime_identity.missing_files()
    assert missing == []
    for name in ('station_demo.py', 'station_web.py', 'web/workbench.js',
                 'web_backend/commands.py', 'teleop.py',
                 'web_backend/lifecycle.py', 'web_backend/security.py',
                 'web/geometry.js'):
        assert name in runtime_identity.RUNTIME_FILES + \
            runtime_identity.WEB_BACKEND_FILES
    target = tmp_path / 'pkg'
    target.mkdir()
    for name, source in runtime_identity.required_paths(package):
        destination = target / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
    before = runtime_identity.compute_implementation_id(target)
    for name in ('station_demo.py', 'web_backend/lifecycle.py',
                 'teleop.py', 'web/geometry.js'):
        with (target / name).open('a', encoding='utf-8') as handle:
            handle.write('\n# audit-only change\n')
        after = runtime_identity.compute_implementation_id(target)
        assert after != before, f'{name} is not part of the identity'
        before = after


def test_r6_missing_required_file_is_reported_not_skipped(tmp_path):
    target = tmp_path / 'pkg'
    target.mkdir()
    for name, source in runtime_identity.required_paths():
        destination = target / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
    complete = runtime_identity.compute_implementation_id(target)
    (target / 'web' / 'workbench.js').unlink()
    missing = runtime_identity.missing_files(target)
    assert 'web/workbench.js' in missing
    assert runtime_identity.compute_implementation_id(target) != complete
    with pytest.raises(RuntimeError):
        runtime_identity.write_manifest(target / 'manifest.json', root=target)
    readiness = line_stop_software_readiness(
        'impl-x', missing_files=missing)
    assert readiness['software_ready'] is False
    assert readiness['blockers'][0]['code'] == FAIL_IMPLEMENTATION_INCOMPLETE


def test_r6_preflight_staged_release_lists_every_required_file(tmp_path):
    sys.path.insert(0, str(runtime_identity.repo_root() / 'scripts'))
    import importlib
    preflight = importlib.import_module('deployment-preflight')
    target = tmp_path / 'staging'
    payload = preflight.stage(target)
    recorded = {entry['path'] for entry in payload['files']}
    prefix = f'{runtime_identity.PACKAGE_RELATIVE}/'
    for name in runtime_identity.RUNTIME_FILES + \
            runtime_identity.WEB_BACKEND_FILES:
        assert prefix + name in recorded, f'{name} missing from release listing'
    assert payload['install_metadata']
    assert payload['missing_install_metadata'] == []
    # A staged package missing a file must fail verification.
    (target / runtime_identity.PACKAGE_RELATIVE / 'station_demo.py').unlink()
    result = preflight.verify(target, None, tmp_path / 'archive')
    assert result['ok'] is False
    assert any('暂存文件缺失' in item or '发布清单列出但树中不存在' in item
               for item in result['problems'])


# ======================================================================
# R2 + R3: production dispatch gates and the live permission gate
# ======================================================================
def _nonzero(commands):
    return [item for item in commands
            if abs(item[1]) > 1e-9 or abs(item[2]) > 1e-9]


def _mission_state(store, mission_id):
    return store.get_mission(mission_id)['state']


def _wait_terminal(store, mission_id, harness, max_steps=400):
    terminal = ('SUCCEEDED', 'FAILED', 'CANCELED')
    return run_stream(
        harness,
        lambda _index: _mission_state(store, mission_id) in terminal,
        max_steps=max_steps)


@pytest.mark.parametrize('v3,activation,expected', [
    (True, True, ''),
    (True, False, 'EXECUTION_PROFILE_UNSUPPORTED'),
    (False, True, 'PILOT_V3_DISABLED'),
    (False, False, 'PILOT_V3_DISABLED'),
])
def test_r2_both_board_switches_are_required(tmp_path, v3, activation,
                                             expected):
    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    os.environ[V3_ENABLE] = '1' if v3 else '0'
    os.environ[ACTIVATE] = '1' if activation else '0'
    harness = stack['harness']
    if expected:
        started = _wait_terminal(stack['store'], mission['id'], harness,
                                 max_steps=400)
        assert started, 'the controller must close the refused mission'
        row = stack['store'].get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == expected
        assert harness.controller.pilot is None, \
            'a refused start must not build a live pilot'
        assert _nonzero(harness.commands) == [], \
            'a refused start must never publish a non-zero velocity'
    else:
        run_stream(harness, lambda _index: (
            harness.controller.pilot is not None
            and len(_nonzero(harness.commands)) > 0), max_steps=400)
        assert harness.controller.pilot is not None
        assert harness.controller.active_profile == 'nav_line_stop_v2'
        assert harness.controller.pilot_mode == 'navigation_v3'
        assert len(_nonzero(harness.commands)) > 0
        stack['bus'].submit('cancel', None)
        _wait_terminal(stack['store'], mission['id'], harness)
        assert _mission_state(stack['store'], mission['id']) == 'CANCELED'
        assert _nonzero(harness.commands[-3:]) == []


def test_r2_v2_activation_does_not_bypass_the_v3_interlock(tmp_path):
    """The exact review reproduction, on the production dispatcher."""

    stack = harness_stack(tmp_path, v3=False, activate=True)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    harness = stack['harness']
    _wait_terminal(stack['store'], mission['id'], harness)
    row = stack['store'].get_mission(mission['id'])
    assert row['state'] == 'FAILED'
    assert row['reason_code'] == 'PILOT_V3_DISABLED'
    assert harness.controller.pilot is None
    assert _nonzero(harness.commands) == []


def _start_and_reach(harness, predicate, max_steps=1200):
    reached = harness.run_until(predicate, max_seconds=max_steps * 0.05)
    assert reached, 'mission never reached the expected phase'


def test_r3_revoking_spin_permission_stops_the_rotation(tmp_path):
    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    harness = stack['harness']
    _start_and_reach(harness, lambda: harness.controller.pilot is not None
                     and harness.controller.pilot.phase == PHASE_DEPARTURE
                     and harness.controller.state == 'COARSE', max_steps=400)
    writable = json.loads(stack['config_path'].read_text(encoding='utf-8'))
    writable['permissions']['spin_node_ids'] = ['n2', 'n3']
    stack['config_path'].write_text(json.dumps(writable, ensure_ascii=False),
                                    encoding='utf-8')
    before = len(harness.commands)
    harness.step()
    problem = harness.controller._last_permission_problem
    assert problem is not None
    assert problem['code'] == FAIL_TURN_NOT_ALLOWED
    tail = harness.commands[before:]
    assert tail, 'the gate runs on a production tick'
    assert _nonzero(tail) == [], 'the revocation tick must be zero velocity'
    assert harness.controller.pilot is None or not harness.controller.pilot.active
    _wait_terminal(stack['store'], mission['id'], harness)
    row = stack['store'].get_mission(mission['id'])
    assert row['state'] == 'FAILED'
    assert row['reason_code'] == FAIL_TURN_NOT_ALLOWED
    assert row['stop_confirmed'] == 1


def test_r3_removing_the_permission_file_stops_the_route(tmp_path):
    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    harness = stack['harness']
    _start_and_reach(harness, lambda: harness.controller.pilot is not None
                     and harness.controller.pilot.phase == 'TRACK_LINE',
                     max_steps=800)
    stack['config_path'].unlink()
    before = len(harness.commands)
    harness.step()
    assert harness.controller._last_permission_problem is not None
    assert _nonzero(harness.commands[before:]) == []
    _wait_terminal(stack['store'], mission['id'], harness)
    row = stack['store'].get_mission(mission['id'])
    assert row['state'] == 'FAILED'
    assert row['reason_code'] == FAIL_POLICY_UNSUPPORTED


def test_r3_changed_site_numbers_stop_the_route(tmp_path):
    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    harness = stack['harness']
    _start_and_reach(harness, lambda: harness.controller.pilot is not None
                     and harness.controller.pilot.phase == 'TRACK_LINE',
                     max_steps=800)
    writable = json.loads(stack['config_path'].read_text(encoding='utf-8'))
    writable['site_measurements']['a_brake_min_m_s2'] = 0.05
    stack['config_path'].write_text(json.dumps(writable, ensure_ascii=False),
                                    encoding='utf-8')
    before = len(harness.commands)
    harness.step()
    assert harness.controller._last_permission_problem['code'] == \
        FAIL_CONFIG_STALE
    assert _nonzero(harness.commands[before:]) == []
    _wait_terminal(stack['store'], mission['id'], harness)
    row = stack['store'].get_mission(mission['id'])
    assert row['state'] == 'FAILED'
    assert row['reason_code'] == FAIL_CONFIG_STALE


# ======================================================================
# R8: continuous evidence from the production dispatch
# ======================================================================
def test_r8_production_mission_writes_continuous_trace(tmp_path):
    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    harness = stack['harness']
    harness.run_until_settled(max_seconds=180.0)
    row = stack['store'].get_mission(mission['id'])
    assert row['state'] == 'SUCCEEDED'
    health = harness.controller.trace_health()
    assert health['enabled'] is True
    assert health['samples_dropped'] == 0

    directory = stack['trace_root'] / health['run_id']
    lines = (directory / 'controller.jsonl').read_text(
        encoding='utf-8').splitlines()
    rows = [json.loads(line) for line in lines]
    ticks = [item for item in rows if item['kind'] == 'route_tick']
    assert len(ticks) > 100, f'only {len(ticks)} continuous samples'
    sample = ticks[len(ticks) // 2]
    for key in ('mission_id', 'route_hash', 'config_hash', 'implementation_id',
                'requested_profile', 'active_profile', 'node_id',
                'arrival_phase', 'map_pose', 'e_cross', 'e_psi', 'e_yaw',
                'v_cmd', 'w_cmd', 'measured_vx', 'measured_wz', 'pose_stamp',
                'odom_stamp', 'tau_bound_s', 'a_brake_min', 'dropped_records',
                'trace_schema_version'):
        assert key in sample, f'trace row misses {key}'
    # Plan 54 G3: the row must actually carry the paired pose, the same-time
    # map->odom, the applied psi_ref and the real mission identity.
    paired = [item for item in ticks if item.get('odom_pose_status') == 'paired']
    assert paired, 'no route_tick has a paired odometry pose'
    for item in paired[:20]:
        assert item['odom_pose']['x'] is not None
        assert item['map_to_odom_at_stamp']['valid'] is True
        assert abs(item['map_to_odom_at_stamp']['yaw']) < 0.2
        assert item['psi_ref'] is not None or item['psi_ref_status'] in (
            'phase_not_applicable', 'unavailable')
        assert item['request_id']
        assert item['generation'] is not None
    edge_rows = [item for item in ticks
                 if item.get('incoming_edge_status') == 'value']
    assert edge_rows, 'no route_tick names its incoming edge'
    assert sample['mission_id'] == mission['id']
    assert sample['config_hash'] == row['route']['config_hash']
    # R1 and R8 meet here: the row names the measured braking numbers.
    assert sample['tau_bound_s'] == pytest.approx(0.25)
    assert sample['a_brake_min'] == pytest.approx(0.12)
    phases = {item['arrival_phase'] for item in ticks}
    for phase in ('TRACK_LINE', 'TERMINAL_STRAIGHT', 'BRAKE_CONFIRM',
                  'VERIFY_STOP'):
        assert phase in phases, f'no continuous sample in {phase}'
    switch_rows = [item for item in ticks if item.get('phase_switch')]
    assert switch_rows, 'phase changes must be recorded immediately'
    # 10 Hz target: the mission ran tens of seconds of simulated time.
    duration = ticks[-1]['monotonic_now'] - ticks[0]['monotonic_now']
    assert len(ticks) >= 0.8 * duration * 10.0 - 2
