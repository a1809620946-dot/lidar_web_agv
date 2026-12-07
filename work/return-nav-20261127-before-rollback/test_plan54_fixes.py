"""Plan 54 G1-G4: the three remaining acceptance gaps.

G1/G2  the release identity and the deployment preflight must cover the real
       release tree and verify the actual bytes/archive that is uploaded;
G3     the continuous trace must carry a same-time paired odometry pose,
       map->odom, psi_ref and the real mission identity;
G4     the acceptance export must keep the sign of the yaw error and group by
       node/direction/load.

Every test uses a throwaway directory or the production harness; the real
repository is only read, and no service/vehicle is touched.
"""

import io
import json
import math
from pathlib import Path
import shutil
import sys
import tarfile
import uuid

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPTS = REPO / 'scripts'
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(REPO / 'board' / 'simple_follower_ros2'))

import importlib.util  # noqa: E402

from simple_follower_ros2 import implementation_id  # noqa: E402


def _load(name):
    path = SCRIPTS / f'{name}.py'
    spec = importlib.util.spec_from_file_location(name.replace('-', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


deployment_preflight = _load('deployment-preflight')
g2_controlled_switch = _load('g2-controlled-switch')
export_mission_evidence = _load('export-mission-evidence')

ISOLATED_ENV = ('STATION_LINE_STOP_V2_ACTIVATE', 'STATION_PILOT_V3_ENABLE',
                'STATION_LINE_STOP_V2_TEST_EVIDENCE', 'S100_TRACE_ROOT',
                'STATION_ORDINARY_STOP_CONFIG', 'S100_TRACE')


@pytest.fixture(autouse=True)
def _restore_process_state():
    """The production harness patches the environment and station_demo.time."""

    import os
    saved = {key: os.environ.get(key) for key in ISOLATED_ENV}
    saved_clock = None
    module = None
    try:
        import station_harness
        module = station_harness.load_station_module()
        saved_clock = module.time
    except Exception:  # noqa: BLE001 - optional stub setup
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
# G1: complete dependency/asset identity
# ----------------------------------------------------------------------
def _copy_runtime_tree(target):
    for name, source in implementation_id.required_paths():
        destination = target / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
    return target


def test_g1_real_dependencies_are_discovered_and_change_the_id(tmp_path):
    for name in ('teleop.py', 'web_backend/lifecycle.py',
                 'web_backend/security.py', 'web/geometry.js'):
        assert name in (implementation_id.RUNTIME_FILES
                        + implementation_id.WEB_BACKEND_FILES), name
    target = _copy_runtime_tree(tmp_path / 'pkg')
    before = implementation_id.compute_implementation_id(target)
    for name in ('teleop.py', 'web_backend/lifecycle.py',
                 'web_backend/security.py', 'web/geometry.js'):
        with (target / name).open('a', encoding='utf-8') as handle:
            handle.write('\n// plan54 identity probe\n')
        after = implementation_id.compute_implementation_id(target)
        assert after != before, f'{name} is outside the release identity'
        before = after


def test_g1_staged_release_covers_the_whole_tree(tmp_path):
    staging = tmp_path / 'staging'
    payload = deployment_preflight.stage(staging)
    recorded = {entry['path'] for entry in payload['files']}
    prefix = f'{implementation_id.PACKAGE_RELATIVE}/'
    for name in ('teleop.py', 'web_backend/lifecycle.py',
                 'web_backend/security.py', 'web/geometry.js',
                 'station_demo.py', 'web/vendor/three.module.min.js'):
        assert prefix + name in recorded, name
    for name in implementation_id.INSTALL_METADATA:
        assert name in recorded, name
    assert not any('/test/' in path or path.endswith('.pyc')
                   for path in recorded)
    assert not any(path.endswith('.md') for path in recorded)
    result = deployment_preflight.verify(staging, None, tmp_path / 'archive',
                                         require_declared=False)
    assert result['ok'] is True, result['problems']
    assert result['staged_recomputed_implementation_id'] == \
        result['staged_implementation_id']


def test_g1_build_verifies_the_archive_that_would_be_uploaded(tmp_path):
    archive = tmp_path / 'release.tar.gz'
    result = deployment_preflight.build(archive)
    assert result['ok'] is True, result['problems']
    assert Path(result['archive']).is_file()
    with tarfile.open(archive, 'r:gz') as handle:
        names = {member.name for member in handle.getmembers()}
    assert 'release_manifest.json' in names
    assert 'simple_follower_ros2/simple_follower_ros2/teleop.py' in names
    assert 'simple_follower_ros2/setup.py' in names


def test_g1_release_inventory_excludes_pytest_temporary_artifacts(tmp_path):
    root = tmp_path / 'release'
    package = root / 'simple_follower_ros2'
    package.mkdir(parents=True)
    (package / 'keep.py').write_text('safe', encoding='utf-8')
    for directory in ('.pytest-tmp-plan112', '.pytest-tmp-release',
                      '.pytest_tmp-old'):
        artifact = package / directory / 'nested'
        artifact.mkdir(parents=True)
        (artifact / 'state.db').write_text('temporary', encoding='utf-8')
    work_artifact = package / 'work' / 'pytest-run' / 'nested'
    work_artifact.mkdir(parents=True)
    (work_artifact / 'state.db').write_text('temporary', encoding='utf-8')
    entries = implementation_id.release_inventory(root)
    names = {name for name, _path in entries}
    assert 'simple_follower_ros2/keep.py' in names
    assert not any('.pytest-tmp' in name or '.pytest_tmp' in name
                   for name in names)
    assert implementation_id.is_excluded(
        'simple_follower_ros2/.pytest-tmp-plan112/state.db')
    assert implementation_id.is_excluded(
        'simple_follower_ros2/work/pytest-run/nested/state.db')


def test_g2_remote_command_decodes_utf8_without_shell_rewrite(monkeypatch):
    import base64
    from types import SimpleNamespace

    command = 'cd "/tmp/含引号" && find . -name "*.bak.*"'
    encoded = base64.b64encode(command.encode('utf-8')).decode('ascii')
    seen = {}

    def fake_run(argv, **kwargs):
        seen['argv'] = argv
        seen['kwargs'] = kwargs
        return SimpleNamespace(returncode=0, stdout='ok\n', stderr='')

    monkeypatch.setattr(g2_controlled_switch.subprocess, 'run', fake_run)
    args = SimpleNamespace(
        encoded_command=encoded, host='board', user='wheeltec',
        key='test-key', timeout=5)
    assert g2_controlled_switch.run_encoded_remote_command(args) == 0
    assert seen['argv'][-1] == command
    assert seen['kwargs']['capture_output'] is True
    assert seen['kwargs']['text'] is True


# ----------------------------------------------------------------------
# G2: verify actual bytes, install metadata and the final archive
# ----------------------------------------------------------------------
def _stage(tmp_path):
    staging = tmp_path / 'staging'
    deployment_preflight.stage(staging)
    return staging


def _manifest_path(staging):
    return staging / implementation_id.RELEASE_MANIFEST_NAME


def _read_manifest(staging):
    return json.loads(_manifest_path(staging).read_text(encoding='utf-8'))


def _write_manifest(staging, payload):
    _manifest_path(staging).write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + '\n',
        encoding='utf-8')


def test_g2_top_level_id_disagreeing_with_bytes_is_rejected(tmp_path):
    staging = _stage(tmp_path)
    victim = (staging / implementation_id.PACKAGE_RELATIVE
              / 'station_demo.py')
    victim.write_text(victim.read_text(encoding='utf-8')
                      + '\n# audit-only repack\n', encoding='utf-8')
    manifest = _read_manifest(staging)
    entry = next(item for item in manifest['files']
                 if item['path'].endswith('/station_demo.py'))
    data = victim.read_bytes()
    import hashlib
    entry['sha256'] = hashlib.sha256(data).hexdigest()
    entry['bytes'] = len(data)
    _write_manifest(staging, manifest)
    result = deployment_preflight.verify(
        staging, None, tmp_path / 'archive', require_declared=False)
    assert result['ok'] is False
    assert any('实际字节' in problem for problem in result['problems'])


def test_g2_empty_install_metadata_is_rejected(tmp_path):
    staging = _stage(tmp_path)
    manifest = _read_manifest(staging)
    manifest['install_metadata'] = []
    _write_manifest(staging, manifest)
    result = deployment_preflight.verify(
        staging, None, tmp_path / 'archive', require_declared=False)
    assert result['ok'] is False
    assert any('安装元数据' in problem for problem in result['problems'])


def test_g2_missing_install_metadata_is_rejected(tmp_path):
    staging = _stage(tmp_path)
    (staging / 'simple_follower_ros2' / 'setup.py').unlink()
    result = deployment_preflight.verify(
        staging, None, tmp_path / 'archive', require_declared=False)
    assert result['ok'] is False
    assert any('安装元数据' in problem or '发布清单列出但树中不存在'
               in problem for problem in result['problems'])


def test_g2_template_health_reads_the_staged_template(tmp_path):
    staging = _stage(tmp_path)
    template = (staging / 'simple_follower_ros2' / 'parameters'
                / 'line_stop_v2.template.json')
    template.write_text('{not json', encoding='utf-8')
    result = deployment_preflight.verify(
        staging, None, tmp_path / 'archive', require_declared=False)
    assert result['ok'] is False
    assert any('模板' in problem for problem in result['problems'])


def test_g2_archive_member_change_is_rejected(tmp_path):
    archive = tmp_path / 'release.tar.gz'
    built = deployment_preflight.build(archive)
    assert built['ok'] is True, built['problems']
    tampered = tmp_path / 'release-tampered.tar.gz'
    with tarfile.open(archive, 'r:gz') as source:
        with tarfile.open(tampered, 'w:gz') as destination:
            for member in source.getmembers():
                handle = source.extractfile(member) if member.isfile() else None
                if member.name.endswith('/path_guidance.py') and handle:
                    data = handle.read() + b'\n# tamper after preflight\n'
                    info = tarfile.TarInfo(member.name)
                    info.size = len(data)
                    info.mode = member.mode
                    info.mtime = member.mtime
                    destination.addfile(info, io.BytesIO(data))
                elif handle is not None:
                    destination.addfile(member, handle)
                else:
                    destination.addfile(member)
    result = deployment_preflight.verify_archive(tampered)
    assert result['ok'] is False
    assert any('摘要不一致' in problem or '实际字节' in problem
               for problem in result['problems'])


# ----------------------------------------------------------------------
# G3: paired odometry / map->odom / psi_ref / identity in the trace
# ----------------------------------------------------------------------
def _trace_ticks(stack):
    harness = stack['harness']
    health = harness.controller.trace_health()
    directory = stack['trace_root'] / health['run_id']
    rows = [json.loads(line) for line in
            (directory / 'controller.jsonl').read_text(
                encoding='utf-8').splitlines()]
    return [item for item in rows if item['kind'] == 'route_tick']


def test_g3_trace_carries_paired_odom_and_map_to_odom(tmp_path):
    from test_plan52_fixes import (
        create_mission, harness_stack, place_at_start)

    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    stack['harness'].run_until_settled(max_seconds=180.0)
    ticks = _trace_ticks(stack)
    assert len(ticks) > 100
    paired = [item for item in ticks if item['odom_pose_status'] == 'paired']
    assert paired, 'no same-time odometry pairing was recorded'
    for item in paired:
        odom = item['odom_pose']
        assert odom['frame_id'] == 'odom'
        assert odom['child_frame_id'] == 'base_footprint'
        assert odom['source_stamp'] is not None
        assert odom['received_mono'] is not None
        assert abs(item['paired_stamp_delta_s']) <= 0.12
        transform = item['map_to_odom_at_stamp']
        assert transform['valid'] is True
        assert math.isfinite(transform['x'])
        assert math.isfinite(transform['y'])
        assert math.isfinite(transform['yaw'])
        assert abs(transform['yaw']) < 0.2
    guided = [item for item in ticks
              if item['psi_ref_status'] == 'value']
    assert guided, 'psi_ref is never reported while the guidance law runs'
    assert all(item['psi_ref'] is not None for item in guided)
    assert any(item['arrival_phase'] == 'TERMINAL_STRAIGHT'
               for item in guided)
    missions = [item for item in ticks if item['mission_id']]
    assert missions
    assert all(item['request_id'] for item in missions)
    assert all(item['generation'] is not None for item in missions)
    edge_rows = [item for item in ticks
                 if item['incoming_edge_status'] == 'value']
    assert edge_rows
    for item in edge_rows:
        assert item['point_index'] >= 1
        assert item['incoming_edge_id']
    # A zero reference offset means the two named coordinate definitions agree.
    for item in ticks:
        if item['control_reference_pose'] is not None:
            assert item['map_base_pose']['x'] == pytest.approx(
                item['control_reference_pose']['x'], abs=1e-6)
            assert item['map_base_pose']['yaw'] == pytest.approx(
                item['control_reference_pose']['yaw'], abs=1e-6)


def test_g3_map_to_odom_is_the_same_time_transform():
    import types
    from station_harness import load_station_module

    StationController = load_station_module().StationController
    map_pose = types.SimpleNamespace(x=1.0, y=0.0, yaw=0.1)
    paired = {'valid': True, 'x': 1.0, 'y': 0.0, 'yaw': 0.0,
              'source_stamp': 5.0, 'stamp_delta_s': 0.0}
    result = StationController._map_to_odom(map_pose, paired, 5.0)
    assert result['valid'] is True
    assert result['yaw'] == pytest.approx(0.1)
    assert result['pose_stamp'] == pytest.approx(5.0)
    assert result['odom_stamp'] == pytest.approx(5.0)
    # T_map_odom = T_map_base * inverse(T_odom_base); composing it back with the
    # odom pose must return the map pose exactly.
    cos_yaw, sin_yaw = math.cos(result['yaw']), math.sin(result['yaw'])
    x = (result['x'] + cos_yaw * paired['x']
         - sin_yaw * paired['y'])
    y = (result['y'] + sin_yaw * paired['x']
         + cos_yaw * paired['y'])
    assert x == pytest.approx(map_pose.x)
    assert y == pytest.approx(map_pose.y)
    assert result['yaw'] + paired['yaw'] == pytest.approx(map_pose.yaw)


def test_g3_correction_and_export_keep_paired_evidence(tmp_path):
    from test_plan52_fixes import (
        create_mission, harness_stack, place_at_start)

    stack = harness_stack(tmp_path)
    mission = create_mission(stack)
    place_at_start(stack['harness'], stack['store'], mission['id'])
    harness = stack['harness']
    # Touch the terminal phase first (a 4 deg bias from the start would fail the
    # 3 deg capture gate); then a residual measurement bias forces the stop to
    # need a bounded correction, the phase the old sparse evidence could not
    # describe at all.
    assert harness.run_until(
        lambda: harness.controller.pilot is not None
        and harness.controller.pilot.phase == 'BRAKE_CONFIRM',
        max_seconds=120.0)
    harness.plant.caster_bias_rad = math.radians(4.0)
    # The production response guard expects a chassis that starts turning within
    # ~0.35 s.  The default harness plant is deliberately much slower (tau_w
    # 0.18 s + 80 ms command delay); this test isolates evidence, not that guard,
    # so use a responsive plant for the injected correction.
    harness.plant.tau_w = 0.05
    harness.plant.command_delay_s = 0.02
    assert harness.run_until(
        lambda: harness.controller.pilot is not None
        and harness.controller.pilot.phase == 'YAW_CORRECT',
        max_seconds=20.0)
    # Let the bounded correction finish and the node reach its confirmed hold;
    # the injected bias is removed only after the evidence is written.
    harness.run_until(
        lambda: harness.controller.pilot is None
        or harness.controller.pilot.phase in ('NODE_HOLD', 'DEPARTURE_ALIGN'),
        max_seconds=30.0)
    ticks = _trace_ticks(stack)
    correction = [item for item in ticks
                  if item['arrival_phase'] == 'YAW_CORRECT']
    assert correction, 'no continuous sample in YAW_CORRECT'
    assert all(item['odom_pose_status'] == 'paired' for item in correction)
    assert all(item['map_to_odom_at_stamp']['valid'] for item in correction)
    # In a correction phase psi_ref is not the applied heading: that must be
    # "phase not applicable", not a fabricated value or a collection failure.
    assert all(item['psi_ref_status'] == 'phase_not_applicable'
               for item in correction)
    evidence = stack['store'].mission_evidence(mission['id'])
    row = stack['store'].get_mission(mission['id'])
    assert evidence['summary']['node_stops']
    for stop in evidence['summary']['node_stops']:
        assert stop['request_id'] == row['request_id']
        assert stop['incoming_edge_id']
        assert stop['generation'] == row['generation']


def test_g3_missing_same_time_odom_is_explicit_not_latest(tmp_path):
    from test_plan52_fixes import harness_stack

    stack = harness_stack(tmp_path)
    controller = stack['harness'].controller
    controller._odom_poses.clear()
    result = controller._paired_odom_pose(123.0)
    assert result['valid'] is False
    assert result['reason'] == 'no_odom_pose_samples'
    controller._odom_poses.append({
        'x': 1.0, 'y': 2.0, 'yaw': 0.3, 'frame_id': 'odom',
        'source_stamp': 100.0, 'received_mono': 1000.0})
    stale = controller._paired_odom_pose(123.0)
    assert stale['valid'] is False
    assert stale['reason'] == 'no_odom_sample_within_tolerance'
    # The newest sample is reported, never silently substituted as "same time".
    assert stale['source_stamp'] == 100.0
    assert stale['stamp_delta_s'] == pytest.approx(-23.0)


@pytest.mark.parametrize('exact_tf', [True, False])
def test_route_resolves_one_frame_odom_skew_at_the_control_stamp(tmp_path, monkeypatch, exact_tf):
    from types import SimpleNamespace
    from test_plan52_fixes import harness_stack
    from simple_follower_ros2.line_capture_pilot import LineCapturePilot
    from simple_follower_ros2.waypoint_pilot import Waypoint

    harness = harness_stack(tmp_path)['harness']
    controller = harness.controller
    controller._odom_poses.clear()
    pose_stamp = 100.2
    now = harness.clock.monotonic()
    controller._odom_poses.append({
        'x': 1., 'y': 0., 'yaw': 0., 'frame_id': 'odom_combined',
        'child_frame_id': 'base_footprint', 'source_stamp': pose_stamp - .050683,
        'received_mono': now - .053822,
    })
    stamp = SimpleNamespace(nanoseconds=100200000000)
    controller._map_pose_tf_time = stamp
    pose = SimpleNamespace(x=1.002, y=0., yaw=0.)

    def lookup(*, frame, at_time):
        assert frame == 'odom_combined' and at_time is stamp
        if not exact_tf:
            raise RuntimeError('TF unavailable at requested time')
        return pose, pose_stamp

    monkeypatch.setattr(controller, '_lookup_pose', lookup)
    pair = controller._route_odom_pose(pose_stamp)
    pilot = LineCapturePilot((Waypoint(0., 0.), Waypoint(2., 0.)),
                             require_local_pose=True)
    pilot._theta = 0.
    pilot._local_pose = pair
    failure = pilot._observe_drive_pair(pose, now, pose_stamp)
    if exact_tf:
        assert failure is None
        assert pair['source'] == 'tf_at_map_stamp'
        assert pair['source_stamp'] == pose_stamp
        assert pair['backing_stamp_delta_s'] == pytest.approx(-.050683)
        assert pair['x'] == pose.x
    else:
        assert failure.reason == 'MOTION_FEEDBACK_STALE'


def test_g3_odom_message_without_pose_is_counted(tmp_path):
    import types
    from test_plan52_fixes import harness_stack

    stack = harness_stack(tmp_path)
    controller = stack['harness'].controller
    controller._odom_poses.clear()
    before = controller._odom_pose_failures
    message = types.SimpleNamespace(
        header=types.SimpleNamespace(
            frame_id='odom',
            stamp=types.SimpleNamespace(sec=1, nanosec=0)),
        twist=types.SimpleNamespace(twist=types.SimpleNamespace(
            linear=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0))))
    controller.odom_cb(message)  # must not raise
    assert controller._odom_pose_failures == before + 1
    assert 'odom_pose_parse_failed' in (
        controller._paired_odom_pose(1.0)['reason']
        or 'odom_pose_parse_failed')


# ----------------------------------------------------------------------
# G4: signed statistics and direction/load grouping
# ----------------------------------------------------------------------
def _stop(node_id, point_index, e_yaw_deg, confirmed=True, revoked=False,
          e_lat_m=0.01, incoming_edge_id=None):
    return {
        'node_id': node_id, 'point_index': point_index,
        'incoming_edge_id': incoming_edge_id,
        'target_yaw_rad': 0.0, 'e_long_m': 0.0, 'e_lat_m': e_lat_m,
        'e_yaw_deg': e_yaw_deg, 'correction_entries': 0,
        'correction_seconds': 0.0, 'confirmed': confirmed,
        'revoked': revoked,
    }


def _evidence(mission_id, stops, *, edge_ids=None, points=None, load=None):
    evidence = {
        'schema': 's100.mission-evidence/1',
        'mission': {'id': mission_id, 'state': 'SUCCEEDED', 'kind': 'NAV_ONLY',
                    'reason_code': '', 'trigger_code': '',
                    'failure_phase': '', 'stop_confirmed': True},
        'route': {'guidance_policy': 'line_capture_v1',
                  'contract_version': '50.1',
                  'implementation_id': 'impl-x',
                  'config_hash': 'abc',
                  'edge_ids': edge_ids or [],
                  'points': points or []},
        'identity': {'execution_profile': 'nav_line_stop_v2',
                     'guidance_policy': 'line_capture_v1',
                     'contract_version': '50.1',
                     'implementation_id': 'impl-x',
                     'config_hash': 'abc'},
        'summary': {'node_count': 2,
                    'nodes_confirmed': sum(1 for stop in stops
                                           if stop.get('confirmed')),
                    'max_correction_entries': 0,
                    'node_stops': stops},
    }
    if load is not None:
        evidence['load'] = load
    return evidence


def test_g4_signed_yaw_mean_separates_left_and_right():
    plus = _evidence('m-plus', [_stop('n2', 1, 2.0) for _ in range(10)])
    minus = _evidence('m-minus', [_stop('n2', 1, -2.0) for _ in range(10)])
    mixed = _evidence('m-mixed',
                      [_stop('n2', 1, 2.0), _stop('n2', 1, -2.0)])
    rows = (export_mission_evidence.node_rows(plus)
            + export_mission_evidence.node_rows(minus)
            + export_mission_evidence.node_rows(mixed))
    table = export_mission_evidence.aggregate(rows)
    by_mission = {}
    for row in export_mission_evidence.node_rows(plus):
        by_mission.setdefault(row['mission_id'], row)
    plus_row = export_mission_evidence.aggregate(
        export_mission_evidence.node_rows(plus))[0]
    minus_row = export_mission_evidence.aggregate(
        export_mission_evidence.node_rows(minus))[0]
    mixed_row = export_mission_evidence.aggregate(
        export_mission_evidence.node_rows(mixed))[0]
    assert plus_row['e_yaw_signed_mean_deg'] == pytest.approx(2.0)
    assert plus_row['e_yaw_mean_abs_deg'] == pytest.approx(2.0)
    assert plus_row['e_yaw_positive_count'] == 10
    assert plus_row['e_yaw_negative_count'] == 0
    assert minus_row['e_yaw_signed_mean_deg'] == pytest.approx(-2.0)
    assert minus_row['e_yaw_negative_count'] == 10
    assert mixed_row['e_yaw_signed_mean_deg'] == pytest.approx(0.0)
    assert mixed_row['e_yaw_mean_abs_deg'] == pytest.approx(2.0)
    assert table  # both full tables are non-empty


def test_g4_groups_by_incoming_edge_and_load():
    points = [{'x': 0.0, 'y': 0.0}, {'x': 1.0, 'y': 0.0},
              {'x': 1.0, 'y': 1.0}]
    evidence = _evidence(
        'm-edges',
        [_stop('n2', 1, 1.0, incoming_edge_id='e12'),
         _stop('n3', 2, 1.5, incoming_edge_id='e23')],
        edge_ids=['e12', 'e23'], points=points)
    rows = export_mission_evidence.node_rows(evidence)
    assert rows[0]['incoming_edge_id'] == 'e12'
    assert rows[1]['incoming_edge_id'] == 'e23'
    assert rows[0]['incoming_bearing_deg'] == pytest.approx(0.0)
    assert rows[1]['incoming_bearing_deg'] == pytest.approx(90.0)
    assert rows[0]['load'] is None and rows[0]['load_recorded'] is False
    table = export_mission_evidence.aggregate(rows)
    assert len(table) == 2
    assert {row['incoming_edge_id'] for row in table} == {'e12', 'e23'}
    assert all(row['load'] == 'unknown' for row in table)
    loaded = export_mission_evidence.node_rows(
        _evidence('m-load', [_stop('n2', 1, 0.5)], load='tray-A'))
    loaded_table = export_mission_evidence.aggregate(loaded)
    assert loaded_table[0]['load'] == 'tray-A'
    assert loaded_table[0]['load_recorded'] is True


def test_g4_failures_and_revocations_stay_in_the_denominator():
    confirmed = _stop('n2', 1, -2.0, confirmed=True)
    revoked = _stop('n2', 1, 1.0, confirmed=False, revoked=True)
    evidence = _evidence('m-fail', [confirmed, revoked])
    failed = _evidence('m-aborted', [])
    failed['mission']['state'] = 'FAILED'
    failed['mission']['stop_confirmed'] = False
    rows = (export_mission_evidence.node_rows(evidence)
            + export_mission_evidence.node_rows(failed))
    table = export_mission_evidence.aggregate(rows)
    node_row = next(row for row in table if row['node_id'] == 'n2')
    assert node_row['attempts'] == 2
    assert node_row['confirmed'] == 1
    assert node_row['failed'] == 1
    assert node_row['revoked'] == 1
    assert node_row['success_rate'] == 0.5
    assert node_row['e_yaw_signed_mean_deg'] == pytest.approx(-0.5)
    assert node_row['e_yaw_positive_count'] == 1
    assert node_row['e_yaw_negative_count'] == 1
    missing = next(row for row in table if row['node_id'] is None)
    assert missing['attempts'] == 1
    assert missing['failed'] == 1
    assert missing['success_rate'] == 0.0
