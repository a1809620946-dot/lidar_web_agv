"""ROS adapter tests using in-memory messages and publisher stubs only."""

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType
from types import SimpleNamespace as NS

import pytest

from simple_follower_ros2.docking_debug import (
    CameraPreview, DEFAULTS, DockingSettings, DockingRun, evaluate_docking_entry)


class Twist:
    def __init__(self):
        self.linear = NS(x=0.)
        self.angular = NS(z=0.)


class Parameters:
    def __init__(self, *args):
        pass

    def service_is_ready(self):
        return False


class Bridge:
    def __init__(self):
        self.status = 'CONFIRMED'

    def begin_freeze(self):
        self.status = 'CONFIRMED'

    def freeze_status(self):
        return self.status


class Health:
    def __init__(self):
        self.healthy = True

    def snapshot(self, now=None):
        return NS(task_healthy=self.healthy)


@pytest.fixture
def runtime(monkeypatch, tmp_path):
    for name, exports in {
        'geometry_msgs.msg': {'Twist': Twist},
        'rcl_interfaces.srv': {'GetParameters': NS(Request=lambda: NS(names=[]))},
        'rclpy.qos': {'qos_profile_sensor_data': None},
        'sensor_msgs.msg': {'CameraInfo': object, 'CompressedImage': object},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(exports)
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).parents[1] / 'simple_follower_ros2/docking_runtime.py'
    spec = importlib.util.spec_from_file_location('docking_runtime_test', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    clock = [100.]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    messages, velocities, stops = [], [], []
    bridge = Bridge()
    n = NS(
        state='IDLE', estop_active=False, target_station=None,
        _web_teleop_claimed=lambda: False,
        nav_client=NS(server_is_ready=lambda: False),
        get_clock=lambda: NS(now=lambda: NS(
            nanoseconds=int(clock[0] * 1e9))),
        count_publishers=lambda topic: 1,
        create_subscription=lambda *args: None,
        create_client=lambda *args: Parameters(),
        last_scan_mono=100., last_scan=NS(
            ranges=[2., 2.], angle_min=0., angle_increment=.1,
            range_min=.05, range_max=10.),
        cmd_pub=NS(publish=velocities.append),
        publish_motion=velocities.append,
        imu_bridge=bridge, imu_health=Health(),
        _warn=messages.append, _info=messages.append,
        _enter_fine=lambda: (setattr(n, 'state', 'FINE') or True))

    def begin_stop(kind, ident, final_state, message='', reason_code='',
                   phase='', callback=None, **_kwargs):
        stops.append({'kind': kind, 'final_state': final_state,
                      'reason_code': reason_code, 'phase': phase,
                      'message': message})
        n.state = 'STOPPING'
        velocities.append(Twist())
        n.state = 'IDLE'
        if callback is not None:
            callback()

    n.begin_stop = begin_stop
    r = mod.DockingRuntime(
        n, DockingSettings(tmp_path / 'config.json'), CameraPreview())
    r.camera = {'frame': 'camera_optical', 'calibrated': True,
                'width': 640, 'height': 480, 'fx': 600., 'fy': 600.,
                'cx': 320., 'cy': 240.}
    r.camera_time = r.detector_time = 100.
    r.detector = {'marker_id': 582, 'marker_size': .1,
                  'camera_frame': 'camera_optical',
                  'reference_frame': 'camera_optical',
                  'image_is_rectified': True}
    return r, n, messages, velocities, stops, clock, bridge, mod


def marker(stamp=100., distance=.8, lateral=0., frame='camera_optical',
           size=.1):
    return NS(
        header=NS(stamp=NS(sec=int(stamp),
                           nanosec=round((stamp % 1) * 1e9)),
                  frame_id=frame),
        action=0, id=1, scale=NS(x=size),
        pose=NS(position=NS(x=lateral, z=distance),
                orientation=NS(x=1., y=0., z=0., w=0.)))


@pytest.mark.parametrize('visualization_id', [1, 42])
def test_task_observation_uses_detector_id_instead_of_rviz_object_id(
        runtime, visualization_id):
    r, _, _, velocities, *_ = runtime
    saved = r.settings.snapshot()
    r.set_mission_context({'config': saved['config'],
                           'revision': saved['revision'],
                           'config_hash': saved['config_hash']})
    message = marker()
    message.id = visualization_id
    r.observe(message)
    assert r.observation() is not None
    assert not r.wrong_marker_detected()
    assert not velocities


@pytest.mark.parametrize('stale', [False, True])
def test_task_observation_requires_actual_fresh_matching_detector(runtime, stale):
    r, _, _, velocities, _, clock, *_ = runtime
    saved = r.settings.snapshot()
    r.set_mission_context({'config': saved['config'],
                           'revision': saved['revision'],
                           'config_hash': saved['config_hash']})
    message = marker()
    # An RViz object ID equal to the target cannot authenticate its detector.
    message.id = saved['config']['marker_id']
    if stale:
        r.detector_time = clock[0] - 6.
    else:
        r.detector['marker_id'] = 999
    r.observe(message)
    assert r.observation() is None
    assert r.wrong_marker_detected() is (not stale)
    assert not velocities


def prime(r, clock, frames=6, start=100., step=.15, distance=.8):
    for index in range(frames):
        clock[0] = start + index * step
        r.observe(marker(stamp=clock[0], distance=distance))


def start(r, request_id='op-1', confirm=True, allow_uncalibrated_near=False):
    r.command('docking_start', json.dumps({
        'revision': r.settings.snapshot()['revision'],
        'confirm_motion': confirm, 'request_id': request_id,
        'allow_uncalibrated_near': allow_uncalibrated_near}))


def test_run_identity_is_the_restored_early_servo(runtime):
    """Plan 2026-11-16: the identity is fixed at run creation and reported."""

    r, _, _, _, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    assert r.run.strategy == 'legacy_lateral_servo_20261112'
    r.tick()
    assert r.snapshot()['run']['forward_strategy'] == \
        'legacy_lateral_servo_20261112'
    assert r._record['forward_strategy'] == 'legacy_lateral_servo_20261112'


def test_manual_line_v2_start_dispatch_and_odom_loss(runtime):
    r, n, _, velocities, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    n._odom_vx, n._odom_wz, n._odom_mono = 0., 0., clock[0]
    n._lookup_pose = lambda *, frame: (NS(x=0., y=0., yaw=0.), clock[0] - .02)
    r.command('docking_start', json.dumps({
        'revision': r.settings.snapshot()['revision'], 'confirm_motion': True,
        'request_id': 'v2-test', 'strategy': 'line_v2'}))
    r.tick()
    assert velocities[-1].linear.x > 0.
    assert r.snapshot()['run']['forward_strategy'] == 'line_v2'
    n._lookup_pose = lambda *, frame: (NS(x=0., y=0., yaw=0.), clock[0] - .5)
    r.tick()
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0.


def test_idle_observation_projection_and_optical_normal_angle(runtime):
    r, n, _, velocities, _, clock, _, _ = runtime
    clock[0] = 100.
    r.observe(marker())
    assert n.state == 'IDLE' and velocities == []
    sample = r.observation()
    assert sample['yaw_deg'] == 0
    assert len(sample['corners']) == 4
    assert sample['margin'] > .05
    assert '本页启动' in r.blocked_reason()
    assert r.snapshot()['detector']['marker_id'] == 582


@pytest.fixture
def astra_runtime(runtime, monkeypatch):
    original, node, _, _, _, clock, _, mod = runtime
    monkeypatch.setenv('S100_DOCK_Z_PROFILE', 'astra_pro_zsy11_v1')
    r = mod.DockingRuntime(node, original.settings, CameraPreview())
    config = {**DEFAULTS, 'marker_size': .06, 'target_distance': .371,
              'target_lateral': .006, 'entry_max_range': .61}
    r.settings.save(config, 'astra')
    r.detector = {**original.detector, 'marker_size': .06}
    r.detector_time = clock[0]
    f = 570.3422047415297
    camera = NS(header=marker().header, width=640, height=480, d=[0.] * 5,
                k=[f, 0., 319.5, 0., f, 239.5, 0., 0., 1.],
                p=[f, 0., 319.5, 0., 0., f, 239.5, 0., 0., 0., 1., 0.])
    r.camera_cb(camera)
    return r, camera


def test_astra_direct_distance_entry_overlay_and_raw_gap_points(astra_runtime, runtime):
    r, camera = astra_runtime
    other = runtime[0]
    other.camera_cb(camera)
    other.settings.save(r.settings.config, 'same-intrinsics')
    msg = marker(distance=.600, lateral=.01, size=.06)
    r.observe(msg)
    other.observe(msg)
    raw = other.observation()
    assert raw['distance'] == .600 and 'raw_distance' not in raw
    sample = r.observation()
    assert sample['distance'] == pytest.approx(.630)
    assert sample['raw_distance'] == .600
    assert sample['range'] == pytest.approx((.630 ** 2 + .01 ** 2) ** .5)
    for key in ('corners', 'margin', 'lateral', 'yaw_deg'):
        assert sample[key] == raw[key]
    assert r.reference()['u'] == round(319.5 + camera.k[0] * .006 / .356, 2)
    assert r._sample_summary()['raw_distance'] == .600
    r.preview.latest()
    r.preview.update(b'\xff\xd8frame', 0., sample['stamp_str'])
    assert r.preview.latest_detail()['overlay']['distance'] == .630
    r.command('docking_calibration', json.dumps(
        {'action': 'point', 'gap_m': .10, 'request_id': 'point'}))
    assert r.settings.calibration_snapshot()['points'][0]['z_m'] == .600
    r.set_mission_context({'config': r.settings.config})
    evaluation = r.evaluate(capture=True)
    assert 'ENTRY_RANGE_EXCEEDED' in {b['code'] for b in evaluation['blockers']}
    assert evaluation['decision_frame']['raw_distance'] == .600
    assert evaluation['decision_frame']['distance'] == pytest.approx(.630)
    r.set_mission_context({'config': {**r.settings.config, 'target_gap': .02}})
    assert r.observation() is None
    r.observe(marker(stamp=100., distance=.600, size=.06))
    assert r.observation() is None  # same stamp cannot be reused
    runtime[5][0] += .01
    r.observe(marker(stamp=100.01, distance=.600, size=.06))
    assert r.observation()['distance'] == .600


def test_astra_changed_projection_blocks_frozen_mission(astra_runtime):
    r, camera = astra_runtime
    r.set_mission_context({'config': r.settings.config})
    r.observe(marker(distance=.6, size=.06))
    assert r.observation()
    camera.p[0] = 600.
    r.camera_cb(camera)
    assert r.observation() is None
    assert r.camera_readiness()[:2] == (False, 'SETTINGS_ERROR')
    assert 'SETTINGS_ERROR' in {b['code'] for b in r.health(True)['blockers']}
    camera.p[0] = camera.k[0]
    r.camera_cb(camera)
    assert r.camera_readiness()[0]


def test_stale_future_duplicate_invalid_marker_handling(runtime):
    r, *_ = runtime
    r.observe(marker(stamp=98.))
    assert r.observation() is None
    r.observe(marker(stamp=101.))
    assert r.observation() is None
    r.observe(marker(stamp=99.9))
    r.observe(marker(stamp=99.9, distance=.1))
    assert r.observation()['distance'] == .8
    r.observe(marker(stamp=100., distance=float('nan')))
    assert r.observation() is None


@pytest.mark.parametrize('change', ['size', 'frame', 'detector_stale',
                                    'scan_stale', 'obstacle', 'nav'])
def test_preconditions_block_motion(runtime, change):
    r, n, _, velocities, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    if change == 'size':
        r.detector['marker_size'] = .15
    if change == 'frame':
        r.detector['camera_frame'] = 'wrong_frame'
    if change == 'detector_stale':
        r.detector_time = 0
    if change == 'scan_stale':
        n.last_scan_mono = 0
    if change == 'obstacle':
        n.last_scan.ranges = [.2]
    if change == 'nav':
        n.nav_client.server_is_ready = lambda: True
    start(r)
    assert r.run is None and n.state == 'IDLE' and velocities == []
    assert r.snapshot()['result']['outcome'] == 'rejected'


def test_unstable_entry_is_rejected_before_any_motion(runtime):
    r, n, _, velocities, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    clock[0] = 100.
    r.observe(marker(stamp=100.))
    start(r)
    assert r.run is None and velocities == []
    codes = [item['code'] for item in r.snapshot()['result']['blockers']]
    assert 'ENTRY_UNSTABLE' in codes


def test_manual_near_override_keeps_entry_and_obstacle_checks(runtime):
    r, n, _, velocities, _, clock, _, _ = runtime
    config = {**DEFAULTS, 'target_distance': .127, 'final_zone': .10}
    r.settings.save(config, 'near-config')
    r.child, r.child_config = NS(poll=lambda: None), config
    prime(r, clock)
    assert r.evaluate()['code'] == 'TARGET_NEAR_UNVALIDATED'
    start(r)
    assert r.run is None and not velocities
    n.last_scan.ranges = [.2]
    start(r, allow_uncalibrated_near=True)
    assert r.run is None and not velocities
    n.last_scan.ranges = [2.]
    start(r, allow_uncalibrated_near=True)
    assert r.run is not None and r._record['manual_near_override']
    assert velocities[-1].linear.x == 0
    r.tick()
    assert velocities[-1].linear.x > 0
    r.cancel()
    start(r)
    assert r.run is None


@pytest.mark.parametrize('target_gap, obstacle, blocker', [
    (0., False, None),
    (0., True, 'OBSTACLE'),
    (.04, False, 'CALIBRATION_REQUIRED'),
])
def test_mission_bound_near_distance_preserves_required_entry_gates(
        runtime, target_gap, obstacle, blocker):
    r, n, _, velocities, _, clock, *_ = runtime
    config = {**DEFAULTS, 'target_distance': .14, 'target_gap': target_gap, 'final_zone': .10}
    context = dict(config=config, target_z=.14, mission_id='task-n2', node_id='n2')
    r.set_mission_context(context)
    prime(r, clock)
    n.last_scan_mono = clock[0]
    if obstacle:
        n.last_scan.ranges = [.2]
    evaluation = r.evaluate()
    if blocker is not None:
        assert blocker in {item['code'] for item in evaluation['blockers']}
        started, _ = r.start_for_mission(context)
        assert not started and not velocities
        return
    assert evaluation['can_start']
    assert 'MISSION_NEAR_DIRECT_DISTANCE' in {item['code'] for item in evaluation['warnings']}
    started, _ = r.start_for_mission(context)
    assert started and r.run.config['target_distance'] == .14
    assert velocities[-1].linear.x == 0.
    r.tick()
    assert r.run.last['phase'] == 'approaching'
    assert velocities[-1].linear.x > 0.


def test_start_tick_config_busy_stop_and_result_retention(runtime):
    r, n, _, velocities, stops, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    assert r.run is not None and n.state == 'FINE'
    assert r.phase == 'preparing'
    r.tick()
    assert 0 < velocities[-1].linear.x <= .04
    assert r.phase == 'centering'
    r.command('docking_config', json.dumps(
        {'request_id': 'busy', 'config': DEFAULTS}))
    assert r.settings.snapshot()['error']
    r.tick()
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0
    assert stops and stops[-1]['kind'] == 'docking'
    result = r.snapshot()['result']
    assert result['outcome'] == 'stopped' and result['stop_confirmed'] is True
    assert r.snapshot()['phase'] == 'stopped'
    r.cancel()
    assert r.run is None


def test_terminal_reason_survives_refresh_until_next_request(runtime):
    r, n, _, _, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    r.tick()
    r.observe(marker(stamp=clock[0] + .3, lateral=.4))
    clock[0] += .3
    r.tick()
    first = r.snapshot()['result']
    assert first['outcome'] in ('stopped', 'rejected')
    assert r.snapshot()['result']['message'] == first['message']
    r.observe(marker(stamp=clock[0] + .3))
    clock[0] += .3
    r.tick()
    assert r.snapshot()['result']['message'] == first['message']


def test_late_sensor_loss_stops_the_moving_run(runtime):
    r, n, _, velocities, stops, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    r.tick()
    assert velocities[-1].linear.x > 0
    r.camera_time = 0
    r.tick()
    assert velocities[-1].linear.x == 0
    assert stops[-1]['reason_code'] == 'CAMERA_NOT_READY'


def test_lidar_obstacle_stops_manual_approach_after_orientation_jump(runtime):
    r, n, _, velocities, stops, clock, *_ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    r.tick()
    assert velocities[-1].linear.x > 0.

    clock[0] += .05
    n.last_scan_mono = clock[0]
    n._odom_vx, n._odom_wz, n._odom_mono = .02, 0., clock[0]
    r.observe(marker(stamp=clock[0] - .01, distance=.799))
    r.sample['yaw_deg'] = 4.3
    r.tick()
    assert r.run.last_stamp == r.sample['stamp']
    assert velocities[-1].linear.x > 0.

    clock[0] += .05
    n.last_scan.ranges = [.2]
    n.last_scan_mono = clock[0]
    r.tick()
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0.
    assert stops[-1]['reason_code'] == 'OBSTACLE'


def test_freeze_timeout_rejects_run(runtime):
    r, n, _, velocities, stops, clock, bridge, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    bridge.status = 'WAITING'
    r.tick()
    assert r.phase == 'preparing'
    assert velocities[-1].linear.x == 0
    clock[0] += 6.
    r.camera_time = r.detector_time = n.last_scan_mono = clock[0]
    r.tick()
    assert stops and stops[-1]['reason_code'] == 'IMU_FREEZE_ACK_TIMEOUT'
    assert r.snapshot()['result']['outcome'] == 'rejected'


def test_gap_mode_requires_calibration(runtime):
    r, n, _, velocities, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    r.settings.save({**DEFAULTS, 'target_gap': .02}, 'gap')
    r.child_config = dict(r.settings.snapshot()['config'])
    prime(r, clock)
    start(r)
    assert r.run is None and velocities == []
    message = r.snapshot()['result']['message']
    assert '标定' in message


def test_calibration_points_and_model_are_recorded(runtime):
    r, n, _, _, _, clock, _, _ = runtime
    prime(r, clock)
    r.sample['distance'] = .50
    r.command('docking_calibration', json.dumps(
        {'action': 'point', 'gap_m': .10, 'request_id': 'p1'}))
    r.sample['distance'] = .45
    r.command('docking_calibration', json.dumps(
        {'action': 'point', 'gap_m': .05, 'request_id': 'p2'}))
    r.sample['distance'] = .40
    r.command('docking_calibration', json.dumps(
        {'action': 'point', 'gap_m': .00, 'request_id': 'p3'}))
    r.command('docking_calibration', json.dumps(
        {'action': 'fit', 'request_id': 'fit'}))
    calibration = r.snapshot()['calibration']
    assert calibration['status'] == 'valid'
    assert calibration['model']['offset_m'] == pytest.approx(.40, abs=.01)
    assert calibration['model']['validated_min_z_m'] == pytest.approx(.40)


def test_observation_is_remembered_for_same_frame_overlay(runtime):
    r, *_ = runtime
    r.observe(marker())
    sample = r.observation()
    assert len(sample['corners']) == 4
    assert r.preview.latest() is None  # lease the preview reader
    r.preview.update(b'\xff\xd8frame', 0., sample['stamp_str'])
    detail = r.preview.latest_detail()
    assert detail['stamp'] == sample['stamp_str']
    assert len(detail['overlay']['corners']) == 4
    assert detail['overlay']['width'] == 640


def test_close_leaves_external_detector_alone(runtime):
    r, *_ = runtime
    r.close()
    assert r.child is None


def test_child_exit_is_observed_without_terminating_web(runtime):
    r, *_ = runtime
    r.child = NS(poll=lambda: 1, returncode=1)
    r.poll()
    assert r.child is None and r.detector_time == 0


def test_navigation_waits_for_owned_exit_and_graph_disappearance(
        runtime, monkeypatch):
    r, n, _, velocities, _, _, _, mod = runtime
    child = NS(poll=lambda: None, returncode=0, pid=123)
    r.child = child
    signals = []
    monkeypatch.setattr(mod.os, 'killpg', lambda *args: signals.append(args),
                        raising=False)
    assert r.prepare_for_navigation()[1] == 'DETECTOR_STOPPING'
    assert r.prepare_for_navigation()[1] == 'DETECTOR_STOPPING'
    assert len(signals) == 1
    child.poll = lambda: 0
    r.poll()
    assert r.child is None
    assert r.prepare_for_navigation()[1] == 'DETECTOR_ACTIVE_DURING_NAV'
    n.count_publishers = lambda _topic: 0
    r.params.service_is_ready = lambda: True
    assert r.prepare_for_navigation()[1] == 'DETECTOR_ACTIVE_DURING_NAV'
    r.params.service_is_ready = lambda: False
    assert r.prepare_for_navigation() == (True, 'READY', '')
    assert not velocities


def test_navigation_stop_failure_is_reported_without_motion(runtime, monkeypatch):
    r, _, _, velocities, _, _, _, mod = runtime
    r.child = NS(poll=lambda: None, pid=123)

    def denied(*_args):
        raise PermissionError('test stop denied')

    monkeypatch.setattr(mod.os, 'killpg', denied, raising=False)
    ready, code, message = r.prepare_for_navigation()
    assert not ready and code == 'DETECTOR_STOP_FAILED'
    assert 'test stop denied' in message
    assert not velocities


def test_navigation_graph_query_failure_keeps_vehicle_stationary(runtime):
    r, n, _, velocities, *_ = runtime

    def unavailable(_topic):
        raise RuntimeError('test graph unavailable')

    n.count_publishers = unavailable
    assert r.prepare_for_navigation()[1] == 'DETECTOR_GRAPH_UNAVAILABLE'
    assert not velocities


@pytest.mark.parametrize('mission', [False, True])
def test_detector_launch_uses_saved_size_and_real_camera_frame(
        runtime, monkeypatch, mission):
    r, n, _, velocities, _, _, _, mod = runtime
    n.count_publishers = lambda topic: 0
    r.settings.save({**DEFAULTS, 'marker_size': .15}, 'size')
    launches = []

    def spawn(argv, **kwargs):
        launches.append((argv, kwargs))
        return NS(poll=lambda: None, pid=123)

    monkeypatch.setattr(mod.subprocess, 'Popen', spawn)
    if mission:
        saved = r.settings.snapshot()
        r._mission = {'config': saved['config'],
                      'revision': saved['revision'],
                      'config_hash': saved['config_hash']}
        ready, code = r.prepare_for_mission()
        assert not ready and code == 'DETECTOR_STARTING'
        assert r._mission_detector_started
    else:
        r.start_detector()
    argv, kwargs = launches[0]
    remaps = dict(argv[i + 1].split(':=', 1)
                  for i, arg in enumerate(argv[:-1]) if arg == '-r')
    # Seeing the tag must not flood the navigation TF reader. Both manual and
    # mission-owned detectors still deliver the original camera-frame marker.
    assert remaps['/tf'] == '/aruco_single/tf'
    assert remaps['/image'] == '/camera/color/image_raw'
    assert remaps['/camera_info'] == '/camera/color/camera_info'
    assert '/aruco_single/marker' not in remaps
    assert 'marker_size:=0.15' in argv
    assert 'marker_id:=582' in argv
    assert 'detection_mode:=DM_FAST' in argv
    assert 'camera_frame:=camera_optical' in argv
    assert 'reference_frame:=camera_optical' in argv
    assert kwargs.get('shell', False) is False
    assert r.child_config['marker_size'] == .15
    assert velocities == [] and n.state == 'IDLE'


def test_changed_marker_settings_require_detector_restart(runtime):
    r, _, _, velocities, _, clock, _, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    r.settings.save({**DEFAULTS, 'marker_id': 123}, 'changed')
    r.detector['marker_id'] = 123
    start(r)
    assert r.run is None and not velocities


def test_entry_evaluation_v01_range_boundary_and_v02_lateral():
    observation = {'distance': 1.0, 'lateral': 0., 'yaw_deg': 0.,
                   'age': .05, 'stamp': 1, 'corners': None}
    inside = evaluate_docking_entry(DEFAULTS, observation, {}, stable=True)
    assert inside['can_start'] is True
    outside = evaluate_docking_entry(
        DEFAULTS, {**observation, 'distance': 1.01}, {}, stable=True)
    assert outside['can_start'] is False
    assert outside['blockers'][0]['code'] == 'ENTRY_RANGE_EXCEEDED'
    assert outside['blockers'][0]['measured'] == pytest.approx(1.01)
    v02 = evaluate_docking_entry(
        DEFAULTS, {'distance': .78, 'lateral': -.23, 'yaw_deg': 22.,
                   'age': .05, 'stamp': 2}, {}, stable=True)
    assert v02['code'] == 'ENTRY_LATERAL_EXCEEDED'
    assert v02['blockers'][0]['excess'] == pytest.approx(.03)
    assert '横向' in v02['blockers'][0]['message']


def test_run_reports_stall_when_error_never_improves():
    run = DockingRun(DEFAULTS, 0.)
    sample = {'stamp': 1, 'age': 0., 'distance': .8, 'lateral': 0.,
              'yaw_deg': 0.}
    assert run.step(sample, 0.)[0] == 'approaching'
    for index in range(2, 50):
        phase = run.step({**sample, 'stamp': index}, index * .1)[0]
        if phase == 'stalled':
            break
    assert phase == 'stalled'


def test_stall_reports_unmet_distance_and_preserves_command_odom_evidence(runtime):
    r, n, _, velocities, stops, clock, *_ = runtime
    r.settings.save({**DEFAULTS, 'target_distance': .23,
                     'distance_tolerance': .03,
                     'final_max_linear': .005}, 'recorded-case')
    r.child = NS(poll=lambda: None)
    r.child_config = dict(r.settings.snapshot()['config'])
    prime(r, clock)
    start(r)
    n._odom_vx, n._odom_wz = 0., 0.
    for index in range(41):
        clock[0] += .1
        n._odom_mono = clock[0] - .02
        r.camera_time = r.detector_time = n.last_scan_mono = clock[0]
        r.observe(marker(stamp=clock[0] - .01, distance=.3787038922))
        r.tick()
        if r.run is None:
            break
    assert r.result['code'] == 'STALLED'
    assert r.result['stop_confirmed']
    assert not r.result['arrival']['complete']
    assert '37.9cm' in r.result['message']
    assert '23.0±3.0cm' in r.result['message']
    assert stops[-1]['reason_code'] == 'STALLED'
    assert velocities[-1].linear.x == 0.
    progress = [e for e in r._record['events'] if e['kind'] == 'progress']
    assert 2 <= len(progress) <= 10
    assert progress[0]['requested_command']['linear_m_s'] == .005
    assert progress[0]['odom']['linear_m_s'] == 0.
    assert progress[0]['odom']['age'] == pytest.approx(.02)
    assert progress[-1]['phase'] == 'stalled'
    assert r._record['result']['arrival'] == r.result['arrival']
    # Stop confirmation must not overwrite the terminal sample with a later frame.
    clock[0] += .1
    r.observe(marker(stamp=clock[0] - .01, distance=.23))
    assert r.observation()['distance'] == .23
    r._write_record()
    assert r._record['final_observation']['distance'] == pytest.approx(.3787038922)


@pytest.mark.parametrize('gap', [.35, 3.5])
def test_short_marker_gap_stops_then_resumes_without_terminal_failure(runtime, gap):
    r, n, _, velocities, stops, clock, *_ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    r.tick()
    assert velocities[-1].linear.x > 0.
    clock[0] += .35  # Field incident: 347 ms old, versus a 300 ms stop gate.
    r.camera_time = r.detector_time = n.last_scan_mono = clock[0]
    r.tick()
    assert r.run is not None and r.run.last['phase'] == 'waiting'
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0.
    assert not stops and r.result is None
    for _ in range(round((gap - .35) / .05)):
        clock[0] += .05
        r.camera_time = r.detector_time = n.last_scan_mono = clock[0]
        r.tick()
        assert r.run is not None and r.run.last['phase'] == 'waiting'
        assert velocities[-1].linear.x == velocities[-1].angular.z == 0.
    clock[0] += .05
    r.camera_time = r.detector_time = n.last_scan_mono = clock[0]
    r.observe(marker(stamp=clock[0] - .01, distance=.8))
    r.tick()
    assert r.run is not None and r.run.last['phase'] == 'approaching'
    assert velocities[-1].linear.x > 0.
    assert not stops


def test_persistent_marker_gap_aborts_after_configured_loss_window(runtime):
    r, n, _, velocities, stops, clock, *_ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    prime(r, clock)
    start(r)
    r.tick()
    for _ in range(55):
        clock[0] += .1
        r.camera_time = r.detector_time = n.last_scan_mono = clock[0]
        r.tick()
        if r.run is None:
            break
    assert r.result['code'] == 'LOST'
    assert r.result['duration'] > DEFAULTS['abort_timeout']
    assert stops[-1]['reason_code'] == 'LOST'
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0.


@pytest.mark.parametrize('mission', [False, True])
def test_candidate_planner_does_not_compete_with_mission_control(runtime, monkeypatch, mission):
    r, _, _, _, _, clock, _, mod = runtime
    calls = []
    def planner(*args, **kwargs):
        calls.append(True)
        return {'solution': True, 'v': .02, 'w': 0.}
    monkeypatch.setattr(mod.docking_controller, 'shadow_plan', planner)
    r._run_config = dict(DEFAULTS)
    if mission:
        r.set_mission_context({'config': dict(DEFAULTS), 'mission_id': 'task'})
    r.observe(marker(stamp=clock[0] - .01))
    r._update_shadow(r.observation(), clock[0], (.02, 0.))
    assert bool(calls) is (not mission)


def test_debug_dock_uses_pinned_profile_and_rejects_stale_graph(runtime):
    r, node, _, velocities, _, _, _, _ = runtime
    dock = NS(profile_id='dock-a-r1', profile_revision=1, forward_strategy='line_v2')
    graph = NS(nodes=[NS(id='dock-a', kind='dock', docking=dock)], graph_revision=2)
    profile = {'node_id': 'dock-a', 'revision': 1, 'source_hash': 'bound',
               'params': {**DEFAULTS, 'marker_id': 583, 'v2_return_speed': .07},
               'target_z': .23}
    node.site_store = NS(active_map=lambda: {'id': 'active', 'revision': 1},
                         get_graph=lambda *_: graph,
                         get_dock_profile=lambda *_: profile)
    r.command('docking_select', json.dumps({'dock_id': 'dock-a', 'request_id': 'selection'}))
    assert r.operation['state'] == 'applied'
    assert r._settings_view()['config']['marker_id'] == 583
    assert r._settings_view()['config']['v2_return_speed'] == .07
    assert r.geometry_info()['target_z'] == .23
    graph.graph_revision += 1
    r.command('docking_start', {'dock_id': 'dock-a', 'revision': 1,
                                'confirm_motion': True, 'strategy': 'line_v2'})
    assert r.operation['state'] == 'rejected'
    assert r.result['code'] == 'STALE_CONFIG'
    assert not velocities
