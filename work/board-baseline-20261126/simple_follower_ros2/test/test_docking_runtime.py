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


def prime(r, clock, frames=6, start=100., step=.15, distance=.8):
    for index in range(frames):
        clock[0] = start + index * step
        r.observe(marker(stamp=clock[0], distance=distance))


def start(r, request_id='op-1', confirm=True):
    r.command('docking_start', json.dumps({
        'revision': r.settings.snapshot()['revision'],
        'confirm_motion': confirm, 'request_id': request_id}))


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


def test_detector_launch_uses_saved_size_and_real_camera_frame(
        runtime, monkeypatch):
    r, n, _, velocities, _, _, _, mod = runtime
    n.count_publishers = lambda topic: 0
    r.settings.save({**DEFAULTS, 'marker_size': .15}, 'size')
    launches = []

    def spawn(argv, **kwargs):
        launches.append((argv, kwargs))
        return NS(poll=lambda: None, pid=123)

    monkeypatch.setattr(mod.subprocess, 'Popen', spawn)
    r.start_detector()
    argv, kwargs = launches[0]
    assert 'marker_size:=0.15' in argv
    assert 'marker_id:=582' in argv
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
