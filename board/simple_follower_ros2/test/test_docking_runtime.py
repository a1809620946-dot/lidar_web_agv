"""ROS adapter tests using in-memory messages and publisher stubs only."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest

from simple_follower_ros2.docking_debug import CameraPreview, DockingSettings, DockingRun, DEFAULTS


class Twist:
    def __init__(self):
        self.linear = NS(x=0.)
        self.angular = NS(z=0.)


class Parameters:
    def __init__(self, *args):
        pass

    def service_is_ready(self):
        return False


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
    monkeypatch.setattr(mod.time, 'monotonic', lambda: 100.)
    messages, velocities = [], []
    n = NS(state='IDLE', estop_active=False, target_station=None,
        _web_teleop_claimed=lambda: False, nav_client=NS(server_is_ready=lambda: False),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=100_000_000_000)),
        count_publishers=lambda topic: 1,
        create_subscription=lambda *args: None,
        create_client=lambda *args: Parameters(),
        last_scan_mono=100., last_scan=NS(ranges=[2., 2.], angle_min=0.,
            angle_increment=.1, range_min=.05, range_max=10.),
        cmd_pub=NS(publish=velocities.append), _warn=messages.append, _info=messages.append)
    r = mod.DockingRuntime(n, DockingSettings(tmp_path / 'config.json'), CameraPreview())
    r.camera = {'frame': 'camera_optical', 'calibrated': True}
    r.camera_time = r.detector_time = 100.
    r.detector = {'marker_id': 582, 'marker_size': .1, 'camera_frame': 'camera_optical',
                  'reference_frame': 'camera_optical', 'image_is_rectified': True}
    n._enter_fine = lambda: (setattr(n, 'state', 'FINE') or True)
    return r, n, messages, velocities, mod


def marker(stamp=100., distance=.8, lateral=0., frame='camera_optical'):
    return NS(header=NS(stamp=NS(sec=int(stamp), nanosec=round((stamp % 1) * 1e9)), frame_id=frame),
              action=0, id=1, scale=NS(x=.1),
              pose=NS(position=NS(x=lateral, z=distance), orientation=NS(x=1., y=0., z=0., w=0.)))


def test_idle_observation_and_optical_normal_angle(runtime):
    r, n, _, velocities, _ = runtime
    r.observe(marker())
    assert n.state == 'IDLE' and velocities == []
    assert r.observation()['yaw_deg'] == 0
    assert '本页启动' in r.blocked_reason()
    # visualization Marker.id is always 1, actual tag id comes from detector.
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


@pytest.mark.parametrize('change', ['size', 'frame', 'detector_stale', 'scan_stale', 'obstacle', 'nav'])
def test_preconditions_block_motion(runtime, change):
    r, n, _, velocities, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    r.observe(marker())
    if change == 'size': r.detector['marker_size'] = .15
    if change == 'frame': r.detector['camera_frame'] = 'wrong_frame'
    if change == 'detector_stale': r.detector_time = 0
    if change == 'scan_stale': n.last_scan_mono = 0
    if change == 'obstacle': n.last_scan.ranges = [.2]
    if change == 'nav': n.nav_client.server_is_ready = lambda: True
    r.command('docking_start', 0)
    assert r.run is None and n.state == 'IDLE' and velocities == []


def test_start_tick_stop_and_config_busy(runtime):
    import json
    r, n, _, velocities, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    r.observe(marker())
    r.command('docking_start', 0)
    assert r.run is not None and n.state == 'FINE'
    r.tick()
    assert 0 < velocities[-1].linear.x <= .04
    r.command('docking_config', json.dumps({'request_id': 'busy', 'config': DEFAULTS}))
    assert r.settings.snapshot()['error']
    r.tick()
    assert velocities[-1].linear.x == velocities[-1].angular.z == 0
    r.cancel()
    assert r.run is None


def test_close_leaves_external_detector_alone(runtime):
    r, *_ = runtime
    r.close()
    assert r.child is None


def test_child_exit_is_observed_without_terminating_web(runtime):
    r, *_ = runtime
    r.child = NS(poll=lambda: 1, returncode=1)
    r.poll()
    assert r.child is None and r.detector_time == 0


def test_detector_launch_uses_saved_size_and_real_camera_frame(runtime, monkeypatch):
    r, n, _, velocities, mod = runtime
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
    r, _, _, velocities, _ = runtime
    r.child, r.child_config = NS(poll=lambda: None), dict(DEFAULTS)
    r.observe(marker())
    r.settings.save({**DEFAULTS, 'marker_id': 123}, 'changed')
    # Even if an external dynamic parameter edit reports the new ID, the
    # detector's startup configuration must still match.
    r.detector['marker_id'] = 123
    r.command('docking_start', 1)
    assert r.run is None and not velocities
