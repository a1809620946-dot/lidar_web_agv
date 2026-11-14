"""Plan 63 A: the parked-DOCKED learning permission at the controller boundary.

The rule itself is tested without ROS in ``test_motion_supervisor.py``.  This
module proves the *wiring*: the real ``StationController`` collects the facts
from its own fields and the real ``ImuPolicyBridge`` publishes the resulting
``allow_residual``.  It runs on :mod:`station_harness` (stubbed ROS), never on a
robot and never with a real IMU.
"""

import json
import os
from types import SimpleNamespace

import pytest


ENV_KEYS = ('STATION_ORDINARY_STOP_CONFIG', 'S100_TRACE',
            'S100_TRACE_ROOT')


@pytest.fixture(autouse=True)
def _isolate_process_state():
    """The harness owns ``os.environ`` and the controller's clock for a while."""

    import station_harness

    module = station_harness.load_station_module()
    keys = (module.ORDINARY_STOP_CONFIG_ENV, module.TRACE_ENABLE_ENV,
            'S100_TRACE_ROOT')
    saved_env = {key: os.environ.get(key) for key in keys}
    saved_clock = module.time
    yield
    for key, value in saved_env.items():
        if value is None:
            os.environ.pop(key, None)
        else:
            os.environ[key] = value
    module.time = saved_clock


@pytest.fixture
def harness(tmp_path):
    from station_harness import StationHarness

    built = StationHarness(
        None, tmp_path / 'ordinary_stop.json', trace_root=tmp_path / 'trace')
    try:
        yield built
    finally:
        built.shutdown()


def _ready_ack(bridge, now):
    from simple_follower_ros2.motion_supervisor import parse_ack

    return parse_ack(json.dumps({
        'schema': 1,
        'supervisor_session': bridge.session,
        'seq': 0,
        'bias_epoch': 1,
        'frozen': False,
        'calibration_request_id': '',
        'attempt_request_id': '',
        'ready': True,
        'state': 'READY',
    }), now)


def _install_supervised_bridge(controller, harness):
    """A real bridge with a fresh READY ack, replacing the harness's stub."""

    from simple_follower_ros2.motion_supervisor import ImuPolicyBridge

    now = harness.clock.now_s
    bridge = ImuPolicyBridge(clock=harness.clock.monotonic)
    bridge.on_ack(_ready_ack(bridge, now), now)
    controller.imu_bridge = bridge
    return bridge


def _quiet_parked(harness, **overrides):
    controller = harness.controller
    now = harness.clock.now_s
    controller.state = 'DOCKED'
    controller.park_confirmed_at = now
    controller._odom_mono = now
    controller._odom_vx = 0.0
    controller._odom_vy = 0.0
    controller._odom_wz = 0.0
    for name, value in overrides.items():
        setattr(controller, name, value)
    return controller


def _published_policy(controller):
    message = controller.policy_pub.published[-1]
    return json.loads(message.data)


def test_confirmed_stop_then_docked_publishes_learning(harness):
    controller = _quiet_parked(harness)
    _install_supervised_bridge(controller, harness)

    controller.begin_stop('route', None, 'SUCCEEDED', '到达并停稳')
    assert controller.park_confirmed_at == 0.0
    controller._finish_stop(confirmed=True)
    assert controller.park_confirmed_at > 0.0
    controller._complete_coarse(None)
    assert controller.state == 'DOCKED'

    assert controller._park_learning_ready() is True
    controller._publish_imu_policy()
    assert _published_policy(controller)['allow_residual'] is True


def test_unconfirmed_stop_never_becomes_a_park_proof(harness):
    controller = _quiet_parked(harness)
    _install_supervised_bridge(controller, harness)

    controller.begin_stop('route', None, 'SUCCEEDED', '到达')
    controller._finish_stop(confirmed=False)
    assert controller.park_confirmed_at == 0.0
    assert controller.state == 'FAULT'
    controller._publish_imu_policy()
    assert _published_policy(controller)['allow_residual'] is False


def test_nav2_arrival_does_not_claim_a_confirmed_stop(harness):
    controller = _quiet_parked(harness)
    _install_supervised_bridge(controller, harness)

    controller._complete_coarse(None, stop_confirmed=False)
    assert controller.state == 'DOCKED'
    assert controller.park_confirmed_at == 0.0
    controller._publish_imu_policy()
    assert _published_policy(controller)['allow_residual'] is False


def test_parked_learning_is_denied_while_a_task_or_owner_exists(harness):
    cases = {
        'mission_active': dict(mission_id='mission-1'),
        'docking_active': dict(docking=SimpleNamespace(run=object())),
        'pending_start': dict(pending_start={'mission_id': 'm'}),
        'stop_in_progress': dict(_stop={'kind': 'mission'}),
        'odom_stale': dict(_odom_mono=0.0),
        'odom_moving': dict(_odom_vx=0.2),
    }
    for expected, overrides in cases.items():
        controller = _quiet_parked(harness, **overrides)
        _install_supervised_bridge(controller, harness)
        assert controller._park_learning_ready() is False, expected
        assert expected in controller._park_learning_blockers
        controller._publish_imu_policy()
        assert _published_policy(controller)['allow_residual'] is False, expected
        # Reset the mutable state for the next sub-case.
        for name in overrides:
            if name == 'docking':
                controller.docking = None
            elif name == 'pending_start':
                controller.pending_start = None
            elif name == '_stop':
                controller._stop = None
            elif name == 'mission_id':
                controller.mission_id = None
            elif name == '_odom_mono':
                controller._odom_mono = harness.clock.now_s
            elif name == '_odom_vx':
                controller._odom_vx = 0.0


def test_a_claimed_teleop_owner_blocks_parked_learning(harness):
    controller = _quiet_parked(harness)
    _install_supervised_bridge(controller, harness)
    controller.web_teleop_manager = SimpleNamespace(
        snapshot=lambda: {'claimed': True}, output_enabled=True)
    try:
        assert controller._park_learning_ready() is False
        assert 'teleop_claimed' in controller._park_learning_blockers
        controller._publish_imu_policy()
        assert _published_policy(controller)['allow_residual'] is False
    finally:
        controller.web_teleop_manager = None
