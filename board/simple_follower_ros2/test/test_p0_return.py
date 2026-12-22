"""Reverse TF dropout, wheel confirmation and rear interlock at the ZSY11 settings."""

from types import SimpleNamespace

import pytest

from simple_follower_ros2.dock_mission import ReturnPoseRecovery
from station_harness import load_station_module
from test_dock_mission_chain import DockStack, block_rear


def run_hold(delay, *, moving=False, freeze=None, attempts=0, repeat_at=None):
    station = load_station_module()
    controller = object.__new__(station.StationController)
    recovery = ReturnPoseRecovery(attempts=attempts)
    mission = SimpleNamespace(return_pose_recovery=recovery)
    controller.last_motion_at = -1.
    controller._odom_vx = controller._odom_vy = 0.
    controller._odom_wz = .02 if moving else 0.
    controller._ros_now = lambda: 1000. + now
    for tick in range(40):
        now = tick * .05
        valid = now >= delay and tick != repeat_at
        stamp = 1000. + int(now * 10) / 10 if valid else 1000. + now - .35
        controller._pose_stamp = stamp
        controller.odom_stamp = 1000. + (min(now, .72) if freeze == 'source' else now)
        controller._odom_mono = min(now, .72) if freeze == 'receipt' else now
        odom = dict(source='tf:odom_combined', source_stamp=stamp, valid=valid,
                    reason='' if valid else 'fused_pose_stale',
                    age_s=1000. + now - stamp, age_limit_s=.25)
        if not controller._hold_return_pose(mission, odom, now):
            return now, odom, recovery
        if tick == 0:
            recovery.zero_stamp = controller._ros_now()
    pytest.fail('return hold did not terminate')


@pytest.mark.parametrize('delay', [.30, .70])
def test_new_tf_still_needs_full_wheel_confirmation(delay):
    elapsed, pose, recovery = run_hold(delay, attempts=1)
    assert delay + .50 <= elapsed <= delay + .55
    assert pose['valid'] and recovery.recovered == 1
    assert recovery.attempts == 2 and recovery.total_s == elapsed


def test_another_gap_restarts_quiet_evidence():
    elapsed, pose, recovery = run_hold(.4, repeat_at=17)
    assert 1.4 <= elapsed < 1.6 and pose['valid']
    assert recovery.attempts == recovery.recovered == 1


@pytest.mark.parametrize('failure', ['moving', 'source', 'receipt'])
def test_movement_or_frozen_wheel_clock_cannot_release(failure):
    elapsed, pose, recovery = run_hold(.7, moving=failure == 'moving', freeze=failure)
    assert elapsed == 1.6 and not pose['valid'] and not recovery.recovered
    assert pose['rejection'] == 'fused_pose_recovery_timeout'


def test_tf_progress_and_retry_limits():
    station = load_station_module()
    assert station._configured_return_tf_wait_seconds('1.3') == .75
    assert station._configured_return_tf_wait_seconds('1.2') == 1.2
    elapsed, pose, recovery = run_hold(.75)
    assert elapsed == .75 and pose['rejection'] == 'fused_pose_wait_timeout'
    elapsed, pose, recovery = run_hold(.3, attempts=2)
    assert elapsed == 0. and pose['rejection'] == 'fused_pose_retry_limit'
    assert recovery.attempts == 2


@pytest.mark.parametrize('obstacle', [True, False])
def test_line_return_during_late_tf_recovery(tmp_path, obstacle):
    stack = DockStack(tmp_path, forward_strategy='line_v2',
                      docking_overrides={'v2_return_speed': .2, 'max_duration': 120.})
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETURN')
        recovery = controller.dock_mission.return_pose_recovery
        get_pose = controller._dock_odom_pose

        def late():
            sample = get_pose()
            stamp = controller._ros_now() - .35
            controller._pose_stamp = stamp
            return dict(sample, source='tf:odom_combined', source_stamp=stamp,
                        age_s=.35, age_limit_s=.25, valid=False, reason='fused_pose_stale')

        controller._dock_odom_pose = late
        for _ in range(14):
            stack.step()
            assert stack.history[-1][1:] == (0., 0.)
        assert recovery.attempts == 1 and not recovery.recovered
        controller._dock_odom_pose = get_pose
        if obstacle:
            block_rear(stack)
        for _ in range(9):
            stack.step()
            assert stack.history[-1][1:] == (0., 0.)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        if obstacle:
            assert row['reason_code'] == 'RETURN_BLOCKED' and not recovery.recovered
        else:
            assert row['state'] == 'SUCCEEDED', row['reason_message']
            assert recovery.recovered == 1 and 1.2 <= recovery.total_s < 1.6
    finally:
        stack.close()
