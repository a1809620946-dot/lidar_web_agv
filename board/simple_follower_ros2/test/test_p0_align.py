"""ZSY11: only trim a line-dock heading before the visual handover."""

import math

import pytest

from simple_follower_ros2 import dock_mission as dm
from test_dock_mission import make_mission, make_profile
from test_dock_mission_chain import DockStack, read_trace


def mission_at_gate():
    mission = make_mission(
        handover_yaw=math.radians(5.23),
        profile=make_profile(params=dict(dm.DOCKING_DEFAULTS)),
        forward_strategy=dm.LINE_STRATEGY)
    mission.begin_align((1.2, 0., 0.), (10., 2., math.radians(177.)), 0.)
    return mission


def check(mission, yaw, now=3., *, delta=0., x=1.2):
    return mission.check_stopped_alignment(
        (x, 0., math.radians(yaw)),
        (10., 2., dm.wrap_angle(math.radians(177. + yaw + delta))), now)


def test_small_turn_slows_after_breakaway():
    mission = mission_at_gate()
    assert mission.align_step(.1, 0., .25) == (.1, False, '')
    rate, done, code = mission.align_step(.2, math.radians(3.), .25, wheel_wz=.09)
    assert .07 <= rate < .09 and not done and not code
    assert mission.align_step(.6, math.radians(7.6), .25) == (0., True, '')


def test_n2_overshoot_trims_once_without_chasing_a_reversal():
    mission = mission_at_gate()
    assert check(mission, 7.19)['action'] == 'trim'
    assert mission.handover_source == 'pre_align'
    w, done, code = mission.align_step(
        3.1, math.radians(7.19), .25, odom_yaw=math.radians(-175.81))
    assert -.1 < w < 0 and not done and not code
    # Local reaches target first. Don't keep driving on delayed map feedback.
    assert mission.align_step(
        3.4, math.radians(6.4), .25, odom_yaw=math.radians(-178.)) == (0., True, '')
    assert check(mission, 3.5, 4.)['action'] == 'accept'
    assert mission.failure is None


def test_trim_rechecks_stopped_heading_and_preserves_deadline():
    mission = mission_at_gate()
    deadline = mission._align_deadline
    assert check(mission, 2., deadline - .1)['action'] == 'trim'
    assert mission._align_deadline == deadline
    assert check(mission, 7.7, deadline)['action'] == 'reject'
    assert mission.failure['code'] == 'DOCK_ENTRY_NOT_MET'
    assert mission.handover_source == 'pre_align'


@pytest.mark.parametrize('kwargs', [
    {'yaw': 7.19, 'x': 1.6}, {'yaw': 10.}, {'yaw': 8., 'delta': 3.},
    {'yaw': float('nan')},
])
def test_invalid_pose_never_authorizes_a_trim(kwargs):
    mission = mission_at_gate()
    assert check(mission, **kwargs)['action'] == 'reject'
    assert mission.align_trim_error is None


def test_trim_needs_fresh_paired_tf_and_radar_clearance():
    mission = mission_at_gate()
    assert check(mission, 7.19)['action'] == 'trim'
    assert mission.align_step(3.1, math.radians(7.19)) == (0., False, 'RETURN_POSE_INVALID')
    blocked = mission.align_wait(5.6, 'blocked')
    assert blocked['w'] == 0 and blocked['code'] == 'DOCK_ALIGN_TIMEOUT'


def test_line_gate_stops_twice_before_one_visual_start(tmp_path):
    stack = DockStack(tmp_path, handover_yaw=math.radians(2.),
                      forward_strategy='line_v2',
                      docking_overrides={'max_duration': 120.})
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCK_ALIGN')
        # Reproduce a stopped heading 1.7 degrees short of the taught heading.
        stack.harness.plant.yaw = math.radians(.3)
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        rows = [(v, w) for state, v, w in stack.history if state == 'DOCK_ALIGN']
        assert all(v == 0. for v, _ in rows)
        assert any(w > 0. for _, w in rows)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row['reason_message']
        assert stack.start_count == 1
        controller._stop_trace()
        events = read_trace(stack.root / 'trace')
        assert [e['action'] for e in events if e['kind'] == 'dock_align_recheck'] == [
            'trim', 'accept']
        assert len([e for e in events if e['kind'] == 'dock_handover_frozen']) == 1
    finally:
        stack.close()
