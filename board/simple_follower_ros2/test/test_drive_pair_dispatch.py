"""Reproduce the two near-51 ms TF leads through the real station dispatch."""

import json
from types import SimpleNamespace

import pytest

from simple_follower_ros2.line_capture_pilot import LineCapturePilot, PHASE_TRACK
from simple_follower_ros2.ordinary_arrival import FAIL_FEEDBACK_STALE, MotionSample
from simple_follower_ros2.path_guidance import GuidanceParams
from test_line_capture_pilot import straight
from test_plan52_fixes import _isolate_process_state  # noqa: F401
from test_plan95_navigation_docking import moving_stack


@pytest.mark.parametrize('lag, repeated', [(.050583, False), (.050701, True)])
def test_drive_pair_dispatch(tmp_path, lag, repeated):
    stack, harness, mission = moving_stack(tmp_path)
    controller = harness.controller
    try:
        # Leave room for a delayed source stamp without regressing /odom or
        # letting the previous message become the nearest neighbour.
        harness.step(.10)
        assert controller.pilot.phase == PHASE_TRACK
        snapshot = controller.pilot.snapshot()
        assert snapshot['r'] > 1.
        assert snapshot['drive_localization_correction']['status'] == 'paired'
        start = len(harness.commands)
        harness.odom_stamp = harness.pose_stamp - lag
        harness.step()
        assert harness.commands[start:] and all(
            v == w == 0 for _, v, w in harness.commands[start:])
        assert controller.mission_id == mission['id']
        harness.odom_stamp = harness.pose_stamp - (lag if repeated else 0.)
        harness.step()
        assert harness.run_until_settled(max_seconds=90.)
        row = stack['store'].get_mission(mission['id'])
        assert row['state'] == ('FAILED' if repeated else 'SUCCEEDED'), row['reason_message']
        assert row['stop_confirmed'] == 1 and harness.commands[-1][1:] == (0., 0.)
        assert controller.mission_id is None and stack['store'].active_activity() is None
        if repeated:
            assert row['trigger_code'] == 'MOTION_FEEDBACK_STALE'
            assert all(v == w == 0 for _, v, w in harness.commands[start:])
    finally:
        harness.shutdown()

    rows = (json.loads(line) for path in stack['trace_root'].glob('*/controller.jsonl')
            for line in path.read_text(encoding='utf-8').splitlines())
    ticks = [tick for tick in rows if tick['kind'] == 'route_tick']
    wait, = [tick for tick in ticks if tick['event'] == 'drive_pair_wait']
    assert wait['paired_stamp_delta_s'] == pytest.approx(-lag, abs=1e-6)
    assert wait['odom_stamp'] == wait['paired_odom_pose']['source_stamp']
    assert 0. <= wait['odom_age_s'] <= .05
    assert wait['v_cmd'] == wait['w_cmd'] == 0.
    recovered = [tick for tick in ticks if tick['event'] == 'drive_pair_recovered']
    if repeated:
        assert not recovered
        assert ticks[-1]['reason_code'] == 'MOTION_FEEDBACK_STALE'
        assert ticks[-1]['pose_stamp'] - wait['pose_stamp'] == pytest.approx(.05)
        assert ticks[-1]['paired_stamp_delta_s'] == pytest.approx(-lag, abs=1e-6)
    else:
        recovery, = recovered
        assert recovery['v_cmd'] == recovery['w_cmd'] == 0.
        assert recovery['pose_stamp'] - wait['pose_stamp'] == pytest.approx(.05)
        assert recovery['odom_stamp'] > wait['odom_stamp']
        assert recovery['paired_stamp_delta_s'] == pytest.approx(0., abs=1e-6)


def step(pilot, now, tf, odom, *, age=.008, x=.28, shift=0., yaw=0., vx=.197):
    pose = SimpleNamespace(x=x + shift, y=0., yaw=yaw)
    local = dict(valid=True, x=x, y=0., yaw=0., frame_id='odom_combined',
                 child_frame_id='base_footprint', source_stamp=odom, received_mono=now-age)
    return pilot.update(pose, now, tf, motion=MotionSample(vx, 0., 0., odom, now-age),
                        local_pose=local)


def tracking():
    pilot = LineCapturePilot(straight(2.88), guidance_params=GuidanceParams(v_max=.2),
                             require_local_pose=True)
    for i in range(1, 41):
        now = i * .05
        step(pilot, now, now, now, x=0., vx=0.)
    assert pilot.phase == PHASE_TRACK
    return pilot


@pytest.mark.parametrize('period, tf_delta, lag, age, distance', [
    (.098469, .1007066, .0507014, .005510, 1.054),
    (.030606, .0996561, .0505834, .008484, .2844),
])
def test_recorded_timing_then_odom_catches_up_before_next_tf(period, tf_delta, lag, age, distance):
    # The last two logged timestamps are from 102. Recovery is synthetic.
    pilot = tracking()
    step(pilot, 2.2, 2.1, 2.1, x=distance-.02)
    now, tf = 2.2 + period, 2.1 + tf_delta
    waited = step(pilot, now, tf, tf-lag, age=age, x=distance)
    assert waited.event == 'drive_pair_wait'
    assert waited.linear == waited.angular == 0.
    caught_up = step(pilot, now+.05, tf, tf, x=distance)
    assert caught_up.linear == caught_up.angular == 0. and not caught_up.event
    recovered = step(pilot, now+.10, tf+.1, tf+.1, x=distance+.02)
    assert recovered.event == 'drive_pair_recovered'
    assert recovered.linear == recovered.angular == 0.
    assert pilot.snapshot()['drive_localization_correction']['wait_s'] == pytest.approx(.10)
    moving = step(pilot, now+.15, tf+.1, tf+.1, x=distance+.02)
    assert 0. < moving.linear <= .005001
    repeated = step(pilot, now+.2, tf+.2, tf+.149, x=distance+.03)
    assert repeated.reason == FAIL_FEEDBACK_STALE


@pytest.mark.parametrize('skew, age, x', [
    (.051, .008, .28), (-.100, .008, .28), (-.051, .1, .28), (-.051, .008, 2.6),
])
def test_only_fresh_single_lag_far_from_approach_can_wait(skew, age, x):
    output = step(tracking(), 2.2, 2.15, 2.15+skew, age=age, x=x)
    assert output.reason == FAIL_FEEDBACK_STALE
    assert output.linear == output.angular == 0.


@pytest.mark.parametrize('elapsed, advance, change', [
    (.16, 0., {}), (.16, .1, {}), (.10, .1, {'shift': .6}),
    (.10, .1, {'yaw': .2}), (.10, .1, {'x': 2.60}),
])
def test_expired_wait_pose_jump_or_lost_clearance_ends_route(elapsed, advance, change):
    pilot = tracking()
    assert step(pilot, 2.2, 2.15, 2.099).event == 'drive_pair_wait'
    output = step(pilot, 2.2+elapsed, 2.15+advance, 2.15+advance, **change)
    assert output.reason == FAIL_FEEDBACK_STALE
    assert output.linear == output.angular == 0.
