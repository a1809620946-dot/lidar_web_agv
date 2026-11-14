"""Small checks for the user-authorised wider functional-test profile."""
import json
import math
from pathlib import Path

import pytest

from simple_follower_ros2.line_capture_pilot import LineCapturePilot
from simple_follower_ros2.ordinary_arrival import (
    LineStopParams, MotionSample, line_stop_config_from_dict)
from simple_follower_ros2.waypoint_pilot import PilotState
from closed_loop_sim import DifferentialPlant, run_case
from test_line_capture_pilot import straight
from test_plan62_recovery import _paired_local, _reach_departure


def profile():
    path = Path(__file__).resolve().parents[1] / 'parameters/line_stop_v2.wide_test.json'
    return json.loads(path.read_text(encoding='utf-8'))


@pytest.mark.parametrize('shift,paused,failed', [(2, False, False),
                                                (6, False, False),
                                                (10, True, False),
                                                (16, False, True)])
def test_wider_yaw_trigger_preserves_large_jump_stop(shift, paused, failed):
    params = LineStopParams.from_dict(profile()['stop_params'])
    pilot = LineCapturePilot(straight(), stop_params=params,
                             require_local_pose=True)
    now = _reach_departure(pilot) + .05
    pose = type('Pose', (), {'x': 0., 'y': 0.,
                             'yaw': .1 + math.radians(shift)})()
    out = pilot.update(pose, now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0, 0, .1, now, now))
    assert (out.state == PilotState.FAILED) == failed
    assert pilot.snapshot()['departure_guard']['pause_active'] == paused
    if failed or paused:
        assert out.linear == out.angular == 0


@pytest.mark.parametrize('heading', [90., 180.])
def test_wide_profile_turn_and_arrival(heading):
    config = profile()
    parsed = line_stop_config_from_dict(config)
    assert set(('n1', 'n2', 'n3', 'n4')) <= set(parsed.spin_node_ids)
    pilot = LineCapturePilot(straight(), arrival_config=config)
    plant = DifferentialPlant(seed=9, w_deadband=.06,
                              pose_noise_xy=0, pose_noise_yaw=0,
                              odom_noise_v=0, odom_noise_w=0)
    plant.place(0, 0, math.radians(heading))
    result = run_case(pilot, plant, max_seconds=100,
                      goal_truth=(2.04, 0, 0))
    assert result['state'] == 'SUCCEEDED', result['message']
    assert result['arrival_ok']
    turning = [r for r in result['history'] if r['phase'] == 'DEPARTURE_ALIGN']
    assert turning[-1]['t'] - turning[0]['t'] < 30
    assert all(r['v_cmd'] == 0 and abs(r['w_cmd']) <= .30 for r in turning)
    assert max(r['v_cmd'] for r in result['history']) > .10
