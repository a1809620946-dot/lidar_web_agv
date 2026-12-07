"""Repeated field retreat failures: chassis deadband and inconsistent pose gates."""
import math

import pytest

from simple_follower_ros2.docking_debug import (
    RETREAT_DEFAULTS, RETREAT_TERMINAL_PHASES, VisualRetreatRun, retreat,
)

REF = {'distance': .8808, 'lateral': .0634, 'yaw_deg': .324}
CONFIG = {**RETREAT_DEFAULTS, 'speed_m_s': .03, 'near_speed_m_s': .02,
          'stable_seconds': 1.2}


def observation(x, y=0., yaw=0., stamp=1, noise=0.):
    dx, dy = REF['distance'] - x, -REF['lateral'] - y
    return {'distance': dx*math.cos(yaw) + dy*math.sin(yaw),
            'lateral': dx*math.sin(yaw) - dy*math.cos(yaw),
            'yaw_deg': REF['yaw_deg'] - math.degrees(yaw) + noise,
            'stamp': stamp, 'age': .02}


@pytest.mark.parametrize('heading', [-3.4, 3.4])
def test_rotated_vehicle_at_reference_is_not_required_to_reproduce_tag_x(heading):
    result = retreat(CONFIG, REF, observation(.015, yaw=math.radians(heading)))
    assert abs(result['error']['lateral_m']) > .03
    assert abs(result['error']['target_left_m']) < .002
    assert result['phase'] == 'settling'
    assert result['v'] == result['w'] == 0.


def test_matching_tag_x_cannot_hide_a_real_vehicle_lateral_offset():
    # Reproducing raw x/z with a rotated camera is a different vehicle pose.
    sample = {**REF, 'yaw_deg': REF['yaw_deg'] + 4., 'stamp': 1, 'age': .02}
    result = retreat(CONFIG, REF, sample)
    assert abs(result['error']['lateral_m']) == 0.
    assert abs(result['error']['target_left_m']) > .06
    assert result['phase'] != 'settling'


@pytest.mark.parametrize('heading', [-8., 8.])
def test_body_at_reference_with_bad_yaw_still_fails(heading):
    result = retreat(CONFIG, REF, observation(0., yaw=math.radians(heading)))
    assert result['phase'] == 'reference_mismatch'
    assert result['v'] == result['w'] == 0.


def test_historic_optimistic_visual_frame_does_not_poison_progress_forever():
    run = VisualRetreatRun(CONFIG, REF, 0.)
    for i in range(81):
        x = .08 if i == 0 else .20 - .0006*i
        phase, _, _ = run.step(observation(x, stamp=i+1), i*.1,
                               motion_distance=.0006*i)
        assert phase == 'retreating', run.last
    assert run.last['progress']['cause'] is None


def test_visual_jitter_cannot_hide_a_stationary_chassis():
    run = VisualRetreatRun(CONFIG, REF, 0.)
    for i in range(61):
        phase, v, w = run.step(observation(.20-.001*i, stamp=i+1), i*.1,
                               motion_distance=0.)
        if phase == 'stalled':
            break
    assert phase == 'stalled'
    assert v == w == 0.
    assert run.last['progress']['cause'] == 'wheel_no_motion'
    assert '轮式里程计' in run.last['reason']


@pytest.mark.parametrize('near_speed,expected', [(.005, 'stalled'), (.02, 'returned')])
@pytest.mark.parametrize('heading', [-2., 2.])
def test_closed_loop_with_chassis_deadband_and_camera_noise(near_speed, expected, heading):
    cfg = {**CONFIG, 'near_speed_m_s': near_speed}
    run = VisualRetreatRun(cfg, REF, 0.)
    x, y, yaw, travel = .505, 0., math.radians(heading), 0.
    for i in range(2401):
        phase, v, w = run.step(observation(x, y, yaw, i+1, .7*math.sin(i*1.73)),
                               i*.05, motion_distance=travel)
        assert v <= 0.
        assert abs(w) <= .08 + 1e-9
        if phase in RETREAT_TERMINAL_PHASES:
            break
        # Model the observed low-speed response, not an ideal actuator that
        # implements arbitrarily tiny commands. This does not measure deadband.
        actual_v = .85*v if abs(v) >= .01 else 0.
        actual_w = w if actual_v else 0.
        x += actual_v*math.cos(yaw)*.05
        y += actual_v*math.sin(yaw)*.05
        yaw += actual_w*.05
        travel += abs(actual_v)*.05
    assert phase == expected, run.last
    if expected == 'returned':
        assert math.hypot(x, y) < .04
        assert abs(math.degrees(yaw)) < 5.
        assert run.stable_frames >= 3
    else:
        assert x > .08
        assert run.last['progress']['wheel_travel_m'] < .004


def test_true_visual_stall_is_still_a_failure_with_wheel_motion():
    run = VisualRetreatRun(CONFIG, REF, 0.)
    for i in range(61):
        phase, v, w = run.step(observation(.12, stamp=i+1), i*.1,
                               motion_distance=.002*i)
        if phase == 'stalled':
            break
    assert phase == 'stalled'
    assert v == w == 0.
    assert run.last['progress']['cause'] == 'visual_no_progress'
