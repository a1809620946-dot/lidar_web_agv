"""Field regressions: immediate endpoint rejection and false reverse offset."""
import math

import pytest

from simple_follower_ros2.docking_debug import (
    DEFAULTS, RETREAT_DEFAULTS, DockingRun, VisualRetreatRun, retreat,
)
from test_visual_retreat import make_visual_mission


def config(tolerance=3.):
    return {**DEFAULTS, 'target_distance': .377, 'target_lateral': .0036,
            'target_yaw_deg': 6.5, 'yaw_tolerance_deg': tolerance,
            'distance_tolerance': .005, 'stable_seconds': 1.2,
            'max_linear': .02, 'min_linear': .02, 'final_max_linear': .02}


def sample(stamp, distance=.38113916, yaw=2.78504, lateral=.00840817):
    return dict(stamp=stamp, age=.02, distance=distance, lateral=lateral, yaw_deg=yaw)


def test_endpoint_bad_frame_stops_and_rechecks_then_requires_a_real_hold():
    run = DockingRun(config(), 0.)
    assert run.step(sample(1), 0.) == ('waiting', 0., 0.)
    for i in range(1, 30):
        phase, v, w = run.step(sample(i+1, yaw=4.5), i*.05)
        assert v == w == 0.
        if phase == 'docked':
            break
    assert phase == 'docked'
    assert run.stable_frames >= 3
    assert i*.05 >= 1.2


@pytest.mark.parametrize('tolerance,expected', [(3., 'alignment_required'), (5., 'docked')])
def test_confirmed_contact_angle_respects_the_explicit_experiment_tolerance(tolerance, expected):
    run = DockingRun(config(tolerance), 0.)
    for i in range(71):
        phase, v, w = run.step(sample(i+1), i*.05)
        assert v == w == 0.
        if phase in ('alignment_required', 'docked'):
            break
    assert phase == expected
    assert run.arrival(sample(i+1), i*.05)['complete'] == (expected == 'docked')


def test_endpoint_range_jitter_cannot_resume_forward_motion_at_contact():
    run = DockingRun(config(), 0.)
    run.step(sample(1), 0.)
    for i in range(1, 66):
        phase, v, w = run.step(sample(i+1, distance=.384), i*.05)
        assert v == w == 0.
    assert phase == 'alignment_required'


def test_frozen_camera_stamp_is_not_a_new_stationary_arrival_observation():
    run = DockingRun(config(), 0.)
    raw = sample(7, yaw=6.5)
    run.step(raw, 0.)
    assert run.step(raw, .4) == ('waiting', 0., 0.)
    assert run.step(raw, 5.1) == ('lost', 0., 0.)
    assert not run.arrival(raw, 5.1)['complete']


REF = dict(distance=.8605, lateral=.0487, yaw_deg=-3.916)
RETREAT = {**RETREAT_DEFAULTS, 'speed_m_s': .03, 'near_speed_m_s': .02}


def test_field_first_reverse_frame_is_not_a_ten_centimetre_vehicle_offset():
    raw = sample(1, distance=REF['distance']-.48057183623313904,
                 lateral=REF['lateral']-.039385609328746796,
                 yaw=5.542303484004911)
    assert retreat(RETREAT, REF, raw)['phase'] == 'outside_envelope'
    run = VisualRetreatRun(RETREAT, REF, 0.)
    heading = math.degrees(-1.370686833058493 - -1.3149)
    phase, v, w = run.step(raw, .01, motion_distance=0., heading_delta_deg=heading)
    assert phase == 'retreating'
    assert v == -.03
    assert abs(run.last['error']['target_left_m']) < .01
    assert run.last['observation_filter']['heading_source'] == 'paired_odom'
    assert run.last['observation_filter']['marker_yaw_change_deg'] > 9.


def test_mission_supplies_relative_heading_from_its_frozen_odom_pose():
    mission = make_visual_mission(speed_m_s=.03, near_speed_m_s=.02)
    assert mission.freeze_visual_reference(sample(1, **{
        'distance': REF['distance'], 'lateral': REF['lateral'],
        'yaw': REF['yaw_deg']}), (1.2, 0., 0.), (10., 5., 0.), now=1.2)[0]
    mission.begin_docking('fixture', 2.)
    mission.dock_stop_confirming()
    heading = math.radians(-3.196)
    assert mission.begin_visual_retreat(2.5, (1.6, 0., heading), (10.4, 5., heading))[0]
    result = mission.retreat_step(2.6, (1.6, 0., heading), (10.4, 5., heading),
        sample=sample(2, distance=.38, lateral=.0093, yaw=5.5423))
    assert not result['code'], result
    assert result['v'] < 0.
    assert abs(result['error']['target_left_m']) < .01


def test_true_lateral_offset_is_not_hidden_by_ignoring_noisy_marker_normals():
    run = VisualRetreatRun(RETREAT, REF, 0.)
    raw = sample(1, distance=.5, lateral=REF['lateral']+.13, yaw=80.)
    assert run.step(raw, .01, motion_distance=0., heading_delta_deg=0.) == (
        'outside_envelope', 0., 0.)


def test_true_heading_mismatch_cannot_be_accepted_even_if_marker_yaw_matches():
    # Camera returned to its reference position but is rotated by -8 degrees.
    angle = math.radians(-8.)
    raw = sample(1, distance=REF['distance']*math.cos(angle)
                 - REF['lateral']*math.sin(angle),
                 lateral=REF['distance']*math.sin(angle)
                 + REF['lateral']*math.cos(angle), yaw=REF['yaw_deg'])
    run = VisualRetreatRun(RETREAT, REF, 0.)
    assert run.step(raw, .01, motion_distance=.4, heading_delta_deg=-8.) == (
        'reference_mismatch', 0., 0.)


@pytest.mark.parametrize('heading', [float('nan'), float('inf'), 'bad'])
def test_invalid_odom_heading_never_falls_back_to_untrusted_marker_angle(heading):
    run = VisualRetreatRun(RETREAT, REF, 0.)
    assert run.step(sample(1, distance=.4), .01, heading_delta_deg=heading) == (
        'waiting', 0., 0.)


@pytest.mark.parametrize('normal_bias', [-12., 12.])
def test_paired_heading_closed_loop_still_uses_visual_translation_to_return(normal_bias):
    x, y, yaw, travel = .48, 0., math.radians(2.), 0.
    run = VisualRetreatRun(RETREAT, REF, 0.)
    for i in range(2401):
        dx, dy = REF['distance']-x, -REF['lateral']-y
        raw = sample(i+1, distance=dx*math.cos(yaw)+dy*math.sin(yaw),
                     lateral=dx*math.sin(yaw)-dy*math.cos(yaw),
                     yaw=REF['yaw_deg']-math.degrees(yaw)+normal_bias*math.sin(i*.17))
        phase, v, w = run.step(raw, i*.05, motion_distance=travel,
                               heading_delta_deg=math.degrees(yaw))
        assert v <= 0.
        if phase == 'returned':
            break
        assert phase in ('retreating', 'settling'), run.last
        x += .85*v*math.cos(yaw)*.05
        y += .85*v*math.sin(yaw)*.05
        yaw += w*.05
        travel += abs(.85*v)*.05
    assert phase == 'returned', run.last
    assert math.hypot(x, y) < .04
