"""Field regressions: saturated stationary bias and planar-tag yaw flips."""
import math

import pytest

from simple_follower_ros2.docking_debug import (
    RETREAT_DEFAULTS, VisualRetreatRun, retreat,
)
from simple_follower_ros2.imu_bias import BiasConfig, StationaryResidualTracker

REF = {'distance': .8889, 'lateral': .0021, 'yaw_deg': 4.556}
CONFIG = {**RETREAT_DEFAULTS, 'speed_m_s': .03, 'stable_seconds': 1.2}


def sample(distance=.76, yaw=4.556, stamp=1, lateral=.0341):
    return {'distance': distance, 'lateral': lateral, 'yaw_deg': yaw,
            'stamp': stamp, 'age': .02}


def established_run(distance=.76, yaw=4.556, lateral=.0341):
    run = VisualRetreatRun(CONFIG, REF, 0.)
    for i in range(5):
        run.step(sample(distance, yaw, i+1, lateral), i*.05)
    return run


def test_field_yaw_flip_stops_then_recovers_without_terminal_envelope_failure():
    run = established_run()
    bad = sample(.7589569, REF['yaw_deg']-9.284343, 6)
    assert retreat(CONFIG, REF, bad)['phase'] == 'outside_envelope'
    assert run.step(bad, .25) == ('waiting', 0., 0.)
    assert run.last['observation_filter']['accepted'] is False
    phase, v, _ = run.step(sample(stamp=7), .3)
    assert phase == 'retreating'
    assert v < 0.


@pytest.mark.parametrize('repeated_stamp', [False, True])
def test_persistent_yaw_disagreement_never_drives_and_times_out(repeated_stamp):
    run = established_run()
    for i in range(101):
        phase, v, w = run.step(sample(yaw=-12., stamp=6 if repeated_stamp else i+6),
                               .25+i*.05)
        assert v == w == 0.
    assert phase == 'lost'


def test_small_angle_noise_is_median_filtered_without_false_arrival():
    run = established_run(distance=REF['distance'], lateral=REF['lateral'])
    for i in range(20):
        # Raw yaw is outside 5 degrees on every other observation. Filtering
        # must never turn these into continuous successful arrival evidence.
        phase, v, w = run.step(sample(REF['distance'], REF['yaw_deg'] + (5.5 if i%2 else 0.),
                                     i+6, REF['lateral']), .25+i*.1)
        assert phase != 'returned'
        assert v == w == 0.


def test_real_lateral_displacement_is_still_rejected():
    run = established_run(lateral=REF['lateral'])
    assert run.step(sample(lateral=-.13, stamp=6), .25) == ('outside_envelope', 0., 0.)


def test_legitimate_smooth_turn_and_wrapped_yaw_are_accepted():
    ref = {**REF, 'yaw_deg': 179.}
    run = VisualRetreatRun(CONFIG, ref, 0.)
    for i in range(25):
        angle = .1*i
        yaw = math.radians(angle)
        raw = {'distance': .7*math.cos(yaw), 'lateral': -.7*math.sin(yaw),
               'yaw_deg': (179.+angle+180.)%360.-180., 'stamp': i+1, 'age': .02}
        phase, _, _ = run.step(raw, i*.05)
        assert phase == 'retreating', run.last
        assert run.last['observation_filter']['accepted']


@pytest.mark.parametrize('sign', [-1., 1.])
def test_measured_stationary_bias_demand_converges_with_headroom(sign):
    config = BiasConfig()
    demand = sign*.000714207
    tracker = StationaryResidualTracker(limit=config.residual_limit)
    for i in range(4001):
        tracker.observe(i*.05, demand-tracker.residual, True)
    assert abs(demand-tracker.residual) < 1e-6
    assert tracker.saturation()['state'] == 'ok'
    assert tracker.saturation()['ratio'] < .8


def test_motion_and_permission_loss_freeze_the_larger_residual_budget():
    tracker = StationaryResidualTracker()
    for i in range(2001):
        tracker.observe(i*.05, .000714207-tracker.residual, True)
    before = tracker.residual
    for i in range(600):
        tracker.observe(101.+i*.05, .15, False)
    assert tracker.residual == before
    tracker.freeze()
    for i in range(600):
        tracker.observe(132.+i*.05, .0002, True)
    assert tracker.residual == before


def test_drift_beyond_budget_remains_finite_and_diagnosed():
    tracker = StationaryResidualTracker()
    for i in range(4001):
        tracker.observe(i*.05, .003-tracker.residual, True)
    assert tracker.residual == BiasConfig().residual_limit
    assert tracker.saturation()['state'] == 'at_limit'
