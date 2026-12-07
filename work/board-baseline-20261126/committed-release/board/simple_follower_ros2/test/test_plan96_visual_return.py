"""Regression of the near-n2 reverse failure and noisy endpoint steering."""
import math

import pytest

from simple_follower_ros2.docking_debug import (
    RETREAT_DEFAULTS, RETREAT_TERMINAL_PHASES, VisualRetreatRun, retreat,
)


REFERENCE = {'distance': .8369, 'lateral': .021, 'yaw_deg': 5.347}


def config(**changes):
    return {**RETREAT_DEFAULTS, 'speed_m_s': .03, 'stable_seconds': 1.2,
            **changes}


def observation(x, y=0., yaw=0., stamp=1, yaw_noise=0.):
    """Fixed world marker, independently transform into the moving camera."""
    dx, dy = REFERENCE['distance'] - x, -REFERENCE['lateral'] - y
    return {'distance': dx * math.cos(yaw) + dy * math.sin(yaw),
            'lateral': dx * math.sin(yaw) - dy * math.cos(yaw),
            'yaw_deg': REFERENCE['yaw_deg'] - math.degrees(yaw) + yaw_noise,
            'stamp': stamp, 'age': .02}


@pytest.mark.parametrize('noise', [-2., 2.])
def test_near_end_yaw_noise_cannot_command_a_tight_spin(noise):
    result = retreat(config(), REFERENCE, observation(.09, yaw_noise=noise))
    assert result['phase'] == 'retreating'
    assert result['v'] == -.005
    assert abs(result['w']) <= .02 + 1e-12
    assert abs(result['w'] / result['v']) <= 4. + 1e-12


def test_actual_reverse_progress_is_not_canceled_by_growing_tag_yaw():
    run = VisualRetreatRun(config(), REFERENCE, 0.)
    for index in range(60):
        # Real position closes by 6 mm/s while yaw drifts to ~8 degrees.
        # Tag lateral and angle grow; the three-axis score previously stalled.
        sample = observation(.18 - .0006 * index,
                             yaw=math.radians(1. + .12 * index), stamp=index+1)
        phase, v, _w = run.step(sample, .1 * index)
        assert phase == 'retreating', (index, run.last)
        assert v < 0.
    assert run.best_error < .15


def test_real_position_stall_is_still_a_failure_with_residual_evidence():
    run = VisualRetreatRun(config(), REFERENCE, 0.)
    for index in range(80):
        phase, v, w = run.step(observation(.09, stamp=index+1), index*.1)
        if phase == 'stalled':
            break
    assert phase == 'stalled'
    assert (v, w) == (0., 0.)
    assert run.last['error']['distance_m'] > .08
    assert '角度差' in run.last['reason']


@pytest.mark.parametrize('x', [0., .09])
def test_frozen_source_stamp_stops_then_fails_even_with_fresh_receive_age(x):
    run = VisualRetreatRun(config(), REFERENCE, 0.)
    sample = observation(x, stamp=17)
    run.step(sample, .01)
    assert run.step(sample, .5) == ('waiting', 0., 0.)
    assert run.step(sample, 5.2) == ('lost', 0., 0.)


def test_yaw_gate_still_refuses_position_only_arrival():
    result = retreat(config(), REFERENCE,
                     observation(0., yaw=math.radians(-8.)))
    assert result['phase'] == 'reference_mismatch'
    assert result['v'] == result['w'] == 0.


@pytest.mark.parametrize('noise', [0., 1., 2.])
@pytest.mark.parametrize('initial_yaw', [-1., 1.])
def test_closed_loop_noisy_reverse_still_returns_without_heading_growth(
        noise, initial_yaw):
    x, y, yaw = .457, 0., math.radians(initial_yaw)
    run = VisualRetreatRun(config(), REFERENCE, 0.)
    for index in range(2401):
        phase, v, w = run.step(
            observation(x, y, yaw, index+1, noise*math.sin(index*1.73)),
            index*.05)
        assert v <= 0.
        if v:
            assert abs(w/v) <= 4. + 1e-12
        else:
            assert w == 0.
        if phase in RETREAT_TERMINAL_PHASES:
            break
        x += v * math.cos(yaw) * .05
        y += v * math.sin(yaw) * .05
        yaw += w * .05
        assert abs(math.degrees(yaw)) < 3.
    assert phase == 'returned', run.last
    assert math.hypot(x, y) < .031
    assert abs(math.degrees(yaw)) < 3.
