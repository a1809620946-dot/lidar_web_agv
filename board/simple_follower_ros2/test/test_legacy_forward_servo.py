"""Plan 2026-11-16 limited rollback: the restored early forward servo.

What is asserted:

* the restored servo reproduces the pre-2026-11-13 backup function on
  representative and boundary observations, so this is an extraction and not a
  rewrite of the control law;
* the production run path uses that servo only: the cubic planner, its
  candidate search and the stop-and-revalidate window are never entered, so a
  search budget can no longer refuse an otherwise admissible approach;
* the endpoint yaw gate, the fresh-frame arrival rules and the zero-speed
  failure phases are unchanged: reaching the range band is not docking success;
* the servo command is not reshaped by the cubic planner's curvature bound.

Offline only: no ROS node, board, camera or vehicle is used.
"""

import hashlib
import importlib.util
import math
from pathlib import Path

import pytest

from simple_follower_ros2 import docking_debug
from simple_follower_ros2 import docking_legacy_servo as servo
from simple_follower_ros2.docking_debug import DEFAULTS, DockingRun


#: The backup the servo was extracted from (2026-11-13, before the first
#: new-strategy deployment).  It lives in the documentation repository, outside
#: the board repository, so these comparisons skip when it is not checked out.
BACKUP = (Path(__file__).resolve().parents[3].parent
          / 'lidar_web' / 'docs' / '2026-11-14' / '110_evidence'
          / 'before-nov13' / 'docking_debug.py')
BACKUP_SHA256 = (
    'acaaecce6e1d9f4d253271759c23c9034efdd094cb16f6b7230d658bd16cfc30')
BACKUP_MANIFEST = 'impl-c6dc1d1941707102'


def backup_module():
    spec = importlib.util.spec_from_file_location(
        'legacy_docking_backup', BACKUP)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.skipif(not BACKUP.exists(), reason='backup evidence not present')
def test_backup_is_the_expected_file():
    digest = hashlib.sha256(BACKUP.read_bytes()).hexdigest()
    assert digest == BACKUP_SHA256
    assert BACKUP_MANIFEST


CASES = (
    # distance, lateral, yaw, expected phase
    (0.85, 0.000, 0.0, 'approaching'),
    (0.80, 0.020, 2.0, 'approaching'),
    (0.80, -0.020, -2.0, 'approaching'),
    (0.60, 0.080, -4.0, 'approaching'),
    (0.41, 0.010, 2.0, 'settling'),     # inside the band on all three axes
    (0.40, 0.000, 0.0, 'settling'),
    (0.40, 0.020, -3.0, 'settling'),
    (0.20, 0.000, 0.0, 'too_close'),
    (0.37, 0.000, 0.0, 'too_close'),
    (0.41, 0.060, 0.0, 'alignment_required'),
    (0.41, 0.000, 8.0, 'alignment_required'),
    (1.20, 0.000, 0.0, 'outside_entry'),
    (0.85, 0.250, 0.0, 'outside_entry'),
    (0.85, 0.000, 30.0, 'outside_entry'),
    (0.0, 0.000, 0.0, 'invalid'),
    (-0.10, 0.000, 0.0, 'invalid'),
    (float('nan'), 0.000, 0.0, 'invalid'),
    (float('inf'), 0.000, 0.0, 'invalid'),
    (0.85, float('nan'), 0.0, 'invalid'),
)


@pytest.mark.skipif(not BACKUP.exists(), reason='backup evidence not present')
@pytest.mark.parametrize('distance,lateral,yaw,expected', CASES)
def test_extracted_servo_matches_the_backup(distance, lateral, yaw, expected):
    backup = backup_module()
    restored = servo.approach(DEFAULTS, distance, lateral, yaw)
    original = backup.approach(DEFAULTS, distance, lateral, yaw)
    assert restored == original
    assert restored[0] == expected


@pytest.mark.parametrize('distance,lateral,yaw,expected', CASES)
def test_restored_servo_speed_and_yaw_bounds(distance, lateral, yaw, expected):
    phase, v, w = servo.approach(DEFAULTS, distance, lateral, yaw)
    assert phase == expected
    assert 0. <= v <= DEFAULTS['max_linear']
    assert abs(w) <= DEFAULTS['max_angular']
    if v == 0.:
        assert w == 0.


def test_minimum_speed_floor_and_near_end_cap():
    config = {**DEFAULTS, 'target_distance': .23, 'distance_tolerance': .005,
              'final_zone': .15, 'linear_gain': .30, 'max_linear': .04,
              'final_max_linear': .02, 'min_linear': .005}
    phase, v, w = servo.approach(config, .236, 0., 0.)
    assert phase == 'approaching'
    assert v == pytest.approx(config['min_linear'])
    phase, v, w = servo.approach(config, .33, 0., 0.)
    assert phase == 'approaching'
    assert v == pytest.approx(config['final_max_linear'])
    assert w == pytest.approx(0.)


def test_production_run_never_enters_the_cubic_planner(monkeypatch):
    def refuse(*_args, **_kwargs):
        raise AssertionError('cubic planner entered on the restored servo path')

    monkeypatch.setattr(docking_debug.docking_pose_control, 'plan', refuse)
    monkeypatch.setattr(
        docking_debug.docking_pose_control, 'ExpandedSearch', refuse)
    monkeypatch.setattr(docking_debug, 'approach', refuse)

    run = DockingRun(DEFAULTS, 0.)
    assert run.strategy == 'legacy_lateral_servo_20261112'
    phases = []
    for index in range(10):
        observation = {'stamp': index, 'age': 0.,
                       'distance': .90-.02*index, 'lateral': 0.,
                       'yaw_deg': 0.}
        phase, v, w = run.step(observation, index*.1, motion=None)
        phases.append(phase)
        assert v > 0.
        assert run.control['strategy'] == run.strategy
        assert run.control['planned_w'] == run.control['output_w'] == w
        assert run.control['angular_rate_limited'] is False
        assert 'stopped_search' not in run.control
        assert 'search_status' not in run.control
    assert phases == ['approaching']*10
    assert run.revalidations == 0
    assert run.revalidate_seconds == 0.
    assert run._expanded_search is None
    assert run._revalidate is None


def test_servo_command_is_not_curvature_limited():
    config = {**DEFAULTS, 'target_distance': .23, 'distance_tolerance': .005,
              'final_zone': .15, 'linear_gain': .30, 'max_linear': .04,
              'final_max_linear': .02, 'min_linear': .005,
              'angular_gain': .50, 'max_angular': .15}
    run = DockingRun(config, 0.)
    observation = {'stamp': 1, 'age': 0., 'distance': .237,
                   'lateral': .15, 'yaw_deg': 0.}
    phase, v, w = run.step(observation, 0.)
    assert phase == 'approaching'
    assert v == pytest.approx(config['min_linear'])
    assert abs(w) == pytest.approx(config['angular_gain']*.15)
    assert abs(w) > v*4.    # the cubic planner curvature bound is not applied
    assert abs(w) <= config['max_angular']


def test_endpoint_yaw_gate_is_not_relaxed():
    config = {**DEFAULTS, 'target_distance': .23}
    run = DockingRun(config, 0.)
    phases = []
    for index in range(40):
        observation = {'stamp': index, 'age': 0., 'distance': .23,
                       'lateral': 0., 'yaw_deg': 8.2}
        phase, v, w = run.step(observation, index*.1)
        phases.append(phase)
        assert (v, w) == (0., 0.)
    assert 'docked' not in phases
    assert phases[-1] == 'alignment_required'
    arrival = run.arrival({'stamp': 39, 'age': 0., 'distance': .23,
                           'lateral': 0., 'yaw_deg': 8.2}, 3.9)
    assert arrival['geometry_accepted'] is False
    assert arrival['complete'] is False


def test_zero_speed_failures_keep_their_phases():
    run = DockingRun(DEFAULTS, 0.)
    assert run.step({'stamp': 1, 'age': 0., 'distance': .10,
                     'lateral': 0., 'yaw_deg': 0.}, 0.) == \
        ('too_close', 0., 0.)
    run = DockingRun(DEFAULTS, 0.)
    assert run.step({'stamp': 1, 'age': 0., 'distance': .85,
                     'lateral': .30, 'yaw_deg': 0.}, 0.) == \
        ('outside_entry', 0., 0.)
    run = DockingRun(DEFAULTS, 0.)
    assert run.step({'stamp': 1, 'age': 9., 'distance': .85,
                     'lateral': 0., 'yaw_deg': 0.}, 0.)[0] == 'waiting'
    assert run.step({'stamp': 1, 'age': 9., 'distance': .85,
                     'lateral': 0., 'yaw_deg': 0.}, 6.) == ('lost', 0., 0.)


def test_debug_yaw_only_relaxes_entry_and_forward_approach():
    config = {**DEFAULTS, 'entry_max_yaw_deg': 15., 'target_yaw_deg': -2.5}
    sample = {'stamp': 1, 'age': 0., 'distance': .51,
              'lateral': 0., 'yaw_deg': 13.4}
    assert DockingRun(config, 0.).step(sample, 0.) == ('outside_entry', 0., 0.)
    assert DockingRun(config, 0., require_entry_yaw=False).step(sample, 0.)[0] == 'approaching'
    sample['distance'] = config['target_distance']
    run = DockingRun(config, 0., require_entry_yaw=False)
    assert run.step(sample, 0.) == ('waiting', 0., 0.)
    assert run.step({**sample, 'stamp': 2}, 3.2) == (
        'alignment_required', 0., 0.)


def test_unreachable_band_mid_error_still_commands_forward():
    """The servo never claims a plan failed; it keeps approaching."""

    run = DockingRun(DEFAULTS, 0.)
    for index in range(15):
        observation = {'stamp': index, 'age': 0., 'distance': .45,
                       'lateral': .01, 'yaw_deg': 2.}
        phase, v, w = run.step(observation, index*.1)
        assert phase == 'approaching'
        assert v > 0.
        assert run.control.get('solution') is None
    assert math.isfinite(v) and math.isfinite(w)
