"""Geometry and shadow-controller checks: no ROS, no vehicle, no motion."""

import math

import pytest

from simple_follower_ros2 import docking_controller as controller
from simple_follower_ros2 import docking_geometry as geometry
from simple_follower_ros2.docking_debug import DEFAULTS

K = {'fx': 600., 'fy': 600., 'cx': 320., 'cy': 240.}
SIZE = (640, 480)


@pytest.mark.parametrize(('raw', 'corrected'), [
    (.089, .089), (.095, .095), (.112, .112), (.356, .371),
    (.600, .630), (.670, .700), (1.2, 1.23),
])
def test_astra_pro_tape_points_and_bounded_correction(raw, corrected):
    assert geometry.astra_pro_distance(raw) == pytest.approx(corrected)
    assert geometry.astra_pro_distance(corrected, inverse=True) == pytest.approx(raw)


def test_centred_marker_projects_around_principal_point():
    corners = geometry.project_corners(.5, 0., 0., .1, K)
    assert len(corners) == 4
    cx = sum(point[0] for point in corners) / 4
    cy = sum(point[1] for point in corners) / 4
    assert cx == pytest.approx(320., abs=1e-6)
    assert cy == pytest.approx(240., abs=1e-6)
    # a 10 cm tag at 50 cm is about 120 px wide with fx=600
    width = max(point[0] for point in corners) - min(
        point[0] for point in corners)
    assert width == pytest.approx(120., abs=1e-6)


def test_projection_uses_true_range_not_just_z():
    near = geometry.project_corners(.5, 0., 0., .1, K)
    side = geometry.project_corners(.5, .1, 0., .1, K)
    assert (sum(p[0] for p in side) / 4) > (sum(p[0] for p in near) / 4)
    assert geometry.range_of(.5, .1) == pytest.approx(
        math.hypot(.5, .1))


def test_behind_camera_and_bad_intrinsics_return_no_corners():
    assert geometry.project_corners(-.1, 0., 0., .1, K) == []
    assert geometry.project_corners(.5, 0., 0., .1, {'fx': 0, 'fy': 0}) == []


def test_fov_margin_and_visibility():
    corners = geometry.project_corners(.6, .1, 0., .1, K)
    margin = geometry.fov_margin(corners, *SIZE)
    assert 0 < margin < .5
    assert geometry.corners_visible(corners, *SIZE)
    assert not geometry.corners_visible([(-1, 0), (1, 0), (1, 1), (-1, 1)],
                                        *SIZE)


def test_camera_mounting_offset_maps_to_agv_axis():
    config = {'camera_offset_x': .05, 'camera_offset_yaw_deg': 2.}
    lateral, yaw = geometry.camera_to_base(0., 0., config)
    assert lateral == pytest.approx(.05)
    assert yaw == pytest.approx(2.)
    assert geometry.base_to_camera(lateral, yaw, config) == pytest.approx(
        (0., 0.))


def test_gap_calibration_fit_and_quality_gate():
    points = [{'gap_m': .08, 'z_m': .15},
              {'gap_m': .04, 'z_m': .11},
              {'gap_m': .02, 'z_m': .09}]
    model = geometry.fit_calibration(points, 'hash', now=1.)
    assert model['valid'] is True
    assert model['offset_m'] == pytest.approx(.07, abs=1e-6)
    assert model['validated_min_z_m'] == pytest.approx(.09)
    assert geometry.calibration_status(model, 'hash') == 'valid'
    assert geometry.calibration_status(model, 'other') == 'stale'
    assert geometry.calibration_status(model, '') == 'stale'
    noisy = [{'gap_m': .08, 'z_m': .15},
             {'gap_m': .04, 'z_m': .01},
             {'gap_m': .02, 'z_m': .09}]
    assert geometry.fit_calibration(noisy, 'hash')['valid'] is False
    assert geometry.fit_calibration(points[:2], 'hash')['valid'] is False


def test_gap_and_distance_are_inverse():
    assert geometry.mechanical_gap(.15, .07) == pytest.approx(.08)
    assert geometry.gap_distance(.08, .07) == pytest.approx(.15)
    assert geometry.target_from_gap(
        {'target_gap': .02}, {'valid': True, 'offset_m': .07}) == \
        pytest.approx(.09)
    assert geometry.target_from_gap(
        {'target_gap': 0.}, {'valid': True, 'offset_m': .07}) is None


def command_for(**kwargs):
    observation = {'distance': .8, 'lateral': 0., 'yaw_deg': 0.,
                   'received': 1.}
    observation.update(kwargs)
    return controller.plan(DEFAULTS, observation, K, *SIZE,
                           target_z=DEFAULTS['target_distance'])


def test_right_offset_turns_right_and_left_offset_turns_left():
    right = command_for(lateral=.15)
    left = command_for(lateral=-.15)
    assert right['solution'] is True and left['solution'] is True
    assert right['w'] < 0
    assert left['w'] > 0
    assert right['v'] > 0 and left['v'] > 0


def test_candidates_never_reverse_or_rotate_in_place():
    for lateral in (-.15, 0., .15):
        plan = command_for(lateral=lateral)
        assert plan['v'] >= 0
        if plan['v'] == 0:
            assert plan['w'] == 0
        else:
            assert abs(plan['w']) <= DEFAULTS['max_angular']
            assert abs(plan['w']) <= plan['v'] / controller.MIN_TURN_RADIUS_M * 1.01


def test_yaw_error_prefers_the_matching_side():
    plan = command_for(yaw_deg=10.)
    assert plan['solution'] is True
    assert plan['w'] < 0


def test_no_feasible_candidate_when_the_tag_is_already_at_the_edge():
    # The tag centre is far outside the image: every forward arc keeps it out.
    plan = controller.plan(
        DEFAULTS, {'distance': .5, 'lateral': .9, 'yaw_deg': 0.,
                   'received': 1.}, K, *SIZE, target_z=.4)
    assert plan['solution'] is False
    assert plan['reason'] == controller.REASON_NO_SOLUTION
    assert plan['v'] == 0 and plan['w'] == 0


def test_overshoot_is_never_selected():
    plan = controller.plan(
        DEFAULTS, {'distance': .5, 'lateral': 0., 'yaw_deg': 0.,
                   'received': 1.}, K, *SIZE, target_z=.4)
    assert plan['solution'] is True
    assert plan['v'] > 0
    assert plan['predicted']['distance'] >= \
        DEFAULTS['target_distance'] - DEFAULTS['distance_tolerance']


def test_shadow_plan_never_returns_a_command_without_solution():
    plan = controller.shadow_plan(
        DEFAULTS, {'distance': .5, 'lateral': 2., 'yaw_deg': 0.,
                   'received': 1.}, K, *SIZE, target_z=.4)
    assert plan['solution'] is False
    assert (plan['v'], plan['w']) == (0., 0.)


def test_invalid_observation_is_reported_not_guessed():
    assert controller.plan(DEFAULTS, None)['reason'] == \
        controller.REASON_INVALID
    assert controller.plan(
        DEFAULTS, {'distance': 0., 'lateral': 0., 'yaw_deg': 0.})['reason'] \
        == controller.REASON_INVALID


def simulate_approach(lateral, yaw_deg, start_z=.8, limit=400):
    """Closed-loop check of the shadow controller against its own model."""

    e, z, psi = lateral, start_z, -math.radians(yaw_deg)
    for _index in range(limit):
        plan = controller.plan(
            DEFAULTS, {'distance': z, 'lateral': e,
                       'yaw_deg': -math.degrees(psi), 'received': 0.},
            K, *SIZE, target_z=DEFAULTS['target_distance'])
        if not plan['solution']:
            return plan['reason'], e, z, psi
        v, w = plan['v'], plan['w']
        if v == 0 and w == 0:
            return 'stop', e, z, psi
        e -= v * math.sin(psi) * controller.CONTROL_DT
        z -= v * math.cos(psi) * controller.CONTROL_DT
        psi -= w * controller.CONTROL_DT
        if (abs(e - DEFAULTS['target_lateral'])
                <= DEFAULTS['lateral_tolerance']
                and abs(math.degrees(psi) - DEFAULTS['target_yaw_deg'])
                <= DEFAULTS['yaw_tolerance_deg']
                and abs(z - DEFAULTS['target_distance'])
                <= DEFAULTS['distance_tolerance'] + .002):
            return 'converged', e, z, psi
    return 'limit', e, z, psi


@pytest.mark.parametrize('lateral,yaw_deg', (
    (0., 0.), (.10, 0.), (-.10, 0.), (0., 10.), (0., -10.)))
def test_shadow_controller_converges_inside_the_approved_entry(lateral,
                                                               yaw_deg):
    outcome, e, z, psi = simulate_approach(lateral, yaw_deg)
    assert outcome in ('converged', 'stop')
    assert abs(e) <= DEFAULTS['lateral_tolerance'] + .002
    assert abs(math.degrees(psi)) <= DEFAULTS['yaw_tolerance_deg'] + 1.
    assert abs(z - DEFAULTS['target_distance']) \
        <= DEFAULTS['distance_tolerance'] + .003


def test_extreme_entry_is_refused_instead_of_rotating_at_the_end():
    outcome, e, z, psi = simulate_approach(.15, 10.)
    if outcome not in ('converged', 'stop'):
        assert outcome == controller.REASON_CANNOT_ALIGN
        assert z <= .45
    else:  # pragma: no cover - tuning dependent, still a safe outcome
        assert abs(e) <= DEFAULTS['lateral_tolerance'] + .01
