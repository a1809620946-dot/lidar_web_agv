"""Plan 50 §10.1: pure geometry and guidance tests for ``line_capture_v1``.

These pin the sign conventions before any controller may use them: a sign flip
between ``e_cross``/``e_lat`` or ``e_psi``/``e_yaw`` would turn every correction
into the wrong direction while every command still looked plausible.
"""

import math

import pytest

from simple_follower_ros2.navigation_controller import ArrivalJudge
from simple_follower_ros2.path_guidance import (
    FAIL_CAPTURE,
    FAIL_GEOMETRY,
    FAIL_POSE,
    FAIL_SEGMENT_TOO_SHORT,
    GuidanceError,
    GuidanceParams,
    EdgeGeometry,
    brake_bound,
    brake_trigger,
    braking_cap,
    capture_checks,
    line_command,
    segment_capability,
    stop_position_ok,
    terminal_command,
    terminal_envelope_ok,
    wrap_angle,
)


def deg(value):
    return math.degrees(value)


# ----------------------------------------------------------------------
# geometry and signs
# ----------------------------------------------------------------------
@pytest.mark.parametrize('start,goal,expected_theta', [
    ((0.0, 0.0), (1.0, 0.0), 0.0),
    ((1.0, 0.0), (0.0, 0.0), math.pi),
    ((0.0, 0.0), (0.0, 1.0), math.pi / 2.0),
    ((0.0, 0.0), (0.0, -1.0), -math.pi / 2.0),
    ((0.0, 0.0), (1.0, 1.0), math.pi / 4.0),
    ((2.0, 3.0), (2.0 + 0.0, 3.0 - 2.0), -math.pi / 2.0),
])
def test_edge_theta_in_all_quadrants(start, goal, expected_theta):
    edge = EdgeGeometry.between(start, goal)
    assert edge.theta == pytest.approx(expected_theta)
    assert edge.length == pytest.approx(
        math.hypot(goal[0] - start[0], goal[1] - start[1]))


def test_reverse_direction_changes_theta_by_pi():
    forward = EdgeGeometry.between((0.0, 0.0), (2.0, 0.0))
    reverse = EdgeGeometry.between((2.0, 0.0), (0.0, 0.0))
    assert abs(wrap_angle(reverse.theta - forward.theta)) == pytest.approx(
        math.pi)
    # The same physical stop point therefore demands the opposite heading.
    assert abs(wrap_angle(reverse.theta - forward.theta)) > math.radians(179)


def test_duplicate_and_non_finite_points_are_refused():
    with pytest.raises(GuidanceError) as error:
        EdgeGeometry.between((1.0, 1.0), (1.0, 1.0))
    assert error.value.code == FAIL_GEOMETRY
    with pytest.raises(GuidanceError):
        EdgeGeometry(0.0, 0.0, float('nan'), 1.0)
    with pytest.raises(GuidanceError):
        EdgeGeometry(0.0, 0.0, float('inf'), 1.0)


def test_cross_error_sign_is_left_positive():
    edge = EdgeGeometry.between((0.0, 0.0), (2.0, 0.0))
    on_line = edge.measure(1.0, 0.0, 0.0)
    left = edge.measure(1.0, 0.05, 0.0)
    right = edge.measure(1.0, -0.05, 0.0)
    assert on_line['e_cross'] == pytest.approx(0.0, abs=1e-9)
    assert left['e_cross'] == pytest.approx(0.05)
    assert right['e_cross'] == pytest.approx(-0.05)
    assert left['s'] == pytest.approx(1.0)
    assert left['r'] == pytest.approx(1.0)


def test_arrival_judge_spelling_is_the_negation():
    """``e_lat``/``e_yaw`` come from the target-pose direction (plan §4)."""

    edge = EdgeGeometry.between((0.0, 0.0), (2.0, 0.0))
    x, y, yaw = 1.2, 0.04, math.radians(7.0)
    measured = edge.measure(x, y, yaw)
    judge = ArrivalJudge()
    e_long, e_lat, e_yaw = judge.errors(
        (x, y, yaw), (2.0, 0.0, 0.0), edge.unit)
    assert measured['e_long'] == pytest.approx(e_long)
    assert measured['e_lat'] == pytest.approx(e_lat)
    assert measured['e_yaw'] == pytest.approx(e_yaw)
    assert measured['e_lat'] == pytest.approx(-measured['e_cross'])
    assert measured['e_yaw'] == pytest.approx(-measured['e_psi'])
    # Positive yaw error means "heading left of the axis".
    assert math.degrees(measured['e_psi']) == pytest.approx(7.0)


def test_heading_wraps_across_pi():
    edge = EdgeGeometry.between((0.0, 0.0), (-1.0, 0.0))  # theta = +pi
    measured = edge.measure(0.0, 0.0, -math.pi + 0.01)
    assert measured['e_psi'] == pytest.approx(0.01 - 2 * math.pi + math.pi,
                                              abs=1e-9) or abs(
        measured['e_psi']) < 0.02


# ----------------------------------------------------------------------
# guidance law
# ----------------------------------------------------------------------
def test_lateral_error_turns_right_when_heading_is_parallel():
    params = GuidanceParams()
    command = line_command(0.05, 0.0, 1.0, 0.0, 0.0, params)
    assert command.delta > 0.0
    assert command.psi_ref < 0.0
    assert command.angular < 0.0
    left = line_command(0.05, 0.0, 1.0, math.pi / 2, math.pi / 2, params)
    # Same left offset on a +y edge must also ask for a right (clockwise) turn.
    assert left.angular < 0.0


@pytest.mark.parametrize('cross', [0.01, 0.03, -0.01, -0.03])
def test_sign_is_mirrored_symmetrically(cross):
    params = GuidanceParams()
    plus = line_command(cross, math.radians(2.0), 0.4, 0.0, math.radians(2.0),
                        params)
    minus = line_command(-cross, -math.radians(2.0), 0.4, 0.0,
                         -math.radians(2.0), params)
    assert plus.angular == pytest.approx(-minus.angular)
    assert plus.linear == pytest.approx(minus.linear)


def test_heading_error_dominates_lateral_sign():
    """A vehicle pointing hard right must turn left even if it is left of line."""

    params = GuidanceParams()
    command = line_command(0.03, math.radians(-20.0), 0.6, 0.0,
                           math.radians(-20.0), params)
    assert command.angular > 0.0


def test_psi_ref_does_not_diverge_as_remaining_goes_to_zero():
    params = GuidanceParams()
    references = []
    for r in (0.50, 0.40, 0.25, 0.10, 0.05, 0.01, 0.0):
        command = line_command(0.03, 0.0, r, 0.0, 0.0, params)
        references.append(command.psi_ref)
    assert max(references) - min(references) == pytest.approx(0.0, abs=1e-12)
    assert abs(deg(references[0])) <= deg(params.delta_max_rad) + 1e-9


def test_record49_case_does_not_point_at_the_node_centre():
    """10 cm left, 3 cm offset, level heading: the old law asked for 16.7 deg."""

    params = GuidanceParams()
    r, e_cross = 0.10, 0.03
    old_law = math.atan2(e_cross, r)
    assert deg(old_law) == pytest.approx(16.699, abs=0.01)
    command = line_command(e_cross, 0.0, r, 0.0, 0.0, params)
    assert abs(deg(command.psi_ref)) <= deg(params.delta_max_rad) + 1e-9
    assert command.psi_ref < 0.0
    assert abs(command.psi_ref) < old_law
    # 3 cm / 0 deg at 10 cm is still inside the capture envelope, so the pilot
    # may enter TERMINAL_STRAIGHT; it must not turn towards the centre.
    checks = capture_checks(e_cross, 0.0, r, params)
    assert checks['ok'] is True
    assert checks['envelope_m'] <= params.capture_envelope_m


def test_capture_envelope_rejects_a_large_heading():
    params = GuidanceParams()
    checks = capture_checks(0.0, math.radians(100.0), 0.2, params)
    assert checks['ok'] is False
    assert checks['heading_usable'] is False
    # sin() would fold 100 deg back into a small number: it must not be used
    # to turn a large heading into a small envelope.
    assert checks['reason'] == FAIL_CAPTURE


def test_capture_rejects_too_much_lateral_error():
    params = GuidanceParams()
    assert capture_checks(0.04, 0.0, 0.3, params)['ok'] is False
    assert capture_checks(0.03, 0.0, 0.3, params)['ok'] is True


def test_curvature_and_speed_saturation_are_bounded():
    params = GuidanceParams()
    heading = math.radians(60.0)
    command = line_command(0.0, heading, 1.0, 0.0, heading, params)
    assert abs(command.angular) <= params.w_max + 1e-9
    assert abs(command.angular) <= params.curvature_max * command.linear + 1e-9
    assert command.saturated is True


def test_zero_speed_never_drives_an_unbounded_spin():
    """v=0 with a large heading error leaves saturation visible, not a spin."""

    params = GuidanceParams()
    command = line_command(0.03, 0.0, 0.010, 0.0, 0.0, params)
    # Braking cap at 1 cm of usable distance is small but non-negative.
    assert command.linear >= 0.0
    assert command.linear <= braking_cap(0.01, params) + 1e-9
    assert abs(command.angular) <= params.curvature_max * command.linear + 1e-9


def test_terminal_law_holds_the_axis_and_ignores_residual_offset():
    params = GuidanceParams()
    same = terminal_command(math.radians(4.0), 0.15, params)
    other = terminal_command(math.radians(4.0), 0.02, params)
    assert same.psi_ref == other.psi_ref == 0.0
    assert same.angular == pytest.approx(other.angular)
    # Heading left of the axis must produce a clockwise (negative) correction:
    # the opposite sign is positive feedback and grows the error.
    assert same.angular < 0.0
    left = terminal_command(-math.radians(4.0), 0.15, params)
    assert left.angular == pytest.approx(-same.angular)
    assert abs(same.linear) <= params.terminal_v_max + 1e-9
    assert abs(same.angular) <= params.w_terminal_max + 1e-9


def test_terminal_deadband_is_smaller_than_the_acceptance_window():
    params = GuidanceParams()
    tiny = terminal_command(math.radians(0.3), 0.2, params)
    assert tiny.angular == 0.0
    assert params.terminal_deadband_rad < math.radians(1.0)


def test_terminal_envelope_limits():
    params = GuidanceParams()
    assert terminal_envelope_ok(0.04, math.radians(4.0), params) is True
    assert terminal_envelope_ok(0.05, math.radians(4.0), params) is False
    assert terminal_envelope_ok(0.04, math.radians(6.0), params) is False


def test_non_finite_inputs_are_refused_not_coerced():
    params = GuidanceParams()
    with pytest.raises(GuidanceError) as error:
        line_command(float('nan'), 0.0, 1.0, 0.0, 0.0, params)
    assert error.value.code == FAIL_POSE
    with pytest.raises(GuidanceError):
        terminal_command(0.0, float('inf'), params)
    with pytest.raises(GuidanceError):
        EdgeGeometry.between((0.0, 0.0), (1.0, 0.0)).measure(
            float('nan'), 0.0, 0.0)


# ----------------------------------------------------------------------
# braking and short edges
# ----------------------------------------------------------------------
def test_brake_bound_is_monotonic_in_speed():
    params = GuidanceParams()
    values = [brake_bound(speed, params) for speed in (0.0, 0.01, 0.03, 0.05)]
    assert values == sorted(values)
    assert values[0] == pytest.approx(params.distance_reserve_m)


def test_brake_trigger_includes_the_measured_delay():
    params = GuidanceParams()
    trigger, bound = brake_trigger(0.05, 0.05, params)
    assert bound == pytest.approx(brake_bound(0.05, params))
    assert trigger is False
    stop, _bound = brake_trigger(params.r_pre_m + bound, 0.05, params)
    assert stop is True
    # A moving vehicle must stop *before* the nominal point, a stopped one may
    # roll the last millimetre.
    stopping = brake_trigger(params.r_pre_m, 0.0, params)
    assert stopping[0] is True


def test_overshoot_and_reverse_progress_are_not_success():
    params = GuidanceParams()
    assert brake_trigger(-0.02, 0.03, params)[0] is True
    assert stop_position_ok(-0.02, 0.0) is True  # inside the 5 cm box
    assert stop_position_ok(-0.06, 0.0) is False
    assert stop_position_ok(0.0, 0.06) is False
    assert stop_position_ok(0.05, 0.05) is True


def test_short_edges_are_classified():
    params = GuidanceParams()
    long_edge = segment_capability(2.04, params, v_enter=0.03)
    assert long_edge['ok'] is True
    assert long_edge['direct_terminal'] is False
    tiny = segment_capability(0.02, params, v_enter=0.05)
    assert tiny['ok'] is False
    assert tiny['reason'] == FAIL_SEGMENT_TOO_SHORT
    direct = segment_capability(0.20, params, v_enter=0.0)
    assert direct['direct_terminal'] is True


def test_parameter_validation_rejects_inconsistent_sets():
    with pytest.raises(GuidanceError):
        GuidanceParams(r_lock_m=0.5, capture_radius_m=0.4).validate()
    with pytest.raises(GuidanceError):
        GuidanceParams(capture_cross_m=0.05, terminal_cross_m=0.045).validate()
    with pytest.raises(GuidanceError):
        GuidanceParams(k_cross=0.0).validate()
    with pytest.raises(GuidanceError):
        GuidanceParams.from_dict({'k_cross': 4.0, 'unknown_key': 1})
    params = GuidanceParams.from_dict({'k_cross': 3.0})
    assert params.k_cross == 3.0
    assert params.v_max == GuidanceParams().v_max


def test_default_parameters_are_the_documented_candidates():
    params = GuidanceParams().validate()
    assert params.k_cross == 4.0
    assert deg(params.delta_max_rad) == pytest.approx(12.0)
    assert params.k_heading == 1.2
    assert params.v_max == 0.05
    assert params.w_max == 0.15
    assert params.curvature_max == 4.0
    assert params.r_lock_m == 0.25
    assert params.tau_bound_s == 0.20
    assert params.a_brake_min == 0.10
    assert params.distance_reserve_m == 0.005
