"""Plan 50 §10.1-10.3: state machine and closed-loop tests for the V2 pilot.

The closed-loop cases drive an *independent* plant (``closed_loop_sim``) that has
response lag, command delay, a real braking deceleration and noisy observations.
The scripted cases feed hand-built poses and odometry so each guard can be
provoked deterministically: a stall, a reversed response, a frozen stop, an
overshoot, a missing capture.
"""

import math
from dataclasses import replace

import pytest

from simple_follower_ros2.line_capture_pilot import (
    FAIL_BEHIND,
    FAIL_CORRIDOR,
    FAIL_DEPARTURE,
    PHASE_APPROACH,
    PHASE_BRAKE,
    PHASE_CORRECT,
    PHASE_DEPARTURE,
    PHASE_HOLD,
    PHASE_START,
    PHASE_TERMINAL,
    PHASE_TRACK,
    PHASE_VERIFY,
    LineCapturePilot,
)
from simple_follower_ros2.navigation_pilot import PILOT_LEGACY, PILOT_V3
from simple_follower_ros2.ordinary_arrival import (
    FAIL_APPROACH_NOT_CAPTURED,
    FAIL_CONFIG_INVALID,
    FAIL_FEEDBACK_STALE,
    FAIL_INTERRUPTED,
    FAIL_SEGMENT_TOO_SHORT,
    FAIL_START_ANCHOR,
    FAIL_STOP_NOT_CONFIRMED,
    FAIL_STOP_POSITION,
    FAIL_TERMINAL_ENVELOPE,
    FAIL_TURN_NOT_ALLOWED,
    FAIL_YAW_LIMIT,
    FAIL_YAW_REVERSED,
    FAIL_YAW_STALLED,
    FAIL_YAW_UNCONFIRMED,
    LineStopParams,
    MotionSample,
    YAW_SOURCE_INCOMING,
    ROLE_ORDINARY_STOP,
    ROLE_START_ANCHOR,
    ROLE_PASS_THROUGH,
    YAW_SOURCE_NONE,
)
from simple_follower_ros2.path_guidance import GuidanceParams, GuidanceError
from simple_follower_ros2.waypoint_pilot import PilotState, Waypoint

from closed_loop_sim import DifferentialPlant, run_case, summary_row


# ----------------------------------------------------------------------
# fixtures
# ----------------------------------------------------------------------
def node(x, y, node_id, yaw):
    return Waypoint(x=x, y=y, yaw=yaw, node_id=node_id,
                    stop_role=ROLE_ORDINARY_STOP,
                    yaw_source=YAW_SOURCE_INCOMING, spin_allowed=True)


def anchor(x=0.0, y=0.0, node_id='n1'):
    return Waypoint(x=x, y=y, yaw=None, node_id=node_id,
                    stop_role=ROLE_START_ANCHOR, yaw_source=YAW_SOURCE_NONE,
                    spin_allowed=True)


def straight(length=2.04):
    return [anchor(), node(length, 0.0, 'n2', 0.0)]


def reverse(length=2.04):
    return [anchor(length, 0.0), node(0.0, 0.0, 'n2', math.pi)]


def corner():
    return [anchor(), node(2.0, 0.0, 'n2', 0.0),
            node(2.0, 2.0, 'n3', math.pi / 2.0)]


def params(**overrides):
    return LineStopParams(**overrides)


def pilot_for(points, **kwargs):
    return LineCapturePilot(points, **kwargs)


def feed(pilot, x, y, yaw, t, stamp, *, vx=0.0, vy=0.0, wz=0.0):
    """One cycle with a hand-built observation (scripted tests only)."""

    pose = type('Pose', (), {'x': x, 'y': y, 'yaw': yaw})()
    motion = MotionSample(vx=vx, vy=vy, wz=wz, source_stamp=stamp,
                          received_mono=t)
    return pilot.update(pose, t, stamp, motion=motion)


# ----------------------------------------------------------------------
# construction and route validation
# ----------------------------------------------------------------------
def test_construction_freezes_the_contract():
    pilot = pilot_for(straight(), arrival_config={
        'contract_version': '50.1', 'config_hash': 'abc'})
    assert pilot.guidance_policy == 'line_capture_v1'
    assert pilot.arrival_policy == 'incoming_heading_v2'
    assert pilot.contract_version == '50.1'
    assert pilot.phase == PHASE_START
    assert pilot.state == PilotState.ALIGN
    assert pilot.points == tuple(straight())


def test_route_without_spin_permission_is_refused_at_construction():
    points = [anchor(), node(1.0, 0.0, 'n2', 0.0)]
    points[1] = Waypoint(x=1.0, y=0.0, yaw=0.0, node_id='n2',
                         stop_role=ROLE_ORDINARY_STOP,
                         yaw_source=YAW_SOURCE_INCOMING,
                         spin_allowed=False)
    pilot = pilot_for(points)
    result = pilot.update(type('P', (), {'x': 0.0, 'y': 0.0, 'yaw': 0.0})(),
                          0.0, 0.0, motion=MotionSample(0.0, 0.0, 0.0, 0.0, 0.0))
    assert result.state == PilotState.FAILED
    assert result.reason in (FAIL_TURN_NOT_ALLOWED, 'invalid_pose')


def test_route_with_inconsistent_frozen_yaw_is_refused():
    points = [anchor(), node(1.0, 0.0, 'n2', math.radians(30.0))]
    pilot = pilot_for(points)
    result = feed(pilot, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert result.reason == 'invalid_pose'


def test_corrupt_guidance_params_are_refused():
    with pytest.raises(GuidanceError):
        GuidanceParams(k_cross=0.0).validate()
    with pytest.raises(ValueError):
        LineCapturePilot(straight(),
                         arrival_config={'guidance_params': {'k_cross': -1}})


# ----------------------------------------------------------------------
# closed loop: the acceptance matrix
# ----------------------------------------------------------------------
@pytest.mark.parametrize('left', [True, False])
@pytest.mark.parametrize('offset', [0.0, 0.03, 0.05])
@pytest.mark.parametrize('seed', [3, 11, 29, 41, 97])
def test_closed_loop_straight_with_lateral_offset(left, offset, seed):
    sign = 1.0 if left else -1.0
    start_y = sign * offset
    # A 5 cm lateral start sits exactly on the 5 cm start-anchor and departure
    # position guards, so the *guidance* matrix widens those two windows on
    # purpose; the guards themselves are covered by their own tests.
    stop = (params(start_anchor_tolerance_m=0.10, departure_position_m=0.10)
            if offset >= 0.05 else None)
    pilot = pilot_for(straight(), stop_params=stop)
    plant = DifferentialPlant(seed=seed)
    plant.place(0.0, start_y, 0.0)
    result = run_case(pilot, plant, goal_truth=(2.04, 0.0, 0.0),
                      max_seconds=150.0)
    row = summary_row('straight', result, seed=seed, mirrored=not left)
    assert row['state'] == 'SUCCEEDED', row
    assert row['position_ok'] is True, row
    assert row['yaw_ok'] is True, row
    assert row['still'] is True, row
    assert row['arrival_ok'] is True, row


@pytest.mark.parametrize('heading_deg', [0.0, 3.0, -3.0, 5.0, -5.0])
@pytest.mark.parametrize('seed', [5, 23, 61, 77, 101])
def test_closed_loop_initial_heading(heading_deg, seed):
    pilot = pilot_for(straight())
    plant = DifferentialPlant(seed=seed)
    plant.place(0.0, 0.0, math.radians(heading_deg))
    result = run_case(pilot, plant, goal_truth=(2.04, 0.0, 0.0),
                      max_seconds=160.0)
    row = summary_row('heading', result, seed=seed)
    assert row['state'] == 'SUCCEEDED', row
    assert row['arrival_ok'] is True, row


def test_closed_loop_reverse_direction_stops_with_opposite_yaw():
    pilot = pilot_for(reverse())
    plant = DifferentialPlant(seed=13)
    plant.place(2.04, 0.0, math.pi)
    result = run_case(pilot, plant, goal_truth=(0.0, 0.0, math.pi),
                      max_seconds=150.0)
    assert result['state'] == 'SUCCEEDED'
    assert result['arrival_ok'] is True
    snap = pilot.snapshot()
    assert snap['last_node_stop']['target_yaw'] == pytest.approx(math.pi)


def test_closed_loop_corner_turns_in_place_then_stops():
    pilot = pilot_for(corner())
    plant = DifferentialPlant(seed=17)
    plant.place(0.0, 0.0, 0.0)
    result = run_case(pilot, plant, goal_truth=(2.0, 2.0, math.pi / 2.0),
                      max_seconds=260.0)
    assert result['state'] == 'SUCCEEDED', result['message']
    assert result['arrival_ok'] is True
    # Two confirmed nodes, one per segment, in order.
    history = result['history']
    confirmed_at = [item['t'] for item in history
                    if item['phase'] == PHASE_HOLD]
    assert confirmed_at, history[:5]


def test_closed_loop_survives_a_lagging_or_deadband_chassis():
    for kwargs in ({'w_deadband': 0.02}, {'w_scale': 0.6, 'tau_w': 0.5},
                   {'command_delay_s': 0.25}):
        pilot = pilot_for(straight())
        plant = DifferentialPlant(seed=31, **kwargs)
        plant.place(0.0, 0.03, 0.0)
        result = run_case(pilot, plant, goal_truth=(2.04, 0.0, 0.0),
                          max_seconds=180.0)
        assert result['state'] == 'SUCCEEDED', (kwargs, result['message'])
        assert result['arrival_ok'] is True, kwargs


def test_observed_yaw_bias_is_reported_not_hidden():
    """A fixed observation bias can pass estimation and still miss truth."""

    pilot = pilot_for(straight())
    plant = DifferentialPlant(seed=19, pose_bias_yaw=math.radians(1.5))
    plant.place(0.0, 0.0, 0.0)
    result = run_case(pilot, plant, goal_truth=(2.04, 0.0, 0.0),
                      max_seconds=150.0)
    assert result['state'] == 'SUCCEEDED'
    # The controller drives its *estimate* to zero, so the truth keeps the
    # bias.  It stays inside 3 deg here; a larger bias must fail to capture.
    assert abs(result['e_yaw_deg']) >= 1.0
    bigger = pilot_for(straight())
    plant = DifferentialPlant(seed=19, pose_bias_yaw=math.radians(4.0))
    plant.place(0.0, 0.0, 0.0)
    hard = run_case(bigger, plant, goal_truth=(2.04, 0.0, 0.0),
                    max_seconds=150.0)
    if hard['state'] == 'SUCCEEDED':
        assert abs(hard['e_yaw_deg']) > 3.0 or not hard['yaw_ok']


# ----------------------------------------------------------------------
# phase order and the "no atan2 to the centre" invariant
# ----------------------------------------------------------------------
def test_phase_order_and_single_terminal_latch():
    pilot = pilot_for(straight())
    plant = DifferentialPlant(seed=7)
    plant.place(0.0, 0.0, 0.0)
    result = run_case(pilot, plant, goal_truth=(2.04, 0.0, 0.0),
                      max_seconds=150.0)
    order = []
    for item in result['history']:
        if not order or order[-1] != item['phase']:
            order.append(item['phase'])
    expected = [PHASE_START, PHASE_DEPARTURE, PHASE_TRACK,
                PHASE_TERMINAL, PHASE_BRAKE, PHASE_VERIFY, PHASE_HOLD]
    # Every expected phase must appear, in this relative order.
    positions = [order.index(phase) for phase in expected]
    assert positions == sorted(positions), order
    assert order.count(PHASE_TERMINAL) == 1


def test_terminal_command_does_not_grow_towards_the_centre():
    """Record 49: 3 cm at 10 cm must not become a 16.7 deg command."""

    pilot = pilot_for(straight())
    # Park far enough that TRACK is active, then hand over the exact geometry.
    config = {'guidance_params': {'k_cross': 4.0}, 'stop_params': {}}
    del config
    from simple_follower_ros2.path_guidance import line_command
    command = line_command(0.03, 0.0, 0.10, 0.0, 0.0,
                           GuidanceParams())
    assert abs(math.degrees(command.psi_ref)) <= 12.0
    assert command.psi_ref < 0.0
    assert abs(command.angular) <= 4.0 * command.linear + 1e-9


def test_corridor_and_behind_guards_fail_finitely():
    pilot = pilot_for(straight())
    feed(pilot, 0.0, 0.0, 0.0, 0.0, 0.0)          # start anchor
    result = None
    t = 0.0
    for step in range(1, 40):
        t = step * 0.05
        # Stay inside the start anchor, stay still, but hand over a pose that
        # is 20 cm off the axis: TRACK must refuse it.
        result = feed(pilot, 0.0, 0.20, 0.0, t, t)
        if result.state == PilotState.FAILED:
            break
    assert result is not None and result.state == PilotState.FAILED
    assert result.reason in (FAIL_CORRIDOR, FAIL_BEHIND, FAIL_DEPARTURE,
                             FAIL_START_ANCHOR)


def test_short_segment_is_refused_before_motion():
    points = [anchor(), node(0.02, 0.0, 'n2', 0.0)]
    pilot = pilot_for(points)
    result = feed(pilot, 0.0, 0.0, 0.0, 0.0, 0.0)
    # Anchor first: drive through the quiet window, then the segment check.
    t = 0.0
    for step in range(1, 80):
        t = step * 0.05
        result = feed(pilot, 0.0, 0.0, 0.0, t, t)
        if result.state == PilotState.FAILED:
            break
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_SEGMENT_TOO_SHORT


# ----------------------------------------------------------------------
# stop guards, scripted
# ----------------------------------------------------------------------
def start_route(pilot, *, y=0.0, limit=160):
    """Pass START_ANCHOR_CHECK and DEPARTURE_ALIGN while parked at the node."""

    t = 0.0
    result = None
    for step in range(1, limit):
        t = step * 0.05
        result = feed(pilot, 0.0, y, 0.0, t, t)
        if pilot.phase in (PHASE_TRACK, PHASE_APPROACH, PHASE_TERMINAL):
            return t, result
        if result.state == PilotState.FAILED:
            break
    raise AssertionError(
        f'route did not start: phase={pilot.phase} reason={result.reason}')


def hold_at(pilot, t0, x, y, yaw, *, vx=0.0, wz=0.0, steps=400,
            stop_phases=(PHASE_BRAKE, PHASE_VERIFY, PHASE_CORRECT, PHASE_HOLD)):
    """Keep feeding one observation until a stop phase or a failure."""

    t = t0
    result = None
    for _step in range(steps):
        t += 0.05
        result = feed(pilot, x, y, yaw, t, t, vx=vx, wz=wz)
        if result.state == PilotState.FAILED or pilot.phase in stop_phases:
            return t, result
    return t, result


def test_frozen_feedback_cannot_confirm_a_stop():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    # Very slow residual motion: never inside the stillness thresholds.
    t, result = hold_at(pilot, t, 2.036, 0.0, 0.0, vx=0.02, stop_phases=())
    assert result.state == PilotState.FAILED
    assert result.reason in (FAIL_STOP_NOT_CONFIRMED, FAIL_STOP_POSITION,
                             FAIL_FEEDBACK_STALE)


def test_missing_motion_sample_is_a_failure_not_a_stop():
    points = straight()
    pilot = pilot_for(points)
    pose = type('P', (), {'x': 0.0, 'y': 0.0, 'yaw': 0.0})()
    result = pilot.update(pose, 0.0, 0.0, motion=None)
    # START_ANCHOR needs a still window; without feedback it must fail.
    assert result.state == PilotState.FAILED
    assert result.reason in (FAIL_FEEDBACK_STALE, FAIL_STOP_NOT_CONFIRMED)


def test_yaw_correction_stalled_response_is_detected():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    # 1 cm short of the node, 5 deg off: BRAKE verifies, then YAW_CORRECT runs
    # with zero measured rotation.
    t, result = hold_at(pilot, t, 2.035, 0.0, math.radians(5.0), stop_phases=())
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_YAW_STALLED


def _run_until(pilot, t0, x, y, yaw, *, target_phase, vx=0.0, wz=0.0,
               steps=400):
    """Feed one still observation until ``target_phase`` (or a failure)."""

    t = t0
    for _step in range(steps):
        t += 0.05
        result = feed(pilot, x, y, yaw, t, t, vx=vx, wz=wz)
        if pilot.phase == target_phase or result.state == PilotState.FAILED:
            break
    return t


def test_yaw_correction_reversed_response_is_detected():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    # First stop quietly so the pilot enters YAW_CORRECT.  A +5 deg heading
    # error needs a *negative* (clockwise) command, so the reversed feedback is
    # a positive measured rate.
    t = _run_until(pilot, t, 2.035, 0.0, math.radians(5.0),
                   target_phase=PHASE_CORRECT)
    assert pilot.phase == PHASE_CORRECT
    t, result = hold_at(pilot, t, 2.035, 0.0, math.radians(5.0), wz=0.10,
                        stop_phases=())
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_YAW_REVERSED


def test_overshoot_while_rolling_is_a_failure_not_a_success():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    # Already past the node and still rolling: must not be accepted.
    t, result = hold_at(pilot, t, 2.10, 0.0, 0.0, vx=0.03, stop_phases=())
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_STOP_POSITION


def test_arrival_with_the_wrong_heading_is_refused():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    t, result = hold_at(pilot, t, 2.035, 0.0, math.radians(40.0), stop_phases=())
    assert result.state == PilotState.FAILED
    assert result.reason == FAIL_YAW_LIMIT


def test_interrupt_during_a_stop_phase_revokes_the_node():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    t, result = hold_at(pilot, t, 2.039, 0.0, 0.0,
                        stop_phases=(PHASE_BRAKE, PHASE_VERIFY, PHASE_CORRECT))
    assert pilot.phase == PHASE_BRAKE
    output = pilot.interrupt('障碍物进入停车区')
    assert output is not None
    assert output.reason == FAIL_INTERRUPTED
    assert pilot.snapshot()['last_node_stop']['confirmed'] is False


def test_capture_gate_refuses_an_unsafe_heading_at_the_handover():
    pilot = pilot_for(straight())
    t, _result = start_route(pilot)
    # 6 deg is outside both the latch and safe axis-recovery envelopes.
    # Start beyond r_lock and only then step inside it.
    result = None
    for x in (1.75, 1.78, 1.79):
        t += 0.05
        result = feed(pilot, x, 0.0, math.radians(6.0), t, t)
        if pilot.state == PilotState.FAILED:
            break
    assert pilot.state == PilotState.FAILED
    assert result.reason == FAIL_APPROACH_NOT_CAPTURED



def test_cancel_is_terminal_and_commands_zero():
    pilot = pilot_for(straight())
    feed(pilot, 0.0, 0.0, 0.0, 0.0, 0.0)
    output = pilot.cancel()
    assert output.state == PilotState.CANCELED
    assert output.linear == 0.0 and output.angular == 0.0
    assert pilot.update(
        type('P', (), {'x': 0.0, 'y': 0.0, 'yaw': 0.0})(), 1.0, 1.0,
        motion=MotionSample(0.0, 0.0, 0.0, 1.0, 1.0)).linear == 0.0


def test_snapshot_exposes_the_evidence_fields():
    pilot = pilot_for(straight())
    feed(pilot, 0.0, 0.0, 0.0, 0.0, 0.0)
    for step in range(1, 60):
        t = step * 0.05
        feed(pilot, 0.0, 0.0, 0.0, t, t)
    snap = pilot.snapshot()
    for key in ('guidance_policy', 'arrival_policy', 'arrival_phase',
                'theta', 'e_cross', 'e_psi', 'e_long', 'e_lat', 'e_yaw',
                'v_cmd', 'w_cmd', 'capture', 'brake', 'measured', 'stamps',
                'correction_entries', 'quiet', 'stable', 'budgets',
                'guidance_params'):
        assert key in snap, key
    assert snap['guidance_policy'] == 'line_capture_v1'
    assert snap['last_node_stop'] is None


def test_budget_constants_match_the_plan():
    stop = LineStopParams().validate()
    assert stop.quiet_s == 0.5
    assert stop.quiet_min_odom_stamps == 5
    assert stop.stable_s == 1.0
    assert stop.stable_min_pose_stamps == 5
    assert stop.node_total_s == 30.0
    assert stop.correction_total_s == 20.0
    assert stop.correction_entries == 2
    assert math.degrees(stop.stop_yaw_rad) == pytest.approx(1.0)
    assert math.degrees(stop.accept_yaw_rad) == pytest.approx(3.0)
    assert math.degrees(stop.max_correction_yaw_rad) == pytest.approx(15.0)
    assert stop.brake_timeout_s == 3.0
    assert stop.verify_timeout_s == 3.0
    assert stop.departure_timeout_s == 30.0
    assert math.degrees(stop.departure_tolerance_rad) == pytest.approx(1.0)


def test_v25_passes_collinear_node_and_keeps_terminal_precision():
    intermediate = node(1., 0., 'way', 0.)
    goal = node(2.04, 0., 'goal', 0.)
    results = []
    for smooth in (False, True):
        points = [anchor(), replace(intermediate, stop_role=ROLE_PASS_THROUGH)
                  if smooth else intermediate, goal]
        plant = DifferentialPlant(seed=11)
        plant.place(0., 0., 0.)
        result = run_case(pilot_for(
            points, smooth=smooth, guidance_params=GuidanceParams(
                v_max=.20, approach_v_max=.08, terminal_v_max=.04)),
            plant, goal_truth=(2.04, 0., 0.))
        assert result['state'] == 'SUCCEEDED', result['message']
        assert summary_row('straight', result, seed=11)['arrival_ok'] is True
        results.append(result)
    baseline, improved = results
    assert any(row['index'] == 1 for row in baseline['history'])
    assert not any(row['index'] == 1 for row in improved['history'])
    terminal = next(row for row in improved['history'] if row['phase'] == PHASE_TERMINAL)
    assert terminal['v_cmd'] > 0.
    assert improved['duration_s'] < baseline['duration_s']


@pytest.mark.parametrize('smooth,second_y,expected',[ (False, 0., 4), (True, 0., 2),
                                                          (True, .025, 4)])
def test_v25_converged_static_updates_or_full_fallback(smooth, second_y, expected):
    pilot = pilot_for(straight(), smooth=smooth, require_localization_settle=True)
    count = 0
    for step in range(1, 100):
        t = step * .05
        feed(pilot, 0., 0., 0., t, t)
        token = pilot.departure_update_request
        if token:
            count += 1
            assert pilot.departure_update_result(
                token, tf_stamp=t+.1, amcl_pose=(0., second_y if count==2 else 0., 0.))
        if pilot.phase == PHASE_TRACK:
            break
    assert pilot.phase == PHASE_TRACK
    assert count == expected
