"""Control-chain regressions with independent chassis and camera geometry.

No ROS connection, board access, or real motion. Historical entries are
initial conditions for synthetic closed loops, never claimed as replay.
"""
import math
import json
from types import SimpleNamespace

import pytest

from simple_follower_ros2.docking_debug import DEFAULTS, DockingRun, approach
from simple_follower_ros2.docking_pose_control import plan, relative_goal, observation_at
from simple_follower_ros2.line_capture_pilot import LineCapturePilot, PHASE_RECAPTURE
from simple_follower_ros2.ordinary_arrival import MotionSample
from simple_follower_ros2.cubic_capture import CubicCapture
from closed_loop_sim import DifferentialPlant, run_case
from test_line_capture_pilot import straight
from test_wide_functional_profile import profile
from test_plan52_fixes import harness_stack, create_mission
from test_plan52_fixes import _isolate_process_state  # noqa: F401
from test_dock_mission import make_mission


def dock_config():
    return {**DEFAULTS, 'target_distance': .377, 'target_lateral': .0036,
            'target_yaw_deg': 6.5, 'distance_tolerance': .005,
            'yaw_tolerance_deg': 5., 'stable_seconds': 1.2,
            'max_linear': .02, 'min_linear': .02, 'final_max_linear': .02,
            'entry_max_lateral': .15, 'entry_max_yaw_deg': 15., 'max_duration': 45.}


#: Production now runs the restored early servo (plan 2026-11-16).  These
#: closed-loop regressions are the cubic terminal-pose candidate, so they pin it
#: explicitly and keep it covered as the source of the undo candidate.
CUBIC_STRATEGY = 'terminal_pose_cubic_v1'


def cubic_run(config, now, run_id=''):
    return DockingRun(config, now, run_id=run_id, strategy=CUBIC_STRATEGY)


K = {'fx': 600., 'fy': 600., 'cx': 320., 'cy': 240.}
VIEW = {'intrinsics': K, 'width': 640, 'height': 480}


class MarkerWorld:
    """Fixed marker point and normal in a world frame, measured by ray axes.

    This observes the independent DifferentialPlant. It does not call the
    controller's coordinate transform or its rollout/curvature equations.
    """
    def __init__(self, config, initial):
        self.config = config
        z, right, alpha = initial
        beta = math.radians(config['camera_offset_yaw_deg'])
        front, left = (math.cos(beta), -math.sin(beta)), (math.sin(beta), math.cos(beta))
        self.point = (front[0]*z-left[0]*right,
                      -config['camera_offset_x']+front[1]*z-left[1]*right)
        a = math.radians(alpha)
        self.normal = (-front[0]*math.cos(a)-left[0]*math.sin(a),
                       -front[1]*math.cos(a)-left[1]*math.sin(a))

    def measure(self, plant):
        c = self.config
        theta = plant.yaw-math.radians(c['camera_offset_yaw_deg'])
        front = (math.cos(theta), math.sin(theta))
        left = (-front[1], front[0])
        cx = plant.x+math.sin(plant.yaw)*c['camera_offset_x']
        cy = plant.y-math.cos(plant.yaw)*c['camera_offset_x']
        delta = (self.point[0]-cx, self.point[1]-cy)
        z = sum(delta[i]*front[i] for i in (0, 1))
        right = -sum(delta[i]*left[i] for i in (0, 1))
        nx = -sum(self.normal[i]*left[i] for i in (0, 1))
        nz = sum(self.normal[i]*front[i] for i in (0, 1))
        return z, right, math.degrees(math.atan2(nx, -nz))


def dock_loop(initial, *, config=None, tau_w=.18, delay=.08, noise=0., seed=9):
    c = config or dock_config()
    run = cubic_run(c, 0.)
    plant = DifferentialPlant(tau_w=tau_w, command_delay_s=delay, seed=seed)
    world = MarkerWorld(c, initial)
    commands = []
    for i in range(1000):
        now = i*.05
        z, x, a = world.measure(plant)
        sample = dict(stamp=i, age=.02, distance=z+noise*math.sin(i*.61),
                      lateral=x+noise*math.sin(i*.43), yaw_deg=a+noise*100*math.sin(i*.17))
        phase, v, w = run.step(sample, now, view=VIEW)
        commands.append((now, phase, v, w))
        assert 0 <= v <= c['max_linear']
        assert abs(w) <= c['max_angular']+1e-9
        assert abs(w) <= v*4.+1e-9
        plant.command(now, v, w)
        plant.step(.05)
        if phase in ('docked', 'alignment_required', 'outside_entry', 'too_close', 'stalled', 'timeout', 'lost'):
            break
    # Independent physical acceptance, including the real stop after the
    # controller entered its terminal state.
    for _ in range(20):
        plant.step(.05)
    return phase, world.measure(plant), commands, run


@pytest.mark.parametrize('initial', [
    (.8485464454, .0002299616, -1.09196026),
    (.841334343, .0355312042, -.30348064),
    (.8532973528, -.0157338083, 5.67356717),
    (.8450895548, -.0092942826, 1.15113315),
])
@pytest.mark.parametrize('tau,delay', [(.18, .08), (.4, .15)])
def test_all_four_historical_entries_in_independent_closed_loop(initial, tau, delay):
    phase, actual, commands, _ = dock_loop(initial, tau_w=tau, delay=delay)
    assert phase == 'docked', (phase, actual, commands[-1])
    c = dock_config()
    assert abs(actual[0]-c['target_distance']) <= c['distance_tolerance']
    assert abs(actual[1]-c['target_lateral']) <= c['lateral_tolerance']
    assert abs(actual[2]-c['target_yaw_deg']) <= c['yaw_tolerance_deg']


@pytest.mark.parametrize('offset,beta', [(0., 0.), (.045, 3.), (-.04, -4.)])
def test_terminal_pose_includes_measured_camera_mount(offset, beta):
    c = {**dock_config(), 'camera_offset_x': offset, 'camera_offset_yaw_deg': beta}
    plant = DifferentialPlant()
    world = MarkerWorld(c, (.85, -.01, 5.))
    gx, gy, heading = relative_goal(c, .85, -.01, 5., c['target_lateral'], c['target_yaw_deg'])
    plant.place(gx, gy, heading)
    assert world.measure(plant) == pytest.approx((.377, .0036, 6.5), abs=1e-9)
    assert observation_at(c, dict(distance=.85, lateral=-.01, yaw_deg=5.), gx, gy, heading) == pytest.approx(world.measure(plant))


@pytest.mark.parametrize('sign', [-1, 1])
def test_nonzero_mechanical_target_with_noise_and_slow_response(sign):
    c = {**dock_config(), 'target_yaw_deg': sign*6.5, 'target_lateral': sign*.0036}
    phase, actual, _, _ = dock_loop((.85, -sign*.009, sign*1.15),
        config=c, tau_w=.4, delay=.15, noise=.0004)
    assert phase == 'docked', (phase, actual)
    assert abs(actual[0]-c['target_distance']) <= c['distance_tolerance']
    assert abs(actual[1]-c['target_lateral']) <= c['lateral_tolerance']
    assert abs(actual[2]-c['target_yaw_deg']) <= c['yaw_tolerance_deg']


@pytest.mark.parametrize('sign', [-1, 1])
def test_yaw_only_error_changes_actual_command_with_correct_physical_sign(sign):
    c = {**dock_config(), 'target_yaw_deg': 0.}
    p = plan(c, .75, 0., sign*5.)
    assert p['solution']
    # Initial turn can oppose the final orientation to create lateral room.
    # Check the full motion, not a guessed sign of one proportional term.
    phase, actual, _, _ = dock_loop((.75, 0., sign*5.), config=c)
    assert phase == 'docked'
    assert abs(actual[2]) < 5.  # Converges inside the configured acceptance.
    assert abs(actual[2]-c['target_yaw_deg']) <= c['yaw_tolerance_deg']
    assert approach(c, .75, 0., sign*5.) != approach(c, .75, 0., 0.)


def test_insufficient_space_rejects_before_target_without_forward_pulses():
    run = cubic_run(dock_config(), 0.)
    for i in range(70):
        phase, v, w = run.step(dict(stamp=i, age=0., distance=.42, lateral=.0036, yaw_deg=.5), i*.05)
        assert v == w == 0.
    assert phase == 'alignment_required'
    assert run.control['solution'] is False


def test_future_path_visibility_can_reject_an_otherwise_feasible_pose():
    c = dock_config()
    normal = plan(c, .85, -.015, 5.)
    narrow = plan(c, .85, -.015, 5., view={**VIEW, 'width': 50})
    assert normal['solution'] and not narrow['solution']
    assert narrow['v'] == narrow['w'] == 0.


def test_orientation_jump_pauses_until_fresh_consistent_stationary_frames():
    run = cubic_run(dock_config(), 0.)
    sample = dict(stamp=1, age=0., distance=.85, lateral=0., yaw_deg=5.)
    assert run.step(sample, 0.)[0] == 'approaching'
    new = {**sample, 'stamp': 2, 'yaw_deg': 1.}
    assert run.step(new, .05) == ('waiting', 0., 0.)
    assert run.step(new, .3) == ('waiting', 0., 0.)
    assert run.step({**new, 'stamp': 3}, .35, motion=dict(vx=.02, wz=0., age=0.))[0] == 'waiting'
    assert run.step({**new, 'stamp': 4}, .4, motion=dict(vx=0., wz=0., age=0.))[0] == 'approaching'
    assert run._quality_count == 1


def test_continuously_unstable_vision_has_a_nonrenewable_timeout():
    run = cubic_run(dock_config(), 0.)
    sample = dict(stamp=1, age=0., distance=.85, lateral=0., yaw_deg=5.)
    run.step(sample, 0.)
    for i in range(1, 120):
        phase, v, w = run.step({**sample, 'stamp': i+1, 'yaw_deg': 1. if i%2 else 5.}, i*.05)
        assert v == w == 0.
        if phase == 'lost':
            break
    assert phase == 'lost' and i*.05 <= 5.1


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('shift', [.025, .030, .0335, .040])
@pytest.mark.parametrize('remaining', [.55, .30, .244, .15, .06])
@pytest.mark.parametrize('tau', [.18, .4])
def test_capture_gate_boundary_corrections(sign, shift, remaining, tau):
    pilot = LineCapturePilot(straight(), arrival_config=profile())
    plant = DifferentialPlant(tau_w=tau, pose_noise_xy=0, pose_noise_yaw=0, odom_noise_v=0, odom_noise_w=0)
    injected = []
    def inject(step, now, v, w, out):
        if not injected and plant.x > 2.04-remaining:
            plant.pose_bias_xy = (0, sign*shift)
            injected.append(now)
        return v, w
    result = run_case(pilot, plant, max_seconds=110, command_callback=inject)
    assert injected
    assert result['state'] == 'SUCCEEDED', result['message']
    assert abs(plant.y+sign*shift) <= .05
    assert abs(plant.yaw) <= math.radians(3.)
    assert result['last_command'] == [0., 0.]
    assert pilot.snapshot()['capture_recovery']['entries'] <= 2


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('tau', [.18, .4])
def test_historical_335mm_magnitude_revokes_approach_axis_before_handover(sign, tau):
    pilot = LineCapturePilot(straight(), arrival_config=profile())
    plant = DifferentialPlant(tau_w=tau, pose_noise_xy=0, pose_noise_yaw=0, odom_noise_v=0, odom_noise_w=0)
    injected = []
    def inject(step, now, v, w, out):
        if not injected and plant.x > 1.49:
            assert pilot._approach_axis and pilot.phase == 'APPROACH_CAPTURE'
            plant.pose_bias_xy = (0, sign*.0335)
            injected.append(now)
        return v, w
    result = run_case(pilot, plant, max_seconds=110, command_callback=inject)
    assert result['state'] == 'SUCCEEDED', result['message']
    assert pilot.snapshot()['capture_recovery']['entries'] >= 1
    assert any(r['phase'] == PHASE_RECAPTURE for r in result['history'])


def stopped_recapture():
    p = LineCapturePilot(straight(), arrival_config=profile())
    # Initialise through the normal route; then place an observed estimate
    # near the target. The following tests exercise bounded wait exits.
    for i in range(30):
        now = i*.05
        p.update(SimpleNamespace(x=0., y=0., yaw=0.), now, now,
                 motion=MotionSample(0., 0., 0., now, now))
    p.phase = 'APPROACH_CAPTURE'
    p._approach_axis = True
    now += .05
    out = p.update(SimpleNamespace(x=1.70, y=.0335, yaw=0.), now, now,
                   motion=MotionSample(0., 0., 0., now, now))
    assert p.phase == PHASE_RECAPTURE, out.message
    return p, now


def test_unstable_recapture_wait_times_out_and_reports_actual_gate():
    p, now = stopped_recapture()
    for i in range(1, 70):
        t = now+i*.05
        out = p.update(SimpleNamespace(x=1.70, y=.0335, yaw=0.), t, t,
                       motion=MotionSample(.02, 0., 0., t, t))
        assert out.linear == out.angular == 0.
        if out.state.value == 'FAILED':
            break
    assert out.state.value == 'FAILED' and i*.05 <= 3.1
    assert '横向超限' in out.message
    assert '投影包络超限' not in out.message


def test_repeated_obstacle_pauses_cannot_renew_capture_recovery_budget():
    p, now = stopped_recapture()
    for i in range(1, 330):
        t = now+i*.05
        out = p.pause(t, t, motion=MotionSample(0., 0., 0., t, t))
        if out.state.value == 'FAILED':
            break
    assert out.state.value == 'FAILED' and i*.05 <= 15.1


def test_cubic_checks_interior_extrema_not_only_endpoint_curvature():
    path = CubicCapture.between(.15, .04, 0., .02, 0.)
    assert not path.feasible(curvature=4., heading=.2, lateral=.15)
    path = CubicCapture.between(.3, .04, 0., .02, 0.)
    assert path.feasible(curvature=4., heading=.2, lateral=.15)
    assert path.at(0.)[:2] == pytest.approx((.04, 0.))
    assert path.at(.3)[:2] == pytest.approx((.02, 0.))


@pytest.mark.parametrize('remaining,shift,expected', [(.43, .0335, 'SUCCEEDED'), (.06, .060, 'FAILED')])
def test_real_dispatch_recapture_trace_and_slot_cleanup(tmp_path, remaining, shift, expected):
    stack = harness_stack(tmp_path)
    h = stack['harness']
    h.plant.pose_noise_xy = h.plant.pose_noise_yaw = 0.
    h.plant.odom_noise_v = h.plant.odom_noise_w = 0.
    row = create_mission(stack, goal='n2')
    injected = False
    try:
        for _ in range(5000):
            if not injected and h.plant.x > .04-remaining:
                h.plant.pose_bias_xy = (0., shift)
                injected = True
            h.step()
            result = stack['store'].get_mission(row['id'])
            if result['state'] in ('SUCCEEDED', 'FAILED'):
                break
        assert injected and result['state'] == expected, result['reason_message']
        assert result['stop_confirmed'] == 1
        assert stack['store'].active_activity() is None
        assert h.controller.mission_id is None
    finally:
        h.shutdown()
    rows = [json.loads(line) for p in stack['trace_root'].glob('*/controller.jsonl')
            for line in p.read_text(encoding='utf-8').splitlines()]
    routes = [r for r in rows if r['kind'] == 'route_tick']
    assert routes and all('capture_recovery' in r and 'drive_localization_correction' in r for r in routes)
    assert any((r['drive_localization_correction'] or {}).get('status') == 'paired' for r in routes)
    if expected == 'SUCCEEDED':
        assert any((r['capture_recovery'] or {}).get('entries', 0) >= 1 for r in routes)


def test_six_consecutive_tasks_keep_lifecycle_and_physical_stop_bounds(tmp_path):
    stack = harness_stack(tmp_path, start_pose=(.04, 0., math.pi/2))
    h = stack['harness']
    try:
        for i in range(6):
            start, goal = ('n2', 'n3') if i%2 == 0 else ('n3', 'n2')
            row = create_mission(stack, start=start, goal=goal)
            assert h.run_until_settled(max_seconds=180.)
            result = stack['store'].get_mission(row['id'])
            assert result['state'] == 'SUCCEEDED', (i, result['reason_message'])
            assert result['stop_confirmed'] == 1
            assert stack['store'].active_activity() is None
            assert abs(h.plant.x-.04) <= .05
            assert abs(h.plant.y-(2. if goal == 'n3' else 0.)) <= .05
            assert not h.controller.mission_id
    finally:
        h.shutdown()


def near_return():
    mission = make_mission(return_policy=dict(mode='reverse_only', max_distance_m=2.,
        speed_m_s=.03, tolerance_m=.1, timeout_s=120., max_lateral_error_m=.1))
    mission.begin_align((1.2, 0., 0.), (10., 5., 0.), 0.)
    mission.refreeze_handover((1.2, 0., 0.), (10., 5., 0.), 1.)
    mission.begin_wait(1.)
    mission.begin_docking('fixture', 2.)
    assert mission.begin_return(2., (1.6, 0., 0.), (10.4, 5., 0.))[0]
    return mission


def test_return_projection_band_does_not_override_actual_radial_acceptance():
    mission = near_return()
    result = mission.return_step(2.1, (1.299, .019, 0.), (10.099, 5.019, 0.))
    assert result['code'] == '' and not result['done'] and result['v'] < 0.
    assert result['arrival_refinement']['odom_distance'] > .1
    result = mission.return_step(2.2, (1.295, .019, 0.), (10.095, 5.019, 0.))
    assert result['done'] and result['v'] == result['w'] == 0.


def test_return_projection_refinement_has_a_nonrenewable_deadline():
    mission = near_return()
    mission.return_step(2.1, (1.299, .019, 0.), (10.099, 5.019, 0.))
    result = mission.return_step(7.2, (1.299, .019, 0.), (10.099, 5.019, 0.))
    assert result['code'] == 'RETURN_POSE_INVALID' and result['v'] == result['w'] == 0.


@pytest.mark.parametrize('map_pose,odom_pose', [
    ((1.299, .04, 0.), (10.099, 5.04, 0.)),
    ((1.299, .019, .3), (10.099, 5.019, .3)),
    ((1.35, .019, 0.), (10.099, 5.019, 0.)),
])
def test_return_refinement_cannot_hide_large_cross_yaw_or_map_disagreement(map_pose, odom_pose):
    mission = near_return()
    result = mission.return_step(2.1, map_pose, odom_pose)
    assert result['code'] == 'RETURN_POSE_INVALID' and result['v'] == result['w'] == 0.
