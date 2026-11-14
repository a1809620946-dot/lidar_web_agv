"""Real task dispatch and independent dynamics regressions for field report 62."""
import math

import pytest

from simple_follower_ros2.line_capture_pilot import (
    LineCapturePilot, PHASE_APPROACH, PHASE_TERMINAL)
from simple_follower_ros2.ordinary_arrival import MotionSample
from simple_follower_ros2.waypoint_pilot import PilotState
from closed_loop_sim import DifferentialPlant, run_case
from test_line_capture_pilot import feed, start_route, straight
from test_plan52_fixes import _isolate_process_state, harness_stack, create_mission


def test_n2_n3_round_trip_uses_original_mission_system_with_deadband(tmp_path):
    stack = harness_stack(tmp_path, start_pose=(.05, .158, math.pi/2))
    harness, store = stack['harness'], stack['store']
    harness.plant.w_deadband = .06
    harness.plant.pose_noise_xy = harness.plant.pose_noise_yaw = 0
    harness.plant.odom_noise_v = harness.plant.odom_noise_w = 0
    try:
        for start, goal in [('n2', 'n3'), ('n3', 'n2')]:
            mission = create_mission(stack, start=start, goal=goal)
            assert harness.run_until(
                lambda: store.get_mission(mission['id'])['state'] in ('SUCCEEDED', 'FAILED'),
                max_seconds=170)
            row = store.get_mission(mission['id'])
            assert row['state'] == 'SUCCEEDED', (row['reason_code'], row['reason_message'])
            assert not harness.controller.mission_id
        assert abs(harness.plant.y) <= .05
        assert abs(harness.plant.x - .04) <= .05
        assert abs(harness.plant.yaw + math.pi/2) <= math.radians(3)
    finally:
        harness.shutdown()


@pytest.mark.parametrize('along', [-0.052, -0.158, 0.243])
def test_field_start_offsets_work_through_original_task_system(tmp_path, along):
    stack = harness_stack(tmp_path, start_pose=(-2.0 + along, 0.01, 0.0))
    harness, store = stack['harness'], stack['store']
    try:
        mission = create_mission(stack, goal='n2')
        assert harness.run_until(
            lambda: store.get_mission(mission['id'])['state'] in ('SUCCEEDED', 'FAILED'),
            max_seconds=160)
        row = store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', (row['reason_code'], row['reason_message'])
        assert abs(harness.plant.x - 0.04) <= 0.05
        assert abs(harness.plant.y) <= 0.05
        assert abs(harness.plant.yaw) <= math.radians(3)
        assert harness.controller.state == 'DOCKED'
    finally:
        harness.shutdown()


@pytest.mark.parametrize('x,y', [(0.36, 0.0), (0.0, 0.121)])
def test_start_region_does_not_grant_unbounded_or_off_corridor_access(x, y):
    pilot = LineCapturePilot(straight())
    out = feed(pilot, x, y, 0, 0, 0)
    assert out.state == PilotState.FAILED
    assert out.reason == 'START_ANCHOR_MISMATCH'
    assert out.linear == out.angular == 0


def test_departure_drift_is_relative_to_actual_start_position():
    pilot = LineCapturePilot(straight())
    for i in range(20):
        t = i * 0.05
        out = feed(pilot, 0.243, 0.01, 0.1, t, t)
        if pilot.phase == 'DEPARTURE_ALIGN':
            break
    assert pilot.phase == 'DEPARTURE_ALIGN'
    out = feed(pilot, 0.30, 0.01, 0.1, t + .05, t + .05)
    assert out.reason == 'ARRIVAL_DRIFT'
    assert out.linear == out.angular == 0


def _paired_local(x, y, yaw, stamp, received):
    return {'valid': True, 'x': x, 'y': y, 'yaw': yaw,
            'frame_id': 'odom_combined', 'child_frame_id': 'base_footprint',
            'source_stamp': stamp, 'received_mono': received}


def _reach_departure(pilot):
    for index in range(20):
        now = index * 0.05
        out = pilot.update(type('Pose', (), {'x': 0.0, 'y': 0.0,
            'yaw': 0.1})(), now, now,
            motion=MotionSample(0, 0, 0, now, now),
            local_pose=_paired_local(0, 0, 0.1, now, now))
        if pilot.phase == 'DEPARTURE_ALIGN':
            now += 0.05
            out = pilot.update(type('Pose', (), {'x': 0.0, 'y': 0.0,
                'yaw': 0.1})(), now, now,
                motion=MotionSample(0, 0, 0, now, now),
                local_pose=_paired_local(0, 0, 0.1, now, now))
            assert out.state != PilotState.FAILED
            return now
        assert out.state != PilotState.FAILED
    raise AssertionError('pilot did not reach departure alignment')


def test_map_correction_during_departure_pauses_and_resumes_after_stable_pose():
    pilot = LineCapturePilot(straight(), require_local_pose=True)
    now = _reach_departure(pilot)
    now += 0.05
    jump_x = 0.07
    pose = type('Pose', (), {'x': jump_x, 'y': 0.0, 'yaw': 0.1})()
    out = pilot.update(pose, now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0, 0, 0.1, now, now))
    assert out.state != PilotState.FAILED
    assert out.linear == out.angular == 0
    assert pilot.snapshot()['departure_guard']['pause_active']
    for _ in range(55):
        now += 0.05
        pose = type('Pose', (), {'x': jump_x, 'y': 0.0, 'yaw': 0.1})()
        out = pilot.update(pose, now, now,
            motion=MotionSample(0, 0, 0, now, now),
            local_pose=_paired_local(0, 0, 0.1, now, now))
        assert out.state != PilotState.FAILED, out.message
        if pilot.snapshot()['departure_guard']['pause_active']:
            assert out.linear == out.angular == 0
        else:
            break
    assert not pilot.snapshot()['departure_guard']['pause_active']
    assert pilot.snapshot()['departure_guard']['pause_count'] == 1
    now += 0.05
    out = pilot.update(type('Pose', (), {'x': jump_x, 'y': 0.0,
        'yaw': 0.1})(), now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0, 0, 0.1, now, now))
    assert out.state != PilotState.FAILED
    now += 0.05
    out = pilot.update(type('Pose', (), {'x': jump_x, 'y': 0.0,
        'yaw': 0.1})(), now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0, 0, 0.1, now, now))
    assert out.angular != 0


def test_departure_guard_still_fails_for_local_translation_and_bad_pair():
    pilot = LineCapturePilot(straight(), require_local_pose=True)
    now = _reach_departure(pilot)
    now += 0.05
    out = pilot.update(type('Pose', (), {'x': 0.0, 'y': 0.0,
        'yaw': 0.1})(), now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0.06, 0, 0.1, now, now))
    assert out.reason == 'ARRIVAL_DRIFT'
    pilot = LineCapturePilot(straight(), require_local_pose=True)
    now = _reach_departure(pilot) + 0.05
    out = pilot.update(type('Pose', (), {'x': 0.0, 'y': 0.0,
        'yaw': 0.1})(), now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose={**_paired_local(0, 0, 0.1, now, now), 'valid': False})
    assert out.reason == 'MOTION_FEEDBACK_STALE'


def test_field_12cm_map_correction_still_stops_with_numeric_cause():
    pilot = LineCapturePilot(straight(), require_local_pose=True)
    now = _reach_departure(pilot) + .05
    shift = .12049378829163507
    out = pilot.update(type('Pose', (), {'x': shift, 'y': 0., 'yaw': .1})(),
        now, now, motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0, 0, .1, now, now))
    assert out.reason == 'DEPARTURE_LOCALIZATION_SHIFT'
    assert out.linear == out.angular == 0.
    assert '12.05 cm > 12.00 cm' in out.message
    assert pilot.snapshot()['departure_guard']['violations']


def test_map_yaw_correction_pauses_until_the_paired_pose_is_stable():
    pilot = LineCapturePilot(straight(), require_local_pose=True)
    now = _reach_departure(pilot) + 0.05
    yaw_shift = math.radians(2.0)
    pose = type('Pose', (), {'x': 0.0, 'y': 0.0,
                             'yaw': 0.1 + yaw_shift})()
    out = pilot.update(pose, now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0, 0, 0.1, now, now))
    assert out.state != PilotState.FAILED
    assert out.linear == out.angular == 0
    assert pilot.snapshot()['departure_guard']['pause_active']


def test_field_already_captured_at_40cm_latches_axis_without_late_steering():
    pilot = LineCapturePilot(straight())
    t, _ = start_route(pilot)
    out = feed(pilot, 2.04 - .397, .0034, -.0034, t+.05, t+.05, vx=.045)
    assert pilot.phase == PHASE_TERMINAL
    assert pilot.snapshot()['capture']['ok']
    feed(pilot, 2.04-.35, .012, -.02, t+.10, t+.10, vx=.03)
    assert pilot.snapshot()['psi_ref'] == pytest.approx(0.0)


@pytest.mark.parametrize('sign', [-1, 1])
def test_field_3point6_degree_handover_recovers_with_closed_loop(sign):
    pilot = LineCapturePilot(straight())
    t, _ = start_route(pilot)
    # Start an independent plant at the actual failing hand-over pose.
    # run_case owns its clock, so shift the pilot's segment start as well.
    pilot._now = pilot._seg_started = 0.0
    pilot._feedback.reset()  # Transplant to run_case's new simulated clock.
    plant = DifferentialPlant(seed=12, pose_noise_xy=0, pose_noise_yaw=0,
                              odom_noise_v=0, odom_noise_w=0)
    plant.place(2.04 - .2479, sign*.0123, -sign*math.radians(3.6))
    result = run_case(pilot, plant, max_seconds=40,
                      goal_truth=(2.04, 0, 0))
    assert result['state'] == 'SUCCEEDED', result['message']
    assert result['arrival_ok']
    recovery = [r for r in result['history'] if r['phase'] == PHASE_APPROACH]
    assert recovery
    assert all(r['v_cmd'] >= 0 for r in recovery)


@pytest.mark.parametrize('cross,yaw', [(0.031, 3.6), (0.012, 6.0), (.03, -5.0)])
def test_handover_invalid_capture_stops_before_bounded_recovery(cross, yaw):
    pilot = LineCapturePilot(straight())
    t, _ = start_route(pilot)
    out = feed(pilot, 2.04-.249, cross, math.radians(yaw), t+.05, t+.05)
    assert out.linear == out.angular == 0
    if yaw == 6.:
        assert out.state == PilotState.FAILED
        assert out.reason == 'APPROACH_NOT_CAPTURED'
        return
    assert pilot.phase == 'CAPTURE_RECOVERY'
    # No physical progress is supplied. Even when a forward path is feasible,
    # neither an old latch nor a renewable wait may turn this into success.
    for i in range(1, 320):
        out = feed(pilot, 2.04-.249, cross, math.radians(yaw), t+.05+i*.05, t+.05+i*.05)
        if out.state == PilotState.FAILED:
            break
    assert out.state == PilotState.FAILED and i*.05 <= 15.1
    assert out.linear == out.angular == 0


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('heading', [2.6, 176.0])
@pytest.mark.parametrize('deadband', [.06, .09])
def test_bounded_turn_response_search_handles_low_speed_deadband(sign, heading, deadband):
    pilot = LineCapturePilot(straight())
    plant = DifferentialPlant(seed=9, w_deadband=deadband,
                              pose_noise_xy=0, pose_noise_yaw=0,
                              odom_noise_v=0, odom_noise_w=0)
    plant.place(0, 0, sign*math.radians(heading))
    result = run_case(pilot, plant, max_seconds=160, goal_truth=(2.04, 0, 0))
    assert result['state'] == 'SUCCEEDED', result['message']
    assert result['arrival_ok']
    turning = [r for r in result['history'] if r['phase'] == 'DEPARTURE_ALIGN']
    assert all(r['v_cmd'] == 0 and abs(r['w_cmd']) <= .15 for r in turning)


def test_turn_reversal_searches_deadband_independently_per_direction():
    pilot = LineCapturePilot(straight())
    plant = DifferentialPlant(seed=9, tau_w=.4,
                              w_deadband_negative=.06,
                              w_deadband_positive=.11,
                              pose_noise_xy=0, pose_noise_yaw=0,
                              odom_noise_v=0, odom_noise_w=0)
    plant.place(0, 0, math.radians(90))
    result = run_case(pilot, plant, max_seconds=160,
                      goal_truth=(2.04, 0, 0))
    assert result['state'] == 'SUCCEEDED', result['message']
    assert result['arrival_ok']
    turning = [r for r in result['history'] if r['phase'] == 'DEPARTURE_ALIGN']
    assert all(r['v_cmd'] == 0 and abs(r['w_cmd']) <= .15 for r in turning)


@pytest.mark.parametrize('sign', [-1, 1])
def test_terminal_small_turn_with_deadband_is_still_verified(sign):
    pilot = LineCapturePilot(straight())
    t, _ = start_route(pilot)
    pilot._now = pilot._seg_started = 0.0
    pilot._feedback.reset()  # Transplant to run_case's new simulated clock.
    plant = DifferentialPlant(seed=9, w_deadband=.065,
                              pose_noise_xy=0, pose_noise_yaw=0,
                              odom_noise_v=0, odom_noise_w=0)
    plant.place(2.035, .012, sign*math.radians(3.6))
    result = run_case(pilot, plant, max_seconds=30, goal_truth=(2.04, 0, 0))
    assert result['state'] == 'SUCCEEDED', result['message']
    assert result['arrival_ok']
    assert pilot.snapshot()['last_node_stop']['correction_entries'] > 0


def test_no_translation_response_during_axis_recovery_fails_finitely():
    pilot = LineCapturePilot(straight())
    t, _ = start_route(pilot)
    for i in range(1, 150):
        now = t + i*.05
        out = feed(pilot, 2.04-.2479, .0123, -math.radians(3.6), now, now)
        if out.state == PilotState.FAILED:
            break
    assert out.state == PilotState.FAILED
    assert out.reason == 'NODE_ARRIVAL_TIMEOUT'
    assert out.linear == out.angular == 0
