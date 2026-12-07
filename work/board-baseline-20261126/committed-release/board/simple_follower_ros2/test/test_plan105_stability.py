"""Field skew recovery and bounded, real-controller departure admission."""
import math
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from simple_follower_ros2.line_capture_pilot import LineCapturePilot
from simple_follower_ros2.ordinary_arrival import MotionSample
from simple_follower_ros2.waypoint_pilot import PilotState
from test_line_capture_pilot import straight
from test_plan62_recovery import _paired_local
from test_plan52_fixes import harness_stack, create_mission, place_at_start
from test_plan52_fixes import _isolate_process_state  # noqa: F401
from test_visual_retreat import make_visual_mission, sample
from test_visual_retreat_chain import visual_stack
from closed_loop_sim import DifferentialPlant
from test_line_capture_pilot import anchor, node


def retreat_mission(**overrides):
    m = make_visual_mission(**overrides)
    assert m.freeze_visual_reference(sample(.6), (1.2, 0, 0), (10, 5, 0), now=1.2)[0]
    m.begin_docking('fixture', 2)
    m.dock_stop_confirming()
    assert m.begin_visual_retreat(2.5, (1.5, 0, 0), (10.3, 5, 0))[0]
    return m


def test_retreat_wait_preserves_original_deadline_and_recovers_from_field_skew():
    m = retreat_mission()
    before = m.retreat_started_at
    result = m.retreat_pose_wait(2.6, 'no_odom_sample_within_tolerance -142.423ms')
    assert result['waiting'] and result['v'] == result['w'] == 0
    assert m.failure is None and m.phase == 'VISUAL_RETREAT'
    assert m.retreat_pose_ready(2.8) is None
    assert m.retreat_pose_wait_total == pytest.approx(.2)
    assert m.retreat_started_at == before
    result = m.retreat_step(2.8, (1.5, 0, 0), (10.3, 5, 0), sample=sample(.3, stamp=2))
    assert not result['code'] and result['v'] < 0


@pytest.mark.parametrize('recovered', [False, True])
def test_retreat_one_second_limit_cannot_be_bypassed_by_late_recovery(recovered):
    m = retreat_mission()
    m.retreat_pose_wait(2.6, 'missing')
    result = (m.retreat_pose_ready(3.61) if recovered
              else m.retreat_pose_wait(3.61, 'missing'))
    assert result['code'] == 'RETREAT_POSE_INVALID'
    assert result['v'] == result['w'] == 0 and m.failure


def test_repeated_short_outages_share_one_total_budget():
    m = retreat_mission()
    now = 2.6
    for _ in range(6):
        m.retreat_pose_wait(now, 'intermittent')
        result = m.retreat_pose_ready(now + .9)
        if result:
            break
        now += 1.0
    assert result['code'] == 'RETREAT_POSE_INVALID'
    assert m.retreat_pose_wait_count == 6


def test_pose_recovery_wait_cannot_extend_the_whole_retreat_timeout():
    m = retreat_mission(timeout_s=5)
    m.retreat_pose_wait(7.4, 'missing')
    assert m.retreat_pose_wait(7.6, 'missing')['code'] == 'RETREAT_TIMEOUT'


@pytest.mark.parametrize('persistent', [False, True])
def test_real_reverse_controller_zeroes_during_skew_then_recovers_or_releases_slot(tmp_path, persistent):
    stack = visual_stack(tmp_path)
    try:
        row = stack.start()
        c, clock = stack.harness.controller, stack.harness.clock
        assert stack.run_until(lambda: c.state == 'RETREAT_VISUAL')
        original = c._paired_odom_pose
        beginning = clock.now_s
        def skew(stamp):
            paired = original(stamp)
            if c.state == 'RETREAT_VISUAL' and (persistent or clock.now_s < beginning + .2):
                paired.update(valid=False, reason='no_odom_sample_within_tolerance',
                              stamp_delta_s=-.142423)
            return paired
        c._paired_odom_pose = skew
        for _ in range(4):
            stack.step()
            assert stack.harness.commands[-1][1:] == (0, 0)
            assert stack.store.get_mission(row['id'])['state'] == 'RUNNING'
        assert stack.run_until_settled()
        final = stack.store.get_mission(row['id'])
        assert final['state'] == ('FAILED' if persistent else 'SUCCEEDED'), final
        assert final['stop_confirmed'] == 1
        assert stack.store.active_activity() is None
        if persistent:
            assert final['trigger_code'] == 'RETREAT_POSE_INVALID'
    finally:
        stack.close()


def tick(p, now, *, y=.03, local_y=.03, yaw=0.):
    return p.update(SimpleNamespace(x=0., y=y, yaw=yaw), now, now,
        motion=MotionSample(0, 0, 0, now, now),
        local_pose=_paired_local(0., local_y, yaw, now, now))


def departure_pilot():
    p = LineCapturePilot(straight(), require_local_pose=True,
                         require_localization_settle=True)
    for i in range(60):
        now = i*.05
        out = tick(p, now)
        assert out.linear == out.angular == 0 and out.state != PilotState.FAILED
        if p.departure_update_request:
            return p, now
    raise AssertionError('did not request static update')


def test_map_corridor_during_turn_uses_frozen_anchor_plus_odom():
    p, now = departure_pilot()
    # Map correction puts reported pose 13 cm off-axis, while the chassis is
    # still at 3 cm. Correction itself is below the independent 12 cm bound.
    out = tick(p, now+.05, y=.13)
    assert out.state != PilotState.FAILED and out.linear == out.angular == 0
    guard = p.snapshot()['departure_guard']
    assert guard['corridor_source'] == 'turn_anchor_plus_odom_delta'
    assert guard['corridor_cross_m'] == pytest.approx(.03)
    assert guard['map_correction_m'] == pytest.approx(.10)


def test_real_local_translation_during_turn_still_stops():
    p, now = departure_pilot()
    out = tick(p, now+.05, y=.09, local_y=.09)
    assert out.reason == 'ARRIVAL_DRIFT' and out.linear == out.angular == 0


@pytest.mark.parametrize('final_y,expected', [(.03, 'TRACK_LINE'), (.13, 'FAILED')])
def test_four_updates_then_stable_map_are_required_before_forward_motion(final_y, expected):
    p, now = departure_pilot()
    original_budget = p._seg_started
    tokens = []
    for i in range(1, 120):
        token = p.departure_update_request
        if token is not None:
            tokens.append(token)
            assert p.departure_update_result(token, tf_stamp=now)
            assert not p.departure_update_result(token)  # duplicate ACK
        now += .05
        out = tick(p, now, y=final_y)
        assert out.linear == 0  # transition cycle must remain stationary
        if p.phase in ('TRACK_LINE', 'FAILED'):
            break
    assert len(tokens) == 4
    assert p.phase == expected, out.message
    assert p._seg_started == original_budget
    if expected == 'FAILED':
        assert out.reason == 'DEPARTURE_LOCALIZATION_SHIFT'


def test_static_update_deadline_is_finite_and_late_tokens_are_ignored():
    p, now = departure_pilot()
    token = p.departure_update_request
    out = tick(p, now + 8.01)
    assert out.reason == 'DEPARTURE_LOCALIZATION_SHIFT'
    assert not p.departure_update_result(token)


def test_obstacle_pause_invalidates_updates_without_renewing_settle_deadline():
    p, now = departure_pilot()
    token = p.departure_update_request
    assert p.departure_update_result(token, tf_stamp=now)
    for i in range(1, 163):
        stamp = now + i*.05
        out = p.pause(stamp, stamp, motion=MotionSample(0, 0, 0, stamp, stamp))
        assert out.linear == out.angular == 0
        assert not p.departure_update_result(token)
        if not p.active:
            break
    assert out.reason == 'NODE_ARRIVAL_TIMEOUT'
    assert stamp - now <= 8.1


@pytest.mark.parametrize('fault', ['service_missing', 'service_hangs', 'amcl_frozen'])
def test_production_static_update_fault_fails_without_motion_or_stuck_activity(tmp_path, fault):
    stack = harness_stack(tmp_path)
    h = stack['harness']
    c = h.controller
    client = c.nomotion_client
    if fault == 'service_missing':
        client.ready = False
    elif fault == 'service_hangs':
        client.call_async = lambda request: Future()
    elif fault == 'amcl_frozen':
        c.amcl_cb = lambda msg: None
    row = create_mission(stack, goal='n2')
    place_at_start(h, stack['store'], row['id'])
    start = len(h.commands)
    try:
        assert h.run_until_settled(max_seconds=12)
        final = stack['store'].get_mission(row['id'])
        assert final['state'] == 'FAILED', final
        assert final['trigger_code'] == 'DEPARTURE_LOCALIZATION_SHIFT'
        assert final['stop_confirmed'] == 1
        assert all(v == w == 0 for _, v, w in h.commands[start:])
        assert stack['store'].active_activity() is None
    finally:
        h.shutdown()


def test_cancel_releases_pending_update_and_ignores_late_service_completion(tmp_path):
    stack = harness_stack(tmp_path)
    h, c = stack['harness'], stack['harness'].controller
    future = Future()
    c.nomotion_client.call_async = lambda req: future
    row = create_mission(stack, goal='n2')
    place_at_start(h, stack['store'], row['id'])
    try:
        assert h.run_until(lambda: c._departure_update_job is not None, max_seconds=5)
        c.cancel_current_task(row['id'])
        assert h.run_until_settled(max_seconds=5)
        assert c._departure_update_job is None and future.cancelled()
        assert stack['store'].active_activity() is None
        assert stack['store'].get_mission(row['id'])['state'] == 'CANCELED'
    finally:
        h.shutdown()


def test_amcl_pose_before_service_discovery_cannot_confirm_static_update(tmp_path):
    stack = harness_stack(tmp_path)
    h, c = stack['harness'], stack['harness'].controller
    client = c.nomotion_client
    client.ready = False
    events = []
    original_trace = c._trace_event
    def capture(kind, **fields):
        events.append(kind)
        original_trace(kind, **fields)
    c._trace_event = capture
    row = create_mission(stack, goal='n2')
    place_at_start(h, stack['store'], row['id'])
    try:
        assert h.run_until(lambda: c._departure_update_job is not None, max_seconds=5)
        for _ in range(4):
            h.step()  # AMCL advances while service discovery is still pending.
        c.amcl_cb = lambda msg: None
        client.ready = True
        assert h.run_until_settled(max_seconds=6)
        final = stack['store'].get_mission(row['id'])
        assert final['state'] == 'FAILED'
        assert final['trigger_code'] == 'DEPARTURE_LOCALIZATION_SHIFT'
        assert stack['store'].active_activity() is None
        assert 'departure_static_update_confirmed' not in events
        assert c.pilot is None or not c.pilot.active
    finally:
        h.shutdown()


def test_long_route_repeats_static_update_proof_at_every_departure():
    # Twenty arrivals with independent delayed chassis dynamics. New segment
    # budgets and AMCL tokens must not inherit a previous node's success.
    points = [anchor()] + [node(i*.8, 0, f'n{i+1}', 0) for i in range(1, 21)]
    p = LineCapturePilot(points, require_local_pose=True,
                         require_localization_settle=True)
    plant = DifferentialPlant(pose_noise_xy=0, pose_noise_yaw=0,
                              odom_noise_v=0, odom_noise_w=0)
    updates = {}
    for i in range(16000):
        now = i*.05
        token = p.departure_update_request
        if token:
            assert p.departure_update_result(token, tf_stamp=now)
            updates[p.index] = updates.get(p.index, 0) + 1
        pose = SimpleNamespace(x=plant.x, y=plant.y, yaw=plant.yaw)
        out = p.update(pose, now, now, motion=plant.motion_sample(now, now),
            local_pose=_paired_local(plant.x, plant.y, plant.yaw, now, now))
        plant.command(now, out.linear, out.angular)
        plant.step(.05)
        if not p.active:
            break
    assert out.state == PilotState.SUCCEEDED, out.message
    assert updates == {index: 4 for index in range(1, 21)}
    assert abs(plant.x-16.) < .05 and abs(plant.y) < .05
    assert plant.v < .01
