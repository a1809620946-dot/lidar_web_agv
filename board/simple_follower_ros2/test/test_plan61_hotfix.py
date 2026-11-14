"""Emergency regression: production mission dispatch, stop and retry paths."""

import json
import math
import os

import pytest

from test_plan52_fixes import (
    V3_ENABLE, _isolate_process_state, create_mission, harness_stack,
    place_at_start,
)


@pytest.mark.parametrize('refusal', ['distance', 'disabled'])
def test_refused_start_releases_slot_and_accepts_next_mission(tmp_path, refusal):
    stack = harness_stack(tmp_path, start_pose=(-0.03, 0.0, 0.0))
    harness, store = stack['harness'], stack['store']
    try:
        first = create_mission(stack)
        if refusal == 'disabled':
            place_at_start(harness, store, first['id'])
            os.environ[V3_ENABLE] = '0'
        assert harness.run_until(
            lambda: store.get_mission(first['id'])['state'] == 'FAILED',
            max_seconds=10)
        row = store.get_mission(first['id'])
        assert row['reason_code'] == (
            'START_POSE_TOO_FAR' if refusal == 'distance' else 'PILOT_V3_DISABLED')
        assert harness.controller.state == 'IDLE'
        assert harness.controller.pending_start is None
        assert harness.controller.pilot is None
        assert all(v == 0 and w == 0 for _, v, w in harness.commands)
        os.environ[V3_ENABLE] = '1'
        second = create_mission(stack)
        assert second['id'] != first['id']
        place_at_start(harness, store, second['id'])
        assert harness.run_until(
            lambda: store.get_mission(second['id'])['state'] == 'RUNNING',
            max_seconds=10)
        stack['bus'].submit('cancel', None)
        assert harness.run_until(
            lambda: store.get_mission(second['id'])['state'] == 'CANCELED',
            max_seconds=10)
    finally:
        harness.shutdown()


def test_small_turn_without_chassis_response_fails_with_evidence(tmp_path):
    stack = harness_stack(tmp_path, start_pose=(-2.0, 0.0, -math.radians(2.6)))
    harness, store = stack['harness'], stack['store']
    plant = harness.plant
    # A genuinely unresponsive chassis, including the bounded Plan 62 search.
    plant.w_deadband = 1.0
    plant.pose_noise_xy = plant.pose_noise_yaw = 0.0
    plant.odom_noise_v = plant.odom_noise_w = 0.0
    try:
        mission = create_mission(stack)
        assert harness.run_until(
            lambda: store.get_mission(mission['id'])['state'] == 'FAILED',
            max_seconds=15)
        row = store.get_mission(mission['id'])
        assert row['reason_code'] == 'YAW_RESPONSE_STALLED'
        assert row['failure_phase'] == 'NAVIGATING'
        assert row['trigger_code'] == 'YAW_RESPONSE_STALLED'
        assert row['stop_confirmed'] == 1
        assert harness.controller.state == 'IDLE'
        assert harness.controller.mission_id is None
        assert plant.yaw == pytest.approx(-math.radians(2.6))
        assert any(0 < abs(w) < 0.06 for _, _, w in harness.commands)
        assert all(v == 0 for _, v, _ in harness.commands)
        assert all(v == 0 and w == 0 for _, v, w in harness.commands[-3:])
        harness.controller.trace_health()
        rows = [json.loads(line) for path in stack['trace_root'].glob('*/controller.jsonl')
                for line in path.read_text(encoding='utf-8').splitlines()]
        failure = next(item for item in rows if item['kind'] == 'nav3_failure'
                       and item.get('reason') == 'YAW_RESPONSE_STALLED')
        response = failure['yaw_response']
        assert 0 < response['command_wz_rad_s'] <= 0.15
        assert response['measured_wz_rad_s'] == 0
        assert response['command_integral_deg'] >= 2.0
        assert response['response_integral_deg'] == 0
        assert response['integrated_seconds'] > 0
        assert 'rad/s' in failure['message']
        # A stalled turn is terminal; it must not reserve the next task slot.
        assert create_mission(stack)['id'] != mission['id']
    finally:
        harness.shutdown()
