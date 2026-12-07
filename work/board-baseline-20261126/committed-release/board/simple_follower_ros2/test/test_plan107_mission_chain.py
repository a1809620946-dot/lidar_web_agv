"""Production mission dispatch, async AMCL proof and cleanup under turn faults."""
import json
import math
from types import SimpleNamespace

import pytest

from test_plan52_fixes import harness_stack, create_mission
from test_plan52_fixes import _isolate_process_state  # noqa: F401


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('stalled', [False, True])
def test_production_mission_main_turn_static_correction_and_bounded_refinement(tmp_path, sign, stalled):
    stack=harness_stack(tmp_path,start_pose=(-2.,0.,-sign*math.pi/2))
    h=stack['harness'];c=h.controller
    config=json.loads(stack['config_path'].read_text(encoding='utf-8'))
    config['stop_params'].update(departure_max_rad_s=.3,
        departure_accel_rad_s2=.15,departure_tolerance_rad=math.radians(2),
        departure_map_yaw_pause_rad=math.radians(8),departure_timeout_s=60,
        departure_stable_s=.25)
    stack['config_path'].write_text(json.dumps(config),encoding='utf-8')
    h.plant.w_deadband=.06
    h.plant.pose_noise_xy=h.plant.pose_noise_yaw=0
    h.plant.odom_noise_v=h.plant.odom_noise_w=0
    offset=0.;injected=False;saw_refinement=False;ack_counts=[]
    def mapped_pose(timeout=0.):
        nonlocal offset,injected,saw_refinement
        p=c.pilot
        if p and p.departure_update_request and not injected:
            offset=-sign*math.radians(2.42)-h.plant.yaw
            injected=True
        if p and p._departure_stage=='refine':
            saw_refinement=True
            if stalled:h.plant.w_scale=0
        x=h.plant.x+2
        return SimpleNamespace(x=-2+math.cos(offset)*x-math.sin(offset)*h.plant.y,
            y=math.sin(offset)*x+math.cos(offset)*h.plant.y,
            yaw=h.plant.yaw+offset),h.pose_stamp
    c._lookup_pose=mapped_pose
    row=create_mission(stack,goal='n2')
    try:
        assert h.run_until_settled(max_seconds=140)
        final=stack['store'].get_mission(row['id'])
        assert saw_refinement and injected
        assert final['state']==('FAILED' if stalled else 'SUCCEEDED'), (final['trigger_code'],final['reason_message'])
        if stalled:assert final['trigger_code']=='YAW_RESPONSE_STALLED'
        assert final['stop_confirmed']==1
        assert stack['store'].active_activity() is None
        assert c.mission_id is None
    finally:
        h.shutdown()
    trace=[]
    for path in stack['trace_root'].glob('*/controller.jsonl'):
        trace.extend(json.loads(line) for line in path.read_text(encoding='utf-8').splitlines())
    routes=[r for r in trace if r['kind']=='route_tick']
    assert routes and all('departure_workflow' in r and 'yaw_response' in r
                          and 'turn_response_recovery' in r for r in routes)
    assert any(r['departure_workflow']['stage']=='refine' for r in routes)
    proofs=[r for r in trace if r['kind']=='departure_static_update_confirmed']
    assert len(proofs)==(4 if stalled else 8)
