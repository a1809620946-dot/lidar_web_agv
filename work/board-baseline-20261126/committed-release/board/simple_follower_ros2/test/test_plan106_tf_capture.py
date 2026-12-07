"""Future-dated map TF and field-scale localization corrections near capture."""
import math
from types import SimpleNamespace

import pytest
from simple_follower_ros2.line_capture_pilot import LineCapturePilot
from simple_follower_ros2.path_guidance import GuidanceParams, approach_entry_distance
from simple_follower_ros2.waypoint_pilot import PilotState
from test_plan105_stability import departure_pilot, tick
from test_line_capture_pilot import straight
from test_wide_functional_profile import profile
from closed_loop_sim import DifferentialPlant, run_case
from test_plan52_fixes import harness_stack,create_mission,place_at_start
from test_plan52_fixes import _isolate_process_state  # noqa: F401


def test_four_messages_cannot_start_stability_before_control_tf_barrier():
    p, now = departure_pilot()
    for i in range(4):
        assert p.departure_update_result(p.departure_update_request, tf_stamp=now+1.)
        now += .05
        out = tick(p, now)
    barrier = p.snapshot()['departure_static_updates']['tf_barrier_stamp']
    # The original 0.5 second plateau was still before the last correction.
    while now < barrier-.02:
        now += .05
        out = tick(p, now)
        assert out.linear == out.angular == 0 and p.phase == 'DEPARTURE_ALIGN'
    crossing = now
    # New 2.85 cm correction enters with the TF barrier, only then settle.
    while now < crossing+.4:
        now += .05
        out = tick(p, now, y=.0585)
        assert p.phase == 'DEPARTURE_ALIGN' and out.linear == out.angular == 0
    for _ in range(30):
        now += .05
        out = tick(p, now, y=.0585)
        if p.phase != 'DEPARTURE_ALIGN': break
    assert p.phase == 'TRACK_LINE', out.message


def test_ack_without_map_tf_proof_is_rejected():
    p, now = departure_pilot()
    assert p.departure_update_result(p.departure_update_request)
    assert tick(p, now+.05).reason == 'DEPARTURE_LOCALIZATION_SHIFT'


def test_unreachable_tf_barrier_times_out_and_never_drives():
    p, now = departure_pilot()
    for _ in range(4):
        p.departure_update_result(p.departure_update_request, tf_stamp=now+100)
        now += .05
        tick(p, now)
    out = tick(p, now+8)
    assert out.reason == 'DEPARTURE_LOCALIZATION_SHIFT'
    assert out.linear == out.angular == 0


def test_high_speed_approach_reserves_deceleration_before_capture():
    p = GuidanceParams.from_dict(profile()['guidance_params'])
    distance = approach_entry_distance(p,.1)
    assert distance > .61
    assert distance-p.capture_radius_m >= (.2**2-.08**2)/.2 + .2*p.tau_bound_s


@pytest.mark.parametrize('sign', [-1,1])
@pytest.mark.parametrize('tau_w', [.18,.4])
def test_high_speed_field_correction_does_not_create_late_centre_pursuit(sign,tau_w):
    pilot=LineCapturePilot(straight(),arrival_config=profile())
    plant=DifferentialPlant(tau_w=tau_w,pose_noise_xy=0,pose_noise_yaw=0,
                            odom_noise_v=0,odom_noise_w=0)
    injected=[]
    def correction(step,now,v,w,out):
        if not injected and plant.x>1.52:
            plant.pose_bias_xy=(0,sign*.02118)
            injected.append(now)
        return v,w
    result=run_case(pilot,plant,goal_truth=(2.04,0,0),max_seconds=110,
                    command_callback=correction)
    assert injected
    assert result['state']=='SUCCEEDED',result['message']
    assert result['arrival_ok']
    # The added lateral estimate does not become a +/-4.8 degree target.
    after=[r for r in result['history'] if r['t']>injected[0] and r['phase']=='APPROACH_CAPTURE']
    assert all(abs(r['w_cmd']) < .02 for r in after)
    capture_zone=[r for r in result['history'] if 1.64 <= r['truth_x'] <= 1.70]
    assert capture_zone and max(r['truth_v'] for r in capture_zone) <= .081


def test_large_field_correction_still_fails_capture_guard():
    pilot=LineCapturePilot(straight(),arrival_config=profile())
    plant=DifferentialPlant(pose_noise_xy=0,pose_noise_yaw=0,odom_noise_v=0,odom_noise_w=0)
    injected=[]
    def correction(step,now,v,w,out):
        if not injected and plant.x>1.52:
            plant.pose_bias_xy=(0,.08); injected.append(now)
        return v,w
    result=run_case(pilot,plant,max_seconds=110,command_callback=correction)
    assert result['state']=='FAILED'
    assert '捕获' in result['message'] or '运行界限' in result['message']


def test_record_scale_lateral_and_yaw_corrections_with_slower_chassis_converge():
    # A/B evidence in capture_comparison.json: the pre-fix pilot fails at
    # -5.07 degrees under these same independent plant inputs. This is a
    # bounded synthetic case at the recorded error scale, not field replay.
    pilot=LineCapturePilot(straight(),arrival_config=profile())
    plant=DifferentialPlant(tau_w=.4,pose_noise_xy=0,pose_noise_yaw=0,
                            odom_noise_v=0,odom_noise_w=0)
    def correction(step,now,v,w,out):
        if plant.x>1.30:plant.pose_bias_xy=(0,.0071)
        if plant.x>1.52:
            plant.pose_bias_xy=(0,.0071+.02118)
            plant.pose_bias_yaw=-.035
        return v,w
    result=run_case(pilot,plant,max_seconds=110,command_callback=correction,
                    goal_truth=(2.04,0,0))
    assert result['state']=='SUCCEEDED',result['message']
    assert result['arrival_ok']


def test_production_controller_waits_for_future_tf_then_restarts_stability(tmp_path):
    stack=harness_stack(tmp_path);h=stack['harness'];c=h.controller
    row=create_mission(stack,goal='n2');place_at_start(h,stack['store'],row['id'])
    original=c._lookup_pose;barriers=[]
    def corrected_pose(timeout=0.):
        pose,stamp=original(timeout)
        pilot=c.pilot
        settle=getattr(pilot,'_departure_settle',None)
        if settle and settle.get('completed')==4 and not barriers:
            barriers.append(settle['tf_barrier_stamp'])
        if barriers and stamp>=barriers[0]:
            pose=SimpleNamespace(x=pose.x+.0285,y=pose.y,yaw=pose.yaw)
        return pose,stamp
    c._lookup_pose=corrected_pose
    try:
        departed=None
        for _ in range(200):
            h.step()
            pilot=c.pilot
            if pilot and pilot.phase=='TRACK_LINE':
                departed=h.clock.now_s-.05;break
            assert not h.commands or h.commands[-1][1:]==(0,0)
        assert barriers and departed is not None
        assert departed >= barriers[0]+.5-1e-6
        assert h.run_until_settled(max_seconds=100)
        assert stack['store'].get_mission(row['id'])['state']=='SUCCEEDED'
        assert stack['store'].active_activity() is None
    finally:h.shutdown()


def test_new_amcl_pose_and_ack_without_direct_map_tf_cannot_authorize_departure(tmp_path):
    stack=harness_stack(tmp_path);h=stack['harness'];c=h.controller
    row=create_mission(stack,goal='n2');place_at_start(h,stack['store'],row['id'])
    original=c.loc_tracker.on_edge
    # Simulate a transform producer whose TF does not cover fresh AMCL sources.
    def lagged_map(parent,child,stamp,recv_mono,source=''):
        return original(parent,child,stamp-.2 if parent=='map' else stamp,recv_mono,source)
    c.loc_tracker.on_edge=lagged_map
    try:
        assert h.run_until_settled(max_seconds=12)
        final=stack['store'].get_mission(row['id'])
        assert final['state']=='FAILED'
        assert final['trigger_code']=='DEPARTURE_LOCALIZATION_SHIFT'
        assert all(v==w==0 for _,v,w in h.commands)
        assert stack['store'].active_activity() is None
    finally:h.shutdown()
