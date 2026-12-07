"""Whole departure transactions: future TF, localization yaw and delayed turns.

This module uses the pure controller/independent simulated chassis only. It is
also runnable on the board without ROS initialization or velocity publishers.
"""
import math
from types import SimpleNamespace

import pytest

from simple_follower_ros2.line_capture_pilot import LineCapturePilot
from simple_follower_ros2.ordinary_arrival import LineStopParams, MotionSample
from simple_follower_ros2.waypoint_pilot import PilotState
from test_line_capture_pilot import straight, corner, anchor, node
from test_plan62_recovery import _paired_local
from closed_loop_sim import DifferentialPlant


def make_pilot():
    stop = LineStopParams(departure_tolerance_rad=math.radians(2),
                          departure_max_rad_s=.3,
                          departure_accel_rad_s2=.15,
                          departure_map_yaw_pause_rad=math.radians(8),
                          departure_timeout_s=60)
    return LineCapturePilot(straight(), stop_params=stop,
                            require_local_pose=True,
                            require_localization_settle=True)


def feed(p, now, *, map_yaw=0., local_yaw=0., wz=0., stamp=None,
         x=0., local_x=0., local_frame='odom_combined', paired_received=None):
    stamp = now if stamp is None else stamp
    local = _paired_local(local_x, 0., local_yaw, stamp,
                          now if paired_received is None else paired_received)
    local['frame_id'] = local_frame
    return p.update(SimpleNamespace(x=x, y=0., yaw=map_yaw), now, stamp,
        motion=MotionSample(0, 0, wz, now, now), local_pose=local)


def reach_settle(p=None):
    p = make_pilot() if p is None else p
    for i in range(50):
        now = 1+i*.05
        out = feed(p, now)
        assert out.state != PilotState.FAILED, out.message
        if p.departure_update_request:
            return p, now
    raise AssertionError('did not begin static transaction')


def batch(p, now, *, map_yaw=0., local_yaw=0., barrier_delay=1.):
    for i in range(4):
        assert p.departure_update_result(p.departure_update_request,
                                        tf_stamp=now+barrier_delay)
        now += .05
        out = feed(p, now, map_yaw=map_yaw, local_yaw=local_yaw)
        assert out.linear == out.angular == 0
        assert out.state != PilotState.FAILED, out.message
    return now


@pytest.mark.parametrize('recovers', [True, False])
def test_static_departure_waits_at_zero_for_a_fresh_pair(recovers):
    p, now = reach_settle()
    token = p.departure_update_request
    start = now + .1
    waiting = feed(p, start, stamp=now, paired_received=start - .55)
    assert waiting.event == 'paired_pose_wait'
    assert waiting.linear == waiting.angular == 0.
    assert p.departure_update_request == token
    if recovers:
        recovered = feed(p, start + .1)
        assert recovered.state != PilotState.FAILED
        assert recovered.linear == recovered.angular == 0.
        assert recovered.event == 'departure_static_update_wait'
    else:
        for i in range(1, 8):
            output = feed(p, start + i * .1, paired_received=start - .55)
            if output.state == PilotState.FAILED:
                break
        assert output.state == PilotState.FAILED
        assert output.reason == 'MOTION_FEEDBACK_STALE'
        assert output.linear == output.angular == 0.


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('cross_before_fourth', [False, True])
def test_localization_batch_remains_zero_across_yaw_boundary(sign, cross_before_fourth):
    p, now = reach_settle()
    deadline = p._departure_settle['started']+8
    old = (p._phase_started, p._seg_started)
    yaw = sign*math.radians(2.42)
    if cross_before_fourth:
        now = batch(p, now, map_yaw=yaw)
    else:
        now = batch(p, now)
    barrier = p._departure_settle['tf_barrier_stamp']
    while now < barrier+.4:
        now += .05
        out = feed(p, now, map_yaw=yaw)
        assert out.linear == out.angular == 0
        assert p._departure_settle['completed'] == 4
        assert p._departure_stage == 'settle'
    for _ in range(15):
        now += .05
        out = feed(p, now, map_yaw=yaw)
        if p._departure_stage == 'refine':
            break
    assert p._departure_stage == 'refine'
    assert out.linear == out.angular == 0
    assert p._departure_refinement_count == 1
    assert p._departure_settle['started']+8 == deadline
    assert (p._phase_started, p._seg_started) == old


def begin_refinement(sign):
    p, now = reach_settle()
    # Represent a previous large turn that exhausted that direction's recovery.
    p._departure_response_hints = {str(sign): .12}
    now = batch(p, now, map_yaw=-sign*math.radians(2.42), barrier_delay=.1)
    for _ in range(30):
        now += .05
        out = feed(p, now, map_yaw=-sign*math.radians(2.42))
        if p._departure_stage == 'refine':
            return p, now
        assert out.state != PilotState.FAILED, out.message
    raise AssertionError('no refinement')


@pytest.mark.parametrize('sign', [-1, 1])
def test_restart_does_not_stall_at_old_two_degree_integral(sign):
    p, now = begin_refinement(sign)
    start = now
    # Physical response starts late; map pose is intentionally unchanged.
    for i in range(1, 21):
        now = start+i*.05
        wz = 0 if i < 14 else sign*.029
        out = feed(p, now, map_yaw=-sign*math.radians(2.42), wz=wz,
                   local_yaw=sign*max(0, i-13)*.029*.05)
        assert out.state != PilotState.FAILED, out.message
        assert out.linear == 0 and abs(out.angular) <= .1+1e-9
    assert p._turn_response['mode'] == 'responding'


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('fault', ['stall', 'reverse', 'stale', 'frame', 'drift'])
def test_restart_faults_fail_with_zero_output_and_original_budget(sign, fault):
    p, now = begin_refinement(sign)
    original = p._departure_settle['started']
    for i in range(1, 100):
        now += .05
        kwargs = dict(map_yaw=-sign*math.radians(2.42))
        if fault == 'reverse': kwargs['wz'] = -sign*.1
        if fault == 'stale': kwargs['stamp'] = now-1
        if fault == 'frame': kwargs['local_frame'] = 'map'
        if fault == 'drift': kwargs['local_x'] = .06
        out = feed(p, now, **kwargs)
        assert out.linear == 0
        if out.state == PilotState.FAILED:
            break
    expected = {'stall':'YAW_RESPONSE_STALLED','reverse':'YAW_RESPONSE_REVERSED',
                'stale':'ARRIVAL_FEEDBACK_STALE','frame':'MOTION_FEEDBACK_STALE',
                'drift':'ARRIVAL_DRIFT'}
    if fault == 'stale':
        assert 'STALE' in out.reason
    else:
        assert out.reason == expected[fault], out.message
    assert out.linear == out.angular == 0
    assert p._departure_settle['started'] == original
    assert now-original < 8


@pytest.mark.parametrize('sign', [-1, 1])
def test_refinement_uses_local_delta_and_requires_new_four_update_proofs(sign):
    p, now = begin_refinement(sign)
    original = p._departure_settle['started']
    # Changing map yaw within the hard correction bound cannot finish the turn.
    for _ in range(3):
        now += .05
        out = feed(p, now, map_yaw=0.)
        assert p._departure_stage == 'refine'
    delta = sign*math.radians(1.6)
    now += .05
    out = feed(p, now, map_yaw=0., local_yaw=delta, wz=sign*.03)
    assert out.linear == out.angular == 0
    for _ in range(30):
        now += .05
        out = feed(p, now, map_yaw=0., local_yaw=delta)
        if p.departure_update_request:
            break
    assert p._departure_stage == 'settle'
    assert p._departure_settle['completed'] == 0
    now = batch(p, now, map_yaw=0., local_yaw=delta, barrier_delay=6.)
    for _ in range(145):
        now += .05
        out = feed(p, now, map_yaw=0., local_yaw=delta)
        if p.phase == 'TRACK_LINE': break
        assert out.linear == out.angular == 0
    assert p.phase == 'TRACK_LINE', out.message
    assert p._departure_refinement_count == 1
    assert now > original + 8
    assert p._departure_settle['started'] > original


@pytest.mark.parametrize('sign', [-1, 1])
def test_second_localization_yaw_excursion_does_not_grant_another_turn(sign):
    p, now = begin_refinement(sign)
    delta=sign*math.radians(1.6)
    for _ in range(30):
        now += .05
        out=feed(p,now,map_yaw=-sign*math.radians(2.42),local_yaw=delta)
        if p.departure_update_request: break
    now=batch(p,now,map_yaw=-sign*math.radians(2.42),local_yaw=delta,barrier_delay=.1)
    for _ in range(30):
        now += .05
        out=feed(p,now,map_yaw=-sign*math.radians(2.42),local_yaw=delta)
        if out.state == PilotState.FAILED: break
        assert out.linear == out.angular == 0
    assert out.reason == 'DEPARTURE_LOCALIZATION_SHIFT'
    assert p._departure_refinement_count == 1


def test_obstacle_pause_cannot_extend_transaction_deadline():
    p, now = begin_refinement(1)
    started=p._departure_settle['started']
    for i in range(3):
        now += .05
        out=p.pause(now,now,motion=MotionSample(0,0,0,now,now))
        assert out.linear == out.angular == 0
    now=started+8.01
    out=p.pause(now,now,motion=MotionSample(0,0,0,now,now))
    assert out.state == PilotState.FAILED


def test_pause_resume_keeps_refinement_target_and_requires_a_new_measured_stop():
    p,now=begin_refinement(1)
    target=dict(p._departure_refinement)
    started=p._departure_settle['started']
    now += .05
    p.pause(now,now,motion=MotionSample(0,0,.03,now,now))
    for _ in range(5):
        now += .05
        out=feed(p,now,map_yaw=-math.radians(2.42),wz=.03)
        assert out.linear == out.angular == 0
    for _ in range(20):
        now += .05
        out=feed(p,now,map_yaw=-math.radians(2.42))
        if out.angular > 0:break
    assert out.angular > 0
    assert all(p._departure_refinement[key] == target[key] for key in target)
    assert p._departure_refinement_count == 1
    assert p._departure_settle['started'] == started


def test_unreachable_tf_barrier_and_continuing_map_motion_exhaust_original_budget():
    for mode in ('barrier', 'unstable'):
        p,now=reach_settle()
        started=p._departure_settle['started']
        now=batch(p,now,barrier_delay=100 if mode=='barrier' else .1)
        i=0
        while p.active and now < started+9:
            now += .05;i+=1
            out=feed(p,now,map_yaw=math.radians(2.4 if i%4<2 else -2.4)
                     if mode=='unstable' else 0)
            assert out.linear == out.angular == 0
        assert out.state == PilotState.FAILED
        assert p._departure_refinement_count == 0


def test_late_update_token_cannot_satisfy_post_refinement_proof():
    p,now=reach_settle()
    old=p.departure_update_request
    now=batch(p,now,map_yaw=math.radians(2.42),barrier_delay=.1)
    for _ in range(25):
        now += .05
        feed(p,now,map_yaw=math.radians(2.42))
        if p._departure_stage=='refine': break
    assert not p.departure_update_result(old,tf_stamp=now)
    assert p._departure_settle['completed']==0


def test_drive_pause_does_not_reuse_expired_departure_static_deadline():
    p,now=reach_settle()
    started=p._departure_settle['started']
    now=batch(p,now,barrier_delay=.1)
    for _ in range(25):
        now+=.05
        out=feed(p,now)
        if p.phase=='TRACK_LINE':break
    assert p.phase=='TRACK_LINE'
    now=started+9
    out=p.pause(now,now,motion=MotionSample(0,0,0,now,now))
    assert out.state != PilotState.FAILED,out.message
    assert out.linear==out.angular==0


@pytest.mark.parametrize('sign', [-1, 1])
def test_complete_main_turn_then_same_direction_refinement(sign):
    p=make_pilot()
    plant=DifferentialPlant(tau_w=.4,w_deadband=.06,
        pose_noise_xy=0,pose_noise_yaw=0,odom_noise_v=0,odom_noise_w=0)
    plant.place(0,0,-sign*math.pi/2)
    offset=0;injected=False;saw_used_recovery=False;acks=0
    for i in range(900):
        now=1+i*.05
        token=p.departure_update_request
        if token:
            if not injected:
                offset=-sign*math.radians(2.42)-plant.yaw
                injected=True
            p.departure_update_result(token,tf_stamp=now+1)
            acks += 1
        out=feed(p,now,map_yaw=plant.yaw+offset,local_yaw=plant.yaw,wz=plant.w)
        saw_used_recovery |= sign in p._turn_response.get('attempted_signs',[])
        assert out.linear==0
        assert out.state != PilotState.FAILED,out.message
        plant.command(i*.05,out.linear,out.angular);plant.step(.05)
        if p.phase=='TRACK_LINE':break
    assert p.phase=='TRACK_LINE',p.snapshot()
    assert saw_used_recovery
    assert p._departure_refinement_count==1 and acks==8


def test_multiple_corners_reconfirm_and_reset_refinement_budget_per_departure():
    points=corner()+[node(4,2,'n4',0)]
    p=LineCapturePilot(points,stop_params=make_pilot().stop,
                       require_local_pose=True,require_localization_settle=True)
    plant=DifferentialPlant(w_deadband=.06,pose_noise_xy=0,pose_noise_yaw=0,
                            odom_noise_v=0,odom_noise_w=0)
    offset=0;injected=set();acks={}
    local_anchor=(0.,0.);map_anchor=(0.,0.)
    def map_xy():
        dx,dy=plant.x-local_anchor[0],plant.y-local_anchor[1]
        return (map_anchor[0]+math.cos(offset)*dx-math.sin(offset)*dy,
                map_anchor[1]+math.sin(offset)*dx+math.cos(offset)*dy)
    for i in range(8000):
        now=1+i*.05
        token=p.departure_update_request
        if token:
            if p.index not in injected:
                # A map->odom yaw correction rotates both position increments
                # and heading; applying yaw bias alone is not a rigid TF.
                map_anchor=map_xy();local_anchor=(plant.x,plant.y)
                offset=p._theta-math.radians(2.42)-plant.yaw
                injected.add(p.index)
            p.departure_update_result(token,tf_stamp=now+.3)
            acks[p.index]=acks.get(p.index,0)+1
        mx,my=map_xy()
        out=p.update(SimpleNamespace(x=mx,y=my,yaw=plant.yaw+offset),
            now,now,motion=plant.motion_sample(now,now),
            local_pose=_paired_local(plant.x,plant.y,plant.yaw,now,now))
        assert out.state != PilotState.FAILED,out.message
        plant.command(i*.05,out.linear,out.angular);plant.step(.05)
        if not p.active:break
    assert out.state==PilotState.SUCCEEDED,out.message
    assert acks=={1:8,2:8,3:8}


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('deadband', [.04, .06, .09])
def test_delayed_independent_chassis_completes_refinement_and_reconfirmation(sign, deadband):
    p, now = begin_refinement(sign)
    plant=DifferentialPlant(seed=9,w_deadband=deadband,tau_w=.2,
        pose_noise_xy=0,pose_noise_yaw=0,odom_noise_v=0,odom_noise_w=0)
    plant.place(0,0,0)
    offset=-sign*math.radians(2.42)
    out=SimpleNamespace(linear=0.,angular=0.)
    for i in range(140):
        plant.command(i*.05,out.linear,out.angular)
        plant.step(.05)
        now += .05
        token=p.departure_update_request
        if token:
            p.departure_update_result(token,tf_stamp=now+.15)
        out=feed(p,now,map_yaw=plant.yaw+offset,local_yaw=plant.yaw,wz=plant.w)
        assert out.linear == 0
        assert out.state != PilotState.FAILED,out.message
        if p.phase=='TRACK_LINE':break
    assert p.phase=='TRACK_LINE',p.snapshot()
    assert abs(plant.yaw+offset)<=math.radians(2)
