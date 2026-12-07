"""Plan 94/95: production fault injection and mechanical-target commissioning."""
import copy
import math

import pytest

from test_plan52_fixes import (
    _isolate_process_state, harness_stack, create_mission, place_at_start,
)
from test_line_capture_pilot import pilot_for, straight, start_route, feed
from simple_follower_ros2.line_capture_pilot import (
    PHASE_TRACK, PHASE_BRAKE, PHASE_REAPPROACH, _SpatialWindow,
)
from simple_follower_ros2.docking_debug import (
    DEFAULTS, DockingRun, approach, migrate_config, teach_mechanical_target,
    validate_config,
)
from simple_follower_ros2.waypoint_pilot import PilotState


def moving_stack(tmp_path):
    stack = harness_stack(tmp_path)
    h = stack['harness']
    mission = create_mission(stack, goal='n2')
    place_at_start(h, stack['store'], mission['id'])
    assert h.run_until(lambda: h.controller.pilot is not None
                       and h.controller.pilot.phase == PHASE_TRACK
                       and h.controller.pilot._last_cmd[0] > .03, max_seconds=15)
    return stack, h, mission


@pytest.mark.parametrize('fault', ['callback_missing', 'source_frozen', 'nan_twist', 'old_source', 'future_source'])
def test_drive_fault_is_zero_and_preserves_cause(tmp_path, fault):
    stack, h, mission = moving_stack(tmp_path)
    c, original = h.controller, h.controller.odom_cb
    frozen = c.odom_stamp
    def injected(message):
        if fault == 'callback_missing':
            return
        if fault == 'source_frozen':
            stamp = frozen
        elif fault in ('old_source', 'future_source'):
            stamp = h.clock.now_s + (-5 if fault == 'old_source' else 5)
        else:
            message.twist.twist.linear.x = float('nan')
            stamp = h.odom_stamp
        message.header.stamp.sec = int(stamp)
        message.header.stamp.nanosec = int((stamp % 1)*1e9)
        original(message)
    c.odom_cb = injected
    before = h.clock.now_s
    try:
        for _ in range(40):
            h.step()
        tail = [cmd for cmd in h.commands if cmd[0] >= before+1]
        # A confirmed terminal stop may already be idle and no longer publish.
        assert all(v == w == 0 for _, v, w in tail)
        assert h.commands[-1][1:] == (0, 0)
        assert c.pilot is None or not c.pilot.active
        row = stack['store'].get_mission(mission['id'])
        stop = c._stop or {}
        assert (row.get('trigger_code') or stop.get('trigger_code')) == 'MOTION_FEEDBACK_STALE'
    finally:
        h.shutdown()


def test_obstruction_wait_has_deadline_and_releases_slot(tmp_path):
    stack, h, mission = moving_stack(tmp_path)
    c = h.controller
    c._route_scan_blocked = lambda: (True, 'injected obstruction')
    start = len(h.commands)
    try:
        assert h.run_until(lambda: stack['store'].get_mission(mission['id'])['state'] == 'FAILED', max_seconds=40)
        row = stack['store'].get_mission(mission['id'])
        assert row['trigger_code'] == 'NODE_ARRIVAL_TIMEOUT'
        assert row['stop_confirmed'] == 1 and c.mission_id is None
        assert all(v == w == 0 for _, v, w in h.commands[start:])
        assert create_mission(stack, goal='n2')['state'] == 'ACCEPTED'
    finally:
        h.shutdown()


@pytest.mark.parametrize('source_lag', [5, -5])
def test_invalid_scan_source_stops_coarse_then_times_out(tmp_path, source_lag):
    stack, h, mission = moving_stack(tmp_path)
    h.scan_source_lag_s = source_lag
    start = len(h.commands)
    try:
        h.step()
        assert h.controller.route_phase == 'BLOCKED'
        assert h.run_until(lambda: stack['store'].get_mission(mission['id'])['state'] == 'FAILED', max_seconds=40)
        assert all(v == w == 0 for _, v, w in h.commands[start:])
    finally:
        h.shutdown()


def test_short_obstruction_resumes_from_zero_and_can_finish(tmp_path):
    stack, h, mission = moving_stack(tmp_path)
    c = h.controller
    original = c._route_scan_blocked
    original_budget = c.pilot._seg_started
    c._route_scan_blocked = lambda: (True, 'injected obstruction')
    try:
        for _ in range(40): h.step()
        assert c.pilot._last_cmd == (0, 0)
        assert c.pilot._seg_started == original_budget
        c._route_scan_blocked = original
        start = len(h.commands)
        for _ in range(2): h.step()
        assert max(v for _,v,_ in h.commands[start:]) <= .00501
        assert h.run_until_settled(max_seconds=100)
        assert stack['store'].get_mission(mission['id'])['state'] == 'SUCCEEDED'
    finally:
        h.shutdown()


def test_spatial_map_oscillation_cannot_confirm_stop(tmp_path):
    stack, h, mission = moving_stack(tmp_path)
    c = h.controller
    try:
        assert h.run_until(lambda: c.pilot is not None and c.pilot.phase == PHASE_BRAKE, max_seconds=60)
        target = c.pilot.points[c.pilot.index]
        h.plant.place(target.x-.02,target.y,0)
        h.plant.odom_noise_v = h.plant.odom_noise_w = 0
        count = [0]
        def jumping(timeout=0):
            count[0] += 1
            x = target.x+(.035 if count[0] % 2 else -.035)
            return h.station_demo.Pose2D(x,target.y,0),h.pose_stamp
        c._lookup_pose = jumping
        assert h.run_until_settled(max_seconds=10)
        assert stack['store'].get_mission(mission['id'])['state'] == 'FAILED'
        assert not (c._last_node_stop or {}).get('confirmed', False)
    finally:
        h.shutdown()


def test_spatial_window_checks_accumulated_drift_not_just_frame_delta():
    window = _SpatialWindow()
    for i in range(100):
        pose = type('P', (), dict(x=i*.002,y=0,yaw=0))()
        assert not window.update(pose,i*.05,i*.05,1)['ok']


def test_stop_position_shift_waits_then_uses_one_forward_retry():
    p = pilot_for(straight())
    t, _ = start_route(p)
    feed(p,2.012,0,0,t+.05,t+.05,vx=.04)
    assert p.phase == PHASE_BRAKE
    for i in range(1,50):
        now=t+.05+i*.05
        r=.022 if i < 7 else .056
        out=feed(p,2.04-r,0,0,now,now)
        if p.phase == PHASE_REAPPROACH: break
        assert out.state != PilotState.FAILED
        assert out.linear == 0
    assert p.phase == PHASE_REAPPROACH and p._reapproach_count == 1
    # Do not move in the simulated scene. The retry has an 8s budget and cannot
    # keep retrying or announce arrival merely because it emitted commands.
    for i in range(1,180):
        out=feed(p,2.04-.056,0,0,now+i*.05,now+i*.05)
        if out.state == PilotState.FAILED: break
        assert 0 <= out.linear <= .020001
    assert out.state == PilotState.FAILED and p._reapproach_count == 1


def test_forward_retry_recovers_with_independent_plant(tmp_path):
    stack,h,mission=moving_stack(tmp_path)
    c=h.controller
    try:
        assert h.run_until(lambda:c.pilot is not None and c.pilot.phase==PHASE_BRAKE,max_seconds=60)
        target=c.pilot.points[c.pilot.index]
        # A fixed map correction with physically stationary chassis, like the
        # reported case. Subsequent measured motion comes from the plant.
        h.plant.place(target.x-.022,target.y,0)
        h.plant.pose_noise_xy=h.plant.pose_noise_yaw=0
        h.plant.odom_noise_v=h.plant.odom_noise_w=0
        h.plant.pose_bias_xy=(-.034,0)
        p=c.pilot
        assert h.run_until_settled(max_seconds=15)
        assert stack['store'].get_mission(mission['id'])['state']=='SUCCEEDED'
        assert p._reapproach_count==1
        assert abs((h.plant.x-.034)-target.x)<=.05
    finally:h.shutdown()


@pytest.mark.parametrize('r,y,yaw', [(-.056,0,0),(.11,0,0),(.056,.04,0),(.056,0,math.radians(6))])
def test_retry_never_repairs_overshoot_large_shortfall_or_bad_axis(r,y,yaw):
    p=pilot_for(straight());t,_=start_route(p)
    feed(p,2.012,0,0,t+.05,t+.05,vx=.04)
    for i in range(1,90):
        now=t+.05+i*.05
        out=feed(p,2.04-r,y,yaw,now,now)
        assert p.phase != PHASE_REAPPROACH
        if out.state==PilotState.FAILED:break
    assert out.state==PilotState.FAILED


def teach_record():
    events=[]
    for i in range(7):
        events.append(dict(kind='progress',at=100+i*.5,
            observation=dict(distance=.37685+(i%2)*.0001,lateral=.00361,
                             yaw_deg=6.5+(i%2)*.1,age=.03,stamp_str=str(i+1)),
            odom=dict(linear_m_s=0,angular_rad_s=0,age=.01)))
    return dict(run_id='fixture',operation_id='mission-fixture',finished_at=104,events=events)


def test_mechanical_teach_requires_operator_and_stable_multi_frame_evidence():
    record=teach_record()
    with pytest.raises(ValueError):teach_mechanical_target(record)
    proposal=teach_mechanical_target(record,mechanical_confirmed=True)
    assert proposal['target']==dict(target_distance=.377,target_lateral=.0036,target_yaw_deg=6.5,target_gap=0.)
    assert proposal['samples']==7
    for fault in ['moving','repeated_stamp','spread','short','stale']:
        bad=copy.deepcopy(record)
        if fault=='moving':bad['events'][-1]['odom']['linear_m_s']=.01
        if fault=='repeated_stamp':bad['events'][-2]['observation']['stamp_str']='7'
        if fault=='spread':bad['events'][-1]['observation']['distance']+=.03
        if fault=='short':bad['events']=bad['events'][-3:]
        if fault=='stale':bad['events'][-1]['observation']['age']=1
        with pytest.raises(ValueError):teach_mechanical_target(bad,mechanical_confirmed=True)


def test_commissioned_minimum_is_bounded_and_does_not_fake_arrival():
    c=validate_config({**DEFAULTS,'max_linear':.02,'min_linear':.02,
                       'final_max_linear':.02,'target_distance':.377,
                       'target_lateral':.0036,'target_yaw_deg':6.5,
                       'distance_tolerance':.005})
    phase,v,_=approach(c,.39,.0036,6.5)
    assert phase=='approaching' and v==.02
    assert approach(c,.377,.0036,6.5)==('settling',0,0)
    assert approach(c,.377,.0036,12)[0]=='alignment_required'
    with pytest.raises(ValueError):validate_config({**c,'final_max_linear':.005})
    run=DockingRun(c,0)
    for i in range(30):
        phase,v,w=run.step(dict(distance=.377,lateral=.0036,yaw_deg=6.5,age=0,stamp=i),i*.05)
        assert v==w==0
    assert phase=='docked'


def test_old_28_field_settings_get_only_legacy_minimum_default():
    old={k:v for k,v in DEFAULTS.items() if k!='min_linear'}
    migrated,changed=migrate_config(old)
    assert changed and migrated=={**old,'min_linear':.005}
