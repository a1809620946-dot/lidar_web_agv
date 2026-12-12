import time
from dataclasses import replace
import pytest

from simple_follower_ros2.topology import hash_route_payload, compile_route
import test_site_service as fixtures
from test_dock_mission_chain import DockStack, DOCK_X, TARGET_Z


@pytest.mark.parametrize('origin', [(1.,1.),(4.,1.),(7.,1.),(7.,1.17)])
def test_external_preview_freezes_one_dock(origin):
    f=fixtures.DockBindingServiceTest()
    f.setUp()
    try:
        g=f.bind()['graph']
        req=dict(kind='NAV_DOCK',external_plc=True,auto_entry=True,goal_node='c',
                 map_id=g.map_id,map_revision=g.map_revision,graph_revision=g.graph_revision,
                 execution_profile='legacy_v1')
        def fresh():
            now=time.monotonic()
            f.shared_status.update(dict(mode='TOPOLOGY',pose_required=False,pose_confirmed=True,
                tf_fresh=True,scan_fresh=True,base_fresh=True,status_mono=now,
                tf={'map_pose':[*origin,0.],'pose_query_mono':now}))
        fresh()
        p=f.service.plan_route(req)
        assert p['safe'] and p['preview_dock_hash'] and p['route']['topology_entry']['external_plc']
        fresh()
        row=f.service.create_mission(dict(req,origin=list(origin),start_node=p['route']['start_node'],
                request_id='owned',preview_dock_hash=p['preview_dock_hash'],preview_route_hash=p['preview_route_hash']))
        assert row['dock_snapshot']['node_id']=='c'
    finally:
        f.doCleanups()


@pytest.mark.parametrize('action, sensor, at_dock', [('backward',6,False),('forward',5,True)])
def test_single_owned_mission_docks_waits_for_one_di_and_returns(tmp_path,action,sensor,at_dock):
    origin=(DOCK_X if at_dock else 0.,0.)
    stack=DockStack(tmp_path, start_pose=(*origin,0.), forward_strategy='line_v2',
                    docking_overrides={'max_duration':120., 'v2_return_speed':.20})
    try:
        ctl=stack.harness.controller
        # The fixture has no ROS TF buffer. Supply the time-aligned planar TF boundary.
        def fused(at=None):
            h=stack.harness
            return dict(valid=True,x=h.plant.x,y=h.plant.y,yaw=h.plant.yaw,source_stamp=h.pose_stamp,
                        stamp=h.pose_stamp,source='tf:odom_combined',age=0.)
        stack.runtime.line_pose_sample=fused
        lookup=ctl._lookup_pose
        def lookup_with_stamp(*args,**kwargs):
            ctl._map_tf_stamp=stack.harness.clock.now()
            return lookup(*args,**kwargs)
        ctl._lookup_pose=lookup_with_stamp
        ctl.configure_conveyor(lambda *_:None)
        levels={5:0,6:0}
        ctl._open_plc_sensors=lambda external: setattr(ctl,'_plc_read',lambda ch:(str(levels[ch.channel]),''))
        anchor = 'c' if at_dock else 'a'
        compiled=compile_route(stack.graph,'a','c',stack.map['id'],stack.map['revision'])
        if at_dock:
            compiled=replace(compiled,start_node='c',node_ids=('c',),edge_ids=(),
                             points=(compiled.points[-1],),total_length=0.)
        entry=dict(external_plc=True,mode='node',points=[list(origin),list(origin)],length=0.,
                   requested_profile='legacy_v1')
        compiled=replace(compiled,topology_entry=entry)
        compiled=replace(compiled,route_hash=hash_route_payload(compiled.to_payload()))
        stack.store.claim_activity('mission','ext','session',1)
        row=stack.store.create_mission(compiled,kind='NAV_DOCK',request_id='ext',dock_snapshot=stack.snapshot)
        stack.store.retarget_activity('ext',row['id'])
        stack.marker_x=DOCK_X+TARGET_Z+.42
        stack.step()
        assert ctl.start_mission(row['id']),stack.store.get_mission(row['id'])['reason_message']
        def parked():
            return ctl.state=='CONVEYOR_TASK' or stack.store.get_mission(row['id'])['state']=='FAILED'
        assert stack.run_until(parked)
        assert ctl.state=='CONVEYOR_TASK',stack.store.get_mission(row['id'])['reason_message']
        stack.run_until(lambda:False,max_seconds=1.)
        levels[11-sensor]=1
        ctl._external_transfer_command(row['id']+':'+action)
        assert ctl._plc_handoff['external']['phase']=='RUNNING'
        stack.run_until(lambda:False,max_seconds=.5)
        assert ctl.conveyor_outputs.states[7 if sensor==5 else 6]
        levels[sensor]=1
        stack.step()
        assert ctl._plc_handoff['external']['phase']=='SENSOR_STOPPED'
        assert not any(ctl.conveyor_outputs.states[n] for n in (6,7))
        ctl._external_transfer_command(row['id']+':return')
        assert stack.run_until_settled()
        final=stack.store.get_mission(row['id'])
        assert (final['state'],final['phase'],final['stop_confirmed'])==('SUCCEEDED','AT_DOCK',1),final['reason_message']
    finally:
        stack.close()
