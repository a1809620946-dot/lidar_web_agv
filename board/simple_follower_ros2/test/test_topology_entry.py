import math
import time

import pytest

from simple_follower_ros2.map_data import OccupancyGrid
from simple_follower_ros2.topology import Edge, GraphSnapshot, Node, TopologyError
from simple_follower_ros2.topology_entry import entry_paths
from simple_follower_ros2.web_backend.site_service import ApiError
import test_site_service as fixtures


def graph(edges, disabled=()):
    nodes = tuple(Node(k, x=x, y=y, enabled=k not in disabled) for k,x,y in
                  [('a',1.,2.),('b',4.,2.),('c',6.,2.),('d',4.,5.)])
    return GraphSnapshot('test', 1, 1, nodes, tuple(Edge(a+b,a,b) for a,b in edges))


def grid(blocked=()):
    return OccupancyGrid(80,60,.1,0.,0.,0.,tuple(100 if (c,r) in blocked else 0
                        for r in range(60) for c in range(80)))


@pytest.mark.parametrize('position,target,edges,anchor,mode', [
    ((1.,2.),'c',['ab','bc'],'a','node'),
    ((1.4,2.),'c',['ab','bc'],'b','edge'),
    ((1.4,2.),'c',['ab','ba','bc'],'a','edge'),
    ((3.5,4.7),'c',['ab','bc','db'],'d','off_graph'),
    ((4.1,5.),'c',['ab','bc'],'b','off_graph'),
    ((6.,2.),'c',['ab','bc'],'c','node'),
])
def test_select_entry(position,target,edges,anchor,mode):
    key,path,onward = next(entry_paths(graph(edges), grid(), position, target,.2))
    assert (key,path['mode'],onward[0],onward[-1]) == (anchor,mode,anchor,target)


def test_one_way_or_disabled_intermediate_cannot_be_skipped():
    assert not list(entry_paths(graph(['ab','bc']), grid(), (3.,2.),'a',.2))
    assert not list(entry_paths(graph(['ab','bc'], disabled=['b']),grid(),(1.,2.),'c',.2))
    with pytest.raises(TopologyError):
        list(entry_paths(graph(['ab'],disabled=['b']),grid(),(1.,2.),'b',.2))


def test_access_detours_around_wall():
    g = grid({(37,r) for r in range(15,54)})
    _,path,_ = next(entry_paths(graph(['bc']), g, (3.2,3.8),'c',.2))
    pts = path['points']
    assert len(pts)>2
    assert all(g.segment_clear(a,b,.2) for a,b in zip(pts,pts[1:]))
    assert not list(entry_paths(graph(['bc']),grid({(37,r) for r in range(60)}),
                                (3.2,3.8),'c',.2))


def test_off_graph_can_use_farther_entry_if_nearest_is_behind_wall():
    # b is closest but on the other side of a wall. d and c remain connected.
    g = GraphSnapshot('map', 1, 1, (
        Node('b', x=3.9,y=3.), Node('d',x=2.7,y=4.3), Node('c',x=2.7,y=5.3)),
        (Edge('dc','d','c'), Edge('bc','b','c')))
    # The wall cuts b's directed route, so it is ineligible.
    k, path, suffix = next(entry_paths(g,grid({(36,r) for r in range(60)}),
                                       (3.3,3.),'c',.10))
    assert (k,path['mode'],suffix) == ('d','off_graph',['d','c'])


@pytest.fixture
def site():
    f = fixtures.SiteServiceTest()
    f.setUp()
    f.enable_topology()
    try:
        yield f
    finally:
        f.doCleanups()


def preview(f, origin, goal='b'):
    f.shared_status.update(dict(tf_fresh=True, scan_fresh=True, base_fresh=True,
        tf={'map_pose': [*origin, 0.], 'pose_query_mono': time.monotonic()}))
    req = dict(kind='NAV_ONLY', auto_entry=True, execution_profile='legacy_v1',
               map_id=f.saved.map_id,map_revision=f.saved.map_revision,
               graph_revision=f.saved.graph_revision,goal_node=goal)
    plan = f.service.plan_route(req)
    f.shared_status.update(dict(status_mono=time.monotonic(),
        tf={'map_pose': [*origin, 0.], 'pose_query_mono': time.monotonic()}))
    return dict(req, preview_route_hash=plan['preview_route_hash'], origin=list(origin),
                start_node=plan['route']['start_node'],request_id='auto-demo')


@pytest.mark.parametrize('origin', [(1.,2.),(2.,1.),(4.,1.)])
def test_preview_creation_and_retry(site,origin):
    req = preview(site,origin)
    mission = site.service.create_mission(req)
    assert mission['id'] == site.service.create_mission(req)['id']
    assert site.command_bus.pending() == 1
    assert mission['route']['topology_entry']['points'][0] == list(origin)
    assert mission['kind'] == 'NAV_ONLY' and mission['goal_node'] == 'b'


def test_browser_integer_origin_keeps_preview_hash(site):
    req = preview(site, (2.0, 1.0))
    req['origin'] = [2, 1]
    row = site.service.create_mission(req)
    assert row['route_hash'] == req['preview_route_hash']
    with pytest.raises(ApiError):
        site.service.create_mission(dict(req, auto_entry=False))


def test_preview_stale_or_tampered(site):
    req = preview(site,(1.,2.))
    for change in ({'origin':[2.,2.]},{'preview_route_hash':'stale'},{'graph_revision':7},
                   {'kind':'NAV_DOCK'},{'robot_radius':0}):
        with pytest.raises(ApiError):
            site.service.create_mission(dict(req, **change))
    site.shared_status.update({'scan_fresh':False})
    with pytest.raises(ApiError):
        site.service.create_mission(req)
    assert site.command_bus.pending() == 0


@pytest.mark.parametrize('origin,cancel', [((1.,2.),False),((2.,1.),False),((4.,1.),False),
                                          ((1.,2.),True)])
def test_simulated_mission_to_terminal(site,origin,cancel):
    from station_harness import StationHarness
    req = preview(site,origin)
    mission = site.service.create_mission(req)
    harness = StationHarness(site.store, site.root/'unused.json', station_names=('a','b'),
                             start_pose=(*origin,0.))
    try:
        harness.configure(site.command_bus)
        if cancel:
            assert harness.run_until(lambda: harness.controller.state == 'COARSE')
            harness.controller.cancel_current_task(mission['id'])
        assert harness.run_until_settled(max_seconds=240)
        row = site.store.get_mission(mission['id'])
        assert row['state'] == ('CANCELED' if cancel else 'SUCCEEDED'), row['reason_message']
        assert row['stop_confirmed']
        if not cancel:
            assert math.hypot(harness.plant.x-4.,harness.plant.y-1.) < .10
        if origin == (4.,1.):
            assert all(v == 0 and w == 0 for _,v,w in harness.commands)
    finally:
        harness.shutdown()


@pytest.mark.parametrize('action', ['cancel','estop'])
def test_interrupt_during_handoff_drops_onward_route(site, action):
    from station_harness import StationHarness
    origin = (1., 2.)
    mission = site.service.create_mission(preview(site, origin))
    h = StationHarness(site.store, site.root/'unused.json', station_names=('a','b'),
                       start_pose=(*origin, 0.))
    try:
        h.configure(site.command_bus)
        assert h.run_until(lambda: (h.controller._stop or {}).get('phase') == 'TOPOLOGY_ENTRY')
        if action == 'cancel':
            assert h.controller.cancel_current_task(mission['id'])
        else:
            h.controller.emergency_stop()
        assert h.run_until_settled()
        row = site.store.get_mission(mission['id'])
        assert row['state'] == ('CANCELED' if action == 'cancel' else 'FAILED')
        assert h.controller.pending_start is None and h.controller.mission_id is None
        assert math.hypot(h.plant.x - 1., h.plant.y - 1.) < .06
    finally:
        h.shutdown()
