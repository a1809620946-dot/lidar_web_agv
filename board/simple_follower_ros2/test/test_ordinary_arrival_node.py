"""Report 44 at the station-node boundary: snapshot restore and start gates.

``station_demo`` imports ROS, so on a PC this file installs the smallest set of
stand-in modules that lets the class import (the same trick ``test_stop_path``
uses for its skip, but here the stub keeps the *pure* decision code testable
without a robot).  Only methods that do not touch a publisher, timer or service
are bound onto the fake node.

What is covered:

* a stored mission snapshot restores the report 44 point metadata losslessly;
* a tampered snapshot (yaw, order, permission) is rejected with a stable code;
* the new policy cannot start without an enabled on-site configuration, without
  the navigation_v3 driving controller, or with a docking mission kind;
* legacy missions keep starting exactly as before.
"""

import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest

try:
    from simple_follower_ros2 import station_demo
    STATION_AVAILABLE = True
except Exception:  # noqa: BLE001 - PC without ROS
    station_demo = None
    STATION_AVAILABLE = False


def _module(name, **attributes):
    module = types.ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    sys.modules[name] = module
    return module


def _install_ros_stubs():
    """Minimal import surface of station_demo; no behaviour is faked."""

    if STATION_AVAILABLE:
        return

    class _StandIn:
        def __init__(self, *args, **kwargs):
            pass

    class _Node(_StandIn):
        pass

    _module('rclpy')
    _module('rclpy.node', Node=_Node)
    _module('rclpy.executors', SingleThreadedExecutor=_StandIn)
    _module('rclpy.qos', DurabilityPolicy=_StandIn,
            QoSProfile=_StandIn, ReliabilityPolicy=_StandIn)
    _module('rclpy.duration', Duration=_StandIn)
    _module('rclpy.time', Time=_StandIn)
    _module('rclpy.action', ActionClient=_StandIn)
    _module('geometry_msgs')
    _module('geometry_msgs.msg', PoseWithCovarianceStamped=_StandIn,
            Twist=_StandIn)
    _module('nav2_msgs')
    _module('nav2_msgs.action', NavigateToPose=_StandIn)
    _module('nav2_msgs.srv', SaveMap=_StandIn)
    _module('nav_msgs')
    _module('nav_msgs.msg', Odometry=_StandIn)
    _module('tf2_msgs')
    _module('tf2_msgs.msg', TFMessage=_StandIn)
    _module('tf2_ros', Buffer=_StandIn)
    _module('visualization_msgs')
    _module('visualization_msgs.msg', Marker=_StandIn)
    _module('sensor_msgs')
    _module('sensor_msgs.msg', Imu=_StandIn, LaserScan=_StandIn)
    _module('std_msgs')
    _module('std_msgs.msg', Bool=_StandIn, String=_StandIn)
    _module('std_srvs')
    _module('std_srvs.srv', Trigger=_StandIn)


def _load_station():
    """Load ``station_demo`` through the shared harness stub set.

    Both this file and ``station_harness`` need the class importable on a PC
    without ROS.  Using one stub installer (the harness's, which is the richer
    one) makes the result independent of test order and lets the browser
    fixture build the *real* controller in the same process.
    """

    global station_demo, STATION_AVAILABLE
    if station_demo is not None and getattr(station_demo, 'Node', None) is not None:
        return station_demo
    from station_harness import load_station_module
    station_demo = load_station_module()
    STATION_AVAILABLE = True
    return station_demo


class FakeStore:
    def __init__(self, mission, graph=None):
        self.mission = mission
        self.graph = graph
        self.written = []
        self.released = []
        self.events = []

    def get_mission(self, mission_id):
        return self.mission

    def active_map(self):
        return {
            'id': self.mission['map_id'],
            'revision': self.mission['map_revision'],
        }

    def get_graph(self, map_id, revision):
        return self.graph

    def update_mission_state(self, mission_id, state, **fields):
        self.written.append(dict({'mission_id': mission_id, 'state': state},
                                 **fields))

    def release_activity(self, mission_id=None, reason=None):
        self.released.append((mission_id, reason))

    def add_event(self, level, kind, actor='system', operation_id=None,
                  payload=None):
        self.events.append((level, kind, payload))


class Harness:
    """Binds the real station-node decision methods onto a tiny fake node."""

    class _Goals:
        @staticmethod
        def invalidate():
            return None

    goal_generations = _Goals()

    def __init__(self, store):
        self._store = store
        self.pilot = None
        self.state = 'IDLE'
        self.estop_active = False
        self._stop_fault = False
        self.last_scan = object()
        self.last_scan_mono = time.monotonic()
        self.pending_start = None
        self.queued = []
        self.messages = []
        self.arrival_policy = None
        self.arrival_config = None
        self.route_hash = None
        self._ordinary_cfg = None
        self._ordinary_cfg_error = None
        self._ordinary_cfg_at = 0.0
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self._odom_mono = 0.0
        self.odom_stamp = 0.0
        self.pilot_mode = 'legacy'
        self.requested_pilot = None
        self.mission_id = None
        self.mission_kind = None
        self._last_start_refusal = None
        self._last_node_stop = None
        self._trace = None
        self._trace_failures = 0
        self._trace_last_error = None
        self._trace_last_warn = 0.0
        self.stations = {}
        self.route = None
        self.shadow = None
        self._last_shadow_summary = None

    @property
    def site_store(self):
        return self._store

    # -- the real methods under test ------------------------------------
    # Thin wrappers because ``station_demo`` is imported lazily in setUpClass
    # (it needs the ROS stubs first).
    def start_mission(self, mission_id):
        return station_demo.StationController.start_mission(self, mission_id)

    def _load_ordinary_config(self, force=False):
        return station_demo.StationController._load_ordinary_config(
            self, force)

    def ordinary_readiness(self):
        return station_demo.StationController.ordinary_readiness(self)

    def _arrival_start_refusal(self, route, mode, node_ids):
        return station_demo.StationController._arrival_start_refusal(
            self, route, mode, node_ids)

    def _motion_sample(self):
        return station_demo.StationController._motion_sample(self)

    def _start_route_data(self, route, source_label='路径点导航',
                          mission_id=None, mission_kind=None, node_ids=None,
                          route_hash=None):
        return station_demo.StationController._start_route_data(
            self, route, source_label=source_label, mission_id=mission_id,
            mission_kind=mission_kind, node_ids=node_ids,
            route_hash=route_hash)

    def _write_mission_state(self, mission_id, state, message='',
                             reason_code='', phase='', failure_phase='',
                             trigger_code='', stop_confirmed=None):
        return station_demo.StationController._write_mission_state(
            self, mission_id, state, message=message,
            reason_code=reason_code, phase=phase,
            failure_phase=failure_phase, trigger_code=trigger_code,
            stop_confirmed=stop_confirmed)

    def _reject_mission(self, mission_id, message, reason_code):
        return station_demo.StationController._reject_mission(
            self, mission_id, message, reason_code)

    def _pilot_v3_enabled(self):
        return station_demo.StationController._pilot_v3_enabled(self)

    # -- fake collaborators ---------------------------------------------
    def _web_teleop_claimed(self):
        return False

    def _queue_start(self, kind, route, mission_id=None, mission_kind=None,
                     node_ids=None, route_hash=None, **extra):
        self.queued.append({
            'kind': kind, 'route': route, 'mission_id': mission_id,
            'mission_kind': mission_kind, 'node_ids': node_ids,
            'route_hash': route_hash, **extra})
        return True

    def _reset_fine_tracking(self):
        return None

    def _route_station(self):
        station = {}
        if self.route is not None and self.route.station:
            station = dict(self.stations.get(self.route.station, {}))
        if self.route is not None and self.route.dock:
            station['dock'] = self.route.dock
        return station

    def effective_dock_distance(self, station):
        return 0.0

    def effective_dock_mode(self, station):
        return 'nav'

    def _info(self, message):
        self.messages.append(('info', message))

    def _warn(self, message):
        self.messages.append(('warn', message))

    def _error(self, message):
        self.messages.append(('error', message))


class _Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _load_station()

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.config_path = str(self.root / 'ordinary_stop.json')
        previous = os.environ.get('STATION_ORDINARY_STOP_CONFIG')
        os.environ['STATION_ORDINARY_STOP_CONFIG'] = self.config_path
        self.addCleanup(self._restore_env, previous)
        from simple_follower_ros2.ordinary_arrival import config_from_dict
        from simple_follower_ros2.topology import (
            Edge, GraphSnapshot, Node, compile_route)
        self.config_from_dict = config_from_dict
        self.compile_route = compile_route
        self.map_id = 'warehouse'
        self.graph = GraphSnapshot(
            self.map_id, 1, 1,
            (Node('a', x=0.0, y=0.0), Node('b', x=2.0, y=0.0),
             Node('c', x=2.0, y=2.0)),
            (Edge('ab', 'a', 'b'), Edge('bc', 'b', 'c'),
             Edge('cb', 'c', 'b'), Edge('ba', 'b', 'a')),
        )

    def _restore_env(self, previous):
        if previous is None:
            os.environ.pop('STATION_ORDINARY_STOP_CONFIG', None)
        else:
            os.environ['STATION_ORDINARY_STOP_CONFIG'] = previous

    def write_config(self, **overrides):
        data = {
            'schema_version': 1, 'enabled': True, 'config_id': 'site-1',
            'map_id': self.map_id, 'map_revision': 1, 'graph_revision': 1,
            'robot_geometry_hash': 'geom-1',
            'clearance_evidence_id': 'clear-1',
            'ordinary_node_ids': ['a', 'b', 'c'],
            'spin_node_ids': ['a', 'b', 'c'],
            'robot_radius_m': 0.30, 'clearance_margin_m': 0.05,
        }
        data.update(overrides)
        with open(self.config_path, 'w', encoding='utf-8') as handle:
            json.dump(data, handle)
        return self.config_from_dict(data)

    def compiled(self):
        return self.compile_route(
            self.graph, 'a', 'c', self.map_id, 1,
            pilot_version='navigation_v3',
            arrival_policy='incoming_heading_v1',
            ordinary_config=self.write_config())

    def mission(self, payload, kind='NAV_ONLY'):
        return {
            'id': 'mission-test',
            'state': 'ACCEPTED',
            'kind': kind,
            'map_id': self.map_id,
            'map_revision': 1,
            'graph_revision': 1,
            'goal_node': 'c',
            'node_ids': list(payload['node_ids']),
            'route': payload,
            'route_hash': payload['route_hash'],
        }


class MissionSnapshotTest(_Base):
    def test_valid_snapshot_restores_metadata_and_queues(self):
        compiled = self.compiled()
        payload = compiled.to_payload()
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertTrue(node.start_mission('mission-test'))
        self.assertEqual(store.written, [])
        self.assertEqual(len(node.queued), 1)
        queued = node.queued[0]
        self.assertEqual(queued['node_ids'], ('a', 'b', 'c'))
        self.assertEqual(queued['route_hash'], compiled.route_hash)
        restored = queued['route']
        self.assertEqual(restored.points[1].node_id, 'b')
        self.assertEqual(restored.points[1].stop_role, 'ordinary_stop')
        self.assertAlmostEqual(restored.points[2].yaw, math.pi / 2, places=9)
        self.assertEqual(restored.arrival_policy, 'incoming_heading_v1')

    def _tampered(self, compiled, mutate):
        """Change the payload and re-seal its hash.

        The hash check alone already rejects a hand-edited snapshot; re-sealing
        simulates a snapshot that is *self-consistent* but wrong (a buggy or
        older compiler), which is what the field-level checks exist for.
        """

        from simple_follower_ros2.topology import hash_route_payload
        payload = json.loads(json.dumps(compiled.to_payload()))
        mutate(payload)
        payload['route_hash'] = hash_route_payload(payload)
        return payload

    def test_tampered_heading_is_rejected(self):
        compiled = self.compiled()

        def mutate(payload):
            payload['points'][1]['yaw'] = 0.4

        payload = self._tampered(compiled, mutate)
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(node.queued, [])
        self.assertEqual(store.written[-1]['state'], 'FAILED')
        self.assertEqual(store.written[-1]['reason_code'],
                         'ORDINARY_STOP_CONFIG_INVALID')

    def test_missing_permission_field_is_rejected(self):
        compiled = self.compiled()

        def mutate(payload):
            payload['points'][1]['spin_allowed'] = False

        payload = self._tampered(compiled, mutate)
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(store.written[-1]['reason_code'],
                         'NODE_TURN_NOT_ALLOWED')

    def test_hand_edited_snapshot_is_rejected_by_its_hash(self):
        compiled = self.compiled()
        payload = json.loads(json.dumps(compiled.to_payload()))
        payload['points'][1]['yaw'] = 0.4
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(node.queued, [])
        self.assertEqual(store.written[-1]['reason_code'],
                         'MISSION_SNAPSHOT_INVALID')

    def test_configuration_changed_after_planning_is_rejected(self):
        compiled = self.compiled()
        payload = compiled.to_payload()
        self.write_config(config_id='site-2')
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(store.written[-1]['reason_code'],
                         'ORDINARY_STOP_CONFIG_STALE')

    def test_unknown_policy_is_rejected_with_a_stable_code(self):
        compiled = self.compiled()
        payload = json.loads(json.dumps(compiled.to_payload()))
        payload['arrival_policy'] = 'incoming_heading_v9'
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(store.written[-1]['reason_code'],
                         'ARRIVAL_POLICY_UNSUPPORTED')

    def test_docking_kind_is_rejected(self):
        compiled = self.compiled()
        payload = compiled.to_payload()
        store = FakeStore(self.mission(payload, kind='NAV_DOCK'), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(store.written[-1]['reason_code'],
                         'ARRIVAL_POLICY_UNSUPPORTED')

    def test_missing_configuration_is_rejected(self):
        compiled = self.compiled()
        payload = compiled.to_payload()
        os.environ.pop('STATION_ORDINARY_STOP_CONFIG', None)
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertFalse(node.start_mission('mission-test'))
        self.assertEqual(store.written[-1]['reason_code'],
                         'ORDINARY_STOP_CONFIG_INVALID')

    def test_legacy_mission_still_starts(self):
        legacy = self.compile_route(self.graph, 'a', 'c', self.map_id, 1)
        payload = legacy.to_payload()
        store = FakeStore(self.mission(payload), self.graph)
        node = Harness(store)
        self.assertTrue(node.start_mission('mission-test'))
        self.assertEqual(len(node.queued), 1)
        self.assertIsNone(node.queued[0]['route'].arrival_policy)


class StartRouteGateTest(_Base):
    def _route(self):
        compiled = self.compiled()
        from simple_follower_ros2.waypoint_pilot import (
            route_data_from_payload)
        return route_data_from_payload(
            compiled.to_payload(), name='mission-test', station='c')

    def _with_route(self, version):
        from simple_follower_ros2.waypoint_pilot import RouteData
        route = self._route()
        return RouteData(
            name=route.name, points=route.points, station=route.station,
            dock=route.dock, dock_distance=route.dock_distance,
            pilot_version=version, arrival_policy=route.arrival_policy,
            arrival_config=route.arrival_config)

    def test_policy_without_the_board_switch_is_refused(self):
        route = self._route()
        node = Harness(FakeStore({}))
        previous = os.environ.pop('STATION_PILOT_V3_ENABLE', None)
        try:
            self.assertFalse(node._start_route_data(
                route, node_ids=('a', 'b', 'c')))
        finally:
            if previous is not None:
                os.environ['STATION_PILOT_V3_ENABLE'] = previous
        self.assertEqual(node._last_start_refusal[1], 'PILOT_V3_DISABLED')
        self.assertIsNone(node.pilot)

    def test_policy_is_only_driven_by_navigation_v3(self):
        os.environ['STATION_PILOT_V3_ENABLE'] = '1'
        self.addCleanup(os.environ.pop, 'STATION_PILOT_V3_ENABLE', None)
        for version in (None, 'legacy', 'navigation_v3_shadow'):
            node = Harness(FakeStore({}))
            self.assertFalse(
                node._start_route_data(self._with_route(version),
                                       node_ids=('a', 'b', 'c')),
                version)
            self.assertEqual(node._last_start_refusal[1],
                             'ARRIVAL_POLICY_UNSUPPORTED', version)

    def test_policy_route_without_node_order_is_refused(self):
        route = self._route()
        node = Harness(FakeStore({}))
        os.environ['STATION_PILOT_V3_ENABLE'] = '1'
        self.addCleanup(os.environ.pop, 'STATION_PILOT_V3_ENABLE', None)
        self.assertFalse(node._start_route_data(route))
        self.assertEqual(node._last_start_refusal[1],
                         'ARRIVAL_POLICY_UNSUPPORTED')

    def test_enabled_policy_builds_the_ordinary_pilot(self):
        route = self._route()
        node = Harness(FakeStore({}))
        os.environ['STATION_PILOT_V3_ENABLE'] = '1'
        self.addCleanup(os.environ.pop, 'STATION_PILOT_V3_ENABLE', None)
        self.assertTrue(node._start_route_data(
            route, mission_id='mission-test', mission_kind='NAV_ONLY',
            node_ids=('a', 'b', 'c'), route_hash='h'))
        from simple_follower_ros2.navigation_pilot import OrdinaryArrivalPilot
        self.assertIsInstance(node.pilot, OrdinaryArrivalPilot)
        self.assertEqual(node.arrival_policy, 'incoming_heading_v1')
        self.assertEqual(node.route_hash, 'h')
        self.assertEqual(node.pilot_mode, 'navigation_v3')
        snapshot = node.pilot.snapshot()
        self.assertEqual(snapshot['arrival_phase'], 'START_ANCHOR_CHECK')

    def test_motion_sample_uses_odom_fields(self):
        node = Harness(FakeStore({}))
        node._odom_vx = 0.02
        node._odom_vy = -0.01
        node._odom_wz = 0.03
        node._odom_mono = 123.5
        node.odom_stamp = 45.5
        sample = node._motion_sample()
        self.assertAlmostEqual(sample.vx, 0.02)
        self.assertAlmostEqual(sample.vy, -0.01)
        self.assertAlmostEqual(sample.wz, 0.03)
        self.assertAlmostEqual(sample.source_stamp, 45.5)
        self.assertAlmostEqual(sample.received_mono, 123.5)


if __name__ == '__main__':
    unittest.main()
