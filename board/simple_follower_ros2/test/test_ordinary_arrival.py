"""Report 44: ordinary-node incoming-heading stop policy.

Covers the layers of the plan section 10 matrix that are pure Python:

* route semantics (incoming heading, direction reversal, start anchor);
* the frozen permission snapshot and its hash (old hash stays, new hash is
  sensitive to every protected field);
* ``MotionSample`` / ``StopWindow``: "commanded zero" is not "stopped";
* the per-node state machine (start anchor, brake, bounded correction,
  stable verification, HOLD revocation, budgets);
* plan/create acceptance and rejection (same policy/hash, preview freshness,
  controller/kind combinations, configuration failures).

A kinematic plant with actuator lag is used instead of mirroring the controller
formulas, so the closed-loop assertions mean something.  No ROS is imported.
"""

import math
import tempfile
import unittest
from dataclasses import replace

from simple_follower_ros2.navigation_pilot import (
    FAIL_ROUTE,
    OrdinaryArrivalPilot,
    V3Limits,
)
from simple_follower_ros2.ordinary_arrival import (
    ARRIVAL_POLICIES,
    FAIL_DRIFT,
    FAIL_FEEDBACK_STALE,
    FAIL_FIXED_YAW_CONFLICT,
    FAIL_INTERRUPTED,
    FAIL_POSE_STALE,
    FAIL_START_ANCHOR,
    FAIL_STOP_NOT_CONFIRMED,
    FAIL_TIMEOUT,
    FAIL_TURN_NOT_ALLOWED,
    FAIL_YAW_LIMIT,
    FAIL_YAW_UNCONFIRMED,
    FAIL_CONFIG_INVALID,
    FAIL_CONFIG_STALE,
    FAIL_POLICY_UNSUPPORTED,
    POLICY_INCOMING_HEADING_V1,
    ROLE_ORDINARY_STOP,
    ROLE_START_ANCHOR,
    YAW_SOURCE_INCOMING,
    YAW_SOURCE_NONE,
    MotionSample,
    OrdinaryStopError,
    OrdinaryStopParams,
    StopWindow,
    config_from_dict,
    incoming_yaw,
    load_config,
    normalize_arrival_policy,
    validate_route,
    validate_snapshot,
)
from simple_follower_ros2.topology import (
    Edge,
    GraphSnapshot,
    Node,
    TopologyError,
    compile_route,
    hash_route_payload,
)
from simple_follower_ros2.waypoint_pilot import (
    PilotState,
    Pose2D,
    Waypoint,
    route_data_from_payload,
)


def make_config(**overrides):
    data = {
        'schema_version': 1,
        'enabled': True,
        'config_id': 'site-1',
        'map_id': 'm',
        'map_revision': 1,
        'graph_revision': 1,
        'robot_geometry_hash': 'geom-1',
        'clearance_evidence_id': 'clear-1',
        'ordinary_node_ids': ['a', 'b', 'c'],
        'spin_node_ids': ['a', 'b', 'c'],
        'robot_radius_m': 0.30,
        'clearance_margin_m': 0.10,
    }
    data.update(overrides)
    return config_from_dict(data)


def make_graph(nodes=None, edges=None):
    nodes = nodes or (
        Node('a', x=0.0, y=0.0),
        Node('b', x=2.0, y=0.0),
        Node('c', x=2.0, y=2.0),
    )
    edges = edges or (
        Edge('ab', 'a', 'b'), Edge('bc', 'b', 'c'),
        Edge('cb', 'c', 'b'), Edge('ba', 'b', 'a'),
    )
    return GraphSnapshot('m', 1, 1, nodes, edges)


def compiled_route(start='a', goal='c', config=None):
    return compile_route(
        make_graph(), start, goal, 'm', 1,
        pilot_version='navigation_v3',
        arrival_policy=POLICY_INCOMING_HEADING_V1,
        ordinary_config=config or make_config())


def ordinary_points():
    """Points as the compiler freezes them for a(0,0) -> b(2,0) -> c(2,2)."""

    return compiled_route().points


def pilot_at_node(points, node_index, yaw_deg=0.0, params=None,
                  pose=None):
    """Put a pilot into DRIVE on a segment that is about to stop.

    The pose is placed *inside* the stop band on purpose: the assertions are
    about the stop contract, not about the pursuit.
    """

    pilot = OrdinaryArrivalPilot(points, arrival_config={'config_hash': 'x'},
                                 params=params)
    target = points[node_index]
    previous = points[node_index - 1]
    if pose is None:
        pose = Pose2D(target.x - 0.01, target.y, math.radians(yaw_deg))
    pilot.index = node_index
    pilot._begin_align(0.0)
    pilot._begin_drive(previous, 0.0)
    pilot.state = PilotState.DRIVE
    pilot.arrival_phase = 'DRIVE'
    return pilot, pose


class FakeClock:
    """Deterministic monotonic time with a fixed 50 ms control period."""

    def __init__(self, start=1.0, dt=0.05):
        self.now = start
        self.dt = dt

    def tick(self):
        self.now += self.dt
        return self.now


class MotionFeed:
    """Odom source stamps that advance by ``dt`` with each call."""

    def __init__(self, now=1.0, dt=0.05, source=100.0):
        self.now = now
        self.dt = dt
        self.source = source

    def sample(self, vx=0.0, vy=0.0, wz=0.0, advance=True, age=0.0):
        if advance:
            self.source += self.dt
        return MotionSample(vx, vy, wz, self.source, self.now - age)


# ----------------------------------------------------------------------
# configuration
# ----------------------------------------------------------------------
class PolicyTest(unittest.TestCase):
    def test_known_policy_and_empty_legacy_values(self):
        self.assertIsNone(normalize_arrival_policy(None))
        self.assertIsNone(normalize_arrival_policy(''))
        self.assertIsNone(normalize_arrival_policy('   '))
        for value in ARRIVAL_POLICIES:
            self.assertEqual(normalize_arrival_policy(value), value)
            self.assertEqual(normalize_arrival_policy(value.upper()), value)

    def test_unknown_policy_is_refused_not_downgraded(self):
        # Plan 50 promotes incoming_heading_v2 to a real policy; a *different*
        # unknown value must still be refused rather than downgraded to V1.
        self.assertEqual(
            normalize_arrival_policy('incoming_heading_v2'),
            'incoming_heading_v2')
        with self.assertRaises(OrdinaryStopError) as caught:
            normalize_arrival_policy('incoming_heading_v9')
        self.assertEqual(caught.exception.code, FAIL_POLICY_UNSUPPORTED)
        with self.assertRaises(OrdinaryStopError):
            normalize_arrival_policy(42)


class ConfigTest(unittest.TestCase):
    def _write(self, payload, directory, name='ordinary.json'):
        path = f'{directory}/{name}'
        import json
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(payload, handle)
        return path

    def test_unset_or_missing_path_means_not_configured(self):
        self.assertIsNone(load_config(path='', environ={}))
        with tempfile.TemporaryDirectory() as directory:
            self.assertIsNone(load_config(
                path=f'{directory}/absent.json', environ={}))

    def test_malformed_file_is_an_error_not_a_downgrade(self):
        with tempfile.TemporaryDirectory() as directory:
            path = f'{directory}/bad.json'
            with open(path, 'w', encoding='utf-8') as handle:
                handle.write('{not json')
            with self.assertRaises(OrdinaryStopError) as caught:
                load_config(path=path)
            self.assertEqual(caught.exception.code, FAIL_CONFIG_INVALID)

    def test_relative_path_is_refused(self):
        with self.assertRaises(OrdinaryStopError) as caught:
            load_config(path='config/ordinary_stop.json', environ={})
        self.assertEqual(caught.exception.code, FAIL_CONFIG_INVALID)

    def test_unknown_field_and_bad_schema_are_refused(self):
        with self.assertRaises(OrdinaryStopError):
            config_from_dict(dict({
                'schema_version': 1, 'enabled': False, 'config_id': 'c',
                'map_id': 'm', 'map_revision': 1, 'graph_revision': 1,
                'robot_geometry_hash': 'g', 'clearance_evidence_id': 'c',
                'ordinary_node_ids': [], 'spin_node_ids': [],
                'surprise': 1}))
        with self.assertRaises(OrdinaryStopError):
            config_from_dict({'schema_version': 2})

    def test_enabled_config_requires_geometry_and_lists(self):
        ready = make_config()
        self.assertEqual(ready.ready(), (True, '', ''))
        no_radius = make_config(robot_radius_m=None)
        self.assertFalse(no_radius.ready()[0])
        self.assertEqual(no_radius.ready()[1], FAIL_CONFIG_INVALID)
        empty = make_config(ordinary_node_ids=[], spin_node_ids=[])
        self.assertFalse(empty.ready()[0])
        disabled = make_config(enabled=False)
        self.assertFalse(disabled.ready()[0])
        self.assertFalse(disabled.readiness()['ready'])

    def test_ordinary_node_without_spin_permission_is_refused(self):
        with self.assertRaises(OrdinaryStopError) as caught:
            make_config(ordinary_node_ids=['a', 'b'], spin_node_ids=['a'])
        self.assertEqual(caught.exception.code, FAIL_CONFIG_INVALID)

    def test_config_hash_is_stable_and_sensitive(self):
        base = make_config()
        self.assertEqual(base.config_hash(), make_config().config_hash())
        self.assertNotEqual(base.config_hash(),
                            make_config(config_id='site-2').config_hash())
        self.assertNotEqual(base.config_hash(),
                            make_config(map_revision=2).config_hash())
        self.assertNotEqual(base.config_hash(),
                            make_config(robot_radius_m=0.31).config_hash())
        self.assertNotEqual(base.config_hash(),
                            make_config(enabled=False).config_hash())

    def test_motion_parameter_changes_change_the_hash(self):
        # The motion parameters are the module's single definition and are
        # part of the snapshot hash: editing one invalidates old snapshots.
        base = make_config()
        changed = replace(
            base, params=OrdinaryStopParams(stop_yaw_rad=math.radians(1.5)))
        self.assertNotEqual(base.config_hash(), changed.config_hash())
        self.assertEqual(base.to_snapshot()['params'],
                         OrdinaryStopParams().to_dict())
        self.assertNotEqual(base.to_snapshot()['params'],
                            changed.to_snapshot()['params'])
        self.assertEqual(OrdinaryStopParams().to_dict(),
                         OrdinaryStopParams().to_dict())


# ----------------------------------------------------------------------
# stop feedback
# ----------------------------------------------------------------------
class StopWindowTest(unittest.TestCase):
    def setUp(self):
        self.params = OrdinaryStopParams()
        self.window = StopWindow(0.5, self.params, min_pose_stamps=0,
                                 min_odom_stamps=5)
        self.feed = MotionFeed()

    def test_zero_command_without_feedback_is_not_stillness(self):
        result = self.window.update(1.0, 1.0, None)
        self.assertFalse(result['ok'])
        self.assertEqual(result['reason'], FAIL_FEEDBACK_STALE)

    def test_nan_and_infinite_feedback_are_refused(self):
        result = self.window.update(1.0, 1.0, MotionSample(
            float('nan'), 0.0, 0.0, 1.0, 1.0))
        self.assertEqual(result['reason'], FAIL_FEEDBACK_STALE)

    def test_reception_age_is_bounded(self):
        motion = MotionSample(0.0, 0.0, 0.0, 100.0, 1.0)
        result = self.window.update(1.5 + 0.01, 1.0, motion)
        self.assertEqual(result['reason'], FAIL_FEEDBACK_STALE)

    def test_frozen_source_stamp_stops_advancing(self):
        now = 1.0
        motion = MotionSample(0.0, 0.0, 0.0, 100.0, now)
        first = self.window.update(now, now, motion)
        self.assertFalse(first['ok'])
        # Same stamp repeated: never counts, and after 0.5 s it is stale.
        for _ in range(4):
            now += 0.05
            self.window.update(now, now, MotionSample(
                0.0, 0.0, 0.0, 100.0, now))
        now += 0.5
        result = self.window.update(now, now, MotionSample(
            0.0, 0.0, 0.0, 100.0, now))
        self.assertEqual(result['reason'], FAIL_FEEDBACK_STALE)

    def test_regressing_source_stamp_is_refused(self):
        self.window.update(1.0, 1.0, MotionSample(0.0, 0.0, 0.0, 100.0, 1.0))
        result = self.window.update(
            1.05, 1.05, MotionSample(0.0, 0.0, 0.0, 99.0, 1.05))
        self.assertEqual(result['reason'], FAIL_FEEDBACK_STALE)

    def test_frozen_pose_stamp_is_reported_separately(self):
        now = 1.0
        for _ in range(30):
            now += 0.05
            sampler = MotionSample(0.0, 0.0, 0.0, now, now)
            result = self.window.update(now, 7.0, sampler)
            if result['reason']:
                break
        self.assertEqual(result['reason'], FAIL_POSE_STALE)

    def test_moving_feedback_clears_the_window(self):
        now = 1.0
        for _ in range(12):
            now += 0.05
            result = self.window.update(
                now, now, MotionSample(0.0, 0.0, 0.0, now, now))
        self.assertTrue(result['ok'], result)
        now += 0.05
        moved = self.window.update(
            now, now, MotionSample(0.02, 0.0, 0.0, now, now))
        self.assertFalse(moved['quiet'])
        self.assertEqual(moved['held_s'], 0.0)
        self.assertFalse(moved['ok'])
        # ... and the next still sample starts a brand new window.
        now += 0.05
        restarted = self.window.update(
            now, now, MotionSample(0.0, 0.0, 0.0, now, now))
        self.assertFalse(restarted['ok'])
        self.assertLess(restarted['held_s'], 0.1)

    def test_window_needs_duration_and_five_distinct_stamps(self):
        now = 1.0
        motion = MotionSample(0.0, 0.0, 0.0, 1.0, 1.0)
        for index in range(12):
            now += 0.05
            motion = MotionSample(0.0, 0.0, 0.0, 100.0 + index, now)
            result = self.window.update(now, 50.0 + index, motion)
        self.assertTrue(result['ok'])
        self.assertGreaterEqual(result['odom_stamps'], 5)

    def test_same_odom_stamp_cannot_satisfy_the_count(self):
        window = StopWindow(0.5, self.params, min_pose_stamps=5,
                            min_odom_stamps=5)
        now = 1.0
        for index in range(30):
            now += 0.05
            result = window.update(
                now, 50.0 + index,
                MotionSample(0.0, 0.0, 0.0, 100.0, now))
        self.assertFalse(result['ok'])
        self.assertLess(result['odom_stamps'], 5)


# ----------------------------------------------------------------------
# route semantics
# ----------------------------------------------------------------------
class RouteSemanticsTest(unittest.TestCase):
    def test_middle_node_uses_its_incoming_edge(self):
        route = compiled_route()
        self.assertEqual(route.points[0].stop_role, ROLE_START_ANCHOR)
        self.assertIsNone(route.points[0].yaw)
        self.assertEqual(route.points[0].yaw_source, YAW_SOURCE_NONE)
        self.assertTrue(route.points[0].spin_allowed)
        self.assertEqual(route.points[1].stop_role, ROLE_ORDINARY_STOP)
        self.assertAlmostEqual(route.points[1].yaw, 0.0, places=9)
        self.assertAlmostEqual(route.points[2].yaw, math.pi / 2, places=9)
        self.assertEqual(route.points[1].node_id, 'b')
        self.assertEqual(route.points[1].yaw_source, YAW_SOURCE_INCOMING)
        self.assertEqual(route.dock, 'nav')

    def test_reverse_route_uses_the_reversed_edges(self):
        # A(0,0) -> B(2,0) -> C(2,2): B is 0 deg, C is +90 deg.
        forward = compiled_route('a', 'c')
        self.assertAlmostEqual(forward.points[1].yaw, 0.0, places=9)
        self.assertAlmostEqual(forward.points[2].yaw, math.pi / 2, places=9)
        # C -> B -> A: B is -90 deg (coming down the +y edge), A is 180 deg.
        backward = compiled_route('c', 'a')
        self.assertEqual(backward.node_ids, ('c', 'b', 'a'))
        self.assertAlmostEqual(backward.points[1].yaw, -math.pi / 2, places=9)
        self.assertAlmostEqual(abs(backward.points[2].yaw), math.pi, places=9)

    def test_pi_boundary_and_non_axis_edge(self):
        graph = GraphSnapshot('m', 1, 1, (
            Node('a', x=0.0, y=0.0),
            Node('b', x=-1.0, y=0.0),
            Node('c', x=-1.0, y=0.7),
        ), (Edge('ab', 'a', 'b'), Edge('bc', 'b', 'c')))
        route = compile_route(
            graph, 'a', 'c', 'm', 1,
            arrival_policy=POLICY_INCOMING_HEADING_V1,
            ordinary_config=make_config(ordinary_node_ids=['a', 'b', 'c']))
        self.assertAlmostEqual(abs(route.points[1].yaw), math.pi, places=9)
        self.assertAlmostEqual(route.points[2].yaw,
                               math.atan2(0.7, 0.0), places=9)

    def test_incoming_yaw_of_coincident_points_is_not_a_heading(self):
        self.assertIsNone(incoming_yaw((1.0, 1.0), (1.0, 1.0)))

    def test_route_without_permission_is_refused(self):
        cases = [
            (make_config(ordinary_node_ids=['a', 'b'],
                         spin_node_ids=['a', 'b']), FAIL_TURN_NOT_ALLOWED),
            (None, FAIL_CONFIG_INVALID),
            (make_config(enabled=False), FAIL_CONFIG_INVALID),
            (make_config(map_revision=2), FAIL_CONFIG_STALE),
            (make_config(graph_revision=9), FAIL_CONFIG_STALE),
        ]
        for config, code in cases:
            with self.assertRaises(OrdinaryStopError) as caught:
                compile_route(
                    make_graph(), 'a', 'c', 'm', 1,
                    arrival_policy=POLICY_INCOMING_HEADING_V1,
                    ordinary_config=config)
            self.assertEqual(caught.exception.code, code,
                             f'{code} expected, got {caught.exception.code}')

    def test_ordinary_node_missing_spin_clearance_is_refused(self):
        with self.assertRaises(OrdinaryStopError) as caught:
            make_config(ordinary_node_ids=['a', 'b', 'c'],
                        spin_node_ids=['a', 'b'])
        self.assertEqual(caught.exception.code, FAIL_CONFIG_INVALID)

    def test_fixed_heading_or_docking_conflicts(self):
        nodes = (
            Node('a', x=0.0, y=0.0),
            Node('b', x=2.0, y=0.0, approach_yaw=0.5),
        )
        graph = GraphSnapshot('m', 1, 1, nodes, (Edge('ab', 'a', 'b'),))
        with self.assertRaises(OrdinaryStopError) as caught:
            compile_route(
                graph, 'a', 'b', 'm', 1,
                arrival_policy=POLICY_INCOMING_HEADING_V1,
                ordinary_config=make_config())
        self.assertEqual(caught.exception.code, FAIL_FIXED_YAW_CONFLICT)

        nodes = (
            Node('a', x=0.0, y=0.0),
            Node('b', x=2.0, y=0.0, dock_mode='aruco'),
        )
        graph = GraphSnapshot('m', 1, 1, nodes, (Edge('ab', 'a', 'b'),))
        with self.assertRaises(OrdinaryStopError) as caught:
            compile_route(
                graph, 'a', 'b', 'm', 1,
                arrival_policy=POLICY_INCOMING_HEADING_V1,
                ordinary_config=make_config())
        self.assertEqual(caught.exception.code, FAIL_FIXED_YAW_CONFLICT)

    def test_validate_route_returns_true_for_a_permitted_route(self):
        self.assertTrue(validate_route(
            make_config(), map_id='m', map_revision=1, graph_revision=1,
            node_ids=('a', 'b', 'c'),
            node_facts=[{'id': 'a'}, {'id': 'b'}, {'id': 'c'}]))

    def test_shadow_controller_cannot_drive_the_new_policy(self):
        with self.assertRaises(TopologyError):
            compile_route(
                make_graph(), 'a', 'c', 'm', 1,
                pilot_version='navigation_v3_shadow',
                arrival_policy=POLICY_INCOMING_HEADING_V1,
                ordinary_config=make_config())


class RouteHashTest(unittest.TestCase):
    def test_legacy_hash_algorithm_is_unchanged(self):
        plain = compile_route(make_graph(), 'a', 'c', 'm', 1)
        payload = plain.to_payload()
        self.assertEqual(hash_route_payload(payload), plain.route_hash)
        # The historical algorithm drops points; adding points must not change
        # the legacy hash, or every stored mission would fail re-validation.
        mutated = dict(payload)
        mutated['points'] = [{'x': 99.0, 'y': 99.0}]
        self.assertEqual(hash_route_payload(mutated), plain.route_hash)

    def test_new_hash_protects_every_point_field(self):
        route = compiled_route()
        payload = route.to_payload()
        self.assertEqual(hash_route_payload(payload), route.route_hash)
        for index, field, value in (
                (1, 'yaw', 0.5), (1, 'node_id', 'z'),
                (1, 'stop_role', 'start_anchor'),
                (1, 'yaw_source', 'none'),
                (1, 'spin_allowed', False)):
            tampered = dict(payload)
            points = [dict(point) for point in payload['points']]
            points[index][field] = value
            tampered['points'] = points
            self.assertNotEqual(hash_route_payload(tampered),
                                route.route_hash, field)
        tampered = dict(payload)
        tampered['arrival_config'] = dict(payload['arrival_config'])
        tampered['arrival_config']['config_hash'] = '0' * 64
        self.assertNotEqual(hash_route_payload(tampered), route.route_hash)

    def test_unknown_policy_in_a_payload_is_refused(self):
        payload = compiled_route().to_payload()
        payload['arrival_policy'] = 'incoming_heading_v9'
        with self.assertRaises(OrdinaryStopError):
            hash_route_payload(payload)

    def test_payload_round_trip_is_lossless(self):
        route = compiled_route()
        restored = route_data_from_payload(
            route.to_payload(), name='mission-x', station='c')
        self.assertEqual(restored.points, route.points)
        self.assertEqual(restored.arrival_policy, route.arrival_policy)
        self.assertEqual(restored.arrival_config, route.arrival_config)
        self.assertEqual(restored.pilot_version, 'navigation_v3')
        self.assertEqual(restored.dock, 'nav')

    def test_snapshot_validation_rejects_tampering(self):
        route = compiled_route()
        config = make_config()
        self.assertTrue(validate_snapshot(
            route.arrival_policy, route.arrival_config, route.points,
            route.node_ids, config))

        bad_yaw = list(route.points)
        bad_yaw[1] = Waypoint(2.0, 0.0, 0.3, node_id='b',
                              stop_role=ROLE_ORDINARY_STOP,
                              yaw_source=YAW_SOURCE_INCOMING,
                              spin_allowed=True)
        with self.assertRaises(OrdinaryStopError):
            validate_snapshot(route.arrival_policy, route.arrival_config,
                              bad_yaw, route.node_ids, config)

        no_permission = list(route.points)
        no_permission[1] = Waypoint(2.0, 0.0, 0.0, node_id='b',
                                    stop_role=ROLE_ORDINARY_STOP,
                                    yaw_source=YAW_SOURCE_INCOMING,
                                    spin_allowed=False)
        with self.assertRaises(OrdinaryStopError) as caught:
            validate_snapshot(route.arrival_policy, route.arrival_config,
                              no_permission, route.node_ids, config)
        self.assertEqual(caught.exception.code, FAIL_TURN_NOT_ALLOWED)

        misplaced = list(route.points)
        misplaced[1] = Waypoint(2.0, 0.0, 0.0, node_id='c',
                                stop_role=ROLE_ORDINARY_STOP,
                                yaw_source=YAW_SOURCE_INCOMING,
                                spin_allowed=True)
        with self.assertRaises(OrdinaryStopError):
            validate_snapshot(route.arrival_policy, route.arrival_config,
                              misplaced, route.node_ids, config)

        # The permission file changed after planning: refuse the stale snapshot.
        with self.assertRaises(OrdinaryStopError) as caught:
            validate_snapshot(route.arrival_policy, route.arrival_config,
                              route.points, route.node_ids,
                              make_config(config_id='site-2'))
        self.assertEqual(caught.exception.code, FAIL_CONFIG_STALE)


# ----------------------------------------------------------------------
# state machine
# ----------------------------------------------------------------------
class StartAnchorTest(unittest.TestCase):
    def _run_start(self, pose, seconds=1.0, feed='default', motion=0.0,
                   stop_at_event=True):
        pilot = OrdinaryArrivalPilot(ordinary_points(),
                                     arrival_config={'config_hash': 'x'})
        if feed == 'default':
            feed = MotionFeed()
        outputs = []
        now = 1.0
        while now < 1.0 + seconds:
            now += 0.05
            if feed is not None:
                feed.now = now
            output = pilot.update(
                pose, now, 10.0 + now,
                motion=(None if feed is None else feed.sample(vx=motion)))
            outputs.append(output)
            if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
                break
            if stop_at_event and output.event == 'start_anchor_ok':
                break
        return pilot, outputs

    def test_start_anchor_mismatch_is_refused_without_driving(self):
        pilot, outputs = self._run_start(Pose2D(0.3, 0.0, 0.0))
        self.assertEqual(outputs[-1].state, PilotState.FAILED)
        self.assertEqual(outputs[-1].reason, FAIL_START_ANCHOR)
        self.assertTrue(all(output.linear == 0.0 for output in outputs))

    def test_start_anchor_confirming_moves_to_the_first_edge(self):
        pilot, outputs = self._run_start(Pose2D(0.0, 0.0, 0.0))
        self.assertEqual(outputs[-1].event, 'start_anchor_ok')
        self.assertEqual(pilot.index, 1)
        self.assertEqual(pilot.arrival_phase, 'ALIGN')
        self.assertTrue(all(output.linear == 0.0 for output in outputs))
        # The next segment must be driven towards b, not "aligned to a".
        self.assertLess(outputs[-1].angular, 1e-9)

    def test_start_without_motion_feedback_fails(self):
        pilot, outputs = self._run_start(
            Pose2D(0.0, 0.0, 0.0), feed=None, seconds=0.5)
        self.assertEqual(outputs[0].reason, FAIL_FEEDBACK_STALE)

    def test_start_stillness_needs_real_feedback(self):
        # Odom says the vehicle is still rolling: never confirmed.
        pilot, outputs = self._run_start(
            Pose2D(0.0, 0.0, 0.0), seconds=4.0, motion=0.02,
            stop_at_event=False)
        self.assertEqual(outputs[-1].state, PilotState.FAILED)
        self.assertEqual(outputs[-1].reason, FAIL_STOP_NOT_CONFIRMED)


class BrakeTest(unittest.TestCase):
    def test_missing_feedback_fails_instead_of_confirming(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        output = pilot.update(pose, 1.0, 1.0, motion=None)
        self.assertEqual(output.linear, 0.0)
        self.assertEqual(output.angular, 0.0)
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_FEEDBACK_STALE)
        self.assertEqual(pilot.arrival_phase, 'FAILED')

    def test_zero_command_with_moving_odom_never_confirms(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        feed = MotionFeed()
        now = 1.0
        states = []
        for _ in range(120):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample(vx=0.02))
            states.append(output)
            if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_STOP_NOT_CONFIRMED)
        self.assertTrue(all(item.linear == 0.0 and item.angular == 0.0
                            for item in states))

    def test_brake_confirms_then_corrects_a_five_degree_offset(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=5.0)
        feed = MotionFeed()
        now = 1.0
        linear_seen = []
        events = []
        yaw = math.radians(5.0)
        for _ in range(400):
            now += 0.05
            feed.now = now
            output = pilot.update(
                pose, now, now, motion=feed.sample(wz=0.0))
            if output.event:
                events.append(output.event)
            if output.state in (PilotState.SETTLING,
                                PilotState.TERMINAL_ALIGN):
                linear_seen.append(output.linear)
            if pilot.arrival_phase in ('YAW_CORRECT',):
                yaw += output.angular * 0.05
                pose = Pose2D(pose.x, pose.y, yaw)
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.HOLD, output.message)
        self.assertEqual(events[:2],
                         ['node_stop_begin', 'node_yaw_correction_begin'])
        self.assertIn('node_yaw_correction_end', events)
        self.assertIn('node_stop_confirmed', events)
        self.assertTrue(all(value == 0.0 for value in linear_seen),
                        'the correction must never command linear motion')
        self.assertEqual(pilot._correction_entries, 1)
        self.assertLessEqual(abs(pilot._last_errors['e_yaw']),
                             math.radians(3.0))

    def test_large_offset_is_refused_at_entry(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=20.0)
        output = pilot.update(pose, 1.0, 1.0, motion=MotionFeed().sample())
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_YAW_LIMIT)
        self.assertEqual(pilot.arrival_phase, 'FAILED')

    def test_two_degrees_is_corrected_once_to_one_degree(self):
        # S2 semantics: stop threshold 1 deg, acceptance 3 deg.  A 2 deg stop
        # gets one bounded correction towards 1 deg (report 43: 达到较紧的
        # 停止阈值后立刻零速) and is then accepted inside the 3 deg window.
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=2.0)
        feed = MotionFeed()
        now = 1.0
        events = []
        yaw = math.radians(2.0)
        for _ in range(300):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.event:
                events.append(output.event)
            if pilot.arrival_phase == 'YAW_CORRECT':
                yaw += output.angular * 0.05
                pose = Pose2D(pose.x, pose.y, yaw)
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.HOLD, output.message)
        self.assertIn('node_yaw_correction_begin', events)
        self.assertEqual(pilot._correction_entries, 1)

    def test_verification_accepts_one_to_three_degrees_without_chasing_zero(self):
        # Inside VERIFY_STOP the wider 3 deg window is the acceptance rule: the
        # controller must confirm instead of re-entering the correction loop
        # (plan 5.3: yaw 在 1°～3° 继续零速稳定检查，避免追零抖动).
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        pilot.arrival_phase = 'VERIFY_STOP'
        pilot.state = PilotState.SETTLING
        pilot._phase_started = 1.0
        pilot._stable.reset()
        pose = Pose2D(pose.x, pose.y, math.radians(-2.5))
        feed = MotionFeed()
        now = 1.0
        events = []
        for _ in range(200):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.event:
                events.append(output.event)
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.HOLD, output.message)
        self.assertEqual(pilot._correction_entries, 0)
        self.assertNotIn('node_yaw_correction_begin', events)
        self.assertIn('node_stop_confirmed', events)

    def test_verification_retries_when_the_angle_passes_three_degrees(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        pilot.arrival_phase = 'VERIFY_STOP'
        pilot.state = PilotState.SETTLING
        pilot._phase_started = 1.0
        pilot._stable.reset()
        pose = Pose2D(pose.x, pose.y, math.radians(-4.0))
        feed = MotionFeed()
        now = 1.0
        for _ in range(20):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.event == 'node_retry':
                break
        self.assertEqual(output.event, 'node_retry')
        self.assertEqual(pilot.arrival_phase, 'BRAKE_CONFIRM')
        self.assertEqual(pilot._correction_entries, 0)

    def test_drift_during_correction_fails_without_driving_back(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=5.0)
        feed = MotionFeed()
        now = 1.0
        for _ in range(40):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if pilot.arrival_phase == 'YAW_CORRECT':
                break
        pose = Pose2D(pose.x - 0.20, pose.y, pose.yaw)
        output = pilot.update(pose, now + 0.05, now + 0.05,
                              motion=feed.sample())
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_DRIFT)
        self.assertEqual(output.linear, 0.0)


class RetryAndBudgetTest(unittest.TestCase):
    def test_angle_can_be_corrected_twice_but_not_three_times(self):
        params = OrdinaryStopParams()
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=5.0,
                                    params=params)
        feed = MotionFeed()
        now = 1.0
        for _ in range(3000):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if pilot.arrival_phase == 'YAW_CORRECT':
                pose = Pose2D(pose.x, pose.y,
                              pose.yaw + output.angular * 0.05)
            elif pilot.arrival_phase == 'VERIFY_STOP':
                # Knock the heading back each time: the node can never
                # converge, so the entry counter has to stop it.
                pose = Pose2D(pose.x, pose.y, math.radians(6.0))
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_YAW_UNCONFIRMED)
        self.assertEqual(pilot._correction_entries, params.correction_entries)
        self.assertLessEqual(pilot._correction_entries, 2)

    def test_accumulated_correction_time_blocks_a_retry(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=12.0)
        feed = MotionFeed()
        now = 1.0
        for _ in range(20):
            now += 0.05
            feed.now = now
            pilot.update(pose, now, now, motion=feed.sample())
        pilot._correction_seconds = 20.1
        pilot.arrival_phase = 'VERIFY_STOP'
        pilot._stable.reset()
        pilot._phase_started = now
        output = pilot.update(pose, now + 0.05, now + 0.05,
                              motion=feed.sample())
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_YAW_UNCONFIRMED)

    def test_wider_window_is_accepted_when_no_correction_budget_is_left(self):
        # 2.5 deg is inside the 3 deg acceptance window; with no correction
        # budget left the node must confirm instead of failing.
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=2.5)
        pilot._correction_entries = 2
        feed = MotionFeed()
        now = 1.0
        events = []
        for _ in range(200):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.event:
                events.append(output.event)
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.HOLD, output.message)
        self.assertNotIn('node_yaw_correction_begin', events)

    def test_angle_beyond_the_wider_window_with_no_budget_fails(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=5.0)
        pilot._correction_entries = 2
        feed = MotionFeed()
        now = 1.0
        for _ in range(200):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_YAW_UNCONFIRMED)

    def test_node_budget_is_not_reset_by_a_retry(self):
        params = OrdinaryStopParams()
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=5.0,
                                    params=params)
        feed = MotionFeed()
        now = 1.0
        for _ in range(40):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if pilot.arrival_phase == 'YAW_CORRECT':
                break
        # Pretend the node started long ago; the retry must not reset it.
        pilot._node_started = now - params.node_total_s - 0.1
        output = pilot.update(pose, now + 0.05, now + 0.05,
                              motion=feed.sample())
        self.assertEqual(output.reason, FAIL_TIMEOUT)


class HoldAndInterruptTest(unittest.TestCase):
    def _confirm_node(self, pilot, pose, feed):
        now = 1.0
        for _ in range(400):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.state == PilotState.HOLD:
                return now, output
        raise AssertionError('node never confirmed')

    def test_hold_revokes_when_the_vehicle_moves_again(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        feed = MotionFeed()
        now, _output = self._confirm_node(pilot, pose, feed)
        self.assertTrue(pilot._last_stop['confirmed'])
        now += 0.05
        feed.now = now
        output = pilot.update(pose, now, now, motion=feed.sample(vx=0.2))
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_INTERRUPTED)
        self.assertFalse(pilot._last_stop['confirmed'])
        self.assertTrue(pilot._last_stop['revoked'])

    def test_interrupt_only_applies_inside_the_stop_loop(self):
        pilot, _pose = pilot_at_node(ordinary_points(), 1)
        self.assertIsNone(pilot.interrupt('obstacle during drive'))
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        feed = MotionFeed()
        pilot.update(pose, 1.05, 1.05, motion=feed.sample())
        output = pilot.interrupt('obstacle during stop')
        self.assertIsNotNone(output)
        self.assertEqual(output.reason, FAIL_INTERRUPTED)
        self.assertEqual(output.event, 'node_stop_failed')

    def test_intermediate_node_does_not_end_the_route(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1)
        feed = MotionFeed()
        now, output = self._confirm_node(pilot, pose, feed)
        self.assertNotEqual(output.state, PilotState.SUCCEEDED)
        self.assertEqual(pilot.index, 1)
        now += 0.30
        feed.now = now
        output = pilot.update(pose, now, now, motion=feed.sample())
        self.assertEqual(output.event, 'next_point')
        self.assertEqual(pilot.index, 2)

    def test_route_ends_only_after_the_last_node_holds(self):
        pilot, pose = pilot_at_node(ordinary_points(), 2,
                                    pose=Pose2D(1.99, 2.0, math.pi / 2))
        feed = MotionFeed()
        now = 1.0
        for _ in range(400):
            now += 0.05
            feed.now = now
            output = pilot.update(pose, now, now, motion=feed.sample())
            if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.SUCCEEDED)
        self.assertEqual(output.event, 'route_finished')
        self.assertEqual(pilot.arrival_phase, 'DONE')


class ClosedLoopTest(unittest.TestCase):
    """A plant with actuator lag, not a mirror of the controller formulas."""

    class Plant:
        def __init__(self, pose, lag=0.10, dt=0.05):
            self.pose = pose
            self.lag = lag
            self.dt = dt
            self.vx = 0.0
            self.wz = 0.0
            self.source = 100.0
            self.stamp = 0.0

        def step(self, output):
            alpha = min(1.0, self.dt / self.lag)
            self.vx += (output.linear - self.vx) * alpha
            self.wz += (output.angular - self.wz) * alpha
            self.pose = Pose2D(
                self.pose.x + self.vx * math.cos(self.pose.yaw) * self.dt,
                self.pose.y + self.vx * math.sin(self.pose.yaw) * self.dt,
                self.pose.yaw + self.wz * self.dt)
            self.source += self.dt
            self.stamp += self.dt
            return MotionSample(self.vx, 0.0, self.wz, self.source,
                                self.stamp)

    def _drive_route(self, points, start_pose, bias_deg=0.0, limit=6000):
        pilot = OrdinaryArrivalPilot(points, arrival_config={'config_hash': 'x'})
        plant = self.Plant(start_pose)
        now = 1.0
        events = []
        applied_bias = False
        for _ in range(limit):
            now += 0.05
            motion = MotionSample(plant.vx, 0.0, plant.wz, plant.source, now)
            output = pilot.update(plant.pose, now, plant.stamp, motion=motion)
            if output.event:
                events.append((output.event, output.point_index))
            if (bias_deg and not applied_bias
                    and pilot.arrival_phase == 'BRAKE_CONFIRM'):
                plant.pose = Pose2D(plant.pose.x, plant.pose.y,
                                    plant.pose.yaw + math.radians(bias_deg))
                applied_bias = True
            if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
                return pilot, plant, output, events
            motion = plant.step(output)
            plant.source = motion.source_stamp
        return pilot, plant, output, events

    def test_two_node_route_with_injected_bias(self):
        points = ordinary_points()
        pilot, plant, output, events = self._drive_route(
            points, Pose2D(0.0, 0.0, 0.0), bias_deg=-5.0)
        self.assertEqual(output.state, PilotState.SUCCEEDED, output.message)
        confirmed = [index for event, index in events
                     if event == 'node_stop_confirmed']
        self.assertEqual(confirmed, [1, 2])
        self.assertLessEqual(abs(plant.pose.x - 2.0), 0.05)
        self.assertLessEqual(abs(plant.pose.y - 2.0), 0.05)
        self.assertLessEqual(abs(plant.pose.yaw - math.pi / 2), 0.06)

    def test_reverse_route_turns_the_other_way(self):
        points = compiled_route('c', 'a').points
        pilot, plant, output, events = self._drive_route(
            points, Pose2D(2.0, 2.0, -math.pi / 2), bias_deg=4.0)
        self.assertEqual(output.state, PilotState.SUCCEEDED, output.message)
        self.assertLessEqual(abs(plant.pose.x), 0.06)
        self.assertLessEqual(abs(plant.pose.y), 0.06)

    def test_a_large_injected_bias_fails_instead_of_spinning(self):
        points = ordinary_points()
        pilot, plant, output, events = self._drive_route(
            points, Pose2D(0.0, 0.0, 0.0), bias_deg=25.0)
        self.assertEqual(output.state, PilotState.FAILED, output.message)
        self.assertEqual(output.reason, FAIL_YAW_LIMIT)

    def test_fixed_estimator_bias_cannot_be_corrected_by_the_same_estimator(self):
        # The controller only ever sees the map heading.  If the estimator is
        # 3 deg off from the body, an "aligned" map pose is still 3 deg off in
        # the world and this loop cannot know it.  That limit is documented, not
        # hidden: report 43 says the same estimator cannot prove the body.
        pilot, _pose = pilot_at_node(ordinary_points(), 1, yaw_deg=0.0)
        observed = Pose2D(1.99, 0.0, 0.0)   # map says exactly on heading
        feed = MotionFeed()
        now = 1.0
        events = []
        for _ in range(200):
            now += 0.05
            feed.now = now
            output = pilot.update(observed, now, now, motion=feed.sample())
            if output.event:
                events.append(output.event)
            if output.state in (PilotState.HOLD, PilotState.FAILED):
                break
        self.assertEqual(output.state, PilotState.HOLD, output.message)
        self.assertEqual(pilot._correction_entries, 0)
        self.assertNotIn('node_yaw_correction_begin', events)
        self.assertAlmostEqual(pilot._last_errors['e_yaw'], 0.0, delta=0.02)


class DamageTest(unittest.TestCase):
    def test_invalid_route_metadata_is_refused_before_moving(self):
        points = list(ordinary_points())
        points[1] = Waypoint(2.0, 0.0, None, node_id='b',
                             stop_role=ROLE_ORDINARY_STOP,
                             yaw_source=YAW_SOURCE_INCOMING,
                             spin_allowed=True)
        pilot = OrdinaryArrivalPilot(points, arrival_config={})
        output = pilot.update(Pose2D(0.0, 0.0, 0.0), 1.0, 1.0,
                              motion=MotionFeed().sample())
        self.assertEqual(output.state, PilotState.FAILED)
        self.assertEqual(output.reason, FAIL_ROUTE)
        self.assertEqual(output.linear, 0.0)

    def test_non_finite_pose_or_clock_commands_nothing(self):
        pilot, _pose = pilot_at_node(ordinary_points(), 1)
        output = pilot.update(Pose2D(float('nan'), 0.0, 0.0), 1.0, 1.0,
                              motion=MotionFeed().sample())
        self.assertEqual(output.state, PilotState.FAILED)
        pilot, _pose = pilot_at_node(ordinary_points(), 1)
        output = pilot.update(Pose2D(0.0, 0.0, 0.0), float('inf'), 1.0,
                              motion=MotionFeed().sample())
        self.assertEqual(output.state, PilotState.FAILED)

    def test_snapshot_exposes_the_arrival_contract(self):
        pilot, pose = pilot_at_node(ordinary_points(), 1, yaw_deg=5.0)
        feed = MotionFeed()
        now = 1.0
        for _ in range(60):
            now += 0.05
            feed.now = now
            pilot.update(pose, now, now, motion=feed.sample())
        data = pilot.snapshot()
        for key in ('arrival_policy', 'arrival_phase', 'node_id',
                    'target_yaw', 'yaw_source', 'spin_allowed', 'e_yaw',
                    'e_long', 'e_lat', 'e_xy', 'measured', 'quiet',
                    'stable', 'last_node_stop', 'correction_entries'):
            self.assertIn(key, data)
        self.assertEqual(data['arrival_policy'], POLICY_INCOMING_HEADING_V1)
        self.assertIsNotNone(data['measured'])


class LimitsWiringTest(unittest.TestCase):
    def test_parameters_drive_the_shared_limiter(self):
        params = OrdinaryStopParams(correction_max_rad_s=0.11,
                                    max_linear_m_s=0.04)
        pilot = OrdinaryArrivalPilot(ordinary_points(), arrival_config={},
                                     params=params)
        self.assertAlmostEqual(pilot.limits.max_angular_rad_s, 0.11)
        self.assertAlmostEqual(pilot.limits.max_linear_m_s, 0.04)

    def test_invalid_parameters_are_refused(self):
        with self.assertRaises(OrdinaryStopError):
            OrdinaryStopParams(stop_yaw_rad=math.radians(5.0),
                               accept_yaw_rad=math.radians(3.0)).validate()
        with self.assertRaises(OrdinaryStopError):
            OrdinaryStopParams(quiet_s=0.0).validate()

    def test_custom_limits_are_still_respected(self):
        limits = V3Limits(corridor_m=0.2)
        pilot = OrdinaryArrivalPilot(ordinary_points(), limits=limits,
                                     arrival_config={})
        self.assertAlmostEqual(pilot.limits.corridor_m, 0.2)


if __name__ == '__main__':
    unittest.main()
