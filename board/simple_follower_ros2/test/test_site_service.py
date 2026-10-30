"""Tests for the application-level map/graph/mission/mode coordinator."""

from pathlib import Path
import tempfile
import unittest

from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.topology import Edge, GraphSnapshot, Node
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.control import (
    ControlArbiter,
    ModeManager,
)
from simple_follower_ros2.web_backend.pose_gate import PoseGate
from simple_follower_ros2.web_backend.site_service import (
    ApiError,
    SiteService,
)
from simple_follower_ros2.web_backend.state import SharedStatus


def write_map(directory):
    root = Path(directory)
    (root / 'map.pgm').write_bytes(
        b'P5\n10 10\n255\n' + bytes([254] * 100))
    (root / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: 1.0\n'
        'origin: [0,0,0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8')
    return root / 'map.yaml'


class FakeGateway:
    def __init__(self):
        self.calls = []

    def control_unit(self, unit, action):
        self.calls.append((unit, action))

    def profiles_payload(self, status):
        return {'profiles': []}


class SiteServiceTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.store = SiteStore(self.root)
        self.addCleanup(self.store.close)
        self.map = self.store.import_map(
            write_map(self.root), name='warehouse')
        self.store.activate_map(self.map['id'], self.map['revision'])
        self.shared_status = SharedStatus()
        self.shared_status.update({
            'state': 'IDLE',
            'mode': 'IDLE',
            'base_available': True,
            'lidar_available': True,
            'amcl_available': False,
        })
        self.arbiter = ControlArbiter()
        self.modes = ModeManager()
        self.pose_gate = PoseGate()
        self.command_bus = CommandBus()
        self.gateway = FakeGateway()
        self.service = SiteService(
            self.store, self.gateway, self.modes, self.arbiter,
            self.pose_gate, self.command_bus, self.shared_status)
        self.graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (
                Node('a', 'station', 'A', 1.0, 1.0, approach_yaw=0.0),
                Node('b', 'station', 'B', 4.0, 1.0, approach_yaw=0.0),
            ),
            (Edge('ab', 'a', 'b'),),
        )
        self.saved = self.store.save_graph(self.graph, 0)

    def enable_topology(self):
        self.shared_status.update({
            'mode': 'TOPOLOGY',
            'pose_required': False,
            'pose_confirmed': True,
        })
        self.pose_gate.clear()

    def test_graph_save_and_conflict(self):
        result = self.service.get_graph()
        self.assertEqual(result['graph'].graph_revision, 1)
        with self.assertRaises(ApiError) as error:
            self.service.save_graph(
                {
                    'map_id': self.map['id'],
                    'map_revision': self.map['revision'],
                    'graph_revision': 1,
                    'nodes': [],
                    'edges': [],
                }, 0)
        self.assertEqual(error.exception.status, 409)

    def test_plan_and_mission_require_topology_and_pose(self):
        with self.assertRaises(ApiError):
            self.service.create_mission(
                {'start_node': 'a', 'goal_node': 'b'})
        self.enable_topology()
        plan = self.service.plan_route({
            'start_node': 'a', 'goal_node': 'b'})
        self.assertTrue(plan['safe'])
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b'})
        self.assertEqual(mission['state'], 'ACCEPTED')
        self.assertEqual(self.command_bus.pending(), 1)
        self.assertEqual(
            self.store.get_mission(mission['id'])['goal_node'], 'b')

    def test_pose_required_blocks_mission(self):
        self.enable_topology()
        self.shared_status.update({
            'pose_required': True,
            'pose_confirmed': False,
        })
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b'})
        self.assertEqual(error.exception.code, 'pose_required')

    def test_startup_rearms_pose_gate_for_active_map(self):
        gate = PoseGate()
        status = SharedStatus()
        SiteService(
            self.store, self.gateway, self.modes, self.arbiter, gate,
            self.command_bus, status)
        self.assertTrue(gate.required)
        self.assertFalse(gate.confirmed)
        self.assertEqual(gate.snapshot()['pose_map_id'], self.map['id'])
        self.assertEqual(status.get()['active_map_id'], self.map['id'])
        self.assertEqual(
            status.get()['active_map_revision'], self.map['revision'])

    def test_duplicate_cmd_vel_blocks_mission(self):
        self.enable_topology()
        self.shared_status.update({'cmd_vel_publishers': 2})
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b'})
        self.assertEqual(error.exception.code, 'duplicate_cmd_vel')

    def test_profile_transition_and_initial_pose(self):
        self.service.start_profile('localization')
        self.assertEqual(self.modes.mode, 'LOCALIZATION')
        self.assertIn(
            ('s100-localization.service', 'start'), self.gateway.calls)
        self.shared_status.update({'amcl_available': True})
        self.pose_gate.require(self.map['id'], self.map['revision'])
        self.shared_status.update({
            'pose_required': True,
            'pose_confirmed': False,
        })
        result = self.service.initial_pose({
            'map_id': self.map['id'],
            'map_revision': self.map['revision'],
            'x': 1.0, 'y': 1.0, 'yaw': 0.0,
            'confirm': True,
        })
        self.assertTrue(result['operation_id'])
        self.assertEqual(self.command_bus.pending(), 1)
        self.pose_gate.observe(True)
        self.assertTrue(self.pose_gate.confirmed)

    def test_activate_map_rejects_busy(self):
        self.shared_status.update({'state': 'COARSE'})
        with self.assertRaises(ApiError):
            self.service.activate_map(
                self.map['id'], self.map['revision'])

    def test_activate_map_starts_localization_when_hardware_ready(self):
        second = self.store.import_map(
            write_map(self.root), name='warehouse')
        self.service.activate_map(second['id'], second['revision'])
        self.assertEqual(self.modes.mode, 'LOCALIZATION')
        self.assertIn(
            ('s100-localization.service', 'start'), self.gateway.calls)

    def test_stop_profile_stops_all_units(self):
        self.modes.commit('LOCALIZATION', 'localization')
        self.shared_status.update({'mode': 'LOCALIZATION'})
        self.service.stop_profile()
        self.assertEqual(self.modes.mode, 'IDLE')
        self.assertEqual(
            sorted(self.gateway.calls),
            sorted((unit, 'stop') for unit in (
                's100-slam.service', 's100-localization.service',
                's100-nav2.service')))


if __name__ == '__main__':
    unittest.main()
