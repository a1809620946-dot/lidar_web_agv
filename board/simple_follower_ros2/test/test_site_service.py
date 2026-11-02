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
from simple_follower_ros2.web_backend.map_image import PNG_SIGNATURE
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
    def __init__(self, active_units=()):
        self.calls = []
        self.active_units = set(active_units)

    def control_unit(self, unit, action):
        self.calls.append((unit, action))

    def service_properties(self, service):
        return {
            'ActiveState': 'active' if service in self.active_units
            else 'inactive',
            'SubState': 'running' if service in self.active_units
            else 'dead',
            'MainPID': '1' if service in self.active_units else '0',
        }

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
            'imu_bias_ready': True,
            'imu_bias_fresh': True,
            'imu_data_fresh': True,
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
                {'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.enable_topology()
        plan = self.service.plan_route({
            'start_node': 'a', 'goal_node': 'b'})
        self.assertTrue(plan['safe'])
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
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
                'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.assertEqual(error.exception.code, 'POSE_UNCONFIRMED')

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

    def test_startup_restores_mode_from_running_units(self):
        for unit, expected in (
                ('s100-slam.service', 'MAPPING'),
                ('s100-localization.service', 'LOCALIZATION'),
                ('s100-nav2.service', 'LEGACY_NAV')):
            with self.subTest(unit=unit):
                gateway = FakeGateway({unit})
                modes = ModeManager()
                status = SharedStatus()
                SiteService(
                    self.store, gateway, modes, self.arbiter, PoseGate(),
                    self.command_bus, status)
                self.assertEqual(modes.mode, expected)
                self.assertEqual(status.get()['mode'], expected)

    def test_startup_keeps_idle_when_no_unit_is_running(self):
        modes = ModeManager()
        status = SharedStatus()
        SiteService(
            self.store, FakeGateway(), modes, self.arbiter, PoseGate(),
            self.command_bus, status)
        self.assertEqual(modes.mode, 'IDLE')
        self.assertEqual(status.get()['mode'], 'IDLE')

    def test_duplicate_cmd_vel_blocks_mission(self):
        self.enable_topology()
        self.shared_status.update({'cmd_vel_publishers': 2})
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.assertEqual(error.exception.code, 'CONTROL_SOURCE_CONFLICT')

    def test_mission_requires_explicit_kind(self):
        self.enable_topology()
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b'})
        self.assertEqual(error.exception.code, 'KIND_REQUIRED')
        self.assertEqual(self.store.list_missions(), [])

    def test_legacy_dock_nav_maps_to_nav_only(self):
        self.enable_topology()
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'dock': 'nav'})
        self.assertEqual(mission['kind'], 'NAV_ONLY')

    def test_transfer_cycle_is_rejected_as_unavailable(self):
        self.enable_topology()
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b',
                'kind': 'TRANSFER_CYCLE'})
        self.assertEqual(error.exception.status, 422)
        self.assertEqual(error.exception.code, 'FEATURE_NOT_AVAILABLE')

    def test_hard_blocker_does_not_create_a_mission(self):
        self.enable_topology()
        self.shared_status.update({'imu_bias_ready': False})
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.assertEqual(error.exception.code, 'IMU_NOT_CALIBRATED')
        self.assertEqual(self.store.list_missions(), [])
        self.assertIsNone(self.store.active_activity())
        self.assertEqual(self.command_bus.pending(), 0)

    def test_second_mission_is_rejected_while_the_slot_is_taken(self):
        self.enable_topology()
        first = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.assertIsNotNone(self.store.active_activity())
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.assertEqual(error.exception.code, 'TASK_BUSY')
        self.assertEqual(len(self.store.list_missions()), 1)
        self.store.release_activity(first['id'], reason='finished')
        self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})

    def test_request_id_is_idempotent(self):
        self.enable_topology()
        first = self.service.create_mission(
            {'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'},
            request_id='req-1')
        second = self.service.create_mission(
            {'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'},
            request_id='req-1')
        self.assertEqual(first['id'], second['id'])
        self.assertEqual(self.command_bus.pending(), 1)

    def test_cancel_of_unstarted_mission_closes_only_that_mission(self):
        self.enable_topology()
        first = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.store.release_activity(first['id'], reason='controller_started')
        second = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        result = self.service.cancel_mission(first['id'])
        self.assertEqual(result['state'], 'CANCELED')
        self.assertEqual(
            self.store.get_mission(second['id'])['state'], 'ACCEPTED')
        actions = [command.action for command in self.command_bus.drain()]
        self.assertEqual(actions, ['mission', 'mission'])

    def test_cancel_of_owned_mission_submits_identified_cancel(self):
        self.enable_topology()
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        result = self.service.cancel_mission(mission['id'])
        self.assertEqual(result['state'], 'CANCELING')
        commands = self.command_bus.drain()
        self.assertEqual(commands[-1].action, 'cancel')
        self.assertEqual(commands[-1].value, mission['id'])

    def test_readiness_reports_every_blocker(self):
        self.enable_topology()
        self.shared_status.update({
            'imu_bias_ready': False, 'lidar_available': False})
        result = self.service.readiness('NAV_ONLY')
        codes = [item['code'] for item in result['blockers']]
        self.assertFalse(result['can_start'])
        self.assertIn('IMU_NOT_CALIBRATED', codes)
        self.assertIn('SCAN_STALE', codes)

    def test_readiness_is_ready_when_everything_holds(self):
        self.enable_topology()
        self.shared_status.update({'amcl_available': True})
        result = self.service.readiness('NAV_ONLY')
        self.assertEqual(result['blockers'], [])
        self.assertTrue(result['can_start'])

    def test_profile_transition_and_initial_pose(self):
        self.service.start_profile('localization')
        self.assertEqual(self.modes.mode, 'LOCALIZATION')
        self.assertIn(
            ('s100-localization.service', 'start'), self.gateway.calls)
        self.assertEqual(self.command_bus.pending(), 0)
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

    def test_mapping_start_clears_the_previous_save_state(self):
        self.shared_status.update({'map_save_state': 'saved'})
        self.service.start_profile('mapping')
        self.assertEqual(self.modes.mode, 'MAPPING')
        # A command bus call tells the controller a new session began, so its
        # stale "saved" state cannot hide an unsaved run.
        self.assertEqual(self.command_bus.pending(), 1)

    def test_starting_a_profile_that_cycles_localization_rearms_the_gate(self):
        self.pose_gate.clear()
        self.shared_status.update({
            'pose_required': False, 'pose_confirmed': True})
        self.service.start_profile('topology')
        # topology starts s100-localization from IDLE, so AMCL loses its pose.
        self.assertTrue(self.pose_gate.required)
        self.assertFalse(self.pose_gate.confirmed)
        self.assertTrue(self.shared_status.get()['pose_required'])
        self.assertFalse(self.shared_status.get()['pose_confirmed'])

    def test_starting_mapping_also_rearms_because_localization_stops(self):
        self.pose_gate.clear()
        self.service.start_profile('mapping')
        # MAPPING stops s100-localization, so AMCL's pose is gone as well.
        self.assertTrue(self.pose_gate.required)
        self.assertFalse(self.pose_gate.confirmed)

    def test_stopping_localization_rearms_the_gate(self):
        self.service.start_profile('topology')
        self.pose_gate.mark_sent(now=self.pose_gate._clock() + 1)
        self.service.stop_profile()
        self.assertTrue(self.pose_gate.required)
        self.assertFalse(self.pose_gate.confirmed)

    def test_activate_map_starts_localization_when_hardware_ready(self):
        second = self.store.import_map(
            write_map(self.root), name='warehouse')
        self.service.activate_map(second['id'], second['revision'])
        self.assertEqual(self.modes.mode, 'LOCALIZATION')
        self.assertIn(
            ('s100-localization.service', 'start'), self.gateway.calls)

    def test_activate_map_reloads_running_localization(self):
        self.service.start_profile('localization')
        self.gateway.calls.clear()
        second = self.store.import_map(
            write_map(self.root), name='warehouse')
        self.service.activate_map(second['id'], second['revision'])
        # map_server reads the map once at start, so the unit must be cycled.
        self.assertIn(
            ('s100-localization.service', 'stop'), self.gateway.calls)
        self.assertIn(
            ('s100-localization.service', 'start'), self.gateway.calls)
        self.assertEqual(self.modes.mode, 'LOCALIZATION')

    def test_activate_map_rejects_topology_mode(self):
        self.enable_topology()
        with self.assertRaises(ApiError) as error:
            self.service.activate_map(self.map['id'], self.map['revision'])
        self.assertEqual(error.exception.code, 'profile_running')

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

    def test_map_preview_png_and_archive(self):
        import io
        import zipfile
        png = self.service.map_preview_png(
            self.map['id'], self.map['revision'])
        self.assertEqual(png[:8], PNG_SIGNATURE)
        archive = self.service.map_archive(
            self.map['id'], self.map['revision'])
        with zipfile.ZipFile(io.BytesIO(archive)) as bundle:
            self.assertEqual(
                sorted(bundle.namelist()), ['map.pgm', 'map.yaml'])
            descriptor = bundle.read('map.yaml').decode('utf-8')
            self.assertIn('image: map.pgm', descriptor)
            self.assertIn('resolution: 1.0', descriptor)
            self.assertEqual(
                bundle.read('map.pgm')[:2], b'P5')
        with self.assertRaises(ApiError) as error:
            self.service.map_preview_png('missing-map', 1)
        self.assertEqual(error.exception.status, 404)

    def test_save_map_validates_name_and_mode(self):
        self.shared_status.update({'mode': 'MAPPING'})
        with self.assertRaises(ApiError) as error:
            self.service.save_map('中文名')
        self.assertEqual(error.exception.code, 'invalid_name')
        with self.assertRaises(ApiError):
            self.service.save_map('')
        result = self.service.save_map('site_20261030')
        self.assertTrue(result['operation_id'])
        self.assertEqual(self.command_bus.pending(), 1)
        self.shared_status.update({'mode': 'IDLE'})
        with self.assertRaises(ApiError) as error:
            self.service.save_map('site_20261030')
        self.assertEqual(error.exception.code, 'mode_denied')


if __name__ == '__main__':
    unittest.main()
