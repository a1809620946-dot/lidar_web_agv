"""Tests for the application-level map/graph/mission/mode coordinator."""

from pathlib import Path
import math
import tempfile
import time
import unittest

from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.docking_debug import DEFAULTS as DOCKING_DEFAULTS, FORWARD_STRATEGY
from simple_follower_ros2.topology import (
    DockConfig,
    DockReturn,
    Edge,
    GraphSnapshot,
    Node,
    graph_to_dict,
)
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
            'status_mono': time.monotonic(),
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

    def _ready_for_start(self):
        """Same health state as ``test_readiness_is_ready_when_everything_holds``.

        Needed because the pilot version is validated *after* the hard blockers
        (a doomed task must not be created just to report a bad field).
        """

        self.enable_topology()
        self.shared_status.update({
            'amcl_available': True, 'tf_fresh': True,
            'tf': {'healthy': True, 'code': 'OK', 'detail': '定位正常',
                   'combined_age_s': 0.05},
            'scan_fresh': True, 'base_fresh': True,
            'status_mono': time.monotonic(),
        })

    def test_unknown_pilot_version_is_rejected(self):
        self.enable_topology()
        with self.assertRaises(ApiError) as error:
            self.service.plan_route({
                'start_node': 'a', 'goal_node': 'b',
                'pilot_version': 'navigation_v4'})
        self.assertEqual(error.exception.status, 422)
        self.assertEqual(error.exception.code, 'invalid_pilot_version')

    def test_pilot_version_is_stored_in_the_mission_snapshot(self):
        self._ready_for_start()
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY',
            'pilot_version': 'navigation_v3'})
        stored = self.service.get_mission(mission['id'])
        self.assertEqual(stored['route']['pilot_version'], 'navigation_v3')

    def test_legacy_mission_snapshot_has_no_pilot_version(self):
        self._ready_for_start()
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        stored = self.service.get_mission(mission['id'])
        self.assertNotIn('pilot_version', stored['route'])

    def test_readiness_is_ready_when_everything_holds(self):
        self.enable_topology()
        self.shared_status.update({
            'amcl_available': True, 'tf_fresh': True,
            'tf': {'healthy': True, 'code': 'OK', 'detail': '定位正常',
                   'combined_age_s': 0.05},
            'scan_fresh': True, 'base_fresh': True,
            'status_mono': time.monotonic(),
        })
        result = self.service.readiness('NAV_ONLY')
        self.assertEqual(result['blockers'], [])
        self.assertTrue(result['can_start'])
        self.assertEqual(result['localization']['code'], 'OK')

    def test_availability_without_freshness_is_blocked(self):
        """amcl_available only proves the node exists (plan 1.4)."""

        self.enable_topology()
        self.shared_status.update({
            'amcl_available': True, 'tf_fresh': False,
            'tf': {'healthy': False, 'code': 'TF_STALE',
                   'detail': '定位时间戳过期 0.853s（上限 0.75s）',
                   'combined_age_s': 0.853},
            'scan_fresh': True, 'base_fresh': True,
            'status_mono': time.monotonic(),
        })
        result = self.service.readiness('NAV_ONLY')
        codes = [item['code'] for item in result['blockers']]
        self.assertIn('TF_STALE', codes)
        self.assertEqual(result['localization']['code'], 'TF_STALE')
        self.assertAlmostEqual(result['localization']['age_s'], 0.853)

    def test_stale_status_snapshot_blocks_a_start(self):
        self.enable_topology()
        self.shared_status.update({
            'tf_fresh': True, 'scan_fresh': True, 'base_fresh': True,
            'status_mono': time.monotonic() - 5.0,
        })
        codes = [item['code']
                 for item in self.service.readiness('NAV_ONLY')['blockers']]
        self.assertIn('STATUS_STALE', codes)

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


class OrdinaryPolicyServiceTest(unittest.TestCase):
    """Report 44: plan/create acceptance for ``incoming_heading_v1``.

    The route compiler and the pilot are tested in ``test_ordinary_arrival``;
    this class covers the service gate: one configuration read per request, the
    controller/kind combinations, the preview hash, and the stable error codes.
    """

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
            'status_mono': time.monotonic(),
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
        self.config_path = str(self.root / 'ordinary_stop.json')
        self.service = self._service(self.config_path)
        graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (
                Node('a', 'station', 'A', 1.0, 1.0),
                Node('b', 'station', 'B', 4.0, 1.0),
                Node('c', 'station', 'C', 7.0, 1.0),
            ),
            (Edge('ab', 'a', 'b'), Edge('bc', 'b', 'c'),
             Edge('cb', 'c', 'b'), Edge('ba', 'b', 'a')),
        )
        self.store.save_graph(graph, 0)
        self.enable_topology()

    def _service(self, path):
        return SiteService(
            self.store, self.gateway, self.modes, self.arbiter,
            self.pose_gate, self.command_bus, self.shared_status,
            ordinary_config_path=path)

    def enable_topology(self):
        self.shared_status.update({
            'mode': 'TOPOLOGY',
            'pose_required': False,
            'pose_confirmed': True,
        })
        self.pose_gate.clear()

    def write_config(self, **overrides):
        import json
        data = {
            'schema_version': 1,
            'enabled': True,
            'config_id': 'site-1',
            'map_id': self.map['id'],
            'map_revision': self.map['revision'],
            'graph_revision': self.store.get_graph(
                self.map['id'], self.map['revision']).graph_revision,
            'robot_geometry_hash': 'geom-1',
            'clearance_evidence_id': 'clear-1',
            'ordinary_node_ids': ['a', 'b', 'c'],
            'spin_node_ids': ['a', 'b', 'c'],
            'robot_radius_m': 0.30,
            'clearance_margin_m': 0.05,
        }
        data.update(overrides)
        with open(self.config_path, 'w', encoding='utf-8') as handle:
            json.dump(data, handle)
        return data

    def payload(self, **overrides):
        body = {
            'start_node': 'a',
            'goal_node': 'c',
            'kind': 'NAV_ONLY',
            'pilot_version': 'navigation_v3',
            'arrival_policy': 'incoming_heading_v1',
        }
        body.update(overrides)
        return body

    def test_policy_without_a_configuration_is_refused(self):
        self.service = self._service('')
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(self.payload())
        self.assertEqual(error.exception.code, 'ORDINARY_STOP_CONFIG_INVALID')
        self.assertEqual(error.exception.status, 409)

    def test_disabled_configuration_is_refused(self):
        self.write_config(enabled=False)
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(self.payload())
        self.assertEqual(error.exception.code, 'ORDINARY_STOP_CONFIG_INVALID')

    def test_legacy_and_shadow_controllers_are_refused(self):
        self.write_config()
        for version in (None, 'legacy', 'navigation_v3_shadow'):
            body = self.payload()
            body.pop('pilot_version')
            if version:
                body['pilot_version'] = version
            with self.assertRaises(ApiError) as error:
                self.service.plan_route(body)
            self.assertEqual(error.exception.code,
                             'ARRIVAL_POLICY_UNSUPPORTED', version)

    def test_docking_kinds_are_refused(self):
        self.write_config()
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(self.payload(kind='NAV_DOCK'))
        self.assertEqual(error.exception.code, 'DOCK_GOAL_REQUIRED')
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(self.payload(kind='DOCK_DEBUG'))
        self.assertEqual(error.exception.code, 'ARRIVAL_POLICY_UNSUPPORTED')

    def test_unknown_policy_is_refused(self):
        self.write_config()
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(
                self.payload(arrival_policy='incoming_heading_v9'))
        self.assertEqual(error.exception.code, 'ARRIVAL_POLICY_UNSUPPORTED')
        self.assertEqual(error.exception.status, 422)

    def test_node_without_permission_is_refused(self):
        self.write_config(ordinary_node_ids=['a', 'b'],
                          spin_node_ids=['a', 'b'])
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(self.payload())
        self.assertEqual(error.exception.code, 'NODE_TURN_NOT_ALLOWED')

    def test_stale_graph_binding_is_refused(self):
        self.write_config(graph_revision=0)
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(self.payload())
        self.assertEqual(error.exception.code, 'ORDINARY_STOP_CONFIG_STALE')

    def test_plan_exposes_headings_and_the_preview_hash(self):
        self.write_config()
        plan = self.service.plan_route(self.payload())
        self.assertTrue(plan['safe'])
        self.assertEqual(plan['arrival_policy'], 'incoming_heading_v1')
        self.assertTrue(plan['ordinary_stop']['ready'])
        self.assertEqual(plan['preview_route_hash'],
                         plan['route']['route_hash'])
        points = plan['arrival_points']
        self.assertEqual([point['node_id'] for point in points],
                         ['a', 'b', 'c'])
        self.assertIsNone(points[0]['yaw'])
        self.assertIsNone(points[0]['yaw_deg'])
        self.assertAlmostEqual(points[1]['yaw_deg'], 0.0, places=6)
        self.assertAlmostEqual(points[2]['yaw_deg'], 0.0, places=6)
        self.assertTrue(all(point['spin_allowed'] for point in points))

    def test_create_uses_the_previewed_hash(self):
        self.write_config()
        plan = self.service.plan_route(self.payload())
        mission = self.service.create_mission(
            self.payload(preview_route_hash=plan['preview_route_hash']))
        self.assertEqual(mission['state'], 'ACCEPTED')
        stored = self.store.get_mission(mission['id'])
        self.assertEqual(stored['route']['arrival_policy'],
                         'incoming_heading_v1')
        self.assertEqual(
            stored['route']['points'][1]['stop_role'], 'ordinary_stop')
        self.assertEqual(stored['config_hash'],
                         stored['route']['arrival_config']['config_hash'])

    def test_stale_preview_is_refused_before_queueing(self):
        self.write_config()
        plan = self.service.plan_route(self.payload())
        # The permission file changes between preview and creation.
        self.write_config(config_id='site-2')
        with self.assertRaises(ApiError) as error:
            self.service.create_mission(
                self.payload(preview_route_hash=plan['preview_route_hash']))
        self.assertEqual(error.exception.code, 'PREVIEW_STALE')
        self.assertEqual(self.command_bus.pending(), 0)
        self.assertIsNone(self.store.active_activity())

    def test_client_cannot_shrink_the_geometry_for_the_new_policy(self):
        self.write_config(robot_radius_m=10.0)
        plan = self.service.plan_route(
            self.payload(robot_radius=0.01, clearance_margin=0.0))
        self.assertFalse(plan['safe'])
        self.assertTrue(any('净空' in item for item in plan['errors']))

    def test_legacy_route_has_no_arrival_fields(self):
        plan = self.service.plan_route(
            {'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_ONLY'})
        self.assertTrue(plan['safe'])
        self.assertNotIn('arrival_policy', plan['route'])
        self.assertNotIn('node_id', plan['route']['points'][0])
        self.assertIsNone(plan['arrival_policy'])


class FakeDockingSettings:
    """Minimal saved-config source: one file, one revision, one hash."""

    def __init__(self):
        self.revision = 16
        self.config_hash = '4e92760e26f62e5d'
        # A bound profile always embeds the *complete* saved parameter set;
        # a partial one is refused at preview (DOCK_CONFIG_INVALID).
        self.config = dict(DOCKING_DEFAULTS)
        self.config.update({
            'marker_id': 582, 'marker_size': 0.10,
            'target_distance': 0.23, 'target_gap': 0.0,
        })

    def snapshot(self):
        return {
            'config': dict(self.config), 'revision': self.revision,
            'config_hash': self.config_hash, 'error': '', 'review': [],
            'schema_version': 2,
        }

    def calibration_snapshot(self, with_config=True):
        return {'status': 'none', 'model': None, 'points': [], 'error': ''}

    def bump(self):
        self.revision += 1
        self.config_hash = 'changed-hash'


class DockBindingServiceTest(unittest.TestCase):
    """Plan 72 P1: dock data, saved-config binding, preview refusal."""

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
            'state': 'IDLE', 'mode': 'TOPOLOGY',
            'status_mono': time.monotonic(),
            'pose_required': False, 'pose_confirmed': True,
            # Plan 72 P2: creation of a NAV_DOCK now reaches the mission row,
            # so the pre-check needs the same healthy facts a real page has.
            'tf_fresh': True, 'scan_fresh': True, 'base_fresh': True,
            'imu_bias_ready': True, 'imu_bias_fresh': True,
            'imu_data_fresh': True,
        })
        self.settings = FakeDockingSettings()
        self.service = SiteService(
            self.store, FakeGateway(), ModeManager(), ControlArbiter(),
            PoseGate(), CommandBus(), self.shared_status,
            docking_settings=self.settings)
        self.graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (
                Node('a', 'normal', 'A', 1.0, 1.0),
                Node('b', 'normal', 'B', 4.0, 1.0),
                Node('c', 'dock', 'C', 7.0, 1.0,
                     docking=DockConfig(handover_yaw=0.5)),
            ),
            (Edge('ab', 'a', 'b'), Edge('bc', 'b', 'c'),
             Edge('cb', 'c', 'b'), Edge('ba', 'b', 'a')),
        )
        self.store.save_graph(self.graph, 0)

    def bind(self, **overrides):
        body = {'node_id': 'c', 'base_graph_revision': 1,
                'expected_source_revision': 16,
                'expected_source_hash': '4e92760e26f62e5d'}
        body.update(overrides)
        return self.service.bind_dock_profile('c', body, 'tester')

    def test_unbound_dock_preview_names_the_missing_profile(self):
        with self.assertRaises(ApiError) as error:
            self.service.plan_route({
                'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        self.assertEqual(error.exception.code, 'DOCK_PROFILE_MISSING')
        self.assertEqual(error.exception.status, 422)

    def test_binding_uses_the_saved_snapshot_and_writes_the_graph(self):
        result = self.bind()
        profile = result['profile']
        self.assertEqual(profile['id'], 'dock-c')
        self.assertEqual(profile['revision'], 1)
        self.assertEqual(profile['source_revision'], 16)
        self.assertEqual(profile['source_hash'], '4e92760e26f62e5d')
        self.assertEqual(profile['params']['marker_id'], 582)
        self.assertEqual(profile['target_z'], 0.23)
        self.assertEqual(result['graph'].graph_revision, 2)
        node = [item for item in result['graph'].nodes
                if item.id == 'c'][0]
        self.assertEqual(node.docking.profile_id, 'dock-c')
        self.assertEqual(node.docking.profile_revision, 1)

    def test_rebinding_dock_profile_preserves_station_ip(self):
        binding = self.service.bind_dock_plc('c', {
            'map_id': self.map['id'], 'map_revision': self.map['revision'],
            'base_graph_revision': 1, 'plc_ip': '192.168.1.31',
        })
        result = self.bind(base_graph_revision=binding['graph_revision'])
        dock = next(node.docking for node in result['graph'].nodes if node.id == 'c')
        self.assertEqual(dock.plc_ip, '192.168.1.31')
        self.assertEqual(dock.profile_id, 'dock-c')
        self.assertEqual(dock.handover_yaw, 0.5)

    def test_bound_dock_preview_is_ready(self):
        self.bind()
        plan = self.service.plan_route({
            'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        self.assertTrue(plan['dock']['ready'])
        self.assertEqual(plan['dock']['profile']['id'], 'dock-c')
        self.assertEqual(plan['dock']['handover_yaw'], 0.5)
        self.assertEqual(plan['dock']['forward_strategy'], 'line_v2')
        self.assertEqual(plan['dock']['return']['mode'], 'line_v2')

    def test_legacy_dock_round_trip_without_rebinding(self):
        graph = self.bind(forward_strategy=FORWARD_STRATEGY)['graph']
        for strategy in (None, FORWARD_STRATEGY, 'line_v2'):
            payload = graph_to_dict(graph)
            dock = next(n['docking'] for n in payload['nodes'] if n['id'] == 'c')
            self.assertEqual(dock.pop('forward_strategy'), 'line_v2')
            if strategy is not None:
                dock['forward_strategy'] = strategy
            dock['plc_ip'] = '192.168.10.10'
            self.service.save_graph(payload, graph.graph_revision)
            graph = self.service.get_graph()['graph']
            node = next(n for n in graph.nodes if n.id == 'c')
            self.assertEqual(node.docking.plc_ip, '192.168.10.10')
            self.assertEqual(node.docking.profile_revision, 1)
            self.assertEqual(node.docking.handover_yaw, 0.5)
            snapshot = self.service._dock_snapshot(node)
            self.assertEqual(snapshot['profile']['forward_strategy'], 'line_v2')
        dock['forward_strategy'] = 'invalid'
        with self.assertRaises(ApiError) as error:
            self.service.save_graph(payload, graph.graph_revision)
        self.assertEqual(error.exception.code, 'graph_invalid')

    def test_custom_route_freezes_each_selected_dock(self):
        from test_line_stop_contract import measured_config
        from simple_follower_ros2 import implementation_id
        from simple_follower_ros2.ordinary_arrival import line_stop_config_from_dict

        self.bind()
        active = self.store.get_graph(self.map['id'], self.map['revision'])
        nodes = tuple(
            Node('b', 'dock', 'B', node.x, node.y, docking=DockConfig(handover_yaw=0.))
            if node.id == 'b' else node for node in active.nodes)
        graph = self.store.save_graph(GraphSnapshot(
            active.map_id, active.map_revision, active.graph_revision, nodes, active.edges),
            active.graph_revision)
        self.settings.bump()
        self.settings.config.update(marker_id=583, target_distance=.31)
        graph = self.service.bind_dock_profile('b', {
            'base_graph_revision': graph.graph_revision,
            'expected_source_revision': self.settings.revision,
            'expected_source_hash': self.settings.config_hash,
        }, 'tester')['graph']
        data = measured_config(identity={
            'map_id': graph.map_id, 'map_revision': graph.map_revision,
            'graph_revision': graph.graph_revision,
            'implementation_id': implementation_id.implementation_id(),
        }, permissions={'ordinary_node_ids': ['a', 'b', 'c'], 'spin_node_ids': ['a', 'b', 'c']})
        self.service.line_stop_activated = True
        self.service.ordinary_config = lambda: line_stop_config_from_dict(data)
        request = {
            'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK',
            'ordered_node_ids': ['a', 'b', 'c'], 'dock_stop_indices': [1, 2],
            'execution_profile': 'nav_line_stop_v25',
        }
        preview = self.service.plan_route(request)
        self.assertTrue(preview['safe'], preview['errors'])
        self.assertEqual([dock['node_id'] for dock in preview['dock_stops']], ['b', 'c'])
        self.assertEqual([dock['profile']['marker_id'] for dock in preview['dock_stops']], [583, 582])
        with self.assertRaises(ApiError) as error:
            self.service.plan_route(dict(request, plc_link={'seconds': 5}))
        self.assertEqual(error.exception.code, 'DOCK_SEQUENCE_PLC_UNSUPPORTED')
        single_stop = self.service.plan_route(dict(request, dock_stop_indices=[1]))
        self.assertNotEqual(single_stop['preview_dock_hash'], preview['preview_dock_hash'])
        request.update(preview_route_hash=preview['preview_route_hash'],
                       preview_dock_hash=preview['preview_dock_hash'], request_id='two-docks')
        mission = self.service.create_mission(request)
        self.assertEqual([leg['route']['node_ids'] for leg in mission['dock_snapshot']['legs']],
                         [['a', 'b'], ['b', 'c']])
        self.assertEqual(self.service.create_mission(request)['id'], mission['id'])

    def test_v2_binding_is_frozen_in_the_preview(self):
        result = self.bind(forward_strategy='line_v2')
        node = next(node for node in result['graph'].nodes if node.id == 'c')
        self.assertEqual(node.docking.to_dict()['forward_strategy'], 'line_v2')
        snapshot = self.service._dock_snapshot(node)
        self.assertEqual(snapshot['profile']['forward_strategy'], 'line_v2')
        self.assertIn('v2_near_speed', snapshot['profile']['params'])
        plan = self.service.plan_route({
            'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        self.assertEqual(plan['dock']['forward_strategy'], 'line_v2')
        self.assertEqual(plan['dock']['snapshot_hash'], snapshot['snapshot_hash'])

    def visual_graph(self):
        policy = DockReturn(
            mode='visual_reverse_experiment',
            scene='lab_clear_corridor', rotation_policy='lab_taught_clear_area',
            speed_m_s=0.01, near_speed_m_s=0.005, max_angular_rad_s=0.08,
            turn_yaw=math.pi, turn_rate_rad_s=0.10, turn_timeout_s=60.0)
        graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (
                Node('a', 'normal', 'A', 1.0, 1.0),
                Node('c', 'dock', 'C', 7.0, 1.0,
                     docking=DockConfig(handover_yaw=0.5,
                                        return_policy=policy)),
            ),
            (Edge('ac', 'a', 'c'), Edge('ca', 'c', 'a')),
        )
        self.store.save_graph(graph, 1)

    def test_old_visual_settings_are_preserved_but_line_return_is_effective(self):
        self.visual_graph()
        self.bind(base_graph_revision=2)
        plan = self.service.plan_route({
            'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        dock = plan['dock']
        self.assertTrue(dock['ready'], dock['blockers'])
        self.assertFalse(dock['experimental_return'])
        self.assertEqual(dock['return']['mode'], 'line_v2')
        self.assertIsNone(dock['return']['scene'])
        self.assertIsNone(dock['turn_yaw_deg'])
        self.assertEqual(dock['rear_policy'], 'lidar')
        self.assertIn('后方雷达', dock['mode_notice'])
        mission = self.service.create_mission({
            'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK',
            'preview_dock_hash': plan['preview_dock_hash']})
        snapshot = self.store.get_mission(mission['id'])['dock_snapshot']
        self.assertEqual(snapshot['profile']['forward_strategy'], 'line_v2')
        self.assertEqual(snapshot['return']['mode'],
                         'visual_reverse_experiment')
        self.assertAlmostEqual(snapshot['return']['turn_yaw'], math.pi)
        self.assertEqual(snapshot['return']['near_speed_m_s'], 0.005)

    def test_stale_source_revision_is_refused(self):
        with self.assertRaises(ApiError) as error:
            self.bind(expected_source_revision=15)
        self.assertEqual(error.exception.code, 'DOCK_SETTINGS_STALE')
        self.assertEqual(error.exception.status, 409)

    def test_manual_config_changes_do_not_invalidate_bound_dock(self):
        original = self.bind()['profile']
        self.settings.bump()
        self.settings.config.update(marker_id=583, target_distance=.31)
        plan = self.service.plan_route({
            'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        self.assertTrue(plan['dock']['ready'])
        self.assertEqual(plan['dock']['profile']['marker_id'], original['params']['marker_id'])
        self.assertEqual(plan['dock']['profile']['target_z'], original['target_z'])

    def test_untrained_handover_is_reported(self):
        graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (
                Node('a', 'normal', 'A', 1.0, 1.0),
                Node('c', 'dock', 'C', 7.0, 1.0, docking=DockConfig()),
            ),
            (Edge('ac', 'a', 'c'),),
        )
        self.store.save_graph(graph, 1)
        self.bind(base_graph_revision=2)
        with self.assertRaises(ApiError) as error:
            self.service.plan_route({
                'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        self.assertEqual(
            error.exception.code, 'DOCK_HANDOVER_UNTRAINED')

    def test_nav_dock_creation_requires_the_previewed_dock_hash(self):
        self.bind()
        with self.assertRaises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'})
        self.assertEqual(error.exception.code, 'DOCK_PREVIEW_STALE')
        self.assertEqual(self.command_bus_count(), 0)

    def test_nav_dock_creation_freezes_the_bound_snapshot(self):
        self.bind()
        body = {'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'}
        plan = self.service.plan_route(body)
        self.assertTrue(plan['dock']['ready'])
        self.assertTrue(plan['preview_dock_hash'])
        mission = self.service.create_mission(
            dict(body, preview_dock_hash=plan['preview_dock_hash']))
        self.assertEqual(mission['state'], 'ACCEPTED')
        self.assertEqual(mission['kind'], 'NAV_DOCK')
        self.assertEqual(self.command_bus_count(), 1)
        # The row really carries the frozen dock half, not a later read.
        stored = self.store.get_mission(mission['id'])
        snapshot = stored['dock_snapshot']
        self.assertEqual(snapshot['snapshot_hash'],
                         plan['preview_dock_hash'])
        self.assertEqual(snapshot['schema'], 's100.dock-snapshot/1')
        self.assertEqual(snapshot['profile']['source_hash'],
                         '4e92760e26f62e5d')
        self.assertEqual(snapshot['profile']['params']['marker_id'], 582)
        self.assertEqual(snapshot['handover']['yaw'], 0.5)
        self.assertEqual(snapshot['return']['mode'], 'reverse_only')
        # Changing the saved config afterwards must not rewrite that mission.
        self.settings.bump()
        again = self.store.get_mission(mission['id'])
        self.assertEqual(again['dock_snapshot'], snapshot)

    def test_stale_dock_preview_hash_is_refused(self):
        self.bind()
        body = {'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'}
        self.service.plan_route(body)
        with self.assertRaises(ApiError) as error:
            self.service.create_mission(
                dict(body, preview_dock_hash='deadbeefdeadbeef'))
        self.assertEqual(error.exception.code, 'DOCK_PREVIEW_STALE')
        self.assertEqual(self.command_bus_count(), 0)

    def test_rebinding_is_refused_while_a_dock_mission_runs(self):
        self.bind()
        body = {'start_node': 'a', 'goal_node': 'c', 'kind': 'NAV_DOCK'}
        plan = self.service.plan_route(body)
        self.service.create_mission(
            dict(body, preview_dock_hash=plan['preview_dock_hash']))
        revision = self.store.get_graph(
            self.map['id'], self.map['revision']).graph_revision
        with self.assertRaises(ApiError) as error:
            self.bind(base_graph_revision=revision)
        self.assertEqual(error.exception.code, 'DOCK_MISSION_ACTIVE')

    def command_bus_count(self):
        return self.service.command_bus.pending()


if __name__ == '__main__':
    unittest.main()
