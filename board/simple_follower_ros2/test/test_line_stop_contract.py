"""Plan 50 §3: the versioned execution contract, from preview to frozen row.

These tests pin the three things report 49 showed were missing:

* a new NAV_ONLY task cannot be created without naming the law it will run;
* the preview hash, the frozen row and the profile echo cannot disagree;
* a reused ``request_id`` cannot silently return a *different* task.

They drive the production ``SiteService`` over the real ``SiteStore`` (SQLite),
the real topology compiler and the real command bus.  Only sensors and clocks
are absent -- nothing here publishes a velocity.
"""

import json
import math
from pathlib import Path
import tempfile
import time

import pytest

from simple_follower_ros2 import implementation_id as runtime_identity
from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.ordinary_arrival import (
    EXECUTION_PROFILE_LEGACY,
    EXECUTION_PROFILE_NAV_LINE_STOP_V2,
    EXECUTION_PROFILE_NAV_LINE_STOP_V25,
    validate_line_snapshot,
    FAIL_APPROACH_NOT_CAPTURED,
    FAIL_BRAKING_UNVERIFIED,
    FAIL_CONTRACT_UNSUPPORTED,
    FAIL_IMPLEMENTATION_MISMATCH,
    FAIL_PREVIEW_STALE,
    FAIL_PROFILE_MISMATCH,
    FAIL_PROFILE_REQUIRED,
    FAIL_PROFILE_UNSUPPORTED,
    FAIL_REQUEST_CONFLICT,
    FAIL_SEGMENT_TOO_SHORT,
    FAIL_TURN_NOT_ALLOWED,
    OrdinaryStopError,
    line_stop_config_from_dict,
)
from simple_follower_ros2.topology import (
    Edge,
    GraphSnapshot,
    Node,
    compile_route,
)
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.control import (
    ControlArbiter,
    ModeManager,
)
from simple_follower_ros2.web_backend.pose_gate import PoseGate
from simple_follower_ros2.web_backend.site_service import (
    LINE_STOP_ACTIVATE_ENV,
    ApiError,
    SiteService,
)
from simple_follower_ros2.web_backend.state import SharedStatus


TEMPLATE = (Path(__file__).resolve().parents[1]
            / 'parameters' / 'line_stop_v2.template.json')


def write_map(directory):
    root = Path(directory)
    (root / 'map.pgm').write_bytes(b'P5\n10 10\n255\n' + bytes([254] * 100))
    (root / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: 1.0\n'
        'origin: [0,0,0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8')
    return root / 'map.yaml'


class FakeGateway:
    def control_unit(self, unit, action):
        return None

    def service_properties(self, service):
        return {'ActiveState': 'inactive', 'SubState': 'dead', 'MainPID': '0'}

    def profiles_payload(self, status):
        return {'profiles': []}


def measured_config(**overrides):
    """A site file that *is* measured, so ``site_ready`` can be true."""

    data = json.loads(TEMPLATE.read_text(encoding='utf-8'))
    data['enabled'] = True
    data['config_id'] = 'site-50'
    data['identity'].update({
        'map_id': 'warehouse',
        'map_revision': 1,
        'graph_revision': 1,
        'implementation_id': None,
    })
    data['site_measurements'].update({
        'reference_point_id': 'base_footprint',
        'robot_radius_m': 0.30,
        'clearance_margin_m': 0.05,
        'tau_bound_s': 0.25,
        'a_brake_min_m_s2': 0.12,
        'spin_envelope_radius_m': 0.45,
        'measured_at': '2026-11-04T12:00:00+08:00',
        'measured_by': 'site-operator',
    })
    data['evidence'] = {
        'id': 'evidence-50',
        'method': 'tape + stopwatch + odom log',
        'recorded_at': '2026-11-04T12:00:00+08:00',
        'recorded_by': 'site-operator',
        'raw_data': 'evidence/brake-50.csv',
        'test_only': False,
        'applicable_to': 'n2,n3 empty load',
    }
    data['permissions'] = {
        'ordinary_node_ids': ['n2', 'n3'],
        # n1 is the start anchor: no arrival is confirmed there, but the
        # departure rotation happens at it, so it needs spin clearance.
        'spin_node_ids': ['n1', 'n2', 'n3'],
    }
    data['backup_checkpoint_id'] = 'cp-1bf7990d'
    for key, value in overrides.items():
        if key in ('permissions', 'identity', 'site_measurements', 'evidence'):
            data[key].update(value)
        elif key == 'guidance_params':
            data['guidance_params'].update(value)
        else:
            data[key] = value
    return data


class TestLineStopContract:
    @pytest.fixture(autouse=True)
    def setup(self, monkeypatch, tmp_path):
        self.directory = tempfile.TemporaryDirectory()
        self.add_cleanup = self.directory.cleanup
        self.root = Path(self.directory.name)
        self.store = SiteStore(self.root)
        self.map = self.store.import_map(
            write_map(self.root), name='warehouse')
        self.store.activate_map(self.map['id'], self.map['revision'])
        self.graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (
                Node('n1', 'station', 'N1', 2.0, 2.0),
                Node('n2', 'station', 'N2', 4.04, 2.0),
                Node('n3', 'station', 'N3', 4.04, 4.0),
                Node('n4', 'station', 'N4', 6.0, 4.0),
            ),
            (Edge('e12', 'n1', 'n2'), Edge('e23', 'n2', 'n3'),
             Edge('e34', 'n3', 'n4'), Edge('e43', 'n4', 'n3')),
        )
        self.store.save_graph(self.graph, 0)
        self.config_path = self.root / 'line_stop_v2.json'
        self.write_config(measured_config())
        self.shared_status = SharedStatus()
        self.shared_status.update({
            'state': 'IDLE', 'mode': 'TOPOLOGY', 'status_mono': time.monotonic(),
            'base_available': True, 'lidar_available': True,
            'amcl_available': True, 'imu_bias_ready': True,
            'imu_bias_fresh': True, 'imu_data_fresh': True,
            'tf_fresh': True, 'scan_fresh': True, 'base_fresh': True,
            'pose_required': False, 'pose_confirmed': True,
        })
        self.pose_gate = PoseGate()
        self.pose_gate.clear()
        self.command_bus = CommandBus()
        monkeypatch.setattr(
            'simple_follower_ros2.web_backend.site_service.'
            'runtime_identity.implementation_id',
            lambda *args, **kwargs: 'impl-test-0001')
        monkeypatch.delenv(LINE_STOP_ACTIVATE_ENV, raising=False)
        self.service = SiteService(
            self.store, FakeGateway(), ModeManager(), ControlArbiter(),
            self.pose_gate, self.command_bus, self.shared_status,
            ordinary_config_path=str(self.config_path))

    def teardown_method(self, _method):
        self.store.close()
        self.directory.cleanup()

    # -- helpers -------------------------------------------------------
    def write_config(self, data):
        self.config_path.write_text(
            json.dumps(data, ensure_ascii=False), encoding='utf-8')

    def activate(self, monkeypatch):
        monkeypatch.setenv(LINE_STOP_ACTIVATE_ENV, '1')
        self.service = SiteService(
            self.store, FakeGateway(), ModeManager(), ControlArbiter(),
            self.pose_gate, self.command_bus, self.shared_status,
            ordinary_config_path=str(self.config_path))

    def preview(self, **payload):
        body = {'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY'}
        body.update(payload)
        return self.service.plan_route(body)

    def test_ordered_route_is_frozen_and_requires_a_current_preview(self):
        body = {'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
                'execution_profile': EXECUTION_PROFILE_LEGACY,
                'ordered_node_ids': ['n1', 'n2', 'n3', 'n4', 'n3']}
        plan = self.service.plan_route(body)
        assert plan['safe'] is True
        assert list(plan['route']['node_ids']) == body['ordered_node_ids']
        assert list(plan['route']['edge_ids']) == ['e12', 'e23', 'e34', 'e43']
        with pytest.raises(ApiError) as missing:
            self.service.create_mission(body)
        assert missing.value.code == FAIL_PREVIEW_STALE
        with pytest.raises(ApiError) as disconnected:
            self.service.plan_route({**body, 'ordered_node_ids': ['n1', 'n3']})
        assert disconnected.value.code == 'route_unreachable'
        body['preview_route_hash'] = plan['preview_route_hash']
        with pytest.raises(ApiError) as stale:
            self.service.create_mission({**body, 'ordered_node_ids': ['n1', 'n2', 'n3']})
        assert stale.value.code == FAIL_PREVIEW_STALE
        assert self.command_bus.pending() == 0
        mission = self.service.create_mission({**body, 'request_id': 'ordered-route'})
        assert mission['route']['node_ids'] == body['ordered_node_ids']
        assert self.service.create_mission({**body, 'request_id': 'ordered-route'})['id'] == mission['id']
        with pytest.raises(ApiError) as conflict:
            self.service.create_mission({**body, 'request_id': 'ordered-route',
                                         'ordered_node_ids': ['n1', 'n2', 'n3']})
        assert conflict.value.code == FAIL_REQUEST_CONFLICT

    def test_graph_stop_opt_in_admits_new_node_without_bypassing_geometry(self, monkeypatch):
        data = measured_config(evidence={'test_only': True})
        self.write_config(data)
        self.activate(monkeypatch)
        self.service.allow_test_evidence = True
        request = {'goal_node': 'n4', 'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
                   'ordered_node_ids': ['n1', 'n2', 'n3', 'n4']}
        with pytest.raises(ApiError) as locked:
            self.preview(**request)
        assert locked.value.code == FAIL_TURN_NOT_ALLOWED
        data['permissions']['allow_graph_stops'] = True
        self.write_config(data)
        plan = self.preview(**request)
        assert plan['safe'] and plan['permissions']['allow_graph_stops']
        assert plan['arrival_points'][-1]['spin_allowed']
        mission = self.service.create_mission({**request, 'start_node': 'n1',
            'kind': 'NAV_ONLY', 'preview_route_hash': plan['preview_route_hash']})
        assert mission['route']['node_ids'][-1] == 'n4'
        grid = self.store.read_grid(self.map['id'], self.map['revision'])
        original_clear = type(grid).circle_clear
        monkeypatch.setattr(type(grid), 'circle_clear', lambda self, x, y, radius:
                            x < 6 or radius < 0.45)
        blocked = self.preview(**request)
        assert not blocked['safe'] and 'n4' in blocked['errors'][0]
        monkeypatch.setattr(type(grid), 'circle_clear', original_clear)
        data['evidence']['test_only'] = False
        with pytest.raises(OrdinaryStopError):
            line_stop_config_from_dict(data)

    # -- staged / site readiness --------------------------------------
    def test_staged_capability_is_not_ready_and_refuses_creation(self):
        block = self.service.capabilities()['line_stop_v2']
        assert block['supported'] is True
        assert block['staged'] is True
        assert block['activated'] is False
        assert block['software_ready'] is True
        assert block['site_ready'] is True
        assert block['ready'] is False
        with pytest.raises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
                'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2})
        assert error.value.code == FAIL_PROFILE_UNSUPPORTED
        assert error.value.status == 409

    def test_unmeasured_template_blocks_site_ready_even_when_activated(
            self, monkeypatch):
        template = json.loads(TEMPLATE.read_text(encoding='utf-8'))
        template['identity'].update({'map_id': 'warehouse',
                                     'map_revision': 1, 'graph_revision': 1})
        self.write_config(template)
        self.activate(monkeypatch)
        block = self.service.capabilities()['line_stop_v2']
        assert block['activated'] is True
        assert block['site_ready'] is False
        assert block['ready'] is False
        codes = {item['code'] for item in block['blockers']}
        assert FAIL_BRAKING_UNVERIFIED in codes
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert error.value.code in (FAIL_BRAKING_UNVERIFIED, 'ORDINARY_STOP_CONFIG_INVALID')
        # The template's own parse stays honest: candidate numbers never become
        # "measured" just because a test loaded the file.
        config = line_stop_config_from_dict(template)
        assert config.site_ready() is False

    def test_activated_requires_an_explicit_profile_for_new_tasks(
            self, monkeypatch):
        self.activate(monkeypatch)
        block = self.service.capabilities()['line_stop_v2']
        assert block['ready'] is True
        assert block['staged'] is False
        with pytest.raises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY'})
        assert error.value.code == FAIL_PROFILE_REQUIRED
        # An explicit compatibility choice is still possible, and labelled.
        mission = self.service.create_mission({
            'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
            'execution_profile': EXECUTION_PROFILE_LEGACY})
        assert mission['route'].get('execution_profile') == (
            EXECUTION_PROFILE_LEGACY)
        assert mission['legacy_compat'] is True
        assert '未按本版验收' in mission['profile_label']

    # -- preview / create ---------------------------------------------
    def test_preview_freezes_profile_policies_and_hash(self, monkeypatch):
        self.activate(monkeypatch)
        plan = self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert plan['safe'] is True
        assert plan['execution_profile'] == EXECUTION_PROFILE_NAV_LINE_STOP_V2
        assert plan['guidance_policy'] == 'line_capture_v1'
        assert plan['arrival_policy'] == 'incoming_heading_v2'
        assert plan['contract_version'] == '50.1'
        assert plan['implementation_id'] == 'impl-test-0001'
        assert plan['config_hash'] == plan['route']['config_hash']
        assert plan['preview_route_hash'] == plan['route']['route_hash']
        assert plan['legacy_compat'] is False
        assert plan['permissions']['ordinary_node_ids'] == ['n2', 'n3']
        assert plan['reference_point']['reference_point_id'] == 'base_footprint'
        points = plan['arrival_points']
        assert points[0]['stop_role'] == 'start_anchor'
        assert points[0]['yaw'] is None
        assert points[1]['node_id'] == 'n2'
        assert points[1]['yaw'] == pytest.approx(0.0, abs=1e-9)
        assert points[2]['yaw'] == pytest.approx(math.pi / 2.0, abs=1e-9)
        assert all(point['spin_allowed'] for point in points[1:])
        assert plan['segment_capabilities']
        assert all(item['ok'] for item in plan['segment_capabilities'])

    def test_create_needs_the_previewed_hash(self, monkeypatch):
        self.activate(monkeypatch)
        payload = {
            'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2}
        with pytest.raises(ApiError) as error:
            self.service.create_mission(dict(payload))
        assert error.value.code == FAIL_PREVIEW_STALE

        plan = self.preview(**{k: v for k, v in payload.items()
                               if k not in ('start_node', 'goal_node', 'kind')})
        wrong = dict(payload, preview_route_hash='0' * 64)
        with pytest.raises(ApiError) as error:
            self.service.create_mission(wrong)
        assert error.value.code == FAIL_PREVIEW_STALE

        mission = self.service.create_mission(
            dict(payload, preview_route_hash=plan['preview_route_hash']))
        stored = self.service.get_mission(mission['id'])
        assert stored['route']['execution_profile'] == (
            EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert stored['route']['guidance_policy'] == 'line_capture_v1'
        assert stored['route']['arrival_config']['policy'] == (
            'incoming_heading_v2')
        assert stored['route']['points'][1]['yaw_source'] == 'incoming_edge'
        assert stored['route']['points'][1]['spin_allowed'] is True
        assert mission['requested_profile'] == (
            EXECUTION_PROFILE_NAV_LINE_STOP_V2)

    def test_request_id_is_idempotent_only_for_the_same_request(self,
                                                                monkeypatch):
        self.activate(monkeypatch)
        plan = self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        payload = {
            'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
            'preview_route_hash': plan['preview_route_hash'],
            'request_id': 'req-50-1',
        }
        first = self.service.create_mission(dict(payload))
        again = self.service.create_mission(dict(payload))
        assert again['id'] == first['id']
        assert self.command_bus.pending() == 1
        # Same id, different goal: a conflict, not the old task.
        with pytest.raises(ApiError) as error:
            self.service.create_mission(dict(
                payload, goal_node='n4'))
        assert error.value.code in (FAIL_REQUEST_CONFLICT, FAIL_PREVIEW_STALE,
                                    'route_unreachable')
        # Same id, different profile: also a conflict.
        with pytest.raises(ApiError) as error:
            self.service.create_mission(dict(
                payload, execution_profile=EXECUTION_PROFILE_LEGACY))
        assert error.value.code in (FAIL_REQUEST_CONFLICT, FAIL_PREVIEW_STALE)

    def test_changed_configuration_invalidates_the_old_preview(self,
                                                               monkeypatch):
        self.activate(monkeypatch)
        plan = self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        changed = measured_config()
        changed['site_measurements']['tau_bound_s'] = 0.40
        self.write_config(changed)
        payload = {
            'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
            'preview_route_hash': plan['preview_route_hash'],
        }
        with pytest.raises(ApiError) as error:
            self.service.create_mission(payload)
        assert error.value.code == FAIL_PREVIEW_STALE

    # -- refusals ------------------------------------------------------
    def test_unknown_profile_and_field_conflicts_are_refused(self,
                                                             monkeypatch):
        self.activate(monkeypatch)
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile='nav_line_stop_v9')
        assert error.value.code == FAIL_PROFILE_UNSUPPORTED
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2,
                         arrival_policy='incoming_heading_v1')
        assert error.value.code == FAIL_PROFILE_MISMATCH
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2,
                         guidance_policy='line_capture_v9')
        assert error.value.code == FAIL_PROFILE_MISMATCH

    def test_v2_profile_refuses_non_nav_only_kinds(self, monkeypatch):
        self.activate(monkeypatch)
        with pytest.raises(ApiError) as error:
            self.preview(kind='NAV_DOCK',
                         execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        # A normal endpoint is refused as a dock *before* profile expansion;
        # the specific dock error is the useful one for the operator.
        assert error.value.code == 'DOCK_GOAL_REQUIRED'

    def test_v2_profile_allows_a_dock_goal(self, monkeypatch):
        self.activate(monkeypatch)
        expanded = self.service._execution_profile(
            {'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2},
            'NAV_DOCK', dock_goal=True)
        assert expanded['arrival_policy'] == 'incoming_heading_v2'
        with pytest.raises(ApiError) as error:
            self.service._execution_profile(
                {'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2},
                'DOCK_DEBUG', dock_goal=False)
        assert error.value.code == FAIL_PROFILE_UNSUPPORTED

    def test_unknown_contract_is_refused(self, monkeypatch):
        data = measured_config()
        data['identity']['contract_version'] = '99.9'
        self.write_config(data)
        self.activate(monkeypatch)
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert error.value.code == FAIL_CONTRACT_UNSUPPORTED

    def test_declared_implementation_mismatch_is_refused(self, monkeypatch):
        data = measured_config()
        data['identity']['implementation_id'] = 'impl-deadbeef'
        self.write_config(data)
        self.activate(monkeypatch)
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert error.value.code == FAIL_IMPLEMENTATION_MISMATCH

    def test_test_profile_binds_current_identity_and_executes_same_snapshot(
            self, monkeypatch):
        from simple_follower_ros2.ordinary_arrival import validate_line_snapshot
        from simple_follower_ros2.waypoint_pilot import route_data_from_payload
        data = measured_config(identity={
            'implementation_id': 'impl-old', 'graph_revision': 0},
            evidence={'test_only': True})
        self.write_config(data)
        original = self.config_path.read_bytes()
        self.activate(monkeypatch)
        self.service.allow_test_evidence = True
        block = self.service.capabilities()['line_stop_v2']
        assert block['ready'] and block['test_only_evidence']
        assert block['production_ready'] is False
        assert block['declared_implementation_id'] == 'impl-old'
        plan = self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        snapshot = plan['route']['arrival_config']
        assert snapshot['implementation_id'] == 'impl-test-0001'
        assert snapshot['graph_revision'] == 1
        assert snapshot['map_id'] == self.map['id']
        assert snapshot['evidence']['test_only'] is True
        assert snapshot['evidence']['runtime_binding']['source_identity'][
            'graph_revision'] == 0
        route = route_data_from_payload(plan['route'], name='test', station='n3')
        validate_line_snapshot(
            snapshot, route.points, tuple(plan['route']['node_ids']),
            self.service.ordinary_config(), implementation_id='impl-test-0001',
            allow_test_evidence=True)
        mission = self.service.create_mission({
            'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
            'preview_route_hash': plan['preview_route_hash']})
        assert self.store.get_mission(mission['id'])['route_hash'] == plan[
            'preview_route_hash']
        assert self.config_path.read_bytes() == original

    def test_auto_binding_keeps_permissions_and_stale_preview_checks(
            self, monkeypatch):
        data = measured_config(identity={'implementation_id': 'impl-old'},
                               evidence={'test_only': True})
        self.write_config(data)
        self.activate(monkeypatch)
        self.service.allow_test_evidence = True
        plan = self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        data['config_id'] = 'changed-after-preview'
        self.write_config(data)
        with pytest.raises(ApiError) as error:
            self.service.create_mission({
                'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
                'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
                'preview_route_hash': plan['preview_route_hash']})
        assert error.value.code == FAIL_PREVIEW_STALE
        assert self.command_bus.pending() == 0
        data['permissions']['spin_node_ids'] = ['n1']
        self.write_config(data)
        with pytest.raises(ApiError):
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        legacy = self.preview(execution_profile=EXECUTION_PROFILE_LEGACY)
        assert legacy['execution_profile'] == EXECUTION_PROFILE_LEGACY
        assert 'arrival_config' not in legacy['route']
        assert 'arrival_policy' not in legacy['route']

    def test_test_binding_requires_existing_test_opt_in(self, monkeypatch):
        self.write_config(measured_config(
            identity={'implementation_id': 'impl-old'},
            evidence={'test_only': True}))
        self.activate(monkeypatch)
        assert self.service.capabilities()['line_stop_v2']['ready'] is False
        with pytest.raises(ApiError):
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)

    def test_measured_config_stays_bound_even_with_test_opt_in(self, monkeypatch):
        self.write_config(measured_config(identity={'graph_revision': 0}))
        self.activate(monkeypatch)
        self.service.allow_test_evidence = True
        block = self.service.capabilities()['line_stop_v2']
        assert block['ready'] is False
        assert block['runtime_binding'] is None
        with pytest.raises(ApiError):
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)

    def test_unapproved_node_and_short_edge_are_refused(self, monkeypatch):
        data = measured_config()
        data['permissions'] = {'ordinary_node_ids': ['n2'],
                              'spin_node_ids': ['n1', 'n2']}
        self.write_config(data)
        self.activate(monkeypatch)
        with pytest.raises(ApiError) as error:
            self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert error.value.status == 409

        # An edge long enough for the graph but not for the entry speed that
        # this site file declares must be refused at preview, not mid-motion.
        graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 1,
            (Node('n1', 'station', 'N1', 2.0, 2.0),
             Node('short', 'station', 'S', 2.10, 2.0)),
            (Edge('e1s', 'n1', 'short'),),
        )
        self.store.save_graph(graph, 1)
        data = measured_config()
        data['identity']['graph_revision'] = 2
        data['permissions'] = {'ordinary_node_ids': ['short'],
                              'spin_node_ids': ['n1', 'short']}
        data['guidance_params'].update({'approach_v_max': 0.5,
                                        'v_max': 0.5})
        self.write_config(data)
        self.activate(monkeypatch)
        with pytest.raises(ApiError) as error:
            self.preview(goal_node='short',
                         execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert error.value.code == FAIL_SEGMENT_TOO_SHORT

    # -- evidence ------------------------------------------------------
    def test_mission_evidence_exports_the_frozen_identity(self, monkeypatch):
        self.activate(monkeypatch)
        plan = self.preview(execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        mission = self.service.create_mission({
            'start_node': 'n1', 'goal_node': 'n3', 'kind': 'NAV_ONLY',
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
            'preview_route_hash': plan['preview_route_hash'],
        })
        evidence = self.service.mission_evidence(mission['id'])
        assert evidence['schema'] == 's100.mission-evidence/1'
        identity = evidence['identity']
        assert identity['execution_profile'] == (
            EXECUTION_PROFILE_NAV_LINE_STOP_V2)
        assert identity['arrival_policy'] == 'incoming_heading_v2'
        assert identity['contract_version'] == '50.1'
        assert identity['implementation_id'] == 'impl-test-0001'
        assert identity['config_hash'] == plan['config_hash']
        assert evidence['summary']['node_count'] == 3
        assert evidence['summary']['state'] == 'ACCEPTED'
        assert any(event['kind'] == 'mission_created'
                   for event in evidence['events'])


def test_runtime_identity_is_a_digest_not_a_git_hash():
    identity = runtime_identity.implementation_id()
    assert identity.startswith('impl-') and len(identity) == 21
    snapshot = runtime_identity.snapshot()
    assert snapshot['schema'] == 's100.implementation/1'
    assert snapshot['files']
    paths = [item['path'] for item in snapshot['files']]
    assert 'line_capture_pilot.py' in paths
    assert 'path_guidance.py' in paths
    assert runtime_identity.matches(identity) is True
    assert runtime_identity.matches('impl-000000000000') is False


def test_line_stop_config_hash_is_sensitive_to_measurements():
    base = line_stop_config_from_dict(measured_config())
    same = line_stop_config_from_dict(measured_config())
    assert base.config_hash() == same.config_hash()
    changed = line_stop_config_from_dict(
        measured_config(site_measurements={'tau_bound_s': 0.9}))
    assert changed.config_hash() != base.config_hash()
    # The hash covers the guidance numbers too.
    tuned = line_stop_config_from_dict(
        measured_config(guidance_params={'k_cross': 5.0}))
    assert tuned.config_hash() != base.config_hash()


def test_v25_preview_only_merges_automatic_collinear_waypoints():
    raw = measured_config()
    raw['permissions']['ordinary_node_ids'] = ['n1', 'n2', 'n3']
    raw['permissions']['spin_node_ids'] = ['n1', 'n2', 'n3']
    config = line_stop_config_from_dict(raw)
    for y, ordered, want in [(0., None, 'pass_through'),
                             (0., ['n1', 'n2', 'n3'], 'ordinary_stop'),
                             (1., None, 'ordinary_stop')]:
        graph = GraphSnapshot('warehouse', 1, 1,
                              (Node('n1'), Node('n2', x=2.), Node('n3', x=4., y=y)),
                              (Edge('e1', 'n1', 'n2'), Edge('e2', 'n2', 'n3')))
        route = compile_route(graph, 'n1', 'n3', 'warehouse', 1, ordinary_config=config,
                              implementation_id=config.implementation_id,
                              execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V25,
                              ordered_node_ids=ordered)
        assert route.points[1].stop_role == want
        assert route.points[-1].stop_role == 'ordinary_stop'
        args = (route.arrival_config, route.points, route.node_ids, config)
        assert validate_line_snapshot(*args, execution_profile=route.execution_profile)
        if want == 'pass_through':
            with pytest.raises(OrdinaryStopError, match='连续通过条件无效'):
                validate_line_snapshot(*args, execution_profile=EXECUTION_PROFILE_NAV_LINE_STOP_V2)
