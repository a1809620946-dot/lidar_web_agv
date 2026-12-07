"""HTTP integration tests for the /api/v1 site workbench endpoints."""

import tempfile
import time
import unittest

from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.topology import Edge, GraphSnapshot, Node
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.control import (
    ControlArbiter,
    ModeManager,
)
from simple_follower_ros2.web_backend.pose_gate import PoseGate
from simple_follower_ros2.web_backend.site_service import SiteService
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import PoseBuffer, ScanBuffer

try:
    from aiohttp.test_utils import TestClient, TestServer
except ImportError:  # pragma: no cover
    TestClient = None
    TestServer = None


def write_map(directory):
    root = directory
    (root / 'map.pgm').write_bytes(
        b'P5\n10 10\n255\n' + bytes([254] * 100))
    yaml_path = root / 'map.yaml'
    yaml_path.write_text(
        'image: map.pgm\nmode: trinary\nresolution: 1.0\n'
        'origin: [0,0,0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8')
    return yaml_path


class FakeGateway:
    def control_unit(self, unit, action):
        return None

    def profiles_payload(self, status):
        return {'profiles': []}


@unittest.skipUnless(TestClient is not None, 'aiohttp is not installed')
class SiteAdapterTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from simple_follower_ros2.web_backend.app import create_app

        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.store = SiteStore(self.directory.name)
        self.addCleanup(self.store.close)
        from pathlib import Path
        map_record = self.store.import_map(
            write_map(Path(self.directory.name)), name='warehouse')
        self.store.activate_map(map_record['id'], map_record['revision'])
        self.map = map_record
        self.graph = GraphSnapshot(
            map_record['id'], map_record['revision'], 0,
            (
                Node('a', 'station', 'A', 1.0, 1.0),
                Node('b', 'station', 'B', 4.0, 1.0),
            ),
            (Edge('ab', 'a', 'b'),),
        )
        self.store.save_graph(self.graph, 0)
        self.command_bus = CommandBus()
        self.status = SharedStatus()
        self.status.update({
            'state': 'IDLE',
            'mode': 'TOPOLOGY',
            'status_mono': time.monotonic(),
            'base_available': True,
            'lidar_available': True,
            'amcl_available': True,
            'pose_required': False,
            'pose_confirmed': True,
            'imu_bias_ready': True,
            'imu_bias_fresh': True,
            'imu_data_fresh': True,
        })
        self.arbiter = ControlArbiter()
        self.modes = ModeManager()
        self.pose_gate = PoseGate()
        self.service = SiteService(
            self.store, FakeGateway(), self.modes, self.arbiter,
            self.pose_gate, self.command_bus, self.status)
        self.app = create_app(
            self.command_bus,
            self.status,
            ScanBuffer(),
            PoseBuffer(),
            site_service=self.service,
            arbiter=self.arbiter,
        )
        self.client = TestClient(TestServer(self.app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def test_maps_graph_and_plan(self):
        maps = await self.client.get('/api/v1/maps')
        self.assertEqual(maps.status, 200)
        payload = await maps.json()
        self.assertEqual(payload['active']['id'], self.map['id'])

        graph = await self.client.get('/api/v1/graph')
        self.assertEqual(graph.status, 200)
        graph_body = await graph.json()
        graph_payload = graph_body['graph']
        self.assertEqual(graph_payload['graph_revision'], 1)
        self.assertEqual(graph_body['limits']['robot_radius'], 0.22)
        self.assertEqual(graph_body['limits']['clearance_margin'], 0.05)

        plan = await self.client.post('/api/v1/routes/plan', json={
            'start_node': 'a', 'goal_node': 'b'})
        self.assertEqual(plan.status, 200)
        plan_payload = await plan.json()
        self.assertTrue(plan_payload['safe'])
        self.assertEqual(plan_payload['route']['node_ids'], ['a', 'b'])

    async def test_graph_put_revision_conflict(self):
        response = await self.client.put('/api/v1/graph', json={
            'base_graph_revision': 1,
            'graph': {
                'map_id': self.map['id'],
                'map_revision': self.map['revision'],
                'graph_revision': 1,
                'nodes': [
                    {'id': 'a', 'kind': 'station', 'x': 1.0, 'y': 1.0},
                    {'id': 'b', 'kind': 'station', 'x': 4.0, 'y': 1.0},
                ],
                'edges': [
                    {'id': 'ab', 'from_node': 'a', 'to_node': 'b'},
                ],
            },
        })
        self.assertEqual(response.status, 200)
        self.assertEqual((await response.json())['graph']['graph_revision'], 2)
        again = await self.client.put('/api/v1/graph', json={
            'base_graph_revision': 1,
            'graph': {
                'map_id': self.map['id'],
                'map_revision': self.map['revision'],
                'graph_revision': 1,
                'nodes': [],
                'edges': [],
            },
        })
        self.assertEqual(again.status, 409)

    async def test_dock_plc_binding_is_saved_per_node_on_the_active_map(self):
        response = await self.client.get('/api/v1/graph')
        graph = (await response.json())['graph']
        for node in graph['nodes']:
            node['kind'] = 'dock'
        response = await self.client.put('/api/v1/graph', json={
            'base_graph_revision': 1, 'graph': graph,
        })
        self.assertEqual(response.status, 200)
        graph = (await response.json())['graph']
        body = {
            'map_id': graph['map_id'], 'map_revision': graph['map_revision'],
            'base_graph_revision': graph['graph_revision'],
        }

        async def bind(node_id, address, **changes):
            return await self.client.put(
                f'/api/v1/docks/{node_id}/plc-binding',
                json={**body, 'plc_ip': address, **changes})

        self.assertEqual((await bind('a', '192.168.1.999')).status, 400)
        self.assertEqual((await bind('a', '192.168.1.31', map_id='old')).status, 409)
        first = await bind('a', ' 192.168.1.31 ')
        self.assertEqual(first.status, 200)
        self.assertEqual(await first.json(), {
            'plc_ip': '192.168.1.31', 'graph_revision': 3,
        })
        self.assertEqual((await bind('b', '192.168.1.32')).status, 409)
        body['base_graph_revision'] = 3
        self.assertEqual((await bind('b', '192.168.1.31')).status, 400)
        self.assertEqual((await bind('b', '192.168.1.32')).status, 200)

        response = await self.client.get('/api/v1/graph')
        graph = (await response.json())['graph']
        self.assertEqual([n['docking']['plc_ip'] for n in graph['nodes']],
                         ['192.168.1.31', '192.168.1.32'])
        graph['nodes'].append({'id': 'c', 'kind': 'dock', 'x': 5.0, 'y': 1.0})
        response = await self.client.put('/api/v1/graph', json={
            'base_graph_revision': 4, 'graph': graph,
        })
        self.assertEqual(response.status, 400)
        self.assertIn('最多配置 2 个', (await response.json())['message'])

        self.assertEqual((await bind('b', '', base_graph_revision=4)).status, 200)
        response = await self.client.get('/api/v1/graph')
        graph = (await response.json())['graph']
        self.assertNotIn('plc_ip', graph['nodes'][1]['docking'])
        self.assertEqual(graph['nodes'][0]['docking']['plc_ip'], '192.168.1.31')

    async def test_mission_create_and_initial_pose(self):
        response = await self.client.post('/api/v1/missions', json={
            'start_node': 'a', 'goal_node': 'b', 'kind': 'NAV_ONLY'})
        self.assertEqual(response.status, 202)
        payload = await response.json()
        self.assertEqual(payload['mission']['state'], 'ACCEPTED')
        self.assertEqual(self.command_bus.pending(), 1)

        pose = await self.client.post(
            '/api/v1/localization/initial-pose', json={
                'map_id': self.map['id'],
                'map_revision': self.map['revision'],
                'x': 1.0, 'y': 1.0, 'yaw': 0.0,
                'confirm': True,
            })
        self.assertEqual(pose.status, 202)
        self.assertEqual(self.command_bus.pending(), 2)

    async def test_motion_readiness_endpoint(self):
        self.status.update({'amcl_available': True, 'tf_fresh': True,
                            'scan_fresh': True, 'base_fresh': True,
                            'status_mono': time.monotonic()})
        response = await self.client.get(
            '/api/v1/motion/readiness?kind=NAV_ONLY')
        self.assertEqual(response.status, 200)
        payload = await response.json()
        self.assertEqual(payload['schema_version'], 4)
        self.assertEqual(payload['kind'], 'NAV_ONLY')
        self.assertIsInstance(payload['blockers'], list)
        self.assertIn('can_start', payload)
        bad = await self.client.get('/api/v1/motion/readiness?kind=FLY')
        self.assertEqual(bad.status, 422)

    async def test_motion_readiness_hides_nothing_when_blocked(self):
        self.status.update({'imu_bias_ready': False, 'lidar_available': False})
        response = await self.client.get(
            '/api/v1/motion/readiness?kind=NAV_ONLY')
        payload = await response.json()
        codes = [item['code'] for item in payload['blockers']]
        self.assertFalse(payload['can_start'])
        self.assertIn('IMU_NOT_CALIBRATED', codes)
        self.assertIn('SCAN_STALE', codes)

    async def test_mission_without_kind_is_rejected(self):
        response = await self.client.post('/api/v1/missions', json={
            'start_node': 'a', 'goal_node': 'b'})
        self.assertEqual(response.status, 422)

    async def test_imu_calibration_endpoints_require_confirmation(self):
        bad = await self.client.post('/api/v1/imu/calibration', json={})
        self.assertEqual(bad.status, 400)
        ok = await self.client.post('/api/v1/imu/calibration', json={
            'stationary_confirmed': True, 'request_id': 'r-1'})
        self.assertEqual(ok.status, 202)
        cancel = await self.client.post(
            '/api/v1/imu/calibration/cancel', json={})
        self.assertEqual(cancel.status, 202)
        allow = await self.client.post(
            '/api/v1/imu/residual/allow', json={})
        self.assertEqual(allow.status, 202)
        revoke = await self.client.post(
            '/api/v1/imu/residual/revoke', json={})
        self.assertEqual(revoke.status, 202)
        actions = [command.action for command in self.command_bus.drain()]
        self.assertEqual(actions, [
            'imu_calibrate', 'imu_cancel',
            'imu_residual_allow', 'imu_residual_revoke'])

    async def test_diagnostics_and_events(self):
        self.store.add_event('info', 'test_event', 'tester')
        diagnostics = await self.client.get('/api/v1/diagnostics')
        self.assertEqual(diagnostics.status, 200)
        self.assertIn('resources', await diagnostics.json())
        events = await self.client.get('/api/v1/events')
        self.assertEqual(events.status, 200)
        self.assertTrue((await events.json())['events'])

    async def test_selfcheck_page_needs_no_javascript(self):
        response = await self.client.get('/status')
        self.assertEqual(response.status, 200)
        self.assertIn('text/html', response.headers['Content-Type'])
        body = await response.text()
        self.assertIn('S100 服务自检', body)
        self.assertIn('底盘 / 雷达', body)
        self.assertIn('部署版本', body)


@unittest.skipUnless(TestClient is not None, 'aiohttp is not installed')
class MapSocketTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        import asyncio
        from simple_follower_ros2.web_backend.app import create_app
        from simple_follower_ros2.web_backend.streams import MapBuffer
        self.asyncio = asyncio
        self.buffer = MapBuffer()
        app = create_app(
            CommandBus(), SharedStatus(), ScanBuffer(), PoseBuffer(),
            map_buffer=self.buffer,
        )
        self.client = TestClient(TestServer(app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def wait_for_release(self):
        for _ in range(60):
            if self.buffer.client_count == 0:
                return True
            await self.asyncio.sleep(0.05)
        return False

    async def test_one_client_and_a_clean_release(self):
        first = await self.client.ws_connect('/ws/map')
        self.assertEqual(self.buffer.client_count, 1)
        second = await self.client.ws_connect('/ws/map')
        payload = await second.receive_json(timeout=5)
        self.assertEqual(payload['code'], 'map_client_full')
        await second.close()
        self.assertEqual(self.buffer.client_count, 1)
        await first.close()
        self.assertTrue(
            await self.wait_for_release(),
            'map client slot was never released')
        # A reconnect after the release must be accepted, otherwise a page
        # reload leaves the mapping tab stuck on "地图客户端已满".
        again = await self.client.ws_connect('/ws/map')
        self.assertEqual(self.buffer.client_count, 1)
        await again.close()
        self.assertTrue(await self.wait_for_release())


if __name__ == '__main__':
    unittest.main()
