"""Offline regression for the conveyor HTTP API -> CommandBus contract.

Plan 123 C01/C02/C07/C08/C09.  Every test drives the *real* FastAPI-ish aiohttp
app, the real role checks and the real ``CommandBus``; nothing here imports
Hobot.GPIO, talks to a board or writes a real output.
"""

import tempfile
import time
import unittest
from pathlib import Path

from simple_follower_ros2.conveyor_control import ConveyorOperationLog
from simple_follower_ros2.conveyor_manual import (
    MANUAL_DEFAULT_SECONDS,
    MANUAL_MAX_SECONDS,
    MANUAL_MIN_SECONDS,
    manual_payload,
    parse_manual_payload,
)
from simple_follower_ros2.conveyor_tasks import ConveyorTaskStore
from simple_follower_ros2.teleop import TeleopManager
from simple_follower_ros2.web_backend.commands import (
    CommandBus,
    CommandQueueFull,
    InvalidCommand,
)
from simple_follower_ros2.web_backend.plc_link import BRIDGE_PROTOCOL, PlcLink
from simple_follower_ros2.web_backend.security import SecurityManager, hash_password
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import PoseBuffer, ScanBuffer

try:
    from aiohttp.test_utils import TestClient, TestServer
except ImportError:  # pragma: no cover - board dependency, local convenience
    TestClient = None
    TestServer = None


CONVEYOR_READY = {
    'available': True,
    'reason': '',
    'outputs': {channel: False for channel in range(8)},
    'interlock': None,
    'task': {'active': False, 'index': 0, 'count': 0, 'mission_id': None,
             'error': '', 'remaining_s': None},
    'manual_active': False,
    'operation': None,
    'operations': [],
}


class PlcNativeOutputsTest(unittest.TestCase):
    def test_handoff_with_controller_channel_numbers(self):
        link = PlcLink()
        worker = 'worker-for-test-001'
        mission_id = 'mission-test'
        status = {
            'state': 'CONVEYOR_TASK', 'mode': 'TOPOLOGY', 'mission_id': mission_id,
            'status_mono': time.monotonic(), 'base_fresh': True,
            'pose_confirmed': True, 'tf_fresh': True,
            'conveyor': {**CONVEYOR_READY, 'plc_handoff': mission_id},
        }
        heartbeat = {'worker': worker, 'protocol': BRIDGE_PROTOCOL, 'plc_online': True}
        link.heartbeat(heartbeat, status)
        link.reserve('request-test', 'n2', 3)
        mission = {'id': mission_id, 'kind': 'NAV_DOCK', 'goal_node': 'n2',
                   'state': 'RUNNING', 'phase': 'PLC_HANDOFF', 'route': {'plc_handoff': True}}
        link.finish_queue(mission)
        owner = {'mission_id': mission_id, 'worker': worker}
        link.progress({**owner, 'phase': 'WAITING_STATION'}, status)
        self.assertEqual(link.heartbeat(heartbeat, status)['start_blocker'], '')
        link.progress({**owner, 'phase': 'STARTING_AGV'}, status, mission)
        belt = {**owner, 'action': 'backward', 'seconds': 3}
        self.assertFalse(link.allow_belt(belt, status))
        link.progress({**owner, 'phase': 'PLC_START_ACKED'}, status)
        self.assertTrue(link.allow_belt(belt, status))
        status['conveyor'].update(outputs={**CONVEYOR_READY['outputs'], 6: True},
                                  manual_active=True)
        result = link.progress({**owner, 'phase': 'TRANSFERRING'}, status)
        self.assertEqual(result['job']['phase'], 'TRANSFERRING')


class FakeClock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class SequenceIds:
    def __init__(self):
        self.value = 0

    def __call__(self):
        self.value += 1
        return f'op-{self.value}'


# --------------------------------------------------------------------------
# command bus contract (C01/C02/C08)
# --------------------------------------------------------------------------
class ConveyorCommandContractTest(unittest.TestCase):
    def test_manual_start_is_whitelisted_and_serialized_to_a_string(self):
        bus = CommandBus(id_factory=SequenceIds())

        command = bus.submit('conveyor_manual', 'forward')

        # C01: the action is accepted instead of raising invalid_command.
        self.assertEqual(command.action, 'conveyor_manual')
        # C02: the payload is one canonical bounded string, never a dict.
        self.assertIsInstance(command.value, str)
        self.assertEqual(command.value, 'forward:3')
        self.assertFalse(command.high_priority)
        self.assertEqual(bus.pending_normal(), 1)

    def test_dictionary_payload_is_still_rejected(self):
        bus = CommandBus()

        with self.assertRaises(InvalidCommand):
            bus.submit('conveyor_manual', {'action': 'forward'})
        self.assertEqual(bus.pending(), 0)

    def test_manual_duration_is_bounded_and_never_coerced(self):
        bus = CommandBus()
        accepted = bus.submit('conveyor_manual', 'backward:1.5')
        self.assertEqual(accepted.value, 'backward:1.5')

        self.assertEqual(bus.submit('conveyor_manual', 'forward:60').value, 'forward:60')
        for payload in ('stop', '', 'forward:', 'forward:0', 'forward:60.1',
                        'forward:1e9', 'forward:nan', 'forward:inf', 'reverse',
                        'forward:1:2', ' Forward', 2, True, None,
                        ['forward']):
            with self.subTest(payload=payload):
                with self.assertRaises(InvalidCommand):
                    bus.submit('conveyor_manual', payload)

    def test_stop_is_high_priority_and_purges_queued_starts_only(self):
        bus = CommandBus()
        bus.submit('navigate', 'a')
        bus.submit('conveyor_manual', 'forward')
        bus.submit('conveyor_manual', 'backward')

        stop = bus.submit('conveyor_stop')

        # C08: the stop must overtake the queued starts; the unrelated
        # navigation command must survive.
        self.assertTrue(stop.high_priority)
        self.assertEqual(bus.pending_high(), 1)
        batch = bus.drain()
        self.assertEqual([item.action for item in batch],
                         ['conveyor_stop', 'navigate'])
        self.assertEqual(bus.stats()['dropped_high_priority'], 2)

    def test_stop_without_queued_work_still_drains_first(self):
        bus = CommandBus()
        bus.submit('navigate', 'a')
        bus.submit('conveyor_stop')

        self.assertEqual([item.action for item in bus.drain()],
                         ['conveyor_stop', 'navigate'])

    def test_stop_rejects_a_payload(self):
        bus = CommandBus()
        with self.assertRaises(InvalidCommand):
            bus.submit('conveyor_stop', 'forward')

    def test_queue_full_still_rejects_ordinary_conveyor_start(self):
        bus = CommandBus(normal_capacity=1)
        bus.submit('conveyor_manual', 'forward')
        with self.assertRaises(CommandQueueFull):
            bus.submit('conveyor_manual', 'backward')


# --------------------------------------------------------------------------
# manual pulse protocol / operation log (C07/C10)
# --------------------------------------------------------------------------
class ManualPayloadTest(unittest.TestCase):
    def test_default_and_explicit_durations(self):
        self.assertEqual(parse_manual_payload('forward'),
                         ('forward', MANUAL_DEFAULT_SECONDS))
        self.assertEqual(parse_manual_payload('backward:0.1'), ('backward', 0.1))
        self.assertEqual(parse_manual_payload('forward:3'), ('forward', 3.0))
        self.assertLessEqual(MANUAL_DEFAULT_SECONDS, MANUAL_MAX_SECONDS)
        self.assertGreater(MANUAL_MIN_SECONDS, 0)

    def test_serializer_bounds(self):
        self.assertEqual(manual_payload('forward'), 'forward')
        self.assertEqual(manual_payload('forward', 0.5), 'forward:0.5')
        self.assertEqual(manual_payload('forward', 60), 'forward:60')
        for action, seconds in (('forward', 0), ('forward', 60.01),
                                ('forward', float('nan')), ('stop', None),
                                ('forward', True), ('forward', '1')):
            with self.subTest(action=action, seconds=seconds):
                with self.assertRaises(ValueError):
                    manual_payload(action, seconds)

    def test_operation_log_keeps_the_first_verdict(self):
        clock = FakeClock()
        log = ConveyorOperationLog(limit=3, clock=clock)
        log.note('op-1', 'forward', 'running', '正转中', 1.5)
        clock.now = 101.0
        log.note('op-1', 'forward', 'done', '手动动作到时')
        clock.now = 102.0
        # A later shutdown must not rewrite a finished verdict.
        log.note('op-1', 'forward', 'failed', '急停触发')

        record = log.get('op-1')
        self.assertEqual(record['state'], 'done')
        self.assertEqual(record['message'], '手动动作到时')
        self.assertEqual(record['seconds'], 1.5)
        self.assertEqual(record['age_s'], 1.0)
        self.assertEqual(log.latest()['operation_id'], 'op-1')

    def test_operation_log_is_bounded_and_newest_first(self):
        log = ConveyorOperationLog(limit=3)
        for index in range(5):
            log.note(f'op-{index}', 'forward', 'done', 'x')
        snapshot = log.snapshot()
        self.assertEqual([item['operation_id'] for item in snapshot],
                         ['op-4', 'op-3', 'op-2'])
        self.assertIsNone(log.get('op-0'))

    def test_empty_operation_id_is_ignored(self):
        log = ConveyorOperationLog()
        self.assertIsNone(log.note('', 'forward', 'done', 'x'))
        self.assertEqual(log.snapshot(), [])


# --------------------------------------------------------------------------
# HTTP API (C01/C02/C07/C09)
# --------------------------------------------------------------------------
@unittest.skipUnless(TestClient is not None, 'aiohttp is not installed')
class ConveyorApiTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from simple_follower_ros2.web_backend.app import create_app

        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.command_bus = CommandBus(id_factory=SequenceIds())
        self.status = SharedStatus({
            'state': 'IDLE', 'estop_active': False, 'teleop_claimed': False,
            'conveyor': dict(CONVEYOR_READY),
        })
        self.store = ConveyorTaskStore(Path(self.directory.name) / 'task.json')
        self.app = create_app(
            self.command_bus,
            self.status,
            ScanBuffer(),
            PoseBuffer(),
            teleop_manager=TeleopManager(),
            conveyor_store=self.store,
        )
        self.client = TestClient(TestServer(self.app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    # -- task config ---------------------------------------------------
    async def test_get_task_returns_config_and_capability(self):
        response = await self.client.get('/api/v1/conveyor/task')
        self.assertEqual(response.status, 200)
        payload = await response.json()
        self.assertEqual(payload['config']['steps'], [])
        self.assertTrue(payload['conveyor']['available'])

    async def test_put_task_persists_the_three_step_recipe(self):
        recipe = {'steps': [
            {'action': 'backward', 'unit': 'seconds', 'value': 3},
            {'action': 'stop', 'unit': 'seconds', 'value': 3},
            {'action': 'forward', 'unit': 'seconds', 'value': 3},
        ]}
        response = await self.client.put('/api/v1/conveyor/task', json=recipe)
        self.assertEqual(response.status, 200)
        saved = (await response.json())['config']
        self.assertEqual([step['action'] for step in saved['steps']],
                         ['backward', 'stop', 'forward'])
        self.assertEqual(self.store.load(), saved)

    async def test_put_task_rejects_degrees_and_bad_values(self):
        for recipe in (
            {'steps': [{'action': 'forward', 'unit': 'degrees', 'value': 90}]},
            {'steps': [{'action': 'forward', 'value': 0}]},
            {'steps': 'not-a-list'},
        ):
            with self.subTest(recipe=recipe):
                response = await self.client.put(
                    '/api/v1/conveyor/task', json=recipe)
                self.assertEqual(response.status, 400)

    async def test_put_task_is_refused_while_a_task_runs(self):
        # C09: the page already disabled save, the endpoint must too.
        busy = dict(CONVEYOR_READY)
        busy['task'] = {'active': True, 'index': 1, 'count': 3,
                        'mission_id': 'm-1', 'error': '', 'remaining_s': 2.0}
        self.status.update({'conveyor': busy})
        response = await self.client.put(
            '/api/v1/conveyor/task',
            json={'steps': [{'action': 'forward', 'value': 1}]})
        self.assertEqual(response.status, 409)
        self.assertEqual(self.store.load()['steps'], [])

    async def test_put_task_is_refused_while_the_robot_is_busy(self):
        self.status.update({'state': 'RETURN'})
        response = await self.client.put(
            '/api/v1/conveyor/task',
            json={'steps': [{'action': 'forward', 'value': 1}]})
        self.assertEqual(response.status, 409)

    # -- manual pulse --------------------------------------------------
    async def test_manual_forward_queues_a_canonical_bus_command(self):
        response = await self.client.post(
            '/api/v1/conveyor/manual',
            json={'action': 'forward', 'seconds': 60})

        self.assertEqual(response.status, 202)
        payload = await response.json()
        self.assertTrue(payload['operation_id'])
        self.assertEqual(payload['conveyor_action'], 'forward')
        batch = self.command_bus.drain()
        self.assertEqual([(item.action, item.value) for item in batch],
                         [('conveyor_manual', 'forward:60')])
        self.assertEqual(batch[0].operation_id, payload['operation_id'])

    async def test_manual_forward_defaults_to_three_seconds(self):
        await self.client.post('/api/v1/conveyor/manual',
                               json={'action': 'forward'})
        self.assertEqual(self.command_bus.drain()[0].value, 'forward:3')

    async def test_manual_stop_uses_the_high_priority_stop_action(self):
        await self.client.post('/api/v1/conveyor/manual',
                               json={'action': 'forward'})
        response = await self.client.post('/api/v1/conveyor/manual',
                                          json={'action': 'stop'})

        self.assertEqual(response.status, 202)
        self.assertTrue((await response.json())['operation_id'])
        batch = self.command_bus.drain()
        self.assertEqual([item.action for item in batch], ['conveyor_stop'])
        self.assertTrue(batch[0].high_priority)
        self.assertEqual(self.command_bus.pending_normal(), 0)

    async def test_manual_stop_is_accepted_even_when_gpio_looks_unavailable(self):
        # A stale status snapshot must not be able to block a stop.
        self.status.update({'conveyor': {'available': False, 'reason': 'GPIO 未初始化'}})
        response = await self.client.post('/api/v1/conveyor/manual',
                                          json={'action': 'stop'})
        self.assertEqual(response.status, 202)
        self.assertEqual([item.action for item in self.command_bus.drain()],
                         ['conveyor_stop'])

    async def test_manual_start_is_refused_when_gpio_is_unavailable(self):
        self.status.update({'conveyor': {'available': False, 'reason': 'GPIO 未初始化'}})
        response = await self.client.post('/api/v1/conveyor/manual',
                                          json={'action': 'forward'})
        self.assertEqual(response.status, 503)
        self.assertEqual(self.command_bus.pending(), 0)

    async def test_manual_rejects_unknown_action_and_out_of_range_duration(self):
        for body in ({'action': 'left'}, {'action': 'forward', 'seconds': 0},
                     {'action': 'forward', 'seconds': 60.1},
                     {'action': 'forward', 'seconds': 'x'}, ['forward']):
            with self.subTest(body=body):
                response = await self.client.post(
                    '/api/v1/conveyor/manual', json=body)
                self.assertEqual(response.status, 400)
        self.assertEqual(self.command_bus.pending(), 0)

    async def test_manual_requires_operator_role(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        bus = CommandBus()
        status = SharedStatus({
            'state': 'IDLE', 'conveyor': dict(CONVEYOR_READY)})
        store = ConveyorTaskStore(Path(directory.name) / 'task.json')
        security = SecurityManager({
            'enabled': True,
            'session_ttl': 60,
            'allowed_origins': ['http://test.local'],
            'users': {
                'admin': {'role': 'admin', 'password_hash': hash_password('admin pass')},
                'viewer': {'role': 'viewer', 'password_hash': hash_password('viewer pass')},
            },
        })
        from simple_follower_ros2.web_backend.app import create_app
        client = TestClient(TestServer(create_app(
            bus, status, ScanBuffer(), PoseBuffer(),
            teleop_manager=TeleopManager(), security=security,
            conveyor_store=store)))
        await client.start_server()
        self.addAsyncCleanup(client.close)

        async def login(user, password):
            payload = (await (await client.post(
                '/api/v1/auth/login',
                json={'user': user, 'password': password})).json())
            return {'Origin': 'http://test.local',
                    'X-CSRF-Token': payload['csrf_token']}

        viewer = await login('viewer', 'viewer pass')
        response = await client.post('/api/v1/conveyor/manual',
                                     json={'action': 'forward'}, headers=viewer)
        self.assertEqual(response.status, 403)
        response = await client.put('/api/v1/conveyor/task',
                                    json={'steps': []}, headers=viewer)
        self.assertEqual(response.status, 403)
        self.assertEqual(bus.pending(), 0)

        admin = await login('admin', 'admin pass')
        response = await client.post('/api/v1/conveyor/manual',
                                     json={'action': 'forward'}, headers=admin)
        self.assertEqual(response.status, 202)
        self.assertEqual(bus.pending(), 1)


if __name__ == '__main__':
    unittest.main()
