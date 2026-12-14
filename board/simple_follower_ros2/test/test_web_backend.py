"""Offline tests for the P0 control-safety skeleton.

No ROS, aiohttp, systemd, vehicle, or network access is required.
"""

import asyncio
import subprocess
from pathlib import Path
import tempfile
import unittest

from simple_follower_ros2.aruco_service import launch_command, supervise
from simple_follower_ros2.teleop import TeleopManager
from simple_follower_ros2.web_backend.commands import (
    CommandBus,
    CommandQueueFull,
    InvalidCommand,
)
from simple_follower_ros2.web_backend.lifecycle import GenerationCounter
from simple_follower_ros2.web_backend.modules import (
    CommandResult,
    JOURNALCTL,
    ModuleControlError,
    PGREP,
    SYSTEMCTL,
    SystemdGateway,
)
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import PoseBuffer, ScanBuffer
from simple_follower_ros2.web_backend.security import (
    SecurityManager,
    hash_password,
)

try:
    from aiohttp.test_utils import TestClient, TestServer
except ImportError:  # pragma: no cover - board dependency, local convenience
    TestClient = None
    TestServer = None


PACKAGE_ROOT = Path(__file__).parents[1] / 'simple_follower_ros2'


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


class FakeRunner:
    def __init__(self, handler=None):
        self.calls = []
        self._handler = handler or (
            lambda argv, timeout: CommandResult(0))

    def __call__(self, argv, timeout):
        self.calls.append((list(argv), timeout))
        return self._handler(list(argv), timeout)


def systemctl_show(active_state='inactive', main_pid='0'):
    return (
        f'ActiveState={active_state}\n'
        f'SubState={"running" if active_state == "active" else "dead"}\n'
        f'MainPID={main_pid}\n'
    )


def active_handler(argv, timeout):
    if argv[0] == SYSTEMCTL:
        return CommandResult(0, systemctl_show('active', '4321'))
    return CommandResult(0)


class FakeController:
    """Stand-in for the ROS-side consumer of the command port."""

    def __init__(self, bus):
        self.bus = bus
        self.state = 'IDLE'
        self.received = []

    def spin_once(self):
        for command in self.bus.drain():
            self.received.append(command.action)
            if command.action == 'estop':
                self.state = 'ESTOP'
            elif command.action == 'cancel':
                self.state = 'IDLE'
            elif command.action == 'navigate' and self.state == 'IDLE':
                self.state = 'COARSE'


class CommandBusTest(unittest.TestCase):
    def test_ordinary_queue_is_bounded_and_high_priority_is_not(self):
        bus = CommandBus(
            normal_capacity=3,
            high_capacity=2,
            tick_limit=2,
            clock=FakeClock(),
            id_factory=SequenceIds(),
        )
        for _index in range(3):
            bus.submit('fine')
        with self.assertRaises(CommandQueueFull):
            bus.submit('fine')
        self.assertEqual(bus.pending_normal(), 3)

        bus.submit('estop')
        self.assertEqual(bus.pending_normal(), 0)
        bus.submit('cancel')
        bus.submit('reset_estop')
        self.assertEqual(bus.pending_high(), 2)
        self.assertGreaterEqual(bus.stats()['dropped_high_priority'], 1)

    def test_stop_discards_queued_navigation_and_drains_first(self):
        bus = CommandBus(tick_limit=8)
        bus.submit('navigate', 'a')
        bus.submit('fine')
        bus.submit('cancel')

        self.assertEqual(bus.pending_normal(), 0)
        batch = bus.drain()
        self.assertEqual([item.action for item in batch], ['cancel'])

        bus.submit('navigate', 'b')
        bus.submit('route', 'to_c')
        bus.submit('estop')
        batch = bus.drain()
        self.assertEqual([item.action for item in batch], ['estop'])
        self.assertEqual(bus.pending(), 0)

    def test_high_priority_is_drained_before_later_normal_work(self):
        bus = CommandBus(tick_limit=8)
        bus.submit('cancel')
        bus.submit('navigate', 'a')
        batch = bus.drain()
        self.assertEqual(
            [item.action for item in batch], ['cancel', 'navigate'])

    def test_zero_limit_still_drains_safety_commands(self):
        bus = CommandBus(tick_limit=8)
        bus.submit('estop')
        bus.submit('navigate', 'a')
        bus.submit('fine')

        batch = bus.drain(0)
        self.assertEqual([item.action for item in batch], ['estop'])
        self.assertEqual(bus.pending_normal(), 2)

    def test_tick_limit_consumes_only_the_configured_batch(self):
        bus = CommandBus(normal_capacity=16, tick_limit=3)
        for _index in range(8):
            bus.submit('fine')

        first = bus.drain()
        self.assertEqual(len(first), 3)
        self.assertEqual(bus.pending_normal(), 5)
        second = bus.drain()
        self.assertEqual(len(second), 3)
        self.assertEqual(bus.pending_normal(), 2)
        third = bus.drain()
        self.assertEqual(len(third), 2)
        self.assertEqual(bus.pending(), 0)

    def test_operation_id_and_injected_clock_are_recorded(self):
        clock = FakeClock(123.5)
        bus = CommandBus(clock=clock, id_factory=SequenceIds())

        command = bus.submit('navigate', 'a')
        self.assertEqual(command.operation_id, 'op-1')
        self.assertEqual(command.accepted_at, 123.5)
        self.assertFalse(command.high_priority)

        stop = bus.submit('estop')
        self.assertEqual(stop.operation_id, 'op-2')
        self.assertTrue(stop.high_priority)

    def test_invalid_commands_are_rejected_without_queueing(self):
        bus = CommandBus()
        for action, value in (
                ('shell', None),
                ('navigate', {}),
                ('navigate', 'x' * 200),
                ('navigate', float('nan')),
        ):
            with self.subTest(action=action, value=value):
                with self.assertRaises(InvalidCommand):
                    bus.submit(action, value)
        self.assertEqual(bus.pending(), 0)

    def test_fake_controller_receives_estop_instead_of_stale_navigation(self):
        bus = CommandBus()
        controller = FakeController(bus)

        bus.submit('navigate', 'a')
        bus.submit('estop')
        controller.spin_once()

        self.assertEqual(controller.received, ['estop'])
        self.assertEqual(controller.state, 'ESTOP')


class SharedStatusTest(unittest.TestCase):
    def test_server_time_does_not_change_revision(self):
        clock = FakeClock(10.0)
        status = SharedStatus(clock=clock)
        first = status.get()
        clock.now = 11.0
        second = status.get()

        self.assertEqual(first['revision'], second['revision'])
        self.assertNotEqual(first['server_time'], second['server_time'])
        self.assertFalse(status.update(first))
        self.assertEqual(status.revision, first['revision'])

    def test_business_change_increments_revision_once(self):
        status = SharedStatus()
        revision = status.revision

        self.assertTrue(status.update({'state': 'IDLE'}))
        self.assertEqual(status.revision, revision + 1)
        self.assertFalse(status.update({'state': 'IDLE'}))
        self.assertEqual(status.revision, revision + 1)

        self.assertTrue(status.update({
            'state': 'IDLE',
            'route_active': True,
        }))
        self.assertEqual(status.revision, revision + 2)

    def test_partial_update_merges_and_reserved_keys_are_ignored(self):
        status = SharedStatus()
        status.update({'state': 'IDLE', 'last_message': 'ready'})
        revision = status.revision

        status.update({'last_message': 'moving'})
        snapshot = status.get()
        self.assertEqual(snapshot['state'], 'IDLE')
        self.assertEqual(snapshot['last_message'], 'moving')

        self.assertFalse(status.update({
            'server_time': 1.0,
            'revision': 999,
        }))
        self.assertEqual(status.revision, revision + 1)
        self.assertNotEqual(status.get()['revision'], 999)


class SystemdGatewayTest(unittest.TestCase):
    def test_snapshot_uses_exact_show_argv(self):
        runner = FakeRunner(lambda argv, timeout: CommandResult(
            0, systemctl_show('inactive')))
        gateway = SystemdGateway(runner=runner)

        snapshot = gateway.module_snapshot('base', {})
        self.assertEqual(snapshot['state'], 'stopped')
        self.assertEqual(runner.calls, [(
            [
                SYSTEMCTL, 'show', 's100-base.service',
                '--property=ActiveState',
                '--property=SubState',
                '--property=MainPID',
            ],
            5,
        )])

    def test_restart_uses_only_the_whitelisted_sudo_argv(self):
        runner = FakeRunner(active_handler)
        gateway = SystemdGateway(runner=runner)

        snapshot = gateway.control(
            'lidar', 'restart', {'lidar_available': True})
        self.assertEqual(snapshot['state'], 'running')
        self.assertEqual(
            runner.calls[1],
            (['sudo', '-n', SYSTEMCTL, 'restart', 's100-lidar.service'], 25),
        )

    def test_unknown_module_or_action_never_runs_a_command(self):
        runner = FakeRunner()
        gateway = SystemdGateway(runner=runner)

        for name, action in (('camera2', 'start'), ('base', 'explode')):
            with self.subTest(name=name, action=action):
                with self.assertRaises(ModuleControlError) as error:
                    gateway.control(name, action, {})
                self.assertEqual(error.exception.status, 404)
        with self.assertRaises(ModuleControlError):
            gateway.module_logs('unknown', '10')
        self.assertEqual(runner.calls, [])

    def test_external_process_detection_uses_fixed_pgrep(self):
        def handler(argv, timeout):
            if argv[0] == SYSTEMCTL:
                return CommandResult(0, systemctl_show('inactive'))
            return CommandResult(0)

        runner = FakeRunner(handler)
        gateway = SystemdGateway(runner=runner)
        snapshot = gateway.module_snapshot('base', {'base_available': True})

        self.assertEqual(snapshot['state'], 'external')
        self.assertEqual(runner.calls[1], ([
            PGREP, '-f', 'turn_on_wheeltec_robot.launch.py',
        ], 3))

    def test_nav_lock_blocks_module_stop_before_any_sudo(self):
        runner = FakeRunner(active_handler)
        gateway = SystemdGateway(runner=runner)

        with self.assertRaises(ModuleControlError) as error:
            gateway.control('base', 'stop', {'nav_available': True})
        self.assertEqual(error.exception.status, 409)
        self.assertTrue(all(call[0][0] != 'sudo' for call in runner.calls))

    def test_logs_are_clamped_and_truncated(self):
        payload = 'x' * (70 * 1024)

        def handler(argv, timeout):
            return CommandResult(0, payload)

        runner = FakeRunner(handler)
        gateway = SystemdGateway(runner=runner)

        logs = gateway.module_logs('base', '9999')
        self.assertEqual(len(logs), 64 * 1024)
        self.assertEqual(logs, payload[-64 * 1024:])
        self.assertEqual(runner.calls[0][0][:4], [
            JOURNALCTL, '-u', 's100-base.service', '-n',
        ])
        self.assertEqual(runner.calls[0][0][4], '300')

        gateway.module_logs('base', '1')
        self.assertEqual(runner.calls[1][0][4], '20')

    def test_runner_timeout_becomes_a_module_error(self):
        def handler(argv, timeout):
            if argv[0] == SYSTEMCTL:
                return CommandResult(0, systemctl_show('active'))
            raise subprocess.TimeoutExpired(argv, timeout)

        gateway = SystemdGateway(runner=FakeRunner(handler))
        with self.assertRaises(ModuleControlError):
            gateway.control('camera', 'restart', {})

    def test_runner_never_uses_a_shell(self):
        text = (
            PACKAGE_ROOT / 'web_backend' / 'modules.py'
        ).read_text(encoding='utf-8')
        self.assertIn('shell=False', text)
        self.assertNotIn('shell=True', text)
        self.assertNotIn('os.system', text)
        self.assertNotIn("'/bin/sh'", text)

    def test_bulk_stop_reverses_order_and_skips_unmanaged(self):
        runner = FakeRunner(active_handler)
        gateway = SystemdGateway(runner=runner)

        results = gateway.control_all('stop', {})
        self.assertEqual(
            [item['name'] for item in results], ['camera', 'lidar', 'base'])
        sudo_services = [
            call[0][-1]
            for call in runner.calls
            if call[0][0] == 'sudo'
        ]
        self.assertEqual(sudo_services, [
            's100-camera.service',
            's100-lidar.service',
            's100-base.service',
        ])


class ArUcoIsolationTest(unittest.TestCase):
    def test_launch_command_is_a_fixed_argv_list(self):
        command = launch_command({
            'ARUCO_MARKER_SIZE': '0.15',
            'ARUCO_MARKER_ID': '7',
        })
        self.assertEqual(command, [
            'ros2', 'launch', 'aruco_ros', 'single.launch.py',
            'marker_size:=0.15',
            'marker_id:=7',
        ])

        with self.assertRaises(ValueError):
            launch_command({'ARUCO_MARKER_SIZE': '0.1; rm -rf /'})
        with self.assertRaises(ValueError):
            launch_command({'ARUCO_MARKER_ID': '../582'})

    def test_detector_exit_returns_a_code_and_does_not_raise(self):
        calls = []

        class FakeProcess:
            def wait(self):
                return 3

        def spawn(command, start_new_session):
            calls.append((command, start_new_session))
            return FakeProcess()

        self.assertEqual(supervise(spawn=spawn, environ={}), 3)
        self.assertEqual(calls[0][0][:3], [
            'ros2', 'launch', 'aruco_ros',
        ])
        self.assertTrue(calls[0][1])

    def test_spawn_failure_is_contained(self):
        def spawn(command, start_new_session):
            raise OSError('aruco missing')

        self.assertEqual(supervise(spawn=spawn, environ={}), 127)

    def test_station_web_no_longer_owns_aruco_lifecycle(self):
        text = (PACKAGE_ROOT / 'station_web.py').read_text(encoding='utf-8')
        for forbidden in (
                '_start_aruco',
                '_stop_process_group',
                'aruco_process',
                'subprocess',
                'Popen',
        ):
            self.assertNotIn(forbidden, text)

    def test_status_survives_a_missing_detector(self):
        status = SharedStatus()
        status.update({'state': 'IDLE', 'aruco_available': False})
        snapshot = status.get()
        self.assertEqual(snapshot['state'], 'IDLE')
        self.assertFalse(snapshot['aruco_available'])


class GenerationGuardTest(unittest.TestCase):
    def test_only_the_current_generation_is_accepted(self):
        generations = GenerationCounter()
        self.assertEqual(generations.value, 0)

        first = generations.issue()
        self.assertTrue(generations.is_current(first))
        second = generations.issue()
        self.assertFalse(generations.is_current(first))
        self.assertTrue(generations.is_current(second))

        generations.invalidate()
        self.assertFalse(generations.is_current(second))
        self.assertFalse(generations.is_current(False))

    def test_nav_callbacks_compare_the_captured_generation(self):
        text = (PACKAGE_ROOT / 'station_demo.py').read_text(encoding='utf-8')
        self.assertIn('def _goal_cb(self, future, generation)', text)
        self.assertIn('def _result_cb(self, future, generation)', text)
        self.assertIn('self.goal_generations.is_current(generation)', text)
        self.assertIn('self.goal_generations.issue()', text)
        self.assertIn('stale_handle.cancel_goal_async()', text)
        self.assertNotIn('wait_for_server(timeout_sec=3.0)', text)
        self.assertIn('server_is_ready()', text)

    def test_controller_exposes_only_the_bounded_command_port(self):
        text = (PACKAGE_ROOT / 'station_demo.py').read_text(encoding='utf-8')
        self.assertIn('def configure_command_bus(self, command_bus)', text)
        self.assertIn('self.command_bus.drain(', text)
        self.assertIn('LEGACY_COMMAND_TICK_LIMIT', text)


class WebAdapterSourceTest(unittest.TestCase):
    def test_http_adapter_submits_only_to_the_command_bus(self):
        text = (
            PACKAGE_ROOT / 'web_backend' / 'app.py'
        ).read_text(encoding='utf-8')
        self.assertNotIn('controller.', text)
        self.assertIn('command_bus.submit(', text)
        self.assertIn('operation_id', text)
        self.assertIn("'revision': shared_status.revision", text)

    def test_status_socket_pushes_on_revision_and_heartbeat(self):
        text = (
            PACKAGE_ROOT / 'web_backend' / 'app.py'
        ).read_text(encoding='utf-8')
        self.assertIn("current['revision'] != previous_revision", text)
        self.assertIn('STATUS_HEARTBEAT_SECONDS', text)
        self.assertNotIn('current != previous', text)

    def test_packaging_includes_the_new_package_and_entry_point(self):
        text = (Path(__file__).parents[1] / 'setup.py').read_text(
            encoding='utf-8')
        self.assertIn('find_packages', text)
        self.assertIn('simple_follower_ros2.aruco_service:main', text)


class FakeGateway:
    def __init__(self):
        self.calls = []

    def modules_payload(self, status):
        return {'modules': [], 'nav_available': False}

    def control(self, name, action, status):
        self.calls.append((name, action))
        return {'name': name, 'state': 'running'}

    def control_all(self, action, status):
        self.calls.append(('all', action))
        return []

    def module_logs(self, name, lines):
        return ''


@unittest.skipUnless(TestClient is not None, 'aiohttp is not installed')
class HttpAdapterTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from simple_follower_ros2.web_backend.app import create_app

        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.command_bus = CommandBus()
        self.status = SharedStatus()
        self.teleop = TeleopManager()
        self.gateway = FakeGateway()
        self.app = create_app(
            self.command_bus,
            self.status,
            ScanBuffer(),
            PoseBuffer(),
            teleop_manager=self.teleop,
            stations={
                'a': {
                    'x': 0.0,
                    'y': 0.0,
                    'oz': 0.0,
                    'ow': 1.0,
                    'enabled': True,
                },
            },
            routes_dir=self.directory.name,
            systemd_gateway=self.gateway,
        )
        self.client = TestClient(TestServer(self.app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def test_task_returns_operation_id_and_revision(self):
        response = await self.client.post('/api/tasks', json={'station': 'a'})
        self.assertEqual(response.status, 202)
        payload = await response.json()

        self.assertEqual(payload['accepted'], 'a')
        self.assertTrue(payload['operation_id'])
        self.assertEqual(payload['revision'], self.status.revision)
        self.assertEqual(self.command_bus.pending(), 1)

        batch = self.command_bus.drain()
        self.assertEqual(
            [(item.action, item.value) for item in batch],
            [('navigate', 'a')],
        )

    async def test_unknown_station_is_rejected_before_queueing(self):
        response = await self.client.post('/api/tasks', json={'station': 'z'})
        self.assertEqual(response.status, 400)
        self.assertEqual(self.command_bus.pending(), 0)

    async def test_recheck_only_queues_for_idle_fault_with_fresh_feedback(self):
        path = '/api/v1/stop/recheck'
        for state, fresh, estop in [('IDLE', True, False), ('FAULT', False, False),
                                    ('FAULT', True, True)]:
            self.status.update({'state': state, 'base_fresh': fresh, 'estop_active': estop})
            self.assertEqual((await self.client.post(path)).status, 409)
        self.assertEqual(self.command_bus.pending(), 0)
        self.status.update({'state': 'FAULT', 'base_fresh': True, 'estop_active': False})
        self.assertEqual((await self.client.post(path)).status, 202)
        self.assertEqual(self.command_bus.drain()[0].action, 'recheck_stop')

    async def test_estop_discards_pending_navigation(self):
        await self.client.post('/api/tasks', json={'station': 'a'})
        response = await self.client.post('/api/emergency-stop')
        self.assertEqual(response.status, 202)

        self.assertEqual(self.command_bus.pending_normal(), 0)
        batch = self.command_bus.drain()
        self.assertEqual([item.action for item in batch], ['estop'])

    async def test_fine_requires_ready_camera_and_aruco(self):
        response = await self.client.post('/api/tasks/fine')
        self.assertEqual(response.status, 409)
        self.assertEqual(self.command_bus.pending(), 0)

        self.status.update({
            'camera_available': True,
            'aruco_available': True,
        })
        response = await self.client.post('/api/tasks/fine')
        self.assertEqual(response.status, 202)

    async def test_status_socket_pushes_on_business_revision_only(self):
        socket = await self.client.ws_connect('/ws/status')
        first = await socket.receive_json(timeout=1.0)
        self.assertEqual(first['revision'], self.status.revision)

        with self.assertRaises(asyncio.TimeoutError):
            await socket.receive_json(timeout=0.4)

        self.status.update({'state': 'IDLE'})
        changed = await socket.receive_json(timeout=1.0)
        self.assertEqual(changed['state'], 'IDLE')
        self.assertEqual(changed['revision'], self.status.revision)
        await socket.close()

    async def test_fake_controller_applies_accepted_commands(self):
        controller = FakeController(self.command_bus)
        await self.client.post('/api/tasks', json={'station': 'a'})
        await self.client.post('/api/emergency-stop')

        controller.spin_once()
        self.assertEqual(controller.received, ['estop'])
        self.assertEqual(controller.state, 'ESTOP')

    async def test_module_endpoint_uses_injected_gateway(self):
        response = await self.client.post('/api/modules/base/start')
        self.assertEqual(response.status, 202)
        payload = await response.json()
        self.assertEqual(payload['module']['state'], 'running')
        self.assertEqual(self.gateway.calls, [('base', 'start')])


@unittest.skipUnless(TestClient is not None, 'aiohttp is not installed')
class AuthAdapterTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from simple_follower_ros2.web_backend.app import create_app

        self.command_bus = CommandBus()
        self.status = SharedStatus()
        self.security = SecurityManager({
            'enabled': True,
            'session_ttl': 60,
            'allowed_origins': ['http://test.local'],
            'users': {
                'admin': {
                    'role': 'admin',
                    'password_hash': hash_password('admin pass'),
                },
                'viewer': {
                    'role': 'viewer',
                    'password_hash': hash_password('viewer pass'),
                },
            },
        })
        self.app = create_app(
            self.command_bus,
            self.status,
            ScanBuffer(),
            PoseBuffer(),
            teleop_manager=TeleopManager(),
            security=self.security,
        )
        self.client = TestClient(TestServer(self.app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def login(self, user, password):
        response = await self.client.post(
            '/api/v1/auth/login',
            json={'user': user, 'password': password})
        self.assertEqual(response.status, 200)
        return await response.json()

    async def test_login_session_and_logout(self):
        response = await self.client.get('/api/v1/status')
        self.assertEqual(response.status, 401)

        payload = await self.login('admin', 'admin pass')
        self.assertEqual(payload['role'], 'admin')
        session = await self.client.get('/api/v1/auth/session')
        self.assertEqual((await session.json())['role'], 'admin')

        response = await self.client.post(
            '/api/v1/auth/logout',
            headers={
                'Origin': 'http://test.local',
                'X-CSRF-Token': payload['csrf_token'],
            })
        self.assertEqual(response.status, 200)
        self.assertEqual(
            (await self.client.get('/api/v1/status')).status, 401)

    async def test_mutation_requires_csrf_and_origin(self):
        payload = await self.login('admin', 'admin pass')
        response = await self.client.post('/api/v1/estop')
        self.assertEqual(response.status, 403)

        response = await self.client.post(
            '/api/v1/estop',
            headers={
                'Origin': 'http://test.local',
                'X-CSRF-Token': payload['csrf_token'],
            })
        self.assertEqual(response.status, 202)
        self.assertEqual(self.command_bus.pending_high(), 1)

    async def test_viewer_cannot_control_modules(self):
        payload = await self.login('viewer', 'viewer pass')
        response = await self.client.post(
            '/api/modules/base/start',
            headers={
                'Origin': 'http://test.local',
                'X-CSRF-Token': payload['csrf_token'],
            })
        self.assertEqual(response.status, 403)

    async def test_bad_password_is_rejected(self):
        response = await self.client.post(
            '/api/v1/auth/login',
            json={'user': 'admin', 'password': 'wrong'})
        self.assertEqual(response.status, 401)


if __name__ == '__main__':
    unittest.main()
