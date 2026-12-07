"""Tests for the bounded Web teleop state and output decisions."""

from pathlib import Path
import tempfile
import threading
import unittest

from simple_follower_ros2.teleop import (
    TeleopError,
    TeleopManager,
    TeleopRateLimiter,
    TeleopVelocityController,
)


class ManualClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class TestTeleopManager(unittest.TestCase):
    def test_output_requires_explicit_valid_environment(self):
        manager = TeleopManager.from_environment({})

        self.assertEqual(manager.mode, 'dry_run')
        self.assertIs(manager.output_enabled, False)
        live = TeleopManager.from_environment({
            'STATION_TELEOP_OUTPUT': 'enabled',
            'STATION_TELEOP_LINEAR_SPEED': '0.08',
            'STATION_TELEOP_ANGULAR_SPEED': '0.30',
        })
        self.assertEqual(live.mode, 'live')
        self.assertIs(live.output_enabled, True)
        self.assertEqual((live.linear_speed, live.angular_speed), (0.08, 0.3))

        with self.assertRaises(RuntimeError):
            TeleopManager.from_environment({
                'STATION_TELEOP_OUTPUT': 'unexpected',
            })
        with self.assertRaises(ValueError):
            TeleopManager.from_environment({
                'STATION_TELEOP_OUTPUT': 'enabled',
                'STATION_TELEOP_LINEAR_SPEED': '0.21',
            })

    def test_user_config_is_explicit_and_environment_wins(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'teleop.json'
            config.write_text(
                '{"output":"enabled","linear_speed":0.09,'
                '"angular_speed":0.31}',
                encoding='utf-8',
            )
            manager = TeleopManager.from_environment(
                {}, config_path=config)
            self.assertIs(manager.output_enabled, True)
            self.assertEqual(
                (manager.linear_speed, manager.angular_speed),
                (0.09, 0.31),
            )

            disabled = TeleopManager.from_environment({
                'STATION_TELEOP_OUTPUT': 'disabled',
            }, config_path=config)
            self.assertIs(disabled.output_enabled, False)

            config.write_text('{"unknown":true}', encoding='utf-8')
            with self.assertRaises(RuntimeError):
                TeleopManager.from_environment({}, config_path=config)

    def test_single_owner_release_and_reclaim(self):
        manager = TeleopManager()

        self.assertIs(manager.claim('first')['owner'], True)
        with self.assertRaisesRegex(TeleopError, 'another client') as error:
            manager.claim('second')
        self.assertEqual(error.exception.code, 'controller_busy')
        self.assertIs(manager.release('second'), False)
        self.assertIs(manager.release('first', 'socket_closed'), True)
        self.assertIs(manager.claim('second')['owner'], True)

    def test_input_is_latest_only_and_deadman_clears_axes(self):
        manager = TeleopManager(clock=ManualClock())
        manager.claim('client')

        state = manager.apply_input('client', 0, 1, -1, True)
        self.assertEqual(
            (state['forward'], state['turn'], state['deadman']),
            (1, -1, True),
        )

        state = manager.apply_input('client', 1, -1, 1, False)
        self.assertEqual(
            (state['forward'], state['turn'], state['deadman']),
            (0, 0, False),
        )

        for seq in range(2, 10_002):
            manager.apply_input('client', seq, seq % 3 - 1, 0, True)
        state = manager.snapshot('client')
        self.assertEqual(state['last_seq'], 10_001)
        self.assertFalse(hasattr(manager, 'queue'))

    def test_invalid_input_does_not_mutate_state(self):
        cases = [
            ('forward', 2, 'invalid_input'),
            ('forward', True, 'invalid_input'),
            ('turn', -2, 'invalid_input'),
            ('turn', False, 'invalid_input'),
            ('deadman', 1, 'invalid_deadman'),
            ('seq', True, 'invalid_sequence'),
            ('seq', -1, 'invalid_sequence'),
            ('seq', 9_007_199_254_740_992, 'invalid_sequence'),
        ]
        for field, value, code in cases:
            with self.subTest(field=field, value=value):
                manager = TeleopManager()
                manager.claim('client')
                before = manager.snapshot('client')
                payload = {
                    'seq': 0,
                    'forward': 1,
                    'turn': 0,
                    'deadman': True,
                }
                payload[field] = value

                with self.assertRaises(TeleopError) as error:
                    manager.apply_input('client', **payload)

                self.assertEqual(error.exception.code, code)
                self.assertEqual(manager.snapshot('client'), before)

    def test_sequence_must_increase_and_heartbeat_keeps_intent(self):
        manager = TeleopManager()
        manager.claim('client')
        manager.apply_input('client', 4, 1, 0, True)

        with self.assertRaises(TeleopError) as duplicate:
            manager.heartbeat('client', 4)
        self.assertEqual(duplicate.exception.code, 'stale_sequence')

        state = manager.heartbeat('client', 5)
        self.assertEqual(
            (state['forward'], state['turn'], state['deadman']),
            (1, 0, True),
        )

    def test_watchdog_boundary_releases_and_zeroes(self):
        clock = ManualClock()
        manager = TeleopManager(clock=clock)
        manager.claim('client')
        manager.apply_input('client', 0, 1, 0, True)

        clock.now = 0.299
        self.assertIs(manager.expire(), False)
        self.assertIs(manager.snapshot('client')['active'], True)

        clock.now = 0.3
        self.assertIs(manager.expire(), True)
        state = manager.snapshot('client')
        self.assertIs(state['available'], True)
        self.assertEqual(
            (state['forward'], state['turn'], state['deadman']),
            (0, 0, False),
        )
        self.assertEqual(state['last_reason'], 'watchdog_timeout')

    def test_heartbeat_extends_watchdog_without_changing_intent(self):
        clock = ManualClock()
        manager = TeleopManager(clock=clock)
        manager.claim('client')
        manager.apply_input('client', 0, 1, 1, True)

        clock.now = 0.2
        manager.heartbeat('client', 1)
        clock.now = 0.49
        self.assertIs(manager.expire(), False)
        self.assertIs(manager.snapshot('client')['active'], True)

        clock.now = 0.501
        self.assertIs(manager.expire(), True)

    def test_non_owner_cannot_send_input(self):
        manager = TeleopManager()
        manager.claim('owner')

        with self.assertRaises(TeleopError) as error:
            manager.apply_input('other', 0, 1, 0, True)
        self.assertEqual(error.exception.code, 'lease_required')

    def test_live_velocity_is_bounded_and_release_sends_finite_zeroes(self):
        manager = TeleopManager(
            output_enabled=True,
            linear_speed=0.1,
            angular_speed=0.35,
        )
        output = TeleopVelocityController(manager, stop_frames=3)
        self.assertIsNone(output.next_velocity())

        manager.claim('client')
        manager.apply_input('client', 0, 1, -1, True)
        self.assertEqual(output.next_velocity(), (0.1, -0.35))

        manager.release('client')
        self.assertEqual(output.next_velocity(), (0.0, 0.0))
        self.assertEqual(output.next_velocity(), (0.0, 0.0))
        self.assertEqual(output.next_velocity(), (0.0, 0.0))
        self.assertIsNone(output.next_velocity())

    def test_dry_run_never_produces_velocity(self):
        manager = TeleopManager(output_enabled=False)
        output = TeleopVelocityController(manager)
        manager.claim('client')
        manager.apply_input('client', 0, 1, 1, True)

        self.assertIsNone(output.next_velocity())
        self.assertIs(manager.snapshot('client')['active'], True)

    def test_safety_interlock_revokes_live_control(self):
        manager = TeleopManager(output_enabled=True)
        output = TeleopVelocityController(manager)
        manager.claim('client')
        manager.apply_input('client', 0, 1, 0, True)
        self.assertEqual(output.next_velocity(), (0.1, 0.0))

        self.assertEqual(
            output.next_velocity(False, 'nav_available'),
            (0.0, 0.0),
        )
        state = manager.snapshot('client')
        self.assertIs(state['claimed'], False)
        self.assertEqual(state['last_reason'], 'nav_available')

    def test_rate_limiter_bounds_burst_and_sustained_messages(self):
        clock = ManualClock()
        limiter = TeleopRateLimiter(clock=clock)

        for _index in range(20):
            self.assertIs(limiter.allow(), True)
        self.assertIs(limiter.allow(), False)

        clock.now = 1.0 / 30.0
        self.assertIs(limiter.allow(), True)
        self.assertIs(limiter.allow(), False)

        clock.now = 1.1
        for _index in range(20):
            self.assertIs(limiter.allow(), True)
        self.assertIs(limiter.allow(), False)

    def test_concurrent_claim_has_exactly_one_winner(self):
        manager = TeleopManager()
        barrier = threading.Barrier(8)
        results = []
        result_lock = threading.Lock()

        def claim(index):
            barrier.wait()
            try:
                manager.claim(f'client-{index}')
                result = 'won'
            except TeleopError:
                result = 'busy'
            with result_lock:
                results.append(result)

        threads = [
            threading.Thread(target=claim, args=(index,))
            for index in range(8)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()

        self.assertEqual(results.count('won'), 1)
        self.assertEqual(results.count('busy'), 7)

    def test_module_has_no_ros_or_velocity_output_dependencies(self):
        source = (
            Path(__file__).parents[1]
            / 'simple_follower_ros2'
            / 'teleop.py'
        )
        text = source.read_text(encoding='utf-8')

        forbidden_names = (
            'rclpy',
            'geometry_msgs',
            'Twist',
            'cmd_vel',
            'create_publisher',
        )
        for forbidden in forbidden_names:
            self.assertNotIn(forbidden, text)

    def test_websocket_handler_does_not_call_station_controller(self):
        source = (
            Path(__file__).parents[1]
            / 'simple_follower_ros2'
            / 'web_backend'
            / 'app.py'
        )
        text = source.read_text(encoding='utf-8')
        handler_start = text.index('    async def teleop_socket')
        handler_end = text.index("    app.router.add_get('/', index)")
        handler = text[handler_start:handler_end]

        self.assertIn("payload.get('type')", handler)
        self.assertIn('teleop.apply_input(', handler)
        self.assertIn('message_limiter.allow()', handler)
        self.assertIn('asyncio.wait_for(', handler)
        self.assertIn("first_payload.get('accept_output')", handler)
        self.assertIn('_live_teleop_block(shared_status.get())', handler)
        forbidden_names = (
            'controller.',
            'enqueue_command',
            'cmd_pub',
            'Twist',
        )
        for forbidden in forbidden_names:
            self.assertNotIn(forbidden, handler)

    def test_navigation_handlers_check_the_teleop_lease(self):
        source = (
            Path(__file__).parents[1]
            / 'simple_follower_ros2'
            / 'web_backend'
            / 'app.py'
        )
        text = source.read_text(encoding='utf-8')
        task_handler = text[
            text.index('    async def create_task'):
            text.index('    async def fine_docking')
        ]
        fine_handler = text[
            text.index('    async def fine_docking'):
            text.index('    async def cancel_task')
        ]

        self.assertIn("teleop.snapshot()['claimed']", task_handler)
        self.assertIn("teleop.snapshot()['claimed']", fine_handler)

    def test_module_handlers_check_the_teleop_lease(self):
        source = (
            Path(__file__).parents[1]
            / 'simple_follower_ros2'
            / 'web_backend'
            / 'app.py'
        )
        text = source.read_text(encoding='utf-8')
        module_handler = text[
            text.index('    async def control_module'):
            text.index('    async def control_all_modules')
        ]
        all_handler = text[
            text.index('    async def control_all_modules'):
            text.index('    async def get_module_logs')
        ]

        self.assertIn("teleop.snapshot()['claimed']", module_handler)
        self.assertIn("teleop.snapshot()['claimed']", all_handler)

    def test_ros_output_is_confined_to_station_controller_spin_path(self):
        source = (
            Path(__file__).parents[1]
            / 'simple_follower_ros2'
            / 'station_demo.py'
        )
        text = source.read_text(encoding='utf-8')
        processor = text[
            text.index('    def _process_web_teleop'):
            text.index('    def keyboard_loop')
        ]

        self.assertIn('TeleopVelocityController(manager)', text)
        self.assertIn('self._process_web_teleop()', text)
        # P2: teleop goes through the single publish_motion() exit.
        self.assertIn('self.publish_motion(twist)', processor)
        self.assertNotIn('command_queue', processor)
        self.assertIn("self.nav_client.server_is_ready()", text)
        self.assertIn("self.count_publishers('/odom')", text)
        # Only the two low-level helpers may touch /cmd_vel directly.
        self.assertEqual(text.count('self.cmd_pub.publish'), 2)


if __name__ == '__main__':
    unittest.main()
