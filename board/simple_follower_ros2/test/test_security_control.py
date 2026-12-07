"""Offline tests for authentication, ownership, modes, and pose gating."""

import unittest
from unittest.mock import patch

from simple_follower_ros2.web_backend.control import (
    ALL_PROFILE_UNITS,
    ControlArbiter,
    ControlError,
    ModeManager,
)
from simple_follower_ros2.web_backend.modules import (
    CommandResult,
    ModuleControlError,
    SystemdGateway,
)
from simple_follower_ros2.web_backend.pose_gate import PoseGate
from simple_follower_ros2.web_backend.security import (
    SecurityError,
    SecurityManager,
    hash_password,
    verify_password,
)


class ManualClock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class FakeRunner:
    def __init__(self, active=True):
        self.calls = []
        self.active = active

    def __call__(self, argv, timeout):
        self.calls.append((list(argv), timeout))
        if argv[0] == '/usr/bin/systemctl':
            state = 'active' if self.active else 'inactive'
            return CommandResult(
                0,
                f'ActiveState={state}\nSubState=running\nMainPID=12\n')
        return CommandResult(0)


class SecurityManagerTest(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.config = {
            'enabled': True,
            'session_ttl': 60,
            'allowed_origins': ['http://console.local'],
            'allowed_hosts': ['console.local:8088'],
            'users': {
                'admin': {
                    'role': 'admin',
                    'password_hash': hash_password('correct horse'),
                },
                'viewer': {
                    'role': 'viewer',
                    'password_hash': hash_password('viewer pass'),
                },
            },
        }
        self.security = SecurityManager(
            self.config, clock=self.clock,
            token_factory=lambda: 'token-1',
            csrf_factory=lambda: 'csrf-1')

    def test_password_hash_and_login(self):
        encoded = self.config['users']['admin']['password_hash']
        self.assertTrue(verify_password('correct horse', encoded))
        self.assertFalse(verify_password('wrong', encoded))
        session = self.security.login('admin', 'correct horse')
        self.assertEqual((session.user, session.role), ('admin', 'admin'))
        self.assertEqual(session.token, 'token-1')
        self.assertTrue(self.security.authenticate('token-1'))
        self.security.require(session, 'admin')
        with self.assertRaises(SecurityError):
            self.security.require(session, 'superuser')
        self.assertTrue(self.security.logout('token-1'))
        with self.assertRaises(SecurityError):
            self.security.authenticate('token-1')

    def test_bad_password_and_rate_limit(self):
        for _index in range(5):
            with self.assertRaises(SecurityError):
                self.security.login('admin', 'wrong')
        with self.assertRaises(SecurityError) as error:
            self.security.login('admin', 'correct horse')
        self.assertEqual(error.exception.status, 429)
        self.clock.now += 61
        self.assertEqual(
            self.security.login('admin', 'correct horse').role, 'admin')

    def test_session_expiry(self):
        session = self.security.login('admin', 'correct horse')
        self.clock.now += 61
        with self.assertRaises(SecurityError):
            self.security.authenticate(session.token)
        self.clock.now += 1
        self.security.login('admin', 'correct horse')

    def test_system_clock_jump_does_not_expire_session(self):
        with patch('time.time', return_value=946684800):
            security = SecurityManager(self.config)
            session = security.login('admin', 'correct horse')
        with patch('time.time', return_value=1795400000):
            self.assertEqual(security.authenticate(session.token), session)
            expiry = security.session_payload(session)['expires_at']
            self.assertAlmostEqual(expiry, 1795400000 + 60, delta=1)

    def test_csrf_origin_and_host_validation(self):
        session = self.security.login('admin', 'correct horse')
        self.security.validate_mutation(
            session, session.csrf, 'http://console.local',
            'console.local:8088')
        with self.assertRaises(SecurityError):
            self.security.validate_mutation(
                session, 'bad', 'http://console.local', 'console.local:8088')
        with self.assertRaises(SecurityError):
            self.security.validate_mutation(
                session, session.csrf, None, 'console.local:8088')
        with self.assertRaises(SecurityError):
            self.security.validate_mutation(
                session, session.csrf, 'http://evil.local',
                'console.local:8088')
        with self.assertRaises(SecurityError):
            self.security.validate_mutation(
                session, session.csrf, 'http://console.local',
                'evil.local:8088')

    def test_disabled_auth_is_local_admin(self):
        security = SecurityManager({})
        session = security.authenticate(None)
        self.assertTrue(security.anonymous)
        self.assertEqual(session.role, 'admin')
        self.assertTrue(security.validate_mutation(
            session, None, None, 'localhost'))


class ControlArbiterTest(unittest.TestCase):
    def test_one_owner_and_generation(self):
        clock = ManualClock()
        arbiter = ControlArbiter(clock=clock, default_ttl=10)
        teleop = arbiter.claim('teleop', 'a')
        self.assertEqual(teleop.generation, 1)
        with self.assertRaises(ControlError):
            arbiter.claim('topology', 'b')
        same = arbiter.claim('teleop', 'a')
        self.assertEqual(same.generation, 2)
        self.assertFalse(arbiter.release('teleop', 1))
        self.assertTrue(arbiter.release('teleop', 2))
        topology = arbiter.claim('topology', 'b')
        arbiter.require('topology', topology.generation)
        with self.assertRaises(ControlError):
            arbiter.require('topology', 999)
        arbiter.revoke()
        self.assertTrue(arbiter.snapshot()['free'])

    def test_expired_lease_is_reusable(self):
        clock = ManualClock()
        arbiter = ControlArbiter(clock=clock, default_ttl=5)
        arbiter.claim('fine', 'a')
        clock.now = 106
        self.assertTrue(arbiter.snapshot()['free'])
        arbiter.claim('legacy_nav', 'b')


class ModeManagerTest(unittest.TestCase):
    def setUp(self):
        self.modes = ModeManager()
        self.ready = {
            'base_available': True,
            'lidar_available': True,
            'amcl_available': True,
            'nav_available': True,
            'state': 'IDLE',
        }

    def test_localization_stops_nav_and_slam(self):
        plan = self.modes.plan('LOCALIZATION', self.ready)
        self.assertEqual(plan.profile, 'localization')
        self.assertIn('s100-slam.service', plan.stop_units)
        self.assertIn('s100-nav2.service', plan.stop_units)
        self.assertEqual(plan.start_units, ('s100-localization.service',))
        state = self.modes.commit('LOCALIZATION', plan.profile)
        self.assertEqual(state.mode, 'LOCALIZATION')

    def test_mapping_and_legacy_units(self):
        mapping = self.modes.plan('MAPPING', self.ready)
        self.assertEqual(mapping.start_units, ('s100-slam.service',))
        legacy = self.modes.plan('LEGACY_NAV', self.ready)
        self.assertEqual(legacy.start_units, ('s100-nav2.service',))
        self.modes.commit('LOCALIZATION', 'localization')
        idle = self.modes.plan('IDLE', self.ready)
        self.assertEqual(set(idle.stop_units), set(ALL_PROFILE_UNITS))

    def test_reject_busy_estop_and_missing_hardware(self):
        busy = dict(self.ready, state='COARSE')
        with self.assertRaises(ControlError):
            self.modes.plan('LOCALIZATION', busy)
        estop = dict(self.ready, estop_active=True)
        with self.assertRaises(ControlError):
            self.modes.plan('LEGACY_NAV', estop)
        missing = dict(self.ready, lidar_available=False)
        with self.assertRaises(ControlError):
            self.modes.plan('MAPPING', missing)
        with self.assertRaises(ControlError):
            self.modes.plan('LOCALIZATION', self.ready, control_owner='teleop')


class PoseGateTest(unittest.TestCase):
    def test_requires_pose_after_activation_and_command(self):
        gate = PoseGate()
        gate.require('map', 2)
        self.assertFalse(gate.observe(True))
        gate.mark_sent()
        self.assertFalse(gate.observe(False))
        self.assertTrue(gate.observe(True))
        gate.require('map', 3)
        self.assertFalse(gate.confirmed)
        gate.clear()
        self.assertFalse(gate.required)


class ProfileGatewayTest(unittest.TestCase):
    def test_profile_start_uses_fixed_sudo_argv(self):
        runner = FakeRunner()
        gateway = SystemdGateway(runner=runner)
        result = gateway.control_profile(
            'localization', 'start',
            {'base_available': True, 'lidar_available': True,
             'amcl_available': True})
        self.assertTrue(result['ready'])
        sudo_calls = [call[0] for call in runner.calls
                      if call[0][0] == 'sudo']
        self.assertEqual(sudo_calls, [[
            'sudo', '-n', '/usr/bin/systemctl', 'start',
            's100-localization.service',
        ]])

    def test_unknown_profile_unit_is_rejected(self):
        gateway = SystemdGateway(runner=FakeRunner())
        with self.assertRaises(ModuleControlError):
            gateway.control_unit('s100-arbitrary.service', 'start')


if __name__ == '__main__':
    unittest.main()
