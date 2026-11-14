"""Tests for motion_supervisor.py: ownership, slot, readiness, stop, ack."""

import unittest

from simple_follower_ros2.motion_supervisor import (
    ACK_TIMEOUT_SECONDS,
    ActivitySlot,
    CalibrationWatch,
    ControlLease,
    FreezeHandshake,
    LeaseError,
    MotionPolicy,
    MotionState,
    PolicyTracker,
    ReadinessBlocker,
    SlotError,
    StopConfirmation,
    evaluate_readiness,
    parked_learning_blockers,
    parked_learning_ready,
    parse_ack,
    parse_policy,
)


class ParkedLearningRuleTest(unittest.TestCase):
    """Plan 63 A: DOCKED learning is a rule, not a state name.

    Every fact is a reason to refuse, so a controller that cannot prove one of
    them keeps the old deny-by-default behaviour.
    """

    READY = dict(
        state='DOCKED', stop_confirmed=True, stop_in_progress=False,
        pending_start=False, mission_active=False, route_active=False,
        goal_active=False, docking_active=False, teleop_claimed=False,
        odom_fresh=True, odom_quiet=True)

    def facts(self, **overrides):
        values = dict(self.READY)
        values.update(overrides)
        return values

    def test_finished_confirmed_quiet_park_is_ready(self):
        self.assertTrue(parked_learning_ready(**self.READY))
        self.assertEqual(parked_learning_blockers(**self.READY), ())

    def test_every_missing_fact_is_a_blocker(self):
        cases = {
            'not_docked': dict(state='IDLE'),
            'stop_not_confirmed': dict(stop_confirmed=False),
            'stop_in_progress': dict(stop_in_progress=True),
            'pending_start': dict(pending_start=True),
            'mission_active': dict(mission_active=True),
            'route_active': dict(route_active=True),
            'goal_active': dict(goal_active=True),
            'docking_active': dict(docking_active=True),
            'teleop_claimed': dict(teleop_claimed=True),
            'odom_stale': dict(odom_fresh=False),
            'odom_moving': dict(odom_quiet=False),
        }
        for expected, overrides in cases.items():
            with self.subTest(expected=expected):
                blockers = parked_learning_blockers(**self.facts(**overrides))
                self.assertIn(expected, blockers)
                self.assertFalse(parked_learning_ready(**self.facts(**overrides)))

    def test_a_stale_odom_is_not_reported_as_moving(self):
        blockers = parked_learning_blockers(
            **self.facts(odom_fresh=False, odom_quiet=False))
        self.assertIn('odom_stale', blockers)
        self.assertNotIn('odom_moving', blockers)

    def test_docked_alone_never_allows_learning(self):
        # The old bug: any DOCKED was treated as "no task" and denied; the new
        # rule must not swing to "any DOCKED learns".
        self.assertFalse(parked_learning_ready(
            **self.facts(stop_confirmed=False)))


class LeaseTest(unittest.TestCase):
    def test_second_owner_is_refused(self):
        lease = ControlLease()
        generation = lease.claim('topology', 'web', now=0.0)
        self.assertGreater(generation, 0)
        with self.assertRaises(LeaseError):
            lease.claim('docking', 'web', now=1.0)
        self.assertTrue(lease.is_owner('topology', generation))
        self.assertFalse(lease.is_owner('topology', generation + 1))

    def test_same_owner_claim_is_idempotent(self):
        lease = ControlLease()
        first = lease.claim('topology', 'web', now=0.0)
        second = lease.claim('topology', 'web', now=1.0)
        self.assertEqual(first, second)

    def test_release_burns_a_generation(self):
        lease = ControlLease()
        generation = lease.claim('topology', 'web', now=0.0)
        self.assertTrue(lease.release('topology', generation))
        self.assertFalse(lease.is_owner('topology', generation))
        new_generation = lease.claim('docking', None, now=2.0)
        self.assertGreater(new_generation, generation)

    def test_stale_generation_cannot_release_the_new_owner(self):
        lease = ControlLease()
        first = lease.claim('topology', 'web', now=0.0)
        lease.release('topology', first)
        lease.claim('docking', None, now=1.0)
        self.assertFalse(lease.release('topology', first))
        self.assertEqual(lease.owner, 'docking')

    def test_invalidate_clears_owner(self):
        lease = ControlLease()
        lease.claim('topology', 'web', now=0.0)
        lease.invalidate()
        self.assertIsNone(lease.owner)
        self.assertTrue(lease.snapshot(now=0.0)['generation'] >= 2)


class ActivitySlotTest(unittest.TestCase):
    def test_only_one_activity(self):
        slot = ActivitySlot()
        slot.claim('mission', 'mission-1', 's1')
        with self.assertRaises(SlotError):
            slot.claim('calibration', 'req-1', 's1')
        self.assertTrue(slot.busy())
        self.assertTrue(slot.release('mission-1'))
        slot.claim('calibration', 'req-1', 's1')

    def test_wrong_ident_cannot_release(self):
        slot = ActivitySlot()
        slot.claim('mission', 'mission-1')
        self.assertFalse(slot.release('mission-2'))
        self.assertTrue(slot.busy())


class ReadinessTest(unittest.TestCase):
    def _ready_snapshot(self):
        return {
            'estop': False,
            'calibration_active': False,
            'task_busy': False,
            'control_conflict': False,
            'stopping': False,
            'restart_recovery': False,
            'imu_ready': True,
            'imu_heartbeat_fresh': True,
            'imu_data_fresh': True,
            'freeze_ack': True,
            'pose_confirmed': True,
            'tf_fresh': True,
            'map_current': True,
            'scan_fresh': True,
            'base_fresh': True,
            'status_fresh': True,
            'config_ok': True,
            'dock_exit_done': True,
            'dock_enabled': False,
            'dock_tag_fresh': True,
            'dock_envelope_ok': True,
        }

    def test_ready_snapshot_has_no_blockers(self):
        self.assertEqual(evaluate_readiness('NAV_ONLY', self._ready_snapshot()),
                         [])

    def test_stale_status_snapshot_blocks_a_start(self):
        snapshot = self._ready_snapshot()
        snapshot['status_fresh'] = False
        codes = [item.code for item in evaluate_readiness('NAV_ONLY', snapshot)]
        self.assertIn('STATUS_STALE', codes)

    def test_missing_status_freshness_fails_closed(self):
        snapshot = self._ready_snapshot()
        snapshot.pop('status_fresh')
        codes = [item.code for item in evaluate_readiness('NAV_ONLY', snapshot)]
        self.assertIn('STATUS_STALE', codes)

    def test_all_blockers_are_returned_not_just_the_first(self):
        snapshot = self._ready_snapshot()
        snapshot.update(estop=True, imu_ready=False, pose_confirmed=False)
        codes = [item.code for item in evaluate_readiness('NAV_ONLY', snapshot)]
        self.assertIn('ESTOP', codes)
        self.assertIn('IMU_NOT_CALIBRATED', codes)
        self.assertIn('POSE_UNCONFIRMED', codes)
        self.assertGreaterEqual(len(codes), 3)

    def test_dock_debug_does_not_need_pose_or_map(self):
        snapshot = self._ready_snapshot()
        snapshot.update(pose_confirmed=False, tf_fresh=False,
                        map_current=False, dock_tag_fresh=False)
        codes = [item.code for item in evaluate_readiness('DOCK_DEBUG', snapshot)]
        self.assertNotIn('POSE_UNCONFIRMED', codes)
        self.assertIn('DOCK_TAG_LOST', codes)

    def test_nav_dock_needs_the_envelope_and_config(self):
        snapshot = self._ready_snapshot()
        snapshot.update(dock_enabled=False, config_ok=False,
                        dock_envelope_ok=False)
        codes = [item.code for item in evaluate_readiness('NAV_DOCK', snapshot)]
        self.assertIn('DOCKING_NOT_AVAILABLE', codes)
        self.assertIn('CONFIG_INVALID', codes)

    def test_docked_vehicle_cannot_start_a_new_route(self):
        snapshot = self._ready_snapshot()
        snapshot['dock_exit_done'] = False
        codes = [item.code for item in evaluate_readiness('NAV_ONLY', snapshot)]
        self.assertIn('DOCK_EXIT_REQUIRED', codes)

    def test_missing_keys_fail_closed(self):
        codes = [item.code for item in evaluate_readiness('NAV_ONLY', {})]
        self.assertIn('IMU_NOT_CALIBRATED', codes)
        self.assertIn('TF_STALE', codes)

    def test_blocker_payload_is_serialisable(self):
        blocker = evaluate_readiness('NAV_ONLY', {})[0]
        self.assertIsInstance(blocker, ReadinessBlocker)
        payload = blocker.to_dict()
        self.assertEqual(set(payload), {
            'code', 'phase', 'message', 'action',
            'retryable_without_operator'})

    def test_unknown_kind_is_rejected(self):
        with self.assertRaises(ValueError):
            evaluate_readiness('TRANSFER_CYCLE', self._ready_snapshot())


class FreezeHandshakeTest(unittest.TestCase):
    def _ack(self, session='s1', seq=3, frozen=True, received_at=0.0):
        return parse_ack(
            '{"schema":1,"supervisor_session":"%s","seq":%d,"bias_epoch":2,'
            '"frozen":%s,"calibration_request_id":"","ready":true,'
            '"state":"READY"}' % (session, seq, 'true' if frozen else 'false'),
            received_at)

    def test_confirmation_requires_matching_session_and_seq(self):
        handshake = FreezeHandshake(clock=lambda: 0.0)
        handshake.start('s1', 5, now=0.0)
        handshake.observe(self._ack(session='s2', seq=9), now=0.1)
        self.assertEqual(handshake.status, 'PENDING')
        handshake.observe(self._ack(seq=4), now=0.2)
        self.assertEqual(handshake.status, 'PENDING')
        handshake.observe(self._ack(seq=5), now=0.3)
        self.assertEqual(handshake.status, 'CONFIRMED')

    def test_unfrozen_ack_does_not_confirm(self):
        handshake = FreezeHandshake(clock=lambda: 0.0)
        handshake.start('s1', 1, now=0.0)
        handshake.observe(self._ack(seq=1, frozen=False), now=0.1)
        self.assertEqual(handshake.status, 'PENDING')

    def test_timeout_when_no_ack_arrives(self):
        handshake = FreezeHandshake(clock=lambda: 0.0)
        handshake.start('s1', 1, now=0.0)
        self.assertEqual(handshake.check(now=ACK_TIMEOUT_SECONDS + 0.1),
                         'TIMEOUT')

    def test_confirmation_goes_stale(self):
        handshake = FreezeHandshake(clock=lambda: 0.0, ttl=0.6)
        handshake.start('s1', 1, now=0.0)
        handshake.observe(self._ack(seq=1), now=0.1)
        self.assertEqual(handshake.check(now=0.2), 'CONFIRMED')
        self.assertEqual(handshake.check(now=0.1 + 0.6 * 3 + 0.1), 'STALE')


class CalibrationWatchTest(unittest.TestCase):
    """Regression for the vehicle finding of 2026-11-02 11:48.

    The IMU node keeps publishing ``state=READY`` after a previous success, so
    a stale ack must never be read as "this request finished".
    """

    def _ack(self, epoch=1, attempt='old', state='READY', seq=10):
        return parse_ack(
            '{"schema":1,"supervisor_session":"s1","seq":%d,"bias_epoch":%d,'
            '"frozen":true,"calibration_request_id":"","ready":true,'
            '"state":"%s","attempt_request_id":"%s"}'
            % (seq, epoch, state, attempt), 0.0)

    def test_stale_ready_ack_does_not_finish_a_new_request(self):
        watch = CalibrationWatch()
        watch.start('req-new', epoch_before=1, seq=10, now=0.0)
        self.assertEqual(watch.observe(self._ack(), 0.1), 'PENDING')
        self.assertEqual(watch.observe(self._ack(state='COLLECTING'), 1.0),
                         'PENDING')
        self.assertEqual(
            watch.observe(self._ack(epoch=2, attempt='req-new'), 2.0), 'READY')

    def test_epoch_must_advance_even_with_the_matching_attempt(self):
        watch = CalibrationWatch()
        watch.start('req-new', epoch_before=3, seq=5, now=0.0)
        self.assertEqual(watch.observe(self._ack(epoch=3, attempt='req-new'),
                                       0.5), 'PENDING')
        self.assertEqual(watch.observe(self._ack(epoch=4, attempt='req-new'),
                                       1.0), 'READY')

    def test_rejection_is_reported_for_the_matching_attempt(self):
        watch = CalibrationWatch()
        watch.start('req-new', epoch_before=1, seq=5, now=0.0)
        self.assertEqual(
            watch.observe(self._ack(epoch=1, attempt='req-new',
                                    state='REJECTED'), 1.0), 'REJECTED')

    def test_timeout(self):
        watch = CalibrationWatch(timeout=5.0)
        watch.start('req-new', 1, 5, 0.0)
        self.assertEqual(watch.check(4.0), 'PENDING')
        self.assertEqual(watch.check(6.0), 'TIMEOUT')

    def test_reset_allows_a_second_request(self):
        watch = CalibrationWatch()
        watch.start('a', 0, 1, 0.0)
        watch.observe(self._ack(epoch=1, attempt='a'), 1.0)
        self.assertEqual(watch.status, 'READY')
        watch.reset()
        watch.start('b', 1, 9, 2.0)
        self.assertEqual(watch.observe(self._ack(epoch=1, attempt='a', seq=9),
                                       2.5), 'PENDING')
        self.assertEqual(watch.observe(self._ack(epoch=2, attempt='b', seq=9),
                                       3.0), 'READY')


class ImuPolicyBridgeTest(unittest.TestCase):
    """P2-B2: the controller owns the permit channel."""

    def _bridge(self, clock=None):
        from simple_follower_ros2.motion_supervisor import ImuPolicyBridge
        return ImuPolicyBridge(
            clock=clock or (lambda: 0.0), residual_seconds=60.0)

    def _ack(self, epoch=1, attempt='', state='READY', frozen=True, seq=0,
             received_at=0.0):
        return parse_ack(
            '{"schema":1,"supervisor_session":"%s","seq":%d,"bias_epoch":%d,'
            '"frozen":%s,"calibration_request_id":"","ready":true,'
            '"state":"%s","attempt_request_id":"%s"}'
            % (self.session, seq, epoch,
               'true' if frozen else 'false', state, attempt), received_at)

    def setUp(self):
        self.bridge = self._bridge()
        self.session = self.bridge.session

    def test_default_policy_denies_everything(self):
        policy = self.bridge.next_policy('IDLE', now=1.0)
        self.assertFalse(policy.allow_calibrate)
        self.assertFalse(policy.allow_residual)
        self.assertEqual(policy.session, self.session)
        self.assertEqual(policy.seq, 0)
        self.assertEqual(self.bridge.next_policy('IDLE', now=1.2).seq, 1)

    def test_calibration_request_enables_only_calibrate(self):
        ok, _message, request_id = self.bridge.request_calibration(now=1.0)
        self.assertTrue(ok)
        policy = self.bridge.next_policy('CALIBRATING', now=1.0)
        self.assertTrue(policy.allow_calibrate)
        self.assertFalse(policy.allow_residual)
        self.assertEqual(policy.calibration_request_id, request_id)

    def test_calibration_finishes_only_on_epoch_growth_of_this_attempt(self):
        _ok, _message, request_id = self.bridge.request_calibration(now=1.0)
        # Stale ack from a previous calibration must not finish the request.
        self.bridge.on_ack(self._ack(epoch=1, attempt='old', seq=5), now=1.2)
        self.assertEqual(self.bridge.calibration_status(now=1.2), 'PENDING')
        self.bridge.on_ack(
            self._ack(epoch=2, attempt=request_id, seq=5), now=1.4)
        self.assertEqual(self.bridge.calibration_status(now=1.4), 'READY')

    def test_calibration_rejection_and_cancel(self):
        _ok, _message, request_id = self.bridge.request_calibration(now=1.0)
        self.bridge.on_ack(
            self._ack(epoch=1, attempt=request_id, state='REJECTED', seq=5),
            now=1.2)
        self.assertEqual(self.bridge.calibration_status(now=1.2), 'REJECTED')
        self.assertTrue(self.bridge.cancel_calibration(now=2.0))
        self.assertEqual(self.bridge.mode, 'IDLE')

    def test_residual_requires_a_fresh_ready_ack(self):
        ok, _message = self.bridge.allow_residual(now=1.0)
        self.assertFalse(ok)
        self.bridge.on_ack(self._ack(epoch=1, seq=1), now=1.0)
        ack = self.bridge.last_ack
        self.bridge.on_ack(ack, now=1.1)
        ok, _message = self.bridge.allow_residual(now=1.2)
        self.assertTrue(ok)
        policy = self.bridge.next_policy('IDLE', now=1.2)
        self.assertTrue(policy.allow_residual)
        self.bridge.revoke_residual()
        self.assertFalse(self.bridge.next_policy('IDLE', now=1.3).allow_residual)

    def test_residual_expires(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=1), now=0.0)
        self.bridge.allow_residual(now=0.0)
        policy = self.bridge.next_policy('IDLE', now=30.0)
        self.assertTrue(policy.allow_residual)
        self.bridge._expire(61.0)
        self.assertEqual(self.bridge.mode, 'IDLE')
        self.assertFalse(self.bridge.next_policy('IDLE', now=61.0).allow_residual)

    def test_freeze_confirmation_requires_frozen_ack_at_that_seq(self):
        self.bridge.next_policy('IDLE', now=1.0)
        seq = self.bridge.begin_freeze(now=1.0)
        self.bridge.on_ack(
            self._ack(epoch=1, seq=seq - 1), now=1.1)
        self.assertEqual(self.bridge.freeze_status(now=1.1), 'PENDING')
        self.bridge.on_ack(self._ack(epoch=1, seq=seq), now=1.2)
        self.assertEqual(self.bridge.freeze_status(now=1.2), 'CONFIRMED')

    def test_freeze_times_out(self):
        self.bridge.begin_freeze(now=0.0)
        self.assertEqual(self.bridge.freeze_status(now=1.5), 'TIMEOUT')

    def test_starting_a_task_drops_calibration_and_learning(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.bridge.allow_residual(now=0.0)
        self.assertEqual(self.bridge.mode, 'RESIDUAL')
        self.bridge.begin_freeze(now=0.5)
        self.assertEqual(self.bridge.mode, 'IDLE')
        self.assertFalse(self.bridge.next_policy('PREPARING', now=0.6)
                         .allow_residual)

    # -- V3 S0: idle residual learning (2026-11-03) ---------------------
    def test_idle_with_ready_ack_allows_residual_learning(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        policy = self.bridge.next_policy('IDLE', now=0.1)
        self.assertTrue(policy.allow_residual)
        self.assertFalse(policy.allow_calibrate)
        snapshot = self.bridge.snapshot(now=0.1)
        self.assertTrue(snapshot['idle_residual_enabled'])
        self.assertTrue(snapshot['idle_residual_active'])
        self.assertTrue(snapshot['allow_residual'])

    def test_task_states_never_allow_idle_residual(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        for state in ('NAVIGATING', 'DOCKING', 'PREPARING',
                      'STOPPING', 'ESTOP', 'FAULT', 'CALIBRATING'):
            policy = self.bridge.next_policy(state, now=0.1)
            self.assertFalse(policy.allow_residual, state)

    # -- plan 63 A: parked DOCKED (2026-11-05) ---------------------------
    def test_docked_without_the_parked_proof_never_learns(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        # Same DOCKED state, but the controller has not proven the park: this
        # is the "still owns a NAV_DOCK mission / teleop / stop in progress"
        # case and must keep the historical deny.
        for extra in ({}, {'parked': False}):
            policy = self.bridge.next_policy('DOCKED', now=0.1, **extra)
            self.assertFalse(policy.allow_residual)
        self.assertFalse(
            self.bridge.snapshot(now=0.1)['parked_residual_active'])

    def test_parked_docked_with_a_fresh_ready_ack_learns(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        policy = self.bridge.next_policy('DOCKED', now=0.1, parked=True)
        self.assertTrue(policy.allow_residual)
        self.assertFalse(policy.allow_calibrate)
        snapshot = self.bridge.snapshot(now=0.1)
        self.assertTrue(snapshot['parked_learning_requested'])
        self.assertTrue(snapshot['parked_residual_active'])
        # The idle label must not claim the parked permission as its own.
        self.assertFalse(snapshot['idle_residual_active'])

    def test_parked_docked_needs_a_fresh_ready_ack(self):
        self.assertFalse(
            self.bridge.next_policy('DOCKED', now=0.1, parked=True)
            .allow_residual)
        self.bridge.on_ack(
            self._ack(epoch=1, seq=0, state='REJECTED'), now=0.2)
        self.assertFalse(
            self.bridge.next_policy('DOCKED', now=0.3, parked=True)
            .allow_residual)
        # An ack older than the policy TTL is not evidence any more.
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=1.0)
        self.assertTrue(
            self.bridge.next_policy('DOCKED', now=1.1, parked=True)
            .allow_residual)
        self.assertFalse(
            self.bridge.next_policy('DOCKED', now=30.0, parked=True)
            .allow_residual)

    def test_parked_learning_respects_revoke_and_the_auto_switch(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.bridge.revoke_residual()
        self.assertFalse(
            self.bridge.next_policy('DOCKED', now=0.1, parked=True)
            .allow_residual)
        from simple_follower_ros2.motion_supervisor import ImuPolicyBridge
        bridge = ImuPolicyBridge(idle_residual=False)
        bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.assertFalse(
            bridge.next_policy('DOCKED', now=0.1, parked=True).allow_residual)

    def test_starting_a_task_clears_the_parked_permission(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.assertTrue(
            self.bridge.next_policy('DOCKED', now=0.1, parked=True)
            .allow_residual)
        self.bridge.begin_freeze(now=0.2)
        policy = self.bridge.next_policy('PREPARING', now=0.3, parked=True)
        self.assertFalse(policy.allow_residual)
        self.assertFalse(policy.allow_calibrate)

    def test_idle_residual_requires_a_ready_ack(self):
        self.assertFalse(self.bridge.next_policy('IDLE', now=0.1).allow_residual)
        self.bridge.on_ack(
            self._ack(epoch=1, seq=0, state='REJECTED'), now=0.2)
        self.assertFalse(self.bridge.next_policy('IDLE', now=0.3).allow_residual)

    def test_stale_ack_disables_idle_residual(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.assertTrue(self.bridge.next_policy('IDLE', now=0.1).allow_residual)
        self.assertFalse(self.bridge.next_policy('IDLE', now=30.0).allow_residual)

    def test_explicit_revoke_suppresses_idle_learning(self):
        self.bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.bridge.revoke_residual()
        self.assertFalse(self.bridge.next_policy('IDLE', now=0.1).allow_residual)
        self.assertTrue(self.bridge.snapshot(now=0.1)['idle_residual_suppressed'])
        ok, _message = self.bridge.allow_residual(now=0.2)
        self.assertTrue(ok)
        self.assertTrue(self.bridge.next_policy('IDLE', now=0.3).allow_residual)

    def test_idle_residual_switch_off_restores_deny_by_default(self):
        from simple_follower_ros2.motion_supervisor import ImuPolicyBridge
        bridge = ImuPolicyBridge(idle_residual=False)
        bridge.on_ack(self._ack(epoch=1, seq=0), now=0.0)
        self.assertFalse(bridge.next_policy('IDLE', now=0.1).allow_residual)
        self.assertFalse(bridge.snapshot(now=0.1)['idle_residual_enabled'])


class StopConfirmationTest(unittest.TestCase):
    def test_zero_command_with_moving_odom_is_not_stopped(self):
        stop = StopConfirmation(clock=lambda: 0.0)
        stop.begin(now=0.0)
        for index in range(50):
            stop.feed(index * 0.05, 0.2, 0.0, 0.0, odom_fresh=True)
        self.assertEqual(stop.status, 'FAULT')

    def test_quiet_odom_confirms_after_the_hold_time(self):
        stop = StopConfirmation(clock=lambda: 0.0)
        stop.begin(now=0.0)
        for index in range(20):
            stop.feed(index * 0.05, 0.0, 0.0, 0.0, odom_fresh=True)
        self.assertEqual(stop.status, 'CONFIRMED')

    def test_stale_odom_is_never_confirmed(self):
        stop = StopConfirmation(clock=lambda: 0.0)
        stop.begin(now=0.0)
        for index in range(20):
            stop.feed(index * 0.05, 0.0, 0.0, 0.0, odom_fresh=False)
        self.assertNotEqual(stop.status, 'CONFIRMED')

    def test_missing_confirmation_becomes_a_fault(self):
        stop = StopConfirmation(clock=lambda: 0.0)
        stop.begin(now=0.0)
        stop.feed(3.0, 0.2, 0.0, 0.0, odom_fresh=True)
        self.assertEqual(stop.status, 'FAULT')


class LegacyStateMapTest(unittest.TestCase):
    def test_legacy_strings_map_to_authoritative_states(self):
        self.assertEqual(MotionState.NAVIGATING.value, 'NAVIGATING')
        from simple_follower_ros2.motion_supervisor import LEGACY_STATE_MAP
        self.assertIs(LEGACY_STATE_MAP['COARSE'], MotionState.NAVIGATING)
        self.assertIs(LEGACY_STATE_MAP['FINE'], MotionState.DOCKING)
        self.assertIs(LEGACY_STATE_MAP['DOCKED'], MotionState.DOCKED)


class PolicyEncodingTest(unittest.TestCase):
    def test_default_policy_is_deny(self):
        policy = MotionPolicy('s', 0, 'IDLE', False, False, '', 0.0)
        parsed = parse_policy(policy.to_json(), 0.0)
        self.assertFalse(parsed.allow_calibrate)
        self.assertFalse(parsed.allow_residual)

    def test_tracker_denies_after_ttl(self):
        tracker = PolicyTracker(ttl=0.6)
        tracker.observe(MotionPolicy('s', 1, 'IDLE', False, True, '', 1.0), 1.0)
        self.assertTrue(tracker.learning_allowed(1.2))
        self.assertFalse(tracker.learning_allowed(2.0))


if __name__ == '__main__':
    unittest.main()
