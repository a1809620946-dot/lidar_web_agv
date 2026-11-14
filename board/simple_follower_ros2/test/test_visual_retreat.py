"""Plan 79: pure tests for the visual reverse retreat and the turn phase."""

import math
import unittest

from simple_follower_ros2 import dock_mission as dm
from simple_follower_ros2.docking_debug import (
    RETREAT_DEFAULTS, RETREAT_TERMINAL_PHASES, VisualRetreatRun, retreat,
    retreat_config_from_policy, validate_retreat_config,
)


def retreat_config(**overrides):
    config = dict(RETREAT_DEFAULTS)
    config.update(overrides)
    return validate_retreat_config(config)


def sample(distance, lateral=0.0, yaw_deg=0.0, stamp=1):
    return {'distance': distance, 'lateral': lateral, 'yaw_deg': yaw_deg,
            'stamp': stamp, 'stamp_str': str(stamp), 'age': 0.05,
            'range': math.hypot(distance, lateral)}


def make_visual_profile(**overrides):
    params = {
        'marker_id': 582, 'marker_size': 0.10, 'target_distance': 0.23,
        'target_gap': 0.0, 'entry_max_range': 1.0, 'lost_timeout': 0.30,
        'abort_timeout': 5.0, 'stable_seconds': 1.0,
        'camera_offset_x': 0.0, 'camera_offset_yaw_deg': 0.0,
    }
    params.update(overrides.pop('params', {}))
    profile = {
        'id': 'dock-c', 'revision': 1, 'source_revision': 16,
        'source_hash': '4e92760e26f62e5d', 'params': params,
        'target_z': 0.23, 'calibration': {},
    }
    profile.update(overrides)
    return profile


def visual_policy(**overrides):
    policy = {
        'mode': 'visual_reverse_experiment',
        'scene': 'lab_clear_corridor',
        'rotation_policy': 'lab_taught_clear_area',
        'max_distance_m': 2.0,
        'speed_m_s': 0.01,
        'near_speed_m_s': 0.005,
        'tolerance_m': 0.05,
        'timeout_s': 120.0,
        'max_lateral_error_m': 0.10,
        'max_angular_rad_s': 0.08,
        'visual_distance_tolerance_m': 0.03,
        'visual_lateral_tolerance_m': 0.03,
        'visual_yaw_tolerance_deg': 5.0,
        'turn_rate_rad_s': 0.10,
        'turn_timeout_s': 60.0,
        'turn_yaw': None,
    }
    policy.update(overrides)
    return policy


def make_visual_mission(**policy_overrides):
    snapshot = dm.build_dock_snapshot(
        node_id='c', node_x=1.2, node_y=0.0, map_id='site_1',
        map_revision=1, graph_revision=3, profile=make_visual_profile(),
        handover_yaw=0.0, wait_timeout_s=10.0,
        return_policy=visual_policy(**policy_overrides))
    mission = dm.DockMission(snapshot, mission_id='m1')
    mission.begin_align((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 0.0)
    mission.refreeze_handover((1.2, 0.0, 0.0), (10.0, 5.0, 0.0), 1.0)
    mission.begin_wait(1.0)
    return mission


class RetreatConfigTest(unittest.TestCase):
    def test_policy_maps_to_the_controller_bounds(self):
        config = retreat_config_from_policy(visual_policy(),
                                            make_visual_profile()['params'])
        self.assertAlmostEqual(config['speed_m_s'], 0.01)
        self.assertAlmostEqual(config['distance_tolerance_m'], 0.03)
        self.assertAlmostEqual(config['max_duration'], 120.0)
        self.assertAlmostEqual(config['max_range_m'], 1.0)

    def test_bounds_and_cross_field_are_enforced(self):
        for overrides in ({'speed_m_s': 0.5}, {'near_speed_m_s': 0.02},
                          {'distance_tolerance_m': 0.0},
                          {'max_angular_rad_s': 1.0}):
            with self.assertRaises(ValueError):
                retreat_config(**overrides)
        with self.assertRaises(ValueError):
            retreat_config(near_speed_m_s=0.02, speed_m_s=0.01)


class RetreatControlTest(unittest.TestCase):
    config = retreat_config()
    reference = {'distance': 0.60, 'lateral': 0.0, 'yaw_deg': 0.0}

    def test_straight_reverse_never_drives_forward(self):
        result = retreat(self.config, self.reference,
                         sample(0.23))
        self.assertEqual(result['phase'], 'retreating')
        self.assertLess(result['v'], 0.0)
        self.assertAlmostEqual(result['w'], 0.0, places=9)
        self.assertAlmostEqual(result['error']['target_forward_m'], -0.37,
                               places=6)

    def test_lateral_error_turns_the_rear_toward_the_reference(self):
        # The tag was 5 cm right of centre at the handover, so the vehicle has
        # to finish 5 cm left of where it is now: the front turns right and the
        # reverse motion moves left.  A positive ``v`` is never produced.
        right = retreat(self.config, {'distance': 0.60, 'lateral': 0.05,
                                      'yaw_deg': 0.0}, sample(0.23))
        left = retreat(self.config, {'distance': 0.60, 'lateral': -0.05,
                                     'yaw_deg': 0.0}, sample(0.23))
        self.assertLess(right['v'], 0.0)
        self.assertLess(right['w'], 0.0)
        self.assertGreater(right['error']['target_left_m'], 0.0)
        self.assertGreater(left['w'], 0.0)
        self.assertLess(left['error']['target_left_m'], 0.0)

    def test_camera_yaw_offset_rotates_the_body_target(self):
        offset = retreat(self.config, {'distance': 0.60, 'lateral': 0.05,
                                       'yaw_deg': 0.0}, sample(0.23),
                         )['error']['target_left_m']
        config = retreat_config(camera_offset_yaw_deg=10.0)
        rotated = retreat(config, {'distance': 0.60, 'lateral': 0.05,
                                   'yaw_deg': 0.0},
                          sample(0.23))['error']['target_left_m']
        self.assertNotAlmostEqual(offset, rotated, places=4)
        expected = -(-0.37 * math.sin(math.radians(10.0))
                     + (-0.05) * math.cos(math.radians(10.0)))
        self.assertAlmostEqual(rotated, expected, places=6)

    def test_settling_and_past_target_are_distinct(self):
        settled = retreat(self.config, self.reference, sample(0.585))
        self.assertEqual(settled['phase'], 'settling')
        self.assertEqual((settled['v'], settled['w']), (0.0, 0.0))
        # Overshooting the reference band is a mismatch, never a forward
        # correction.
        past = retreat(self.config, self.reference, sample(0.70))
        self.assertEqual(past['phase'], 'past_target')
        self.assertEqual((past['v'], past['w']), (0.0, 0.0))

    def test_wide_lateral_and_far_range_are_refused(self):
        wide = retreat(self.config, self.reference, sample(0.40, lateral=0.25))
        self.assertEqual(wide['phase'], 'outside_envelope')
        far = retreat(self.config, self.reference, sample(1.40))
        self.assertEqual(far['phase'], 'outside_envelope')

    def test_reference_yaw_is_an_acceptance_gate(self):
        result = retreat(self.config, {'distance': 0.60, 'lateral': 0.0,
                                       'yaw_deg': 0.0},
                         sample(.60*math.cos(math.radians(12.)),
                                lateral=-.60*math.sin(math.radians(12.)),
                                yaw_deg=12.0))
        self.assertEqual(result['phase'], 'reference_mismatch')
        self.assertEqual((result['v'], result['w']), (0.0, 0.0))


class VisualRetreatRunTest(unittest.TestCase):
    def test_distinct_frames_and_hold_time_decide_arrival(self):
        config = retreat_config(stable_seconds=0.5)
        run = VisualRetreatRun(config, {'distance': 0.60, 'lateral': 0.0,
                                        'yaw_deg': 0.0}, 0.0, run_id='r1')
        phases = []
        for index in range(40):
            phase, v, w = run.step(sample(0.585, stamp=index + 1),
                                   0.05 * (index + 1))
            phases.append(phase)
            self.assertLessEqual(v, 0.0)
            if v == 0.0:
                self.assertEqual(w, 0.0)
            if phase == 'returned':
                break
        self.assertIn('settling', phases)
        self.assertEqual(phases[-1], 'returned')
        self.assertEqual(run.last['phase'], 'returned')

    def test_replayed_frame_does_not_count(self):
        config = retreat_config(stable_seconds=0.5)
        run = VisualRetreatRun(config, {'distance': 0.60, 'lateral': 0.0,
                                        'yaw_deg': 0.0}, 0.0)
        for index in range(40):
            phase, _v, _w = run.step(sample(0.585, stamp=7),
                                     0.05 * (index + 1))
        self.assertNotEqual(phase, 'returned')

    def test_lost_and_timeout_are_terminal(self):
        config = retreat_config(lost_timeout=0.2, abort_timeout=1.0,
                                max_duration=5.0)
        run = VisualRetreatRun(config, {'distance': 0.60, 'lateral': 0.0,
                                        'yaw_deg': 0.0}, 0.0)
        self.assertEqual(run.step(None, 0.1)[0], 'waiting')
        phase, v, w = run.step(None, 1.5)
        self.assertEqual((phase, v, w), ('lost', 0.0, 0.0))
        self.assertIn(phase, RETREAT_TERMINAL_PHASES)
        timed = VisualRetreatRun(config, {'distance': 0.60, 'lateral': 0.0,
                                          'yaw_deg': 0.0}, 0.0)
        phase, _v, _w = timed.step(sample(0.23), 6.0)
        self.assertEqual(phase, 'timeout')

    def test_stall_is_detected(self):
        config = retreat_config(stable_seconds=5.0, max_duration=60.0)
        run = VisualRetreatRun(config, {'distance': 0.60, 'lateral': 0.0,
                                        'yaw_deg': 0.0}, 0.0)
        run.commanded = True
        run.best_error = 1e9
        run.best_at = 0.0
        phase = ''
        for index in range(80):
            phase, _v, _w = run.step(sample(0.23, stamp=index + 1),
                                     0.05 * (index + 1))
            if phase == 'stalled':
                break
        self.assertEqual(phase, 'stalled')


class VisualMissionTest(unittest.TestCase):
    def freeze(self, mission, distance=0.70):
        text = sample(distance, stamp=3)
        ok, code, message = mission.freeze_visual_reference(
            text, (1.2, 0.0, 0.0), (10.0, 5.0, 0.0), now=1.2)
        self.assertTrue(ok, (code, message))
        return mission.visual_reference

    def begin_retreat(self, mission):
        self.freeze(mission)
        mission.begin_docking('dock-run-1', 2.0)
        mission.dock_stop_confirming()
        ok, code, message = mission.begin_visual_retreat(
            2.5, (1.57, 0.0, 0.0), (10.37, 5.0, 0.0))
        self.assertTrue(ok, (code, message))
        return mission

    def test_reference_is_frozen_once_and_carries_the_paired_pose(self):
        mission = make_visual_mission()
        reference = self.freeze(mission, 0.70)
        self.assertEqual(reference['source'], 'handover')
        self.assertAlmostEqual(reference['map'][0], 1.2)
        self.assertAlmostEqual(reference['odom'][0], 10.0)
        # A later frame never moves the frozen reference.
        again, _code, _message = mission.freeze_visual_reference(
            sample(0.55, lateral=0.2, stamp=9), (1.2, 0.0, 0.0),
            (10.0, 5.0, 0.0), now=1.4)
        self.assertTrue(again)
        self.assertIs(mission.visual_reference, reference)
        self.assertAlmostEqual(mission.visual_reference['distance'], 0.70)

    def test_reference_cannot_be_frozen_before_the_wait_phase(self):
        mission = make_visual_mission()
        mission.begin_docking('dock-run-1', 2.0)
        ok, code, _message = mission.freeze_visual_reference(
            sample(0.7), (1.2, 0.0, 0.0), (10.0, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'DOCK_INTERNAL_ERROR')

    def test_return_requires_a_frozen_reference(self):
        mission = make_visual_mission()
        mission.begin_docking('dock-run-1', 2.0)
        mission.dock_stop_confirming()
        ok, code, _message = mission.begin_visual_retreat(
            2.5, (1.57, 0.0, 0.0), (10.37, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETREAT_REFERENCE_MISSING')
        self.assertEqual(mission.phase, 'FAILED')

    def test_reference_must_describe_a_real_reverse_segment(self):
        mission = make_visual_mission()
        # 0.25 m is the docking target: there is no reverse travel.
        self.freeze(mission, 0.25)
        mission.begin_docking('dock-run-1', 2.0)
        mission.dock_stop_confirming()
        ok, code, _message = mission.begin_visual_retreat(
            2.5, (1.57, 0.0, 0.0), (10.37, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETREAT_REFERENCE_MISSING')

    def test_reference_beyond_the_identified_range_is_refused(self):
        mission = make_visual_mission()
        self.freeze(mission, 0.70)
        mission.context.profile_params['entry_max_range'] = 0.50
        mission.begin_docking('dock-run-1', 2.0)
        mission.dock_stop_confirming()
        ok, code, _message = mission.begin_visual_retreat(
            2.5, (1.57, 0.0, 0.0), (10.37, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETREAT_OUTSIDE_ENVELOPE')

    def test_retreat_reaches_the_stop_confirm_without_forward_motion(self):
        mission = self.begin_retreat(make_visual_mission())
        done = False
        for index in range(1, 80):
            distance = min(0.68, 0.23 + index * 0.01)
            map_x = 1.2 + (distance - 0.70)
            result = mission.retreat_step(
                2.5 + index * 0.1, (map_x, 0.0, 0.0),
                (10.0 + (distance - 0.70), 5.0, 0.0),
                sample=sample(distance, stamp=index + 10))
            self.assertEqual(result['code'], '', result)
            self.assertLessEqual(result['v'], 0.0)
            if result['v'] == 0.0:
                self.assertEqual(result['w'], 0.0)
            done = result['done']
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(mission.phase, 'RETREAT_STOP_CONFIRM')
        self.assertTrue(mission.retreat_distance > 0.20)
        ok, code, _message = mission.verify_retreat_pose(
            (1.2, 0.0, 0.0), (10.0, 5.0, 0.0))
        self.assertTrue(ok, code)
        mission.complete(3.0)
        self.assertEqual(mission.phase, 'AT_DOCK')

    def test_visual_arrival_with_a_wrong_handover_position_is_a_mismatch(self):
        mission = self.begin_retreat(make_visual_mission())
        done = False
        for index in range(1, 80):
            distance = min(0.68, 0.23 + index * 0.01)
            result = mission.retreat_step(
                2.5 + index * 0.1, (1.35, 0.0, 0.0),   # map pose pinned
                (10.0 + (distance - 0.70), 5.0, 0.0),
                sample=sample(distance, stamp=index + 10))
            if result['code']:
                self.assertEqual(result['code'], 'RETREAT_POSITION_MISMATCH')
                return
            done = result['done']
            if done:
                break
        self.fail('a visual arrival away from the handover must not be accepted')

    def test_turn_runs_only_after_the_retreat_stop(self):
        mission = make_visual_mission(turn_yaw=math.pi)
        ok, code, _message = mission.begin_turn(2.0, 0.0)
        self.assertFalse(ok)  # the reference has not even been frozen
        self.freeze(mission)
        mission.begin_docking('dock-run-1', 2.0)
        mission.dock_stop_confirming()
        ok, code, message = mission.begin_visual_retreat(
            2.5, (1.57, 0.0, 0.0), (10.37, 5.0, 0.0))
        self.assertTrue(ok, (code, message))
        done = False
        for index in range(1, 80):
            distance = min(0.68, 0.23 + index * 0.01)
            map_x = 1.2 + (distance - 0.70)
            result = mission.retreat_step(
                2.5 + index * 0.1, (map_x, 0.0, 0.0),
                (10.0 + (distance - 0.70), 5.0, 0.0),
                sample=sample(distance, stamp=index + 10))
            if result['done']:
                done = True
                break
        self.assertTrue(done)
        ok, code, message = mission.begin_turn(10.0, 0.0)
        self.assertTrue(ok, (code, message))
        self.assertEqual(mission.phase, 'RETURN_TURN')
        result = mission.turn_step(10.1, 0.0)
        self.assertGreater(result['w'], 0.0)
        self.assertEqual(result['v'], 0.0)
        result = mission.turn_step(10.2, math.pi)
        self.assertTrue(result['done'])
        self.assertEqual(mission.phase, 'RETURN_STOP_CONFIRM')
        ok, code, message = mission.verify_turn_pose(
            (1.2, 0.0, math.pi), (10.0, 5.0, math.pi))
        self.assertTrue(ok, (code, message))

    def test_turn_timeout_is_reported(self):
        mission = make_visual_mission(turn_yaw=math.pi,
                                      turn_timeout_s=5.0)
        mission._set_phase('RETREAT_STOP_CONFIRM')
        ok, _code, _message = mission.begin_turn(0.0, 0.0)
        self.assertTrue(ok)
        self.assertGreater(mission._turn_deadline, 5.0)
        result = mission.turn_step(mission._turn_deadline + 0.1, 0.0)
        self.assertEqual(result['code'], 'RETURN_TURN_TIMEOUT')

    def test_blocked_turn_wait_keeps_zero_and_still_expires(self):
        """Plan 81 P2: a scan block must never suspend the turn's bound."""

        mission = make_visual_mission(turn_yaw=math.pi,
                                      turn_timeout_s=5.0)
        mission._set_phase('RETREAT_STOP_CONFIRM')
        ok, _code, _message = mission.begin_turn(0.0, 0.0)
        self.assertTrue(ok)
        # Waiting is zero motion and never fails early: the turn stays
        # resumable while the obstacle lasts.
        first = mission.turn_wait(1.0, '周身障碍物影响原地旋转')
        self.assertEqual(first['code'], '')
        self.assertTrue(first['blocked'])
        self.assertEqual((first['v'], first['w']), (0.0, 0.0))
        self.assertEqual(mission.phase, 'RETURN_TURN')
        self.assertAlmostEqual(mission.turn_remaining_s(1.0),
                               mission._turn_deadline - 1.0, places=2)
        later = mission.turn_wait(mission._turn_deadline - 0.1,
                                  '周身障碍物影响原地旋转')
        self.assertEqual(later['code'], '')
        self.assertGreater(later['waiting_s'], 0.0)
        # The unblocked step clears the wait: a later obstacle is a new wait.
        step = mission.turn_step(mission._turn_deadline - 0.05, 0.0)
        self.assertGreater(step['w'], 0.0)
        self.assertIsNone(mission._turn_blocked_since)
        # Blocked until the bound: a clear, actionable code, not an endless wait.
        expired = mission.turn_wait(mission._turn_deadline + 0.1, '雷达数据不可用或已过期')
        self.assertEqual(expired['code'], 'RETURN_TURN_BLOCKED')
        self.assertEqual(mission.phase, 'FAILED')
        self.assertEqual(mission.failure['code'], 'RETURN_TURN_BLOCKED')
        self.assertIn('净空', expired['message'])
        self.assertIn('雷达数据不可用或已过期', expired['message'])
        # A terminal mission reports the same code instead of restarting.
        again = mission.turn_wait(mission._turn_deadline + 1.0, 'x')
        self.assertEqual(again['code'], 'RETURN_TURN_BLOCKED')

    def test_blocked_turn_wait_needs_the_turn_phase(self):
        mission = make_visual_mission(turn_yaw=math.pi)
        result = mission.turn_wait(1.0, '周身障碍物影响原地旋转')
        self.assertEqual(result['code'], 'DOCK_INTERNAL_ERROR')
        self.assertEqual(mission.phase, 'FAILED')

    def test_turn_pose_rejects_a_missed_heading_and_position(self):
        mission = make_visual_mission(turn_yaw=math.pi)
        mission._set_phase('RETREAT_STOP_CONFIRM')
        mission.begin_turn(0.0, 0.0)
        ok, code, _message = mission.verify_turn_pose(
            (1.2, 0.0, 0.0), (10.0, 5.0, 0.0))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')
        mission._set_phase('RETURN_STOP_CONFIRM')
        ok, code, _message = mission.verify_turn_pose(
            (1.2, 0.5, math.pi), (10.0, 5.5, math.pi))
        self.assertFalse(ok)
        self.assertEqual(code, 'RETURN_POSE_INVALID')


if __name__ == '__main__':
    unittest.main()
