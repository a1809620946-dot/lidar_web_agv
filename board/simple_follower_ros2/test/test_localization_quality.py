"""Exercise the actual stationary check with 5 Hz observations and delayed TF."""
import json
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from simple_follower_ros2.localization_quality import LocalizationQuality, _score


def header(stamp, frame):
    sec = math.floor(stamp)
    return NS(frame_id=frame, stamp=NS(sec=sec, nanosec=round((stamp-sec)*1e9)))


class Stationary:
    def __init__(self):
        # ROS map row zero is the bottom. A corner is at x=2 m, y=1.5 m.
        shades = np.full((110, 125), 254, dtype=np.uint8)
        shades[80, :] = shades[:, 90] = 0
        self.grid = dict(seq=1, width=125, height=110, resolution=.05,
                         origin_x=-2.525, origin_y=-2.525, origin_yaw=0.,
                         shades=shades.tobytes())
        self.now = 10.
        self.received = 9.
        self.initial = 1008.
        self.pose = [0., 0., 0.]
        self.motion = 3.
        self.amcl = NS(header=header(1009., 'map'), pose=NS(covariance=[.0004] * 36))
        self.quality = LocalizationQuality(
            NS(snapshot=lambda: self.grid), self.lookup,
            lambda: self.now + 1000, self.trace, clock=lambda: self.now)
        self.records = []
        self.scan = NS(angle_min=0., angle_increment=math.pi / 400,
                       range_min=.05, range_max=10., ranges=[])
        for i in range(201):
            angle = i * self.scan.angle_increment
            self.scan.ranges.append(min(2. / max(1e-6, math.cos(angle)),
                                        1.5 / max(1e-6, math.sin(angle))))
        self.extra = {}

    def trace(self, kind, **data):
        assert kind == 'localization_quality'
        json.dumps(data, allow_nan=False)
        self.records.append(data)

    def lookup(self, frame, stamp):
        assert frame in ('base_footprint', 'laser')
        assert stamp <= self.now + 1000 - .18
        return dict(x=self.pose[0], y=self.pose[1], yaw=self.pose[2],
                    stamp=stamp, correction_stamp=self.now+1000)

    def tick(self, n=1, *, frozen_scan=None):
        for _ in range(n):
            self.now += .2
            ros = self.now + 1000.
            edges = {'map->odom_combined': {'stamp': ros},
                     'odom_combined->base_footprint': {'stamp': ros - .18}}
            s = dict(status_mono=self.now, pose_map_id='M', pose_map_revision=1,
                     pose_required_at=2., pose_sent_at=7.95, initial_pose_sent_at=8.,
                     map_available=True, amcl_available=True, pose_confirmed=True,
                     scan_fresh=True, base_fresh=True, tf_fresh=True,
                     tf=dict(map_pose=self.pose), tf_edges=edges)
            s.update(self.extra)
            stamp = frozen_scan or (ros - .03)
            scan = NS(**vars(self.scan), header=header(stamp, 'laser'))
            self.quality.observe(s, scan, self.amcl, self.received, self.initial, self.motion)
            self.quality.step()
        return self.quality.snapshot()


def test_not_open_in_browser_and_fused_tf_lagging_180ms():
    rig = Stationary()
    result = rig.tick(9)
    assert result['level'] == 'good', result
    assert result['metrics']['samples'] == 4
    assert result['metrics']['tf_age_ms'] == 180
    assert result['baseline_score'] == result['score']
    assert len(rig.records) == 1
    assert rig.quality.request() == ''
    assert rig.quality.snapshot()['level'] == 'checking'
    assert rig.tick(8)['checked_at'] != result['checked_at']
    assert len(rig.records) == 2


def test_shift_after_stationary_correction_rechecks_and_compares_baseline():
    rig = Stationary()
    original = rig.tick(9)
    rig.pose = [.08, .04, 0.]
    assert rig.tick()['level'] == 'checking'
    result = rig.tick(8)
    assert result['level'] == 'poor', result
    assert result['delta'] < -15
    assert result['baseline_score'] == original['score']
    assert result['metrics']['best_dx_m'] == pytest.approx(-.08, abs=.011)


def test_different_station_no_comparison_new_initial_pose_clears_previous():
    rig = Stationary()
    assert rig.tick(9)['level'] == 'good'
    rig.motion = rig.now
    assert rig.tick()['score'] is None
    assert '运动' in rig.quality.request()
    rig.pose = [.75, 0., 0.]
    assert rig.tick(11)['baseline_score'] is None
    rig.extra.update(pose_sent_at=rig.now)
    assert rig.tick()['score'] is None
    rig.extra.update(initial_pose_sent_at=rig.now)
    rig.initial = rig.now + 1000
    assert 'AMCL' in rig.tick()['reason']
    rig.pose = [0., 0., 0.]
    rig.received = rig.now
    rig.amcl.header = header(rig.initial - .01, 'map')
    assert 'AMCL' in rig.tick()['reason']
    rig.amcl.header = header(rig.initial + .01, 'map')
    result = rig.tick(14)
    assert result['level'] == 'good'
    assert result['delta'] == 0


def test_frozen_scan_expires_and_old_green_cannot_survive_missing_data():
    rig = Stationary()
    assert rig.tick(9)['level'] == 'good'
    rig.quality.request()
    result = rig.tick(22, frozen_scan=rig.now + 1000)
    assert result['score'] is None
    assert 'TF' in result['reason']
    rig.extra.update(tf_fresh=False)
    assert 'TF' in rig.tick()['reason']
    rig.extra.update(tf_fresh=True, scan_fresh=False)
    assert '激光' in rig.tick()['reason']


def test_map_change_and_high_covariance():
    rig = Stationary()
    assert rig.tick(9)['level'] == 'good'
    rig.grid['seq'] = 2
    rig.extra.update(pose_map_revision=2)
    assert rig.tick()['score'] is None
    rig.amcl.pose.covariance[0] = .25
    result = rig.tick(8)
    assert result['level'] == 'converging'
    assert result['score'] is result['baseline_score'] is None
    assert result['metrics']['amcl_updates'] == 1
    rig.amcl.header = header(1000. + rig.now, 'map')
    rig.received = rig.now
    assert rig.tick()['level'] == 'checking'
    repeat = rig.tick(8)
    assert repeat['level'] == 'poor'
    assert 'AMCL' in repeat['reason']
    assert repeat['baseline_score'] is None


def test_rechecks_do_not_count_frozen_amcl_or_lock_the_first_score():
    rig = Stationary()
    rig.amcl.pose.covariance[0] = .4642 ** 2
    rig.amcl.pose.covariance[35] = math.radians(13.023) ** 2
    first = rig.tick(9)
    assert first['level'] == 'converging'
    assert first['score'] is first['baseline_score'] is first['delta'] is None
    # Redelivery of the old stamp should not count even with a fresh receipt.
    rig.received = rig.now
    assert rig.quality.request() == ''
    still = rig.tick(9)
    assert still['level'] == 'converging'
    assert still['metrics']['amcl_updates'] == 1
    assert still['baseline_score'] is None
    rig.amcl.pose.covariance = [.0004] * 36
    rig.amcl.header = header(1000. + rig.now, 'map')
    rig.received = rig.now
    assert rig.tick()['level'] == 'checking'
    stable = rig.tick(8)
    assert stable['metrics']['amcl_updates'] == 2
    assert stable['level'] == 'good'
    assert stable['baseline_score'] == stable['score']
    assert stable['delta'] == 0


def test_board_172104_first_amcl_and_geometry_are_separate_signals():
    rig = Stationary()
    metrics = dict(sufficient=True, match_ratio=.8812, residual_m=.0383,
                   gain=.1465, confidence=.2324, best_dx_m=.06, best_dy_m=-.02,
                   best_yaw_deg=.5, jitter_m=0., jitter_deg=.004,
                   sigma_m=.4642, sigma_deg=13.023, amcl_updates=1)
    rig.tick()
    obs = rig.quality._latest
    rig.quality._publish(obs, dict(metrics), rig.pose)
    first = rig.quality.snapshot()
    assert first['level'] == 'converging'
    assert first['score'] is first['baseline_score'] is None
    assert first['metrics']['fit_score'] == 70
    assert '偏移' in first['reason']
    metrics.update(sigma_m=.034, sigma_deg=1.3, amcl_updates=3)
    rig.quality._publish(obs, dict(metrics), rig.pose)
    after = rig.quality.snapshot()
    assert after['level'] == 'poor' and after['score'] == 70
    assert '试算' in after['reason']
    assert after['baseline_score'] is None


def test_opposite_heading_and_ambiguous_results_have_no_comparison():
    rig = Stationary()
    stable = rig.tick(9)
    assert stable['level'] == 'good'
    obs = rig.quality._latest
    rig.pose[2] = math.pi
    rig.quality._publish(obs, dict(stable['metrics']), rig.pose)
    result = rig.quality.snapshot()
    assert result['baseline_score'] is result['delta'] is None
    rig.pose[2] = 0.
    ambiguous = dict(stable['metrics'], sufficient=False, ambiguous=True,
                     reason='位姿多解', best_dx_m=None, best_dy_m=None)
    rig.quality._publish(obs, ambiguous, rig.pose)
    result = rig.quality.snapshot()
    assert result['level'] == 'unknown'
    assert result['score'] is result['baseline_score'] is result['delta'] is None
    assert result['metrics']['fit_score'] == stable['score']


def test_first_reliable_return_near_initial_pose_can_establish_a_reference():
    rig = Stationary()
    rig.amcl.pose.covariance[0] = .25
    assert rig.tick(9)['level'] == 'converging'
    rig.motion = rig.now
    rig.amcl.header = header(1000. + rig.now, 'map')
    rig.amcl.pose.covariance = [.0004] * 36
    rig.received = rig.now
    rig.extra['mission_id'] = 'loop'
    during = rig.tick(11)
    assert during['level'] == 'good'
    assert during['baseline_score'] is None
    rig.extra['mission_id'] = None
    assert rig.quality.request() == ''
    arrived = rig.tick(9)
    assert arrived['baseline_score'] == arrived['score']
    assert arrived['delta'] == 0


def test_no_false_baseline_if_already_moved_without_initial_check():
    rig = Stationary()
    rig.motion = 9.
    result = rig.tick(9)
    assert result['level'] == 'good'
    assert result['baseline_score'] is result['delta'] is None


def test_ambiguous_never_green_and_insufficient_never_scored():
    rig = Stationary()
    m = rig.tick(9)['metrics']
    m.update(sufficient=False, reason='单墙')
    assert _score(m, 90) == ('unknown', None, '单墙')
    m.update(ambiguous=True, reason='位姿多解', best_dx_m=None, best_yaw_deg=None)
    level, value, reason = _score(m, 90)
    assert level == 'unknown' and value > 80 and '多解' in reason
