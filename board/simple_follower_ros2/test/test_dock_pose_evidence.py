"""Operational diagnostics must not turn stale samples into fresh evidence."""

import math
from types import SimpleNamespace

import pytest

from simple_follower_ros2 import dock_pose_evidence as evidence
from test_dock_mission_chain import DockStack


def test_pose_delta_uses_reference_axes_and_wraps_yaw():
    delta = evidence.pose_delta((2., 4., math.pi), (1., 5., -math.pi + .01))
    assert delta['forward_m'] == 1.
    assert delta['left_m'] == -1.
    assert delta['yaw_deg'] == pytest.approx(.573)


def test_cached_localization_only_matches_recent_same_location_and_mission():
    pose = SimpleNamespace(x=1., y=2., yaw=0.)
    result = dict(mission_id='m', age_s=.3, pose=[1., 2., 0.], score=90, level='good')
    reader = SimpleNamespace(snapshot=lambda: result)
    assert evidence.recent_quality(reader, 'm', pose)['score'] == 90
    assert evidence.recent_quality(reader, 'other', pose)['level'] == 'unknown'
    result['age_s'] = 8.
    assert evidence.recent_quality(reader, 'm', pose)['age_s'] == 8.
    result['age_s'] = evidence.MAX_RESULT_AGE + .1
    assert evidence.recent_quality(reader, 'm', pose)['level'] == 'unknown'
    result.update(age_s=.2, pose=[1., 2., .20])
    assert evidence.recent_quality(reader, 'm', pose)['level'] == 'unknown'
    result.update(pose=[1.6, 2., 0.])
    assert evidence.recent_quality(reader, 'm', pose)['level'] == 'unknown'


def test_stale_camera_and_failed_quality_reader_do_not_change_reverse(tmp_path):
    stack = DockStack(tmp_path, forward_strategy='line_v2')
    try:
        ident = stack.start()['id']
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETURN')

        def broken():
            raise RuntimeError('cached sample unavailable')

        controller.localization_quality = SimpleNamespace(snapshot=broken)
        stack.feed_sensors = lambda: None
        assert stack.run_until_settled()
        export = stack.store.mission_evidence(ident)
        assert export['mission']['state'] == 'SUCCEEDED'
        check, = export['summary']['dock_pose_checks']
        returned = check['points']['returned']
        assert returned['localization']['level'] == 'unknown'
        assert returned['marker'] == {'reason': 'observation_stale'}
        assert 'marker' not in check['round_trip']
        assert check['round_trip']['odom']['distance_m'] < .05
    finally:
        stack.close()
