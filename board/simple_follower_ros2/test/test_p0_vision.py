"""ZSY11 2 Hz progress and failure poses. Subsequent observations are simulated."""

import pytest

from test_fov_stop import observe, start_task, tick
from test_docking_runtime import runtime  # noqa: F401


AT_2028 = (
    (.10959211737, .01191552076, -8.18921513, .1),
    (.09495138377, .01351607963, -9.42423982, .567925552),
    (.08679559082, .01176406816, -20.63066544, .299982030),
)
AT_2039 = (
    (.09615997225, .01201762725, -7.62333178, .1),
    (.08840604872, .01147159841, -8.30583776, .595969341),
    (.08021927625, .00882819667, -21.47164798, .235954929),
)


def approach(runtime, poses=AT_2028, threshold=.05):
    adapter, node, _, velocities, *_ = runtime
    start_task(runtime, yaw=poses[0][2], threshold=threshold)
    adapter.run.config.update(v2_near_speed=.02, v2_far_speed=.15)
    # The fixture starts 14 cm from the tag. Connect that start to the
    # recorded samples without an artificial discontinuity in one tick.
    for index in range(1, 5):
        x = (.14 - poses[0][0]) * index / 5.
        observe(runtime, .14 - x, .0036 + (poses[0][1] - .0036) * index / 5., poses[0][2])
        adapter.tick(line_sample=dict(valid=True, x=x, y=0., yaw=0.))
    for pose in poses[:2]:
        observe(runtime, *pose)
        adapter.tick(line_sample=dict(valid=True, x=.14 - pose[0], y=0., yaw=0.))
        assert adapter.phase == 'approaching', adapter.message
    velocities.clear()
    observe(runtime, *poses[-1])
    node._odom_wz = .023 if poses == AT_2028 else .002


@pytest.mark.parametrize('poses,margin', [(AT_2028, .0313133), (AT_2039, -.0158798)])
def test_spike_needs_fresh_geometry_and_stop(runtime, poses, margin):
    adapter, node, _, velocities, *_ = runtime
    approach(runtime, poses)
    assert adapter.observation()['margin'] == pytest.approx(margin, abs=1e-6)
    tick(runtime)
    assert velocities and adapter.phase == 'waiting'
    assert adapter._record['events'][-1]['kind'] == 'fov_recheck_started'
    for _ in range(3):
        tick(runtime)
        assert adapter.run.stable_frames == 0
    node._odom_wz = 0.
    observe(runtime, .093, .008, -6.)
    tick(runtime)
    assert adapter.phase == 'waiting' and adapter.run.stable_frames == 0
    for _ in range(5):
        observe(runtime, .08535, .008, -6., .11)
        tick(runtime)
        assert not adapter.result
    observe(runtime, .08535, .008, -6., .11)
    tick(runtime)
    assert adapter.result['code'] == 'DOCKED'
    assert adapter.result['stop_confirmed']
    assert adapter.result['arrival']['held_seconds'] >= .5


def test_missing_corners_after_recovery_cannot_prove_docking(runtime):
    adapter = runtime[0]
    approach(runtime)
    tick(runtime)
    observe(runtime, .08535, .008, -6.)
    tick(runtime)
    assert adapter.run.stable_frames == 1
    observe(runtime, .08535, .008, -6.)
    adapter.sample.update(corners=None, margin=None)
    tick(runtime)
    assert adapter.result['code'] == 'ENTRY_FOV_MARGIN'


def test_deadline_never_renews(runtime):
    adapter = runtime[0]
    approach(runtime, AT_2039)
    tick(runtime)
    for _ in range(11):
        observe(runtime, *AT_2039[-1][:3])
        tick(runtime)
        assert adapter.run and adapter.run.stable_frames == 0
    observe(runtime, .08535, .008, -6., .11)
    tick(runtime)
    assert adapter.result['code'] == 'ENTRY_FOV_MARGIN'


@pytest.mark.parametrize('reason', ['estop', 'obstacle'])
def test_review_aborts_on_safety_blocker(runtime, reason):
    adapter, node, *_ = runtime
    approach(runtime)
    tick(runtime)
    if reason == 'estop':
        node.estop_active = True
    else:
        node.last_scan.ranges = [.1]
    tick(runtime)
    assert adapter.result['code'] == reason.upper()


@pytest.mark.parametrize('reason', ['tf', 'turn', 'wheel', 'stale', 'corners', 'threshold'])
def test_spike_requires_matching_evidence(runtime, reason):
    adapter, node, _, velocities, *_ = runtime
    approach(runtime, threshold=.06 if reason == 'threshold' else .05)
    if reason == 'wheel':
        node._odom_wz = .1
    elif reason == 'stale':
        node._odom_mono -= .2
    elif reason == 'corners':
        adapter.sample['corners'] = None
    adapter.tick(line_sample=dict(valid=reason != 'tf', x=.052, y=0.,
                                  yaw=.1 if reason == 'turn' else 0.))
    assert adapter.result['code'] == 'ENTRY_FOV_MARGIN'
    assert all(v.linear.x == v.angular.z == 0. for v in velocities)


def test_2046_real_misalignment_still_rejected(runtime):
    approach(runtime, (
        (.10493897, -.01604447, 5.79147, .1),
        (.09759928, -.01605066, 5.43397, .531915698),
        (.09319349, -.01594084, 5.57799, .300007281)))
    tick(runtime)
    assert runtime[0].result['code'] == 'ENTRY_FOV_MARGIN'
