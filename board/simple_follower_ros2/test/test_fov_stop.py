"""ZSY05 straight docking, real trigger poses with synthetic subsequent frames."""
import math

import pytest

from simple_follower_ros2.docking_debug import DEFAULTS
from test_docking_runtime import marker, runtime  # noqa: F401


def observe(runtime, distance, lateral, yaw, dt=.1):
    adapter, node, _, _, _, clock, _, _ = runtime
    clock[0] += dt
    node.last_scan_mono = node._odom_mono = adapter.camera_time = adapter.detector_time = clock[0]
    message = marker(clock[0], distance, lateral, size=.06)
    message.pose.orientation.x = math.cos(math.radians(yaw) / 2)
    message.pose.orientation.z = math.sin(math.radians(yaw) / 2)
    adapter.observe(message)


def start_task(runtime, yaw=-4.7, threshold=.05, strategy='line_v2'):
    adapter, node, _, velocities, _, clock, _, _ = runtime
    adapter.camera.update(fx=570.3422047415297, fy=570.3422047415297,
                          cx=319.5, cy=239.5)
    adapter.detector['marker_size'] = .06
    node._odom_vx = node._odom_wz = 0.
    config = dict(DEFAULTS, marker_size=.06, target_distance=.083, target_lateral=.0036,
                  target_yaw_deg=-2.5, yaw_tolerance_deg=10., distance_tolerance=.005,
                  lateral_tolerance=.02, stable_seconds=.5, entry_stable_seconds=.8,
                  fov_margin=threshold, final_zone=.08)
    context = dict(config=config, target_z=.083, mission_id='check', node_id='n9',
                   forward_strategy=strategy, entry_yaw_limit_deg=25.)
    adapter.set_mission_context(context)
    for _ in range(8):
        observe(runtime, .14, .0036, yaw, dt=.15)
    started, verdict = adapter.start_for_mission(context)
    assert started, verdict
    adapter.tick(line_sample=dict(valid=True, x=0., y=0., yaw=0.))
    assert adapter.run.moved and velocities[-1].linear.x > 0.
    velocities.clear()


def tick(runtime):
    adapter, _, _, velocities, *_ = runtime
    adapter.tick(line_sample=dict(valid=True, x=.052, y=0., yaw=0.))
    assert all(v.linear.x == v.angular.z == 0. for v in velocities)


# 13 recorded last observations. Only in-band, aligned samples can reach settling.
@pytest.mark.parametrize('distance,lateral,yaw,allow', [
    (.08918674, .01403217, -15.95179, False),
    (.08688987, .01237162, -12.05266, True),
    (.08819876, .01208953, -13.20083, False),
    (.09251303, .01609511, -5.21551, False),
    (.10596695, .02190612, -8.17964, False),
    (.09307143, .01615272, -9.17654, False),
    (.08466168, .00844040, -14.06346, False),
    (.08688690, .01216864, -17.03361, False),
    (.08588001, .01148299, -11.65317, True),
    (.09842338, .01868368, -9.53468, False),
    (.08116855, .00752381, -4.52698, True),
    (.08118342, .01097124, -4.79384, True),
    (.08435767, .01158674, -4.72903, True),
])
def test_trigger_frame(runtime, distance, lateral, yaw, allow):
    adapter = runtime[0]
    start_task(runtime, yaw)
    observe(runtime, distance, lateral, yaw)
    assert adapter.observation()['margin'] < .05
    tick(runtime)
    if not allow:
        assert adapter.result['code'] == 'ENTRY_FOV_MARGIN'
        return
    assert adapter.run and adapter.phase == 'settling'
    tick(runtime)
    assert adapter.run.stable_frames == 1
    for _ in range(4):
        observe(runtime, distance, lateral, yaw)
        tick(runtime)
        assert adapter.run and not adapter.result
    observe(runtime, distance, lateral, yaw, .15)
    tick(runtime)
    assert adapter.result['code'] == 'DOCKED'
    assert adapter.result['stop_confirmed'] and adapter.result['arrival']['held_seconds'] >= .5


def test_no_creep_after_border_frame(runtime):
    adapter = runtime[0]
    start_task(runtime)
    observe(runtime, .08436, .01159, -4.73)
    tick(runtime)
    observe(runtime, .092, .008, -4.73)
    tick(runtime)
    assert adapter.phase == 'waiting' and adapter.run.stable_frames == 0


@pytest.mark.parametrize('reason', ['under_floor', 'obstacle', 'stricter', 'legacy', 'estop'])
def test_guards(runtime, reason):
    adapter, node, *_ = runtime
    start_task(runtime, threshold=.06 if reason == 'stricter' else .05,
               strategy='legacy_lateral_servo_20261112' if reason == 'legacy' else 'line_v2')
    observe(runtime, .08436, .014 if reason == 'under_floor' else .01159, -4.73)
    if reason == 'obstacle':
        node.last_scan.ranges = [.10]
    if reason == 'estop':
        node.estop_active = True
    tick(runtime)
    expected = {'estop': 'ESTOP', 'obstacle': 'OBSTACLE'}.get(reason, 'ENTRY_FOV_MARGIN')
    assert adapter.result['code'] == expected


def test_border_during_hold_keeps_timer_and_still_needs_fresh_frames(runtime):
    adapter, _, _, _, _, clock, *_ = runtime
    start_task(runtime)
    for _ in range(2):
        observe(runtime, .08535, .01129, -4.15)
        tick(runtime)
    assert adapter.run.stable_frames == 2
    observe(runtime, .08435767, .01158674, -4.729)
    tick(runtime)
    assert adapter.run.stable_frames == 3
    assert adapter._record['fov_stop']['margin'] == pytest.approx(.049298, abs=.00001)
    # No new timestamp can establish dwell or completion.
    clock[0] += .32
    tick(runtime)
    assert adapter.run.stable_frames == 0 and adapter.phase == 'waiting'
    for _ in range(6):
        observe(runtime, .08535, .01129, -4.15, .11)
        tick(runtime)
    assert adapter.result['code'] == 'DOCKED'


def test_border_hold_expires_when_alignment_is_lost(runtime):
    adapter = runtime[0]
    start_task(runtime)
    observe(runtime, .08436, .01159, -4.73)
    tick(runtime)
    for _ in range(29):
        observe(runtime, .092, .008, -4.73, .11)
        tick(runtime)
        if adapter.result:
            break
    assert adapter.result['code'] == 'ALIGNMENT_REQUIRED'


def test_failed_frame_must_match_control_observation(runtime, monkeypatch):
    adapter = runtime[0]
    start_task(runtime)
    observe(runtime, .08436, .01159, -4.73)
    evaluate = adapter.evaluate

    def different_frame(*args, **kwargs):
        return dict(evaluate(*args, **kwargs), observation_stamp='different')

    monkeypatch.setattr(adapter, 'evaluate', different_frame)
    tick(runtime)
    assert adapter.result['code'] == 'ENTRY_FOV_MARGIN'
