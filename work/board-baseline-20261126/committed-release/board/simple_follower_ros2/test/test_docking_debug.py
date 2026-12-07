"""Offline commissioning checks. Never connect to a robot or publish commands."""

import asyncio
import json
import math
import time
from unittest.mock import patch

import pytest
from aiohttp.test_utils import TestClient, TestServer

from simple_follower_ros2.docking_debug import (
    DEFAULTS, CameraPreview, DockingRun, DockingSettings, approach, validate_config,
)
from simple_follower_ros2.web_backend.app import create_app
from simple_follower_ros2.web_backend.commands import CommandBus, InvalidCommand
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import ScanBuffer, PoseBuffer
from simple_follower_ros2.web_backend.security import SecurityManager


@pytest.mark.parametrize('key,value', [
    ('marker_size', 0), ('marker_size', float('nan')), ('marker_size', float('inf')),
    ('marker_id', 1.1), ('marker_id', True), ('max_linear', .11),
    ('lost_timeout', '0.3'), ('target_distance', -.1), ('extra', 1),
])
def test_config_rejects_invalid_values(key, value):
    with pytest.raises(ValueError):
        validate_config({**DEFAULTS, key: value})


def test_settings_atomic_save_and_reload(tmp_path):
    path = tmp_path / 'settings.json'
    settings = DockingSettings(path)
    config = {**DEFAULTS, 'marker_size': .15}
    settings.save(config, 'request1')
    assert settings.snapshot()['last_request'] == 'request1'
    assert DockingSettings(path).snapshot()['config']['marker_size'] == .15
    with patch('os.replace', side_effect=OSError('disk unavailable')):
        with pytest.raises(OSError):
            settings.save({**config, 'marker_id': 5}, 'request2')
    assert settings.snapshot()['revision'] == 1
    assert DockingSettings(path).snapshot()['config']['marker_id'] == 582
    assert len(list(tmp_path.iterdir())) == 1


def test_corrupted_file_blocks_until_saved(tmp_path):
    path = tmp_path / 'settings.json'
    path.write_text('{"broken":1}', 'utf-8')
    settings = DockingSettings(path)
    assert settings.snapshot()['error']
    settings.save(DEFAULTS, 'repair')
    assert not settings.snapshot()['error']


@pytest.mark.parametrize('z,x,yaw,result', [
    (.4, 0, 0, 'settling'), (.2, 0, 0, 'too_close'),
    (.4, .04, 0, 'alignment_required'), (.4, 0, 10, 'alignment_required'),
    (.8, .3, 0, 'outside_entry'), (.8, 0, 30, 'outside_entry'),
    (float('nan'), 0, 0, 'invalid'), (.8, 0, 0, 'approaching'),
])
def test_approach_acceptance_and_speed(z, x, yaw, result):
    phase, v, w = approach(DEFAULTS, z, x, yaw)
    assert phase == result
    assert 0 <= v <= DEFAULTS['max_linear']
    assert abs(w) <= DEFAULTS['max_angular']
    if v == 0:
        assert w == 0


def sample(stamp, age=0, distance=.4):
    return dict(stamp=stamp, age=age, distance=distance, lateral=0., yaw_deg=0.)


def test_success_needs_distinct_fresh_samples_for_stable_duration():
    run = DockingRun(DEFAULTS, 0)
    assert run.step(sample(1), 0)[0] == 'settling'
    assert run.step(sample(1), .05)[0] == 'settling'
    assert run.stable_frames == 1
    for index in range(2, 7):
        assert run.step(sample(index), (index - 1) * .19)[0] == 'settling'
    assert run.step(sample(7), 1.1)[0] == 'docked'


def test_processing_gap_does_not_count_toward_stable_arrival():
    run = DockingRun(DEFAULTS, 0)
    run.step(sample(1), 0)
    run.step(sample(2), .2)
    assert run.step(sample(3), 2)[0] == 'settling'
    assert run.stable_frames == 1


def test_lost_and_outside_tolerance_reset_stability():
    run = DockingRun(DEFAULTS, 0)
    run.step(sample(1), 0)
    run.step(sample(2), .8)
    assert run.step(sample(2, age=.4), 1.)[0] == 'waiting'
    assert run.step(sample(3), 1.1)[0] == 'settling'
    assert run.step(sample(4), 1.2)[0] == 'settling'
    run.step(sample(5, distance=.6), 1.3)
    assert run.stable_since is None
    assert run.step(sample(5, age=10), 10)[0] == 'lost'
    assert run.step(sample(6), 31)[0] == 'timeout'


def test_sensor_block_stops_immediately_then_aborts():
    run = DockingRun(DEFAULTS, 0)
    assert run.step(sample(1, distance=.8), .1)[1] > 0
    assert run.step(sample(2, distance=.8), .2, ready=False) == ('waiting', 0, 0)
    assert run.step(sample(3, distance=.8), 6, ready=False) == ('lost', 0, 0)


def test_accepted_yaw_noise_does_not_hide_slow_forward_progress():
    config = {**DEFAULTS, 'target_distance': .23,
              'distance_tolerance': .03, 'yaw_tolerance_deg': 3.,
              'final_max_linear': .005, 'max_duration': 60.}
    run = DockingRun(config, 0.)
    for index in range(101):
        now = index * .1
        observation = {**sample(index, distance=.38 - .005 * now),
                       'yaw_deg': min(2.9, .35 * now)}
        assert run.step(observation, now)[0] == 'approaching'
    arrival = run.arrival(observation, now)
    assert arrival['axes']['yaw_deg']['within_tolerance']
    assert not arrival['axes']['distance']['within_tolerance']
    assert not arrival['complete']


def test_forward_progress_survives_yaw_rising_above_arrival_tolerance():
    config = {**DEFAULTS, 'target_distance': .23, 'max_duration': 45.}
    run = DockingRun(config, 0.)
    # Field case: forward speed about 1.2 cm/s, tag yaw rises from ~3.6 to
    # ~8.2 degrees. Yaw is inside the entry envelope, outside final acceptance.
    for index in range(81):
        now = index * .1
        observation = {**sample(index, distance=.851 - .012 * now),
                       'yaw_deg': 3.6 if index == 0 else 8.2}
        phase, v, _w = run.step(observation, now)
        if index in (1, 2):
            # The 4.6-degree single-frame jump is now a quality pause. Fresh
            # consistent frames resume with the original task deadline.
            assert phase == 'waiting' and v == 0.
        else:
            assert phase == 'approaching' and v > 0.
    assert not run.arrival(observation, now)['complete']
    assert not run.arrival(observation, now)['axes']['yaw_deg']['within_tolerance']


def test_improving_alignment_cannot_hide_no_forward_progress():
    config = {**DEFAULTS, 'target_distance': .23, 'max_duration': 45.}
    run = DockingRun(config, 0.)
    for index in range(33):
        now = index * .1
        observation = {**sample(index, distance=.8),
                       'lateral': max(0., .01 - .002 * now),
                       'yaw_deg': 6. - now}
        phase, v, w = run.step(observation, now)
        if phase == 'stalled':
            break
    assert (phase, v, w) == ('stalled', 0., 0.)
    assert 3. < now <= 3.2


def test_distance_acceptance_still_requires_final_yaw_alignment():
    config = {**DEFAULTS, 'target_distance': .23}
    run = DockingRun(config, 0.)
    for index in range(36):
        observation = {**sample(index, distance=.23), 'yaw_deg': 8.2}
        expected = 'waiting' if index < 30 else 'alignment_required'
        assert run.step(observation, index * .1) == (expected, 0., 0.)
    arrival = run.arrival(observation, 1.9)
    assert arrival['axes']['distance']['within_tolerance']
    assert not arrival['axes']['yaw_deg']['within_tolerance']
    assert not arrival['complete']


def test_recorded_stop_position_is_not_docking_success():
    config = {**DEFAULTS, 'target_distance': .23,
              'distance_tolerance': .03, 'stable_seconds': 1.2,
              'yaw_tolerance_deg': 3.}
    run = DockingRun(config, 0.)
    for index in range(40):
        observation = {**sample(index, distance=.3787038922),
                       'lateral': .00605377, 'yaw_deg': 2.24211}
        phase, v, w = run.step(observation, index * .1)
        if phase == 'stalled':
            break
        assert phase == 'approaching'
    assert (phase, v, w) == ('stalled', 0., 0.)
    arrival = run.arrival(observation, index * .1)
    assert not arrival['geometry_accepted'] and not arrival['complete']
    assert arrival['axes']['lateral']['within_tolerance']
    assert arrival['axes']['yaw_deg']['within_tolerance']


def test_arrival_diagnostic_distinguishes_geometry_hold_and_completion():
    config = {**DEFAULTS, 'target_distance': .23, 'stable_seconds': 1.2}
    run = DockingRun(config, 0.)
    for index in range(14):
        observation = sample(index, distance=.23)
        phase, v, w = run.step(observation, index * .1)
        arrival = run.arrival(observation, index * .1)
        assert arrival['geometry_accepted']
        assert arrival['complete'] is (phase == 'docked')
        assert (v, w) == (0., 0.)
    assert arrival['complete']
    assert arrival['held_seconds'] >= 1.2


def test_preview_on_demand_freshness_and_size_bound():
    now = [100.]
    preview = CameraPreview(lambda: now[0])
    jpeg = b'\xff\xd8frame'
    preview.update(jpeg)
    assert preview.latest() is None
    preview.update(jpeg, source_age=2.)
    assert preview.latest() is None
    preview.update(jpeg)
    assert preview.latest() == jpeg
    now[0] += 1.1
    assert preview.latest() is None
    preview.update(b'x' * (2 * 1024 * 1024 + 1))
    assert preview.latest() is None
    preview.update(b'not jpeg')
    assert preview.latest() is None


def test_preview_prefers_a_frame_with_a_same_stamp_overlay():
    now = [100.]
    preview = CameraPreview(lambda: now[0])
    assert preview.latest() is None  # lease the reader
    first, second = b'\xff\xd8one', b'\xff\xd8two'
    preview.update(first, 0., 'stamp-1')
    preview.remember('stamp-1', {'corners': [[1, 2]]})
    detail = preview.latest_detail()
    assert detail['stamp'] == 'stamp-1'
    assert detail['overlay'] == {'corners': [[1, 2]]}
    preview.update(second, 0., 'stamp-2')
    detail = preview.latest_detail()
    assert detail['stamp'] == 'stamp-1'  # newest frame has no observation yet
    preview.remember('stamp-2', {'corners': [[3, 4]]})
    detail = preview.latest_detail()
    assert detail['stamp'] == 'stamp-2'
    assert detail['overlay'] == {'corners': [[3, 4]]}


def test_only_config_command_accepts_long_payload():
    bus = CommandBus()
    bus.submit('docking_config', json.dumps(DEFAULTS))
    with pytest.raises(InvalidCommand):
        bus.submit('fine', 'x' * 200)
    with pytest.raises(InvalidCommand):
        bus.submit('docking_config', 'x' * 4097)
    bus.submit('estop')
    assert [c.action for c in bus.drain()] == ['estop']


def test_api_config_ack_motion_gate_and_stale_preview(tmp_path):
    async def scenario():
        bus = CommandBus()
        settings = DockingSettings(tmp_path / 'settings.json')
        status = SharedStatus({'state': 'IDLE', 'camera_available': True,
            'aruco_available': True, 'docking': {'updated_at': time.time(), 'start_blocked': ''}})
        app = create_app(bus, status, ScanBuffer(), PoseBuffer(),
                         docking_settings=settings, camera_preview=CameraPreview())
        async with TestClient(TestServer(app)) as client:
            r = await client.get('/api/v1/docking/camera.jpg')
            assert r.status == 503 and r.headers['Cache-Control'] == 'no-store'
            r = await client.put('/api/v1/docking/config', json={**DEFAULTS, 'marker_size': .15})
            assert r.status == 202
            request = await r.json()
            assert settings.snapshot()['config']['marker_size'] == .1  # not applied by HTTP
            command = bus.drain()[0]
            payload = json.loads(command.value)
            settings.save(payload['config'], payload['request_id'])  # ROS-thread stand-in
            r = await client.get('/api/v1/docking')
            assert (await r.json())['last_request'] == request['request_id']
            r = await client.post('/api/v1/docking/start', json={'revision': 1})
            assert r.status == 400 and bus.pending() == 0
            r = await client.post('/api/v1/docking/start', json={'revision': 0, 'confirm_motion': True})
            assert r.status == 409 and bus.pending() == 0
            status.update({'docking': {'updated_at': 0, 'start_blocked': ''}})
            r = await client.post('/api/v1/docking/start', json={'revision': 1, 'confirm_motion': True})
            assert r.status == 409 and bus.pending() == 0
            status.update({'docking': {'updated_at': time.time(), 'start_blocked': ''}})
            r = await client.post('/api/v1/docking/start', json={'revision': 1, 'confirm_motion': True})
            assert r.status == 202
            assert bus.drain()[0].action == 'docking_start'
            status.update({'state': 'FINE'})
            r = await client.put('/api/v1/docking/config', json=DEFAULTS)
            assert r.status == 409
            r = await client.post('/api/v1/docking/detector/stop')
            assert r.status == 409
    asyncio.run(scenario())


def test_viewer_cannot_save_start_or_control_detector(tmp_path):
    # Disabled authentication still enforces role through this injected policy.
    class ViewerSecurity(SecurityManager):
        def require(self, session, role):
            from simple_follower_ros2.web_backend.security import SecurityError
            if role != 'viewer':
                raise SecurityError('forbidden', 'forbidden', status=403)
    async def scenario():
        bus = CommandBus()
        app = create_app(bus, SharedStatus({'state': 'IDLE'}), ScanBuffer(), PoseBuffer(),
            security=ViewerSecurity({}), docking_settings=DockingSettings(tmp_path / 'settings.json'))
        async with TestClient(TestServer(app)) as client:
            for path, method, data in [('/api/v1/docking/config', 'put', DEFAULTS),
                ('/api/v1/docking/start', 'post', {'confirm_motion': True, 'revision': 0}),
                ('/api/v1/docking/detector/start', 'post', {})]:
                r = await getattr(client, method)(path, json=data)
                assert r.status == 403
            assert bus.pending() == 0
    asyncio.run(scenario())


def test_api_exposes_groups_calibration_and_report(tmp_path):
    async def scenario():
        bus = CommandBus()
        settings = DockingSettings(tmp_path / 'settings.json')
        preview = CameraPreview()
        assert preview.latest() is None  # lease the reader
        preview.update(b'\xff\xd8frame', 0., 's-1')
        preview.remember('s-1', {'stamp': 's-1', 'corners': [[1, 1]]})
        status = SharedStatus({'state': 'IDLE', 'docking': {
            'updated_at': time.time(), 'start_blocked': ''}})
        app = create_app(bus, status, ScanBuffer(), PoseBuffer(),
                         docking_settings=settings,
                         camera_preview=preview)
        async with TestClient(TestServer(app)) as client:
            payload = await (await client.get('/api/v1/docking')).json()
            assert [group['id'] for group in payload['groups']] == [
                'marker', 'entry', 'approach', 'final', 'safety']
            assert len(payload['fields']) == 29
            assert payload['fields']['entry_max_range']['group'] == 'entry'
            r = await client.get('/api/v1/docking/camera.jpg')
            assert r.headers['X-Frame-Stamp'] == 's-1'
            assert 'corners' in r.headers['X-Frame-Overlay']
            r = await client.post('/api/v1/docking/calibration/point',
                                  json={'gap_m': .08})
            assert r.status == 202
            r = await client.post('/api/v1/docking/calibration/remove')
            assert r.status == 202
            r = await client.post('/api/v1/docking/calibration/point',
                                  json={'gap_m': .5})
            assert r.status == 400
            r = await client.get('/api/v1/docking/report')
            assert r.status == 404
            (tmp_path / 'docking_runs.jsonl').write_text(
                '{"run_id":"abc"}\n', 'utf-8')
            r = await client.get('/api/v1/docking/report')
            assert r.status == 200 and (await r.json())['run_id'] == 'abc'
    asyncio.run(scenario())
