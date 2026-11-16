"""Plan 112 S1/S4: reason-code passthrough, shared camera prerequisite, S5 hook.

The plan-110 field tasks failed with the outer code ``RETREAT_REFERENCE_MISSING``
while the actionable cause was ``CAMERA_NOT_READY``.  Plan 111 section 4.1 asks
for the outer stage, the primary reason and the nested reason to survive all
the way into the task record, and for NAV_DOCK departure to check the camera
before driving.  These are offline unit checks; no ROS node, board or vehicle is
used.
"""
import pytest

from simple_follower_ros2.data_store import SCHEMA_VERSION, SiteStore
from simple_follower_ros2.docking_debug import camera_readiness
from simple_follower_ros2.topology import compile_route
from test_dock_mission import make_mission
from test_data_store_v2 import graph, write_map


# ---------------------------------------------------------------------------
# S1/S4: the shared camera verdict
# ---------------------------------------------------------------------------
def test_camera_readiness_accepts_online_calibrated_fresh_camera():
    camera = {'calibrated': True, 'frame': 'camera_optical'}
    assert camera_readiness(camera, 99.5, 100.0) == (True, '', '')


@pytest.mark.parametrize('camera,camera_time,now', [
    ({}, 99.5, 100.0),
    ({'calibrated': False}, 99.5, 100.0),
    ({'calibrated': True}, 100.0-2.5, 100.0),
    ({'calibrated': True}, float('nan'), 100.0),
    ({'calibrated': True}, None, 100.0),
])
def test_camera_readiness_refuses_unusable_camera(camera, camera_time, now):
    ok, code, detail = camera_readiness(camera, camera_time, now)
    assert ok is False
    assert code == 'CAMERA_NOT_READY'
    assert detail


# ---------------------------------------------------------------------------
# S1: mission failure keeps outer code + nested root cause
# ---------------------------------------------------------------------------
def test_mission_failure_keeps_the_nested_root_cause():
    mission = make_mission()
    mission.fail('RETREAT_REFERENCE_MISSING', '交接视觉参考冻结失败',
                 root_cause='CAMERA_NOT_READY')
    assert mission.failure['code'] == 'RETREAT_REFERENCE_MISSING'
    assert mission.failure['root_cause'] == 'CAMERA_NOT_READY'
    snapshot = mission.snapshot()
    assert snapshot['failure']['root_cause'] == 'CAMERA_NOT_READY'
    # An unknown root cause never replaces the whitelisted outer code.
    other = make_mission()
    other.fail('NOT_A_REAL_CODE', 'x', root_cause='CAMERA_NOT_READY')
    assert other.failure['code'] == 'DOCK_INTERNAL_ERROR'


def test_mission_row_persists_the_root_cause(tmp_path):
    clock = lambda: 1000.0  # noqa: E731 - simple deterministic clock
    store = SiteStore(tmp_path, clock=clock, id_factory=lambda: 'mission-1')
    try:
        record = store.import_map(write_map(tmp_path), name='warehouse')
        store.activate_map(record['id'], record['revision'])
        saved = store.save_graph(graph(record['id'], record['revision']), 0)
        route = compile_route(saved, 'a', 'b', record['id'],
                              record['revision'])
        mission = store.create_mission(route, kind='NAV_DOCK',
                                       request_id='request-1')
        store.update_mission_state(
            mission['id'], 'RUNNING')
        store.update_mission_state(
            mission['id'], 'FAILED', message='交接视觉参考冻结失败',
            phase='WAIT_MARKER', reason_code='RETREAT_REFERENCE_MISSING',
            failure_phase='WAIT_MARKER',
            trigger_code='RETREAT_REFERENCE_MISSING', stop_confirmed=True,
            root_cause='CAMERA_NOT_READY')
        row = store.get_mission(mission['id'])
        assert row['reason_code'] == 'RETREAT_REFERENCE_MISSING'
        assert row['root_cause'] == 'CAMERA_NOT_READY'
        assert store.schema_version == SCHEMA_VERSION
        evidence = store.mission_evidence(mission['id'])
        assert evidence['summary']['root_cause'] == 'CAMERA_NOT_READY'
        assert evidence['summary']['reason_code'] == \
            'RETREAT_REFERENCE_MISSING'
    finally:
        store.close()


def test_root_cause_default_is_empty_not_missing(tmp_path):
    store = SiteStore(tmp_path, clock=lambda: 1000.0,
                      id_factory=lambda: 'mission-2')
    try:
        record = store.import_map(write_map(tmp_path), name='warehouse')
        store.activate_map(record['id'], record['revision'])
        saved = store.save_graph(graph(record['id'], record['revision']), 0)
        route = compile_route(saved, 'a', 'b', record['id'],
                              record['revision'])
        mission = store.create_mission(route, kind='NAV_ONLY',
                                       request_id='request-2')
        assert mission['root_cause'] == ''
    finally:
        store.close()


# ---------------------------------------------------------------------------
# S4: the docking runtime exposes the shared camera verdict in its own clock
# ---------------------------------------------------------------------------
#: Reuse the fully stubbed docking-runtime fixture (no ROS, no board).
from test_docking_runtime import runtime as docking_runtime  # noqa: E402,F401


def test_runtime_camera_gate_uses_runtime_clock(docking_runtime):
    runtime, _node, _messages, _velocities, _stops, clock, *_rest = \
        docking_runtime
    assert runtime.camera_readiness() == (True, '', '')
    clock[0] = runtime.camera_time+5.0
    ok, code, detail = runtime.camera_readiness()
    assert ok is False and code == 'CAMERA_NOT_READY'
    assert '过期' in detail


def test_runtime_camera_gate_refuses_uncalibrated_camera(docking_runtime):
    runtime = docking_runtime[0]
    runtime.camera = {'frame': 'camera_optical', 'calibrated': False}
    ok, code, _detail = runtime.camera_readiness()
    assert ok is False and code == 'CAMERA_NOT_READY'
