import time
from unittest.mock import Mock

import pytest

from simple_follower_ros2.conveyor_control import DO_BACKWARD, DO_FORWARD
from simple_follower_ros2.web_backend import plc_link


def test_canceled_dock_releases_vehicle_and_preserves_station_confirmation(tmp_path, monkeypatch):
    monkeypatch.setattr(plc_link, '_status_age', lambda status: 0)
    path = tmp_path / 'plc-link.json'
    link = plc_link.PlcLink(path)
    link._set(phase='AWAITING_LOAD', mission_id='dock', kind='NAV_DOCK', cancel=False)
    mission = {'id': 'dock', 'state': 'CANCELED', 'stop_confirmed': True}
    conveyor = {'available': True, 'plc_handoff': 'dock', 'outputs': {
        DO_BACKWARD: False, DO_FORWARD: False,
    }}
    status = {'conveyor': conveyor}
    link.reconcile_mission(mission, status)
    assert link.vehicle_locked()
    conveyor['plc_handoff'] = None
    link.reconcile_mission(mission, status)
    assert link.locked()
    assert not link.vehicle_locked()
    assert link.allow_belt({'action': 'forward'}, status)
    link = plc_link.PlcLink(path)
    assert not link.view()['vehicle_locked']
    assert link.view()['job']['phase'] == 'STOP_UNCONFIRMED'
    link.operator('confirm-stop', 'dock', status)
    assert not link.locked()


def test_canceled_approach_releases_slot_without_station_confirmation(tmp_path):
    link = plc_link.PlcLink(tmp_path / 'plc-link.json')
    link.deadline = time.monotonic() + 10
    link.bridge = {'at': time.monotonic(), 'worker': 'worker'}
    link._set(phase='WAITING_ARRIVAL', mission_id='dock', worker='worker')
    link.reconcile_mission({'id': 'dock', 'state': 'CANCELED'}, {})
    assert link.view()['job']['phase'] == 'CANCELED'
    assert not link.locked()


def test_return_requires_owned_stopped_handoff_and_stop_readback(monkeypatch):
    monkeypatch.setattr(plc_link, '_status_age', lambda status: 0)
    link = plc_link.PlcLink()
    link.bridge = {'at': time.monotonic(), 'worker': 'worker', 'plc_online': True, 'stop': 0}
    link._set(phase='AWAITING_LOAD', mission_id='dock', worker='worker',
              kind='NAV_DOCK', cancel=False, belt_requested=True)
    status = {'state': 'CONVEYOR_TASK', 'mission_id': 'dock', 'mode': 'TOPOLOGY',
              'base_fresh': True, 'pose_confirmed': True, 'tf_fresh': True,
              'conveyor': {'available': True, 'plc_handoff': 'dock', 'outputs': {
                  DO_BACKWARD: False, DO_FORWARD: False,
              }}}
    enqueue = Mock()
    command = {'mission_id': 'dock', 'worker': 'worker', 'stop_readback': 1}
    with pytest.raises(plc_link.ApiError):
        link.request_return(command, status, enqueue)
    link.bridge['stop'] = 1
    with pytest.raises(plc_link.ApiError):
        link.request_return(dict(command, mission_id='old-dock'), status, enqueue)
    with pytest.raises(plc_link.ApiError):
        link.request_return(dict(command, stop_readback=0), status, enqueue)
    status['conveyor']['outputs'][DO_BACKWARD] = True
    with pytest.raises(plc_link.ApiError):
        link.request_return(command, status, enqueue)
    enqueue.assert_not_called()
    status['conveyor']['outputs'][DO_BACKWARD] = False
    assert link.request_return(command, status, enqueue)['job']['phase'] == 'RETURNING'
    assert link.request_return(command, status, enqueue)['job']['phase'] == 'RETURNING'
    enqueue.assert_called_once_with('dock')
    link.bridge = None
    assert link.vehicle_locked()
    link.reconcile_mission({'id': 'dock', 'state': 'SUCCEEDED', 'phase': 'AT_DOCK',
                            'stop_confirmed': True}, status)
    assert link.view()['job']['phase'] == 'AWAITING_RESET'
    assert not link.vehicle_locked()
    assert link.locked()
    status.update(state='DOCKED', mission_id=None)
    link.bridge = {'at': time.monotonic(), 'worker': 'worker', 'plc_online': True}
    with pytest.raises(plc_link.ApiError):
        link.confirm_reset(dict(command, registers=[1, 0]), status)
    link._set(sensor_cycle=True, second_goal='n4')
    with pytest.raises(plc_link.ApiError):
        link.confirm_reset(dict(command, registers=[0, 0]), status)
    with pytest.raises(plc_link.ApiError):
        link.confirm_reset(dict(command, registers=[0, 0], second_registers=[1]), status)
    result = link.confirm_reset(dict(command, registers=[0, 0], second_registers=[0]), status)
    assert result['job']['phase'] == 'COMPLETED'
    assert not link.locked()


def test_recheck_proof_must_match_faulted_vehicle_task(monkeypatch):
    monkeypatch.setattr(plc_link, '_status_age', lambda status: 0)
    link = plc_link.PlcLink()
    link._set(phase='STOP_UNCONFIRMED', mission_id='dock', kind='NAV_DOCK')
    mission = {'id': 'dock', 'state': 'FAILED', 'reason_code': 'STOP_NOT_CONFIRMED'}
    outputs = {DO_BACKWARD: False, DO_FORWARD: False}
    status = {'state': 'IDLE', 'base_fresh': True, 'stop_rechecked_mission': 'previous',
              'conveyor': {'available': True, 'outputs': outputs}}
    link.reconcile_mission(mission, status)
    assert link.vehicle_locked()
    status['stop_rechecked_mission'] = 'dock'
    outputs[DO_FORWARD] = True
    link.reconcile_mission(mission, status)
    assert link.vehicle_locked()
    outputs[DO_FORWARD] = False
    link.reconcile_mission(mission, status)
    assert link.locked() and not link.vehicle_locked()


def test_restart_releases_vehicle_after_outputs_are_off(monkeypatch):
    monkeypatch.setattr(plc_link, '_status_age', lambda status: 0)
    link = plc_link.PlcLink()
    link._set(phase='STOP_UNCONFIRMED', mission_id='dock', kind='NAV_DOCK')
    mission = {'id': 'dock', 'state': 'FAILED', 'reason_code': 'PROCESS_RESTARTED'}
    status = {'state': 'IDLE', 'base_fresh': True, 'conveyor': {'available': True, 'outputs': {
        DO_BACKWARD: False, DO_FORWARD: False,
    }}}
    link.reconcile_mission(mission, status)
    assert link.locked()
    assert not link.vehicle_locked()
