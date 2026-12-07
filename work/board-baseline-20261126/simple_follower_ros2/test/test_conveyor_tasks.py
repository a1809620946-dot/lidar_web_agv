import json
import os
import tempfile
from pathlib import Path

import pytest

from simple_follower_ros2.conveyor_control import WorkPermit
from simple_follower_ros2.conveyor_tasks import (
    ConveyorTaskRunner,
    ConveyorTaskStore,
    validate_conveyor_task,
)


class Clock:
    now = 0.0

    def __call__(self):
        return self.now


class Outputs:
    def __init__(self):
        self.events = []
        self.blocked = False

    def enforce_permission(self):
        if self.blocked:
            raise RuntimeError('stationary gate lost')

    def conveyor_forward(self):
        self.events.append('forward')

    def conveyor_backward(self):
        self.events.append('backward')

    def conveyor_stop(self):
        self.events.append('stop')


def test_task_validation_rejects_unknown_units_and_bounds():
    assert validate_conveyor_task({'steps': [
        {'action': 'backward', 'value': 3},
        {'action': 'stop', 'value': 3},
        {'action': 'forward', 'value': 3},
    ]})['steps'][0] == {
        'action': 'backward', 'unit': 'seconds', 'value': 3.0}
    for payload in (
        {'steps': [{'action': 'forward', 'unit': 'degrees', 'value': 90}]},
        {'steps': [{'action': 'forward', 'value': 0}]},
        {'steps': [{'action': 'pause', 'value': 1}]},
    ):
        with pytest.raises(ValueError):
            validate_conveyor_task(payload)


def test_store_writes_validated_atomic_json():
    with tempfile.TemporaryDirectory(dir=Path.cwd()) as directory:
        path = Path(directory) / 'task.json'
        store = ConveyorTaskStore(path)
        config = store.save({'steps': [{'action': 'stop', 'value': 2}]})
        assert store.load() == config
        assert json.loads(path.read_text()) == config


def test_runner_executes_order_and_waits_for_each_duration():
    clock, outputs = Clock(), Outputs()
    permit = WorkPermit(ttl_s=20, clock=clock)
    runner = ConveyorTaskRunner(outputs, permit, clock)
    task = {'steps': [
        {'action': 'backward', 'value': 3},
        {'action': 'stop', 'value': 3},
        {'action': 'forward', 'value': 3},
    ]}
    assert runner.start(task, 'mission-1')
    assert runner.tick() == 'running'
    assert outputs.events == ['backward']
    clock.now = 2.99
    assert runner.tick() == 'running'
    assert outputs.events == ['backward']
    clock.now = 3.0
    assert runner.tick() == 'running'
    clock.now = 6.0
    assert runner.tick() == 'running'
    clock.now = 9.0
    assert runner.tick() == 'done'
    assert outputs.events == ['backward', 'stop', 'forward', 'stop']
    assert not runner.active
    assert not permit.check()[0]


def test_gate_loss_fails_closed_and_refuses_return_completion():
    clock, outputs = Clock(), Outputs()
    permit = WorkPermit(ttl_s=20, clock=clock)
    runner = ConveyorTaskRunner(outputs, permit, clock)
    runner.start({'steps': [{'action': 'backward', 'value': 3}]}, 'mission-2')
    assert runner.tick() == 'running'
    outputs.blocked = True
    clock.now = 0.1
    assert runner.tick() == 'failed'
    assert outputs.events == ['backward', 'stop']
    assert 'stationary gate lost' in runner.error
    assert not runner.active


def test_cancel_stops_outputs_and_revokes_permit():
    clock, outputs = Clock(), Outputs()
    permit = WorkPermit(ttl_s=20, clock=clock)
    runner = ConveyorTaskRunner(outputs, permit, clock)
    runner.start({'steps': [{'action': 'forward', 'value': 4}]}, 'mission-3')
    runner.tick()
    runner.cancel('operator cancel')
    assert outputs.events == ['forward', 'stop']
    assert not runner.active
    assert not permit.check()[0]
