"""Validated, non-blocking conveyor task sequences for dock missions."""

from __future__ import annotations

import json
import math
import os
import tempfile
import time
from pathlib import Path


TASK_SCHEMA = 's100.conveyor-task/1'
TASK_ACTIONS = frozenset(('forward', 'backward', 'stop'))
MAX_STEPS = 20
MAX_STEP_SECONDS = 60.0
MAX_TOTAL_SECONDS = 600.0


def validate_conveyor_task(payload):
    if not isinstance(payload, dict):
        raise ValueError('传送带任务必须是对象')
    steps = payload.get('steps')
    if not isinstance(steps, list) or len(steps) > MAX_STEPS:
        raise ValueError(f'步骤数量必须是 0..{MAX_STEPS}')
    normalized = []
    total = 0.0
    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            raise ValueError(f'第 {index + 1} 步格式无效')
        action = step.get('action')
        unit = step.get('unit', 'seconds')
        value = step.get('value')
        if action not in TASK_ACTIONS:
            raise ValueError(f'第 {index + 1} 步动作必须是正转、反转或停止')
        if unit != 'seconds':
            raise ValueError('当前板卡没有传送带角度反馈，只支持秒数')
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                or not 0.1 <= float(value) <= MAX_STEP_SECONDS):
            raise ValueError(f'第 {index + 1} 步秒数必须在 0.1..{MAX_STEP_SECONDS:g}')
        seconds = float(value)
        total += seconds
        normalized.append({'action': action, 'unit': 'seconds',
                           'value': round(seconds, 3)})
    if total > MAX_TOTAL_SECONDS:
        raise ValueError(f'任务总时长不能超过 {MAX_TOTAL_SECONDS:g} 秒')
    return {'schema': TASK_SCHEMA, 'steps': normalized}


class ConveyorTaskStore:
    def __init__(self, path=None):
        self.path = Path(path or os.environ.get(
            'STATION_CONVEYOR_TASK_FILE',
            os.path.expanduser('~/.ros/s100_conveyor_task.json')))

    def load(self):
        try:
            return validate_conveyor_task(json.loads(
                self.path.read_text(encoding='utf-8')))
        except FileNotFoundError:
            return {'schema': TASK_SCHEMA, 'steps': []}

    def save(self, payload):
        config = validate_conveyor_task(payload)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, temporary = tempfile.mkstemp(
            prefix=self.path.name + '.', dir=str(self.path.parent))
        try:
            with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
                json.dump(config, stream, ensure_ascii=False, indent=2)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            try:
                os.unlink(temporary)
            except FileNotFoundError:
                pass
        return config


class ConveyorTaskRunner:
    """Tick-driven runner; every direction change goes through interlocks."""

    def __init__(self, outputs, work_permit, clock=time.monotonic):
        self.outputs = outputs
        self.work_permit = work_permit
        self.clock = clock
        self.steps = ()
        self.index = 0
        self.deadline = None
        self.mission_id = None
        self.active = False
        self.error = ''

    def start(self, payload, mission_id):
        if self.active:
            raise RuntimeError('传送带任务正在执行')
        config = validate_conveyor_task(payload)
        if not config['steps']:
            return False
        if not self.work_permit.grant(str(mission_id), 'docking_completed'):
            raise RuntimeError('无法获得本次精停任务的传送带许可')
        self.steps = tuple(config['steps'])
        self.index = 0
        self.deadline = self.clock()
        self.mission_id = str(mission_id)
        self.active = True
        self.error = ''
        return True

    def tick(self):
        if not self.active:
            return 'idle'
        try:
            granted, reason = self.work_permit.check(self.mission_id)
            if not granted:
                raise RuntimeError(reason or '传送带许可失效')
            self.outputs.enforce_permission()
            now = self.clock()
            if now < self.deadline:
                return 'running'
            while self.index < len(self.steps):
                step = self.steps[self.index]
                self.index += 1
                self.deadline = now + step['value']
                if step['action'] == 'forward':
                    self.outputs.conveyor_forward()
                elif step['action'] == 'backward':
                    self.outputs.conveyor_backward()
                else:
                    self.outputs.conveyor_stop()
                return 'running'
            return 'done' if self.finish() else 'failed'
        except Exception as error:
            self.error = str(error)
            self.finish()
            return 'failed'

    def finish(self):
        try:
            self.outputs.conveyor_stop()
        except Exception as error:
            self.error = self.error or f'停止输出失败：{error}'
        finally:
            self.work_permit.revoke('传送带任务结束')
            self.active = False
            self.deadline = None
            self.mission_id = None
        return not self.error

    def cancel(self, reason='任务取消'):
        if self.active:
            self.error = str(reason)
            self.finish()

    def snapshot(self):
        return {
            'active': self.active,
            'index': self.index,
            'count': len(self.steps),
            'mission_id': self.mission_id,
            'error': self.error,
            'remaining_s': (None if not self.active or self.deadline is None
                            else max(0.0, round(self.deadline - self.clock(), 3))),
        }
