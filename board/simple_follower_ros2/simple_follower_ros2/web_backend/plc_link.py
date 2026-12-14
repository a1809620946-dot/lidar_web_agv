"""One PLC handoff slot, owned by the PC bridge that was online at creation."""

import json
import os
import time

from simple_follower_ros2.conveyor_control import DO_BACKWARD, DO_FORWARD
from simple_follower_ros2.web_backend.site_service import (
    ApiError, STATUS_MAX_AGE_SECONDS, _status_age,
)


WAITING = {'QUEUEING', 'WAITING_ARRIVAL', 'WAITING_STATION'}
MOVING = {'STARTING_AGV', 'PLC_START_ACKED', 'TRANSFERRING', 'RETURNING', 'STOPPING'}
LOCKED = WAITING | MOVING | {'AWAITING_LOAD', 'STOP_UNCONFIRMED', 'AWAITING_RESET'}
TRANSITIONS = {
    'WAITING_ARRIVAL': {'WAITING_STATION', 'FAILED'},
    'WAITING_STATION': {'WAITING_STATION', 'STARTING_AGV', 'FAILED'},
    'STARTING_AGV': {'PLC_START_ACKED', 'FAILED', 'STOP_UNCONFIRMED'},
    'PLC_START_ACKED': {'TRANSFERRING', 'FAILED', 'STOP_UNCONFIRMED'},
    'TRANSFERRING': {'AWAITING_LOAD', 'FAILED', 'STOP_UNCONFIRMED'},
    'STOP_UNCONFIRMED': {'FAILED'},
}
BRIDGE_TTL = 10.0
BRIDGE_PROTOCOL = 7


def stationary(status, mission=None, handoff_id=None):
    return not stationary_blocker(status, mission, handoff_id)


def stationary_blocker(status, mission=None, handoff_id=None):
    age = _status_age(status)
    conveyor = status.get('conveyor') or {}
    parked = (status.get('state') == 'DOCKED' and not status.get('mission_id')
              if handoff_id is None else
              status.get('state') == 'CONVEYOR_TASK'
              and status.get('mission_id') == handoff_id
              and conveyor.get('plc_handoff') == handoff_id)
    if age is None or age > STATUS_MAX_AGE_SECONDS:
        return 'AGV 状态更新超时'
    if status.get('mode') != 'TOPOLOGY':
        return 'AGV 已退出拓扑模式'
    if status.get('estop_active') or status.get('teleop_claimed'):
        return 'AGV 急停或手动驾驶已介入'
    if not parked or status.get('route_active') or (status.get('docking') or {}).get('active'):
        return f"本任务未处于停车交接状态（{status.get('state')}）"
    if not status.get('base_fresh'):
        return '底盘里程计反馈已过期'
    if not status.get('pose_confirmed') or not status.get('tf_fresh'):
        return 'AGV 定位未确认或定位反馈已过期'
    if mission is not None and (
            status.get('active_map_id'), status.get('active_map_revision')) != (
            mission.get('map_id'), mission.get('map_revision')):
        return 'AGV 活动地图与任务地图不一致'
    return ''


def start_blocker(status, mission=None, handoff_id=None):
    reason = stationary_blocker(status, mission, handoff_id)
    if reason:
        return reason
    conveyor = status.get('conveyor') or {}
    if not conveyor.get('available'):
        return conveyor.get('reason') or 'AGV 传送带不可用'
    if conveyor.get('interlock'):
        return f"AGV 传送带互锁未就绪（{conveyor['interlock']}）"
    if not belt_off(status):
        return 'AGV 传送带输出或操作尚未确认停止'
    return ''


def belt_off(status):
    age = _status_age(status)
    conveyor = status.get('conveyor') or {}
    outputs = conveyor.get('outputs') or {}
    return (age is not None and age <= STATUS_MAX_AGE_SECONDS
            and conveyor.get('available') and not conveyor.get('manual_active')
            and not (conveyor.get('task') or {}).get('active')
            and outputs.get(DO_BACKWARD) is False and outputs.get(DO_FORWARD) is False)


class PlcLink:
    def __init__(self, path=None, abort=None):
        self.path = path
        self.abort = abort
        self.bridge = None
        self.job = None
        self.deadline = 0.0
        if path is not None and path.exists():
            self.job = json.loads(path.read_text(encoding='utf-8'))
            phase = self.job['phase']
            if phase in MOVING | {'AWAITING_LOAD'}:
                self._set(phase='STOP_UNCONFIRMED', message='板卡重启，请确认两端已停止')
            elif phase in WAITING:
                self._set(phase='FAILED', message='板卡重启，交接已结束')

    def _set(self, **fields):
        job = {**(self.job or {}), **fields}
        if self.path is not None:
            temporary = self.path.with_suffix('.tmp')
            with temporary.open('w', encoding='utf-8') as stream:
                json.dump(job, stream, ensure_ascii=False)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(self.path)
        self.job = job
        if (self.abort and job.get('kind') == 'NAV_DOCK' and job.get('mission_id')
                and fields.get('phase') in ('FAILED', 'CANCELED', 'STOP_UNCONFIRMED')):
            self.abort(job['mission_id'])

    def handoff_id(self):
        if self.job and self.job.get('kind') == 'NAV_DOCK':
            return self.job['mission_id']
        return None

    def online(self):
        return self.bridge is not None and time.monotonic() - self.bridge['at'] < BRIDGE_TTL

    def expire(self):
        if self.job is None:
            return
        phase = self.job['phase']
        if phase in ('AWAITING_LOAD', 'RETURNING') and self.job.get('sensor_cycle'):
            if not self.online() or self.bridge['worker'] != self.job['worker']:
                self._set(phase='STOP_UNCONFIRMED', message='两站任务中 PC 中转心跳中断，请确认停机')
            return
        if phase not in (WAITING | MOVING) - {'RETURNING'}:
            return
        worker_online = self.online() and self.bridge['worker'] == self.job['worker']
        if worker_online and time.monotonic() < self.deadline:
            return
        if phase in MOVING:
            self._set(phase='STOP_UNCONFIRMED', message='交接中通信中断，请确认两端已停止')
        elif phase != 'QUEUEING':
            self._set(phase='FAILED', message='等待到站或驻留超时' if worker_online
                      else 'PC 中转心跳中断，联动已终止')

    def locked(self):
        self.expire()
        return self.job is not None and self.job['phase'] in LOCKED

    def vehicle_locked(self):
        return (self.locked() and self.job['phase'] != 'AWAITING_RESET'
                and not self.job.get('vehicle_released'))

    def reconcile_mission(self, mission, status):
        job = self.job
        if (not job or job['mission_id'] != mission.get('id') or not self.vehicle_locked()
                or mission.get('state') not in ('SUCCEEDED', 'CANCELED', 'FAILED')):
            return
        if job['phase'] == 'RETURNING' and mission.get('stop_confirmed') in (1, True):
            if mission['state'] == 'SUCCEEDED' and mission.get('phase') == 'AT_DOCK':
                self._set(phase='AWAITING_RESET', message='AGV 已倒车返回码头并停稳，等待寄存器清零')
            elif mission['state'] in ('CANCELED', 'FAILED'):
                self._set(phase=mission['state'], message='返航已停止，请查看任务结果')
            return
        if mission['state'] == 'SUCCEEDED':
            return
        rechecked = (mission.get('reason_code') == 'STOP_NOT_CONFIRMED'
                     and job['mission_id'] and status.get('stop_rechecked_mission') == job['mission_id'])
        if job['phase'] in WAITING:
            self._set(phase='CANCELED', cancel=True, message='车辆任务已结束，取消 PLC 联动')
        elif ((mission.get('stop_confirmed') in (1, True)
               or ((mission.get('reason_code') == 'PROCESS_RESTARTED' or rechecked)
                   and status.get('state') in ('IDLE', 'DOCKED')
                   and not status.get('estop_active') and not status.get('teleop_claimed')
                   and status.get('base_fresh') and not status.get('mission_id')
                   and not status.get('route_active')))
              and belt_off(status)
              and (status.get('conveyor') or {}).get('plc_handoff') != job['mission_id']):
            self._set(phase='STOP_UNCONFIRMED', cancel=True, vehicle_released=True,
                      message='车辆任务已结束，车载带已停，等待现场确认站台已停止')

    def view(self):
        self.expire()
        bridge = self.bridge or {}
        return {
            'online': self.online(),
            'vehicle_locked': self.vehicle_locked(),
            'protocol': BRIDGE_PROTOCOL,
            'dock_supported': True,
            'return_supported': True,
            'sensor_cycle_supported': True,
            'station': {key: bridge.get(key) for key in (
                'plc_online', 'start', 'stop', 'sensor', 'sensor_ready')},
            'job': (None if self.job is None else {
                key: value for key, value in self.job.items()
                if key not in ('worker', 'request_id')}),
        }

    def heartbeat(self, body, status):
        if body.get('protocol') != BRIDGE_PROTOCOL:
            raise ApiError('请使用新版 PC 联调台重新启动桥接', 409, 'PLC_WORKER_VERSION')
        worker = body.get('worker')
        if not isinstance(worker, str) or not 16 <= len(worker) <= 64:
            raise ApiError('无效的 PC 中转编号', 400)
        self.expire()
        if self.online() and self.bridge['worker'] != worker:
            raise ApiError('已有 PC 中转在线', 409, 'PLC_WORKER_BUSY')
        self.bridge = {
            'worker': worker, 'at': time.monotonic(),
            'plc_online': body.get('plc_online') is True,
            'start': self._register(body.get('start')),
            'stop': self._register(body.get('stop')),
            'sensor': body.get('sensor') is True,
            'sensor_ready': body.get('sensor_ready') is True,
            'second_plc_online': body.get('second_plc_online') is True,
        }
        view = self.view()
        view['stationary'] = stationary(status, handoff_id=self.handoff_id())
        view['start_blocker'] = start_blocker(status, handoff_id=self.handoff_id())
        view['agv'] = {key: status.get(key) for key in ('state', 'mode', 'mission_id',
                                                       'pose_confirmed', 'estop_active')}
        view['agv']['belt_available'] = (status.get('conveyor') or {}).get('available')
        view['agv']['plc_sensor_phase'] = (status.get('conveyor') or {}).get('plc_sensor_phase')
        view['agv']['plc_second_pick_ready'] = self.second_pick_ready(status)
        if (self.job and self.job['phase'] == 'AWAITING_RESET'
                and self.job['worker'] != worker):
            self._set(worker=worker)
        if self.job and self.job['worker'] != worker:
            view['job'] = None
        return view

    def disconnect(self, body):
        if self.bridge and body.get('worker') == self.bridge['worker']:
            self.bridge = None
        return self.view()

    def request_return(self, body, status, enqueue):
        job = self._owned(body)
        if job['phase'] in ('RETURNING', 'AWAITING_RESET', 'COMPLETED'):
            return self.view()
        if (job['phase'] != 'AWAITING_LOAD' or job['cancel'] or self.handoff_id() is None
                or not job['belt_requested'] or not self.online()
                or self.bridge['worker'] != job['worker']
                or not self.bridge['plc_online'] or self.bridge['stop'] != 1
                or type(body.get('stop_readback')) is not int or body['stop_readback'] != 1
                or not stationary(status, handoff_id=job['mission_id']) or not belt_off(status)):
            raise ApiError('返航需要当前任务停车、车载带关闭和 40003 写入回读为 1',
                           409, 'PLC_NOT_READY')
        enqueue(job['mission_id'])
        self._set(phase='RETURNING', message=(
            '首站停机已确认，倒回交接点后继续第二站'
            if job.get('second_goal') else '40003 写入并回读为 1，已提交倒车返航'))
        return self.view()

    def second_pick_ready(self, status):
        job = self.job
        conveyor = status.get('conveyor') or {}
        return bool(job and job.get('second_goal') and job.get('sensor_cycle')
                    and job['phase'] == 'RETURNING' and not job['cancel']
                    and conveyor.get('plc_second_pick_ready') is True
                    and not start_blocker(status, handoff_id=job['mission_id']))

    def second_pick(self, body, status, enqueue):
        job = self._owned(body)
        if (not job.get('second_goal') or not job.get('sensor_cycle')
                or job['phase'] != 'RETURNING' or job['cancel']
                or not self.online() or self.bridge['worker'] != job['worker']):
            raise ApiError('二站抓取任务已变更', 409, 'PLC_LINK_CHANGED')
        if job.get('second_pick') == 'ACKED':
            return self.view()
        if body.get('acknowledged') is True:
            if (job.get('second_pick') != 'REQUESTED'
                    or not stationary(status, handoff_id=job['mission_id'])
                    or not belt_off(status)
                    or (status.get('conveyor') or {}).get('plc_sensor_phase')
                    != 'WAITING_SECOND_STATION_WORK'):
                raise ApiError('车辆未处于二站停车交接状态', 409, 'PLC_NOT_READY')
            enqueue(job['mission_id'])
            self._set(second_pick='ACKED', message='二站抓取写入已应答，等待 DI5 清空后倒车')
        else:
            if not self.bridge.get('second_plc_online') or not self.second_pick_ready(status):
                raise ApiError('二站 PLC、停稳延时或前置工件未就绪', 409, 'PLC_NOT_READY')
            self._set(second_pick='REQUESTED', message='二站已停带，正在写入机械臂抓取信号')
        return self.view()

    def second_pick_failed(self, body):
        job = self._owned(body)
        if (job['phase'] == 'RETURNING' and job.get('second_pick') == 'REQUESTED'):
            detail = str(body.get('message') or '')[:150]
            self._set(phase='STOP_UNCONFIRMED', message=f'二站抓取写入未确认：{detail}')
        return self.view()

    def confirm_reset(self, body, status):
        job = self._owned(body)
        if job['phase'] == 'COMPLETED':
            return self.view()
        values = body.get('registers')
        second = body.get('second_registers')
        needs_second = bool(job.get('sensor_cycle') and job.get('second_goal'))
        if (job['phase'] != 'AWAITING_RESET' or not belt_off(status)
                or status.get('state') not in ('IDLE', 'DOCKED') or status.get('mission_id')
                or not self.online() or self.bridge['worker'] != job['worker']
                or not self.bridge['plc_online']
                or not self._zero_readback(values, 2)
                or (needs_second and not self._zero_readback(second, 1))):
            raise ApiError('尚未确认回码头停稳或联动控制寄存器回读为 0', 409, 'PLC_RESET_NOT_READY')
        station = '首站地址 1、2 和二站地址 0' if needs_second else '首站地址 1、2'
        first_address_0 = self._register(body.get('first_address_0'))
        detail = f'。首站地址 0 回读为 {first_address_0}' if first_address_0 is not None else ''
        self._set(phase='COMPLETED', message=f'AGV 已回码头停稳，{station}已清零并回读确认{detail}')
        return self.view()

    @staticmethod
    def _zero_readback(values, count):
        return (isinstance(values, list) and len(values) == count
                and all(type(value) is int and value == 0 for value in values))

    @staticmethod
    def _register(value):
        return value if type(value) is int and 0 <= value <= 65535 else None

    def reserve(self, request_id, goal, seconds, *, sensor_cycle=False):
        if self.locked():
            raise ApiError('PLC 交接进行中或正在等待停机确认', 409, 'PLC_LINK_BUSY')
        if not self.online() or not self.bridge['plc_online']:
            raise ApiError('请先启动 PC 中转并确认站台 PLC 已连接', 409, 'PLC_OFFLINE')
        self.deadline = time.monotonic() + 300.0
        self._set(**dict(
            request_id=request_id, goal=goal, seconds=seconds, mission_id=None,
            kind=None, sensor_cycle=sensor_cycle,
            worker=self.bridge['worker'], sensor=self.bridge['sensor'],
            cancel=False, belt_requested=False, vehicle_released=False,
            second_pick=None, second_goal=None,
            phase='QUEUEING', message='正在创建导航任务'))

    def finish_queue(self, mission=None):
        if mission is None:
            self._set(phase='FAILED', message='导航任务未创建')
        else:
            legs = (mission.get('dock_snapshot') or {}).get('legs') or []
            first = legs[0]['dock']['node_id'] if legs else mission['goal_node']
            self._set(mission_id=mission['id'], goal=first,
                      second_goal=mission['goal_node'] if legs else None,
                      kind=mission.get('kind', 'NAV_ONLY'),
                      phase='WAITING_ARRIVAL', message='等待本任务到站并确认停稳')

    def _owned(self, body):
        self.expire()
        if (not self.job or not self.job['mission_id']
                or body.get('mission_id') != self.job['mission_id']
                or body.get('worker') != self.job['worker']):
            raise ApiError('PLC 联动任务或 PC 中转已变更', 409, 'PLC_LINK_CHANGED')
        return self.job

    def progress(self, body, status, mission=None):
        job = self._owned(body)
        previous, phase = job['phase'], body.get('phase')
        if not isinstance(phase, str) or phase not in TRANSITIONS.get(previous, set()):
            raise ApiError('PLC 联动阶段已变更', 409, 'PLC_LINK_CHANGED')
        if phase == 'STARTING_AGV':
            bridge = self.bridge or {}
            dock = job.get('kind') == 'NAV_DOCK'
            at_goal = ((mission.get('route') or {}).get('plc_handoff') is True
                       and mission.get('state') == 'RUNNING' and mission.get('phase') == 'PLC_HANDOFF'
                       if dock and mission else
                       mission and mission.get('state') == 'SUCCEEDED'
                       and mission.get('phase') == 'ARRIVED'
                       and mission.get('stop_confirmed') in (1, True))
            if (not at_goal or mission.get('kind') != job.get('kind', 'NAV_ONLY')
                    or mission.get('goal_node') != (job.get('second_goal') or job['goal'])):
                raise ApiError('本任务未确认到站停稳', 409, 'PLC_NOT_READY')
            reason = start_blocker(status, mission, self.handoff_id())
            if reason:
                raise ApiError(reason, 409, 'PLC_NOT_READY')
            if job.get('sensor_cycle') and (status.get('conveyor') or {}).get('plc_sensor_ready') is not True:
                raise ApiError('DI5、DI6 尚未就绪或车载带后置已有工件', 409, 'PLC_NOT_READY')
            if (not self.online() or not bridge.get('plc_online')
                    or (job['sensor'] and not bridge.get('sensor_ready'))):
                raise ApiError('PLC 或驻留信号尚未就绪', 409, 'PLC_NOT_READY')
            self.deadline = time.monotonic() + (50.0 if job.get('sensor_cycle') else job['seconds'] + 20.0)
        if phase == 'TRANSFERRING':
            conveyor = status.get('conveyor') or {}
            outputs = conveyor.get('outputs') or {}
            running = (
                conveyor.get('plc_sensor_phase') in ('REVERSE_TO_FRONT', 'FRONT_PAUSE',
                                                    'REVERSE_TO_REAR', 'LOADED')
                if job.get('sensor_cycle') else
                conveyor.get('manual_active') and outputs.get(DO_BACKWARD) is True)
            if (not job['belt_requested'] or not stationary(status, handoff_id=self.handoff_id())
                    or not running or conveyor.get('interlock')
                    or outputs.get(DO_FORWARD) is not False):
                raise ApiError('未确认车载传送带反转', 409, 'PLC_BELT_NOT_RUNNING')
        if phase == 'AWAITING_LOAD' and (not job['belt_requested'] or not belt_off(status)
                                         or (job.get('sensor_cycle') and
                                             (status.get('conveyor') or {}).get('plc_sensor_phase') != 'LOADED')
                                         or not stationary(status, handoff_id=self.handoff_id())):
            raise ApiError('车载带停止或停靠状态未确认', 409, 'PLC_LINK_CHANGED')
        if phase == 'FAILED' and previous in MOVING | {'STOP_UNCONFIRMED'}:
            if body.get('stopped') is not True or not belt_off(status):
                phase = 'STOP_UNCONFIRMED'
        if job['cancel'] and phase in (
                'STARTING_AGV', 'PLC_START_ACKED', 'TRANSFERRING', 'AWAITING_LOAD'):
            raise ApiError('操作员已取消 PLC 联动', 409, 'PLC_LINK_CHANGED')
        if job['cancel'] and phase in ('FAILED', 'COMPLETED'):
            phase = 'CANCELED'
        message = str(body.get('message') or '')[:250]
        if phase != previous or message != job['message']:
            self._set(phase=phase, message=message)
        return self.view()

    def operator(self, action, mission_id, status):
        self.expire()
        job = self.job
        if not job or not job['mission_id'] or mission_id != job['mission_id']:
            raise ApiError('PLC 联动任务已变更', 409, 'PLC_LINK_CHANGED')
        phase = job['phase']
        if action == 'cancel' and phase in WAITING:
            self._set(phase='CANCELED', cancel=True, message='已取消送料')
        elif action == 'cancel' and phase in MOVING - {'RETURNING'}:
            self._set(cancel=True, message='已请求停止并退出交接')
        elif action == 'cancel' and phase == 'AWAITING_LOAD':
            self._set(phase='STOP_UNCONFIRMED', cancel=True,
                      message='已取消 PLC 联动，等待现场确认站台已停止')
        elif action == 'confirm-stop' and phase == 'STOP_UNCONFIRMED' and belt_off(status):
            self._set(phase='FAILED', message='操作员已确认站台停止，AGV 输出已关闭')
        else:
            raise ApiError('当前阶段无法执行该操作', 409, 'PLC_LINK_CHANGED')
        return self.view()

    def allow_belt(self, body, status):
        if not self.vehicle_locked():
            return 'worker' not in body and 'mission_id' not in body
        authorized = (
            self.job['phase'] == 'PLC_START_ACKED' and not self.job['cancel']
            and not self.job['belt_requested'] and body.get('action') == 'backward'
            and body.get('worker') == self.job['worker']
            and body.get('mission_id') == self.job['mission_id']
            and body.get('seconds') == self.job['seconds']
            and not start_blocker(status, handoff_id=self.handoff_id()))
        if authorized:
            self._set(belt_requested=True)
        return authorized
