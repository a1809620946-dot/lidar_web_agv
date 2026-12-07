"""Web endpoints for the dock conveyor task editor and short manual pulses.

Every action goes through the real ``CommandBus``: the HTTP layer validates the
request shape, serializes a manual pulse into the bounded bus payload and
returns the operation id.  The *verdict* (started / rejected / failed) comes
back through the status snapshot, never from the ``202`` itself.
"""

import json

from aiohttp import web

from simple_follower_ros2.conveyor_manual import manual_payload
from simple_follower_ros2.conveyor_tasks import validate_conveyor_task

#: Save is refused for the same states the page refuses to enable it in, so a
#: direct PUT cannot queue a change the running mission would not use anyway.
SAVE_ALLOWED_STATES = ('IDLE', 'DOCKED')


def _save_blocked_reason(status):
    state = str(status.get('state') or '')
    conveyor = status.get('conveyor') or {}
    task = conveyor.get('task') or {}
    if task.get('active'):
        return '传送带任务运行中，禁止修改配置'
    if status.get('estop_active'):
        return '急停锁定中，禁止修改传送带任务配置'
    if status.get('teleop_claimed'):
        return '手动驾驶占用控制权，禁止修改传送带任务配置'
    if state not in SAVE_ALLOWED_STATES:
        return f'控制器状态为 {state or "未知"}，运行中禁止修改传送带任务配置'
    return ''


def register_conveyor_api(app, shared_status, store, require, submit, accepted,
                          allow_belt=None, handoff_id=None):
    async def task_config(_request):
        try:
            config = store.load()
        except (OSError, ValueError, TypeError) as error:
            return web.json_response(
                {'ok': False, 'message': f'任务配置读取失败：{error}'}, status=500)
        status = shared_status.get()
        return web.json_response({
            'ok': True, 'config': config,
            'conveyor': status.get('conveyor') or {'available': False},
        })

    async def save_task(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        try:
            payload = await request.json()
        except (ValueError, TypeError) as error:
            return web.json_response(
                {'ok': False, 'message': f'请求体不是有效的 JSON：{error}'},
                status=400)
        reason = _save_blocked_reason(shared_status.get())
        if reason:
            return web.json_response({'ok': False, 'message': reason}, status=409)
        try:
            config = store.save(payload)
        except (ValueError, TypeError) as error:
            return web.json_response({'ok': False, 'message': str(error)}, status=400)
        except OSError as error:
            return web.json_response(
                {'ok': False, 'message': f'保存失败：{error}'}, status=500)
        return web.json_response({'ok': True, 'config': config})

    async def manual(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        try:
            body = await request.json()
        except (ValueError, TypeError) as error:
            return web.json_response(
                {'ok': False, 'message': f'请求体不是有效的 JSON：{error}'},
                status=400)
        if not isinstance(body, dict):
            return web.json_response(
                {'ok': False, 'message': '请求体必须是对象'}, status=400)
        action = body.get('action')
        seconds = body.get('seconds')
        if action == 'stop':
            # Safety action: always accepted, even when the status snapshot
            # currently claims the GPIO is unavailable.  A stale snapshot must
            # not be able to block an operator's stop; the control thread
            # records the real verdict against the operation id.
            command = submit('conveyor_stop')
            if isinstance(command, web.Response):
                return command
            return accepted(command, conveyor_action='stop')
        if action not in ('forward', 'backward'):
            return web.json_response(
                {'ok': False,
                 'message': '动作只能是 forward、backward 或 stop'}, status=400)
        status = shared_status.get()
        if allow_belt is not None and not allow_belt(body, status):
            return web.json_response({'ok': False, 'message': 'PLC 联动占用传送带'},
                                     status=409)
        conveyor = status.get('conveyor') or {}
        if not conveyor.get('available'):
            return web.json_response(
                {'ok': False,
                 'message': conveyor.get('reason') or '传送带 GPIO 不可用'},
                status=503)
        try:
            value = manual_payload(
                action, None if seconds is None else seconds)
        except ValueError as error:
            return web.json_response(
                {'ok': False, 'message': str(error)}, status=400)
        if handoff_id is not None and body.get('mission_id') and body['mission_id'] == handoff_id():
            command = submit('plc_handoff_belt', json.dumps(
                {'pulse': value, 'mission_id': body['mission_id']}))
        else:
            command = submit('conveyor_manual', value)
        if isinstance(command, web.Response):
            return command
        return accepted(command, conveyor_action=action)

    async def lamp_test(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        try:
            body = await request.json()
        except ValueError:
            body = None
        color = body.get('color') if isinstance(body, dict) else None
        if color not in ('green', 'red'):
            return web.json_response({'message': '请选择红灯或绿灯'}, status=400)
        conveyor = shared_status.get().get('conveyor') or {}
        if not conveyor.get('lamp_test_available'):
            return web.json_response(
                {'message': '仅在车辆空闲且任务灯未占用时可测试'}, status=409)
        command = submit('conveyor_lamp_test', color)
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    app.router.add_post('/api/v1/conveyor/lamp-test', lamp_test)
    app.router.add_get('/api/v1/conveyor/task', task_config)
    app.router.add_put('/api/v1/conveyor/task', save_task)
    app.router.add_post('/api/v1/conveyor/manual', manual)
