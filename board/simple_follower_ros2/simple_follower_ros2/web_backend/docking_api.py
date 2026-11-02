"""Workbench commissioning endpoints; mutations go through the ROS command bus."""

import json
import time
import uuid

from aiohttp import web

from simple_follower_ros2.docking_debug import FIELDS, validate_config


def register_docking_api(app, shared_status, settings, preview, require,
                         submit, accepted, fine_docking):
    def error(message, status=409):
        return web.json_response({'ok': False, 'message': message}, status=status)

    def idle():
        status = shared_status.get()
        return (status.get('state') in ('IDLE', 'DOCKED')
                and not status.get('teleop_claimed')
                and not status.get('estop_active'))

    async def get_config(request):
        blocked = require(request, 'viewer')
        if blocked is not None:
            return blocked
        if settings is None:
            return error('精停调试未配置', 503)
        status = shared_status.get()
        runtime = status.get('docking')
        runtime_age = time.time() - (runtime or {}).get('updated_at', 0)
        return web.json_response({**settings.snapshot(), 'fields': {
            key: {'default': spec[0], 'min': spec[1], 'max': spec[2],
                  'step': spec[3], 'label': spec[4]} for key, spec in FIELDS.items()},
            'runtime': runtime, 'runtime_fresh': 0 <= runtime_age < 2.,
            'robot': {key: status.get(key) for key in
                      ('state', 'mode', 'teleop_claimed', 'estop_active')}},
            headers={'Cache-Control': 'no-store'})

    async def put_config(request):
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        if settings is None:
            return error('精停调试未配置', 503)
        if not idle():
            return error('请先停止任务和手动驾驶再修改参数')
        try:
            if request.content_length and request.content_length > 4096:
                raise ValueError('参数请求过大')
            config = validate_config(await request.json())
        except (ValueError, TypeError):
            return error('参数无效，请检查字段、数值及允许范围', 400)
        request_id = uuid.uuid4().hex
        command = submit('docking_config', json.dumps(
            {'config': config, 'request_id': request_id}, allow_nan=False))
        if isinstance(command, web.Response):
            return command
        return accepted(command, request_id=request_id, message='等待控制线程应用')

    async def detector(request):
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        if settings is None:
            return error('精停调试未配置', 503)
        action = request.match_info['action']
        if action not in ('start', 'stop'):
            return error('未知识别操作', 400)
        if not idle():
            return error('请先停止任务再控制识别')
        command = submit('docking_detector', action)
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def camera(request):
        blocked = require(request, 'viewer')
        if blocked is not None:
            return blocked
        frame = preview.latest() if preview is not None else None
        if frame is None:
            response = error('等待新鲜相机画面', 503)
        else:
            response = web.Response(body=frame, content_type='image/jpeg')
        response.headers['Cache-Control'] = 'no-store'
        return response

    app.router.add_get('/api/v1/docking', get_config)
    app.router.add_put('/api/v1/docking/config', put_config)
    app.router.add_get('/api/v1/docking/camera.jpg', camera)
    app.router.add_post('/api/v1/docking/detector/{action}', detector)
    app.router.add_post('/api/v1/docking/start', fine_docking)
