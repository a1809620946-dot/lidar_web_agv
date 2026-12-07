"""Workbench commissioning endpoints; mutations go through the ROS command bus."""

import asyncio
import json
import time
import uuid

from aiohttp import web

from simple_follower_ros2.docking_debug import (
    FIELDS, GROUPS, validate_config)
from simple_follower_ros2.topology import ID_PATTERN
from simple_follower_ros2.topology import graph_to_dict
from simple_follower_ros2.web_backend.site_service import ApiError


def fields_payload():
    return {
        key: {'default': spec.default, 'min': spec.minimum,
              'max': spec.maximum, 'step': spec.step,
              'label': spec.label, 'group': spec.group,
              'unit': spec.unit}
        for key, spec in FIELDS.items()}


def register_docking_api(app, shared_status, settings, preview, require,
                         submit, accepted, fine_docking, site_service=None):
    def error(message, status=409):
        return web.json_response({'ok': False, 'message': message},
                                 status=status)

    def api_error(error_object):
        return web.json_response(
            {'ok': False, 'message': str(error_object),
             'code': error_object.code},
            status=error_object.status)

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
        docks = []
        if site_service is not None:
            try:
                graph = (await asyncio.to_thread(site_service.get_graph))['graph']
                docks = [{'id': node.id, 'label': node.label,
                          'ready': bool(node.docking and node.docking.profile_id
                                        and node.docking.profile_revision is not None),
                          'strategy': node.docking.forward_strategy if node.docking else '',
                          'profile_id': node.docking.profile_id if node.docking else None,
                          'profile_revision': node.docking.profile_revision if node.docking else None}
                         for node in graph.nodes if node.kind == 'dock']
            except ApiError:
                pass
        return web.json_response({
            **settings.snapshot(), 'fields': fields_payload(),
            'groups': [{'id': key, 'label': label} for key, label in GROUPS],
            'runtime': runtime, 'runtime_fresh': 0 <= runtime_age < 2.,
            'docks': docks,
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
        return accepted(command, request_id=request_id,
                        message='等待控制线程应用')

    async def select_dock(request):
        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        if not idle():
            return error('请先停止任务和手动驾驶再切换码头')
        try:
            payload = await request.json()
            dock_id = payload.get('dock_id') if isinstance(payload, dict) else None
            if not isinstance(dock_id, str) or (dock_id and not ID_PATTERN.fullmatch(dock_id)):
                return error('码头 ID 无效', 400)
        except (ValueError, TypeError):
            return error('请求格式无效', 400)
        request_id = uuid.uuid4().hex
        command = submit('docking_select', json.dumps(
            {'dock_id': dock_id, 'request_id': request_id}, separators=(',', ':')))
        if isinstance(command, web.Response):
            return command
        return accepted(command, request_id=request_id)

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

    async def calibration(request):
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        if settings is None:
            return error('精停调试未配置', 503)
        action = request.match_info['action']
        if action not in ('point', 'fit', 'reset', 'remove'):
            return error('未知标定操作', 400)
        if not idle():
            return error('请先停止任务再标定')
        payload = {'action': action, 'request_id': uuid.uuid4().hex}
        if action == 'point':
            try:
                body = await request.json()
                gap = body['gap_m']
                if (isinstance(gap, bool) or not isinstance(gap, (int, float))
                        or not 0.0 <= gap <= 0.30):
                    raise ValueError('机械间隙必须在 0～0.30 m 之间')
                payload['gap_m'] = float(gap)
            except (ValueError, KeyError, TypeError):
                return error('请填写 0～0.30 m 的实测机械间隙', 400)
        command = submit('docking_calibration',
                         json.dumps(payload, allow_nan=False))
        if isinstance(command, web.Response):
            return command
        return accepted(command, action=action)

    async def report(request):
        blocked = require(request, 'viewer')
        if blocked is not None:
            return blocked
        if settings is None:
            return error('精停调试未配置', 503)
        path = settings.path.with_name('docking_runs.jsonl')

        def read_last():
            try:
                lines = path.read_text('utf-8').splitlines()
                return json.loads(lines[-1]) if lines else None
            except (OSError, ValueError):
                return None

        record = await asyncio.to_thread(read_last)
        if not record:
            return error('还没有可导出的调试记录', 404)
        return web.json_response(record,
                                 headers={'Cache-Control': 'no-store'})

    async def camera(request):
        blocked = require(request, 'viewer')
        if blocked is not None:
            return blocked
        detail = (preview.latest_detail() if preview is not None
                  and hasattr(preview, 'latest_detail')
                  else None)
        if detail is None and preview is not None:
            frame = preview.latest()
            detail = {'data': frame, 'stamp': None} if frame else None
        if detail is None:
            response = error('等待新鲜相机画面', 503)
        else:
            response = web.Response(body=detail['data'],
                                    content_type='image/jpeg')
            if detail.get('stamp'):
                response.headers['X-Frame-Stamp'] = str(detail['stamp'])
            overlay = detail.get('overlay')
            if overlay:
                response.headers['X-Frame-Overlay'] = json.dumps(
                    overlay, ensure_ascii=True, separators=(',', ':'))
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def bind_profile(request):
        """Bind the already-saved docking config to a dock node (plan 72 P1)."""

        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        if site_service is None:
            return error('站点数据不可用，无法绑定码头配置', 503)
        try:
            payload = await request.json()
        except (ValueError, TypeError):
            return error('请求必须是 JSON', 400)
        if not isinstance(payload, dict):
            return error('请求必须是 JSON 对象', 400)
        node_id = str(payload.get('node_id') or '').strip()
        if not node_id:
            return error('必须提供 node_id', 400)
        try:
            result = await asyncio.to_thread(
                site_service.bind_dock_profile, node_id, payload, 'operator')
        except ApiError as failure:
            return api_error(failure)
        except Exception as failure:  # noqa: BLE001 - boundary response
            return error(f'绑定失败：{failure}', 500)
        return web.json_response({
            'ok': True,
            'node_id': result['node_id'],
            'profile': result['profile'],
            'graph': graph_to_dict(result['graph']),
        }, headers={'Cache-Control': 'no-store'})

    async def get_profile(request):
        blocked = require(request, 'viewer')
        if blocked is not None:
            return blocked
        if site_service is None:
            return error('站点数据不可用', 503)
        profile_id = request.match_info['profile_id']
        revision = request.query.get('revision')
        try:
            revision = int(revision) if revision not in (None, '') else None
        except ValueError:
            return error('revision 必须是整数', 400)
        try:
            profile = await asyncio.to_thread(
                site_service.get_dock_profile, profile_id, revision)
        except ApiError as failure:
            return api_error(failure)
        return web.json_response(
            {'ok': True, 'profile': profile},
            headers={'Cache-Control': 'no-store'})

    app.router.add_get('/api/v1/docking', get_config)
    app.router.add_post(
        '/api/v1/dock-profiles/from-saved', bind_profile)
    app.router.add_get(
        '/api/v1/dock-profiles/{profile_id}', get_profile)
    app.router.add_put('/api/v1/docking/config', put_config)
    app.router.add_post('/api/v1/docking/target', select_dock)
    app.router.add_get('/api/v1/docking/camera.jpg', camera)
    app.router.add_get('/api/v1/docking/report', report)
    app.router.add_post('/api/v1/docking/calibration/{action}', calibration)
    app.router.add_post('/api/v1/docking/detector/{action}', detector)
    app.router.add_post('/api/v1/docking/start', fine_docking)
