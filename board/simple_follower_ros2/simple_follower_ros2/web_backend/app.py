"""aiohttp adapter for the S100 station Web control surface.

Handlers validate requests and submit commands to the bounded ``CommandBus``.
They never call ``StationController`` directly; the ROS spin thread is the only
writer of controller state.
"""

import asyncio
import html
import json
import logging
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time
import uuid

from aiohttp import WSMsgType, web
import yaml

from simple_follower_ros2.docking_debug import (
    FIELDS as DOCK_FIELDS, FORWARD_STRATEGY, LINE_STRATEGY, manual_near_entry,
    validate_entry_yaw_limit,
)
from simple_follower_ros2.ordinary_arrival import (
    CAPTURE_CROSS_MAX_M,
    CAPTURE_CROSS_MIN_M,
    OrdinaryStopError,
    capture_cross_threshold_status,
    update_capture_cross_threshold,
)
from simple_follower_ros2.teleop import (
    TeleopError,
    TeleopManager,
    TeleopRateLimiter,
)
from simple_follower_ros2.topology import (
    DEFAULT_CLEARANCE_MARGIN,
    DEFAULT_MIN_EDGE_LENGTH,
    DEFAULT_ROBOT_RADIUS,
    graph_to_dict,
)
from simple_follower_ros2.waypoint_pilot import (
    RouteError,
    load_route,
    resolve_route_file,
)
from simple_follower_ros2.web_backend.commands import (
    CommandError,
    CommandQueueFull,
)
from simple_follower_ros2.web_backend.control import (
    ControlArbiter,
    ControlError,
)
from simple_follower_ros2.web_backend.diagnostics import resource_snapshot
from simple_follower_ros2.monitor_switch import monitor
from simple_follower_ros2.web_backend.docking_api import register_docking_api
from simple_follower_ros2.web_backend.conveyor_api import register_conveyor_api
from simple_follower_ros2.web_backend.modules import (
    ModuleControlError,
    SystemdGateway,
)
from simple_follower_ros2.web_backend.security import (
    SecurityError,
    SecurityManager,
)
from simple_follower_ros2.web_backend.site_service import ApiError
from simple_follower_ros2.web_backend.plc_link import PlcLink

SCAN_SEND_HZ = 10
STATUS_HEARTBEAT_SECONDS = 1.0
TELEOP_SEND_TIMEOUT_SECONDS = 0.1
MAX_VISUAL_CLIENTS = 2
LIVE_TELEOP_ALLOWED_STATES = ('IDLE', 'DOCKED')
ACTIVE_ROBOT_STATES = ('COARSE', 'FINE', 'CANCELING')
MAX_UPLOAD_BYTES = 32 * 1024 * 1024
BOOT_MONOTONIC = time.monotonic()
PUBLIC_PATHS = frozenset((
    '/',
    '/status',
    '/api/health',
    '/api/v1/health',
    '/api/v1/auth/login',
))
NO_STORE_WEB_PATHS = frozenset((
    '/',
    '/static/app.css',
    '/static/app.js',
    '/static/auth.js',
    '/static/geometry.js',
    '/static/live.js',
    '/static/teleop.js',
    '/static/visualization.js',
    '/static/workbench.js',
    '/static/workbench.css',
    '/static/docking.js',
    '/static/docking.css',
))


def _json_error(message, status, code=None):
    payload = {'ok': False, 'message': message}
    if code:
        payload['code'] = code
    return web.json_response(payload, status=status)


def _api_error(error):
    return _json_error(
        str(error),
        getattr(error, 'status', 400),
        getattr(error, 'code', None),
    )


def _yn(value):
    if value is None:
        return '未知'
    return '就绪' if value else '未就绪'


def _live_teleop_block(status):
    if status.get('estop_active'):
        return 'estop_active', '急停已锁定，请先复位'
    if not status.get('base_available'):
        return 'base_unavailable', '底盘未就绪，不能启用手动驾驶'
    if status.get('nav_available'):
        return 'nav_available', 'NAV2 正在运行，手动驾驶要求先停止 NAV2'
    state = status.get('state', 'STARTING')
    if state not in LIVE_TELEOP_ALLOWED_STATES:
        return 'robot_busy', f'当前状态为 {state}，不能启用手动驾驶'
    return None


@web.middleware
async def _frontend_cache_control(request, handler):
    response = await handler(request)
    if request.path in NO_STORE_WEB_PATHS:
        response.headers['Cache-Control'] = 'no-store'
    return response


def create_app(command_bus, shared_status, scan_buffer, pose_buffer,
               teleop_manager=None, stations=None, routes_dir=None,
               systemd_gateway=None, route_loader=load_route,
               route_resolver=resolve_route_file, security=None,
               site_service=None, arbiter=None, map_buffer=None,
               autostart_modules=(), build='', docking_settings=None,
               camera_preview=None, visual_feed=None, conveyor_store=None,
               localization_quality=None):
    security = security or SecurityManager({})
    arbiter = arbiter or ControlArbiter()
    web_root = Path(__file__).resolve().parent.parent / 'web'
    teleop = teleop_manager or TeleopManager.from_environment()
    gateway = systemd_gateway or SystemdGateway()
    stations = stations or {}
    routes_dir = routes_dir or ''
    visual_clients = {'count': 0}
    clock_helper = Path('/usr/local/sbin/s100-web-set-time')
    clock_reader = Path('/usr/local/lib/s100/startup-clock.py')
    clock_pc = os.environ.get('S100_CLOCK_PC')
    clock_busy = False
    active_mutations = 0
    threshold_update_active = False
    monitor_update_active = False
    site_root = getattr(getattr(site_service, 'store', None), 'root', None)

    @web.middleware
    async def security_middleware(request, handler):
        nonlocal active_mutations
        path = request.path
        if (path in PUBLIC_PATHS or path.startswith('/static/')
                or path == '/favicon.ico'):
            return await handler(request)
        if not path.startswith('/api') and not path.startswith('/ws'):
            return await handler(request)
        token = request.cookies.get(security.cookie_name)
        try:
            session = security.authenticate(token)
        except SecurityError as error:
            return _json_error(str(error), error.status)
        request['session'] = session
        if path.startswith('/ws/') and security.enabled:
            origin = request.headers.get('Origin')
            if not security.origin_allowed(origin, request.host):
                return _json_error('WebSocket Origin 不受信任', 403)
        if request.method not in ('GET', 'HEAD', 'OPTIONS'):
            if monitor_update_active and path not in ('/api/v1/estop', '/api/emergency-stop'):
                return _json_error('性能监控正在切换，请稍后重试', 409, 'MONITOR_SWITCH_BUSY')
            if (threshold_update_active
                    and path not in ('/api/v1/estop', '/api/emergency-stop')):
                return _json_error('导航门限正在保存，请稍后重试', 409,
                                   'THRESHOLD_UPDATE_ACTIVE')
            try:
                security.validate_mutation(
                    session,
                    request.headers.get('X-CSRF-Token'),
                    request.headers.get('Origin'),
                    request.host,
                )
            except SecurityError as error:
                return _json_error(str(error), error.status)
            if clock_busy and path not in ('/api/emergency-stop', '/api/v1/estop'):
                return _json_error('板卡正在校时，请稍候', 409)
            if (path == '/api/v1/localization/initial-pose'
                    or path.endswith('/activate') and path.startswith('/api/v1/maps/')
                    or path.startswith('/api/v1/profiles/') and path.endswith('/start')):
                if plc_link.vehicle_locked():
                    return _json_error('请先结束 PLC 联动', 409, 'PLC_LINK_BUSY')
            active_mutations += 1
            try:
                return await handler(request)
            finally:
                active_mutations -= 1
        return await handler(request)

    app = web.Application(
        client_max_size=MAX_UPLOAD_BYTES,
        middlewares=[security_middleware, _frontend_cache_control],
    )

    async def maintain_plc_link(_app):
        async def expire():
            while True:
                await asyncio.sleep(0.5)
                plc_link.expire()
                job = plc_link.job
                if not site_service or not plc_link.vehicle_locked() or not job.get('mission_id'):
                    continue
                try:
                    mission = await asyncio.to_thread(site_service.get_mission, job['mission_id'])
                except ApiError:
                    continue
                if plc_link.job is job:
                    plc_link.reconcile_mission(mission, shared_status.get())

        task = asyncio.create_task(expire())
        try:
            yield
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    app.cleanup_ctx.append(maintain_plc_link)

    def session_of(request):
        return request.get('session')

    def require(request, role):
        try:
            security.require(session_of(request), role)
        except SecurityError as error:
            return _json_error(str(error), error.status)
        return None

    def reconcile_arbiter():
        lease = arbiter.snapshot()
        owner = lease.get('owner')
        if owner is None or owner == 'teleop':
            return lease
        if shared_status.get().get('state') not in ACTIVE_ROBOT_STATES:
            arbiter.release(owner, lease.get('generation'))
            shared_status.update({'control_owner': None})
        return arbiter.snapshot()

    def claim_owner(owner, linked_mission=False):
        if not linked_mission and plc_link.vehicle_locked():
            return None, _json_error('请先结束 PLC 联动', 409, 'PLC_LINK_BUSY')
        reconcile_arbiter()
        try:
            lease = arbiter.claim(owner, 'web')
        except ControlError as error:
            return None, _json_error(str(error), error.status)
        shared_status.update({'control_owner': owner})
        return lease, None

    def site_unavailable():
        return _json_error('站点数据服务未启动', 503)

    def accepted(command, **extra):
        payload = {
            'ok': True,
            'operation_id': command.operation_id,
            'revision': shared_status.revision,
        }
        payload.update(extra)
        return web.json_response(payload, status=202)

    def submit(action, value=None):
        try:
            return command_bus.submit(action, value)
        except CommandQueueFull as error:
            return _json_error(str(error), 429)
        except CommandError as error:
            return _json_error(str(error), 400)

    plc_link = PlcLink(site_root / 'plc-link.json' if isinstance(site_root, Path) else None,
                       abort=lambda mission_id: submit('plc_handoff_abort', mission_id))

    async def index(_request):
        response = web.FileResponse(web_root / 'index.html')
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def get_status(_request):
        reconcile_arbiter()
        return web.json_response(shared_status.get())

    async def health(_request):
        reconcile_arbiter()
        status = shared_status.get()
        return web.json_response({
            'ok': True,
            'state': status['state'],
            'nav_available': status['nav_available'],
            'mode': status.get('mode'),
            'base_available': status.get('base_available'),
            'lidar_available': status.get('lidar_available'),
            'auth_enabled': security.enabled,
            'revision': status['revision'],
            'uptime_seconds': round(time.monotonic() - BOOT_MONOTONIC, 1),
            'autostart_modules': list(autostart_modules),
            'build': build,
        })

    async def selfcheck(request):
        """Plain-HTML status page: works without JS modules or a modern browser.

        Handy on a phone or when the workbench looks blank: it answers "is the
        service alive, which build, and are the chassis/lidar up".
        """
        reconcile_arbiter()
        status = shared_status.get()
        active_map = (
            f"{status.get('active_map_id') or '无'} "
            f"r{status.get('active_map_revision') or '-'}")
        if status.get('pose_confirmed'):
            gate = '已确认'
        elif status.get('pose_required'):
            gate = '待重新定位'
        else:
            gate = '不需要'
        rows = [
            ('服务时间', time.strftime('%Y-%m-%d %H:%M:%S')),
            ('运行时长', f"{time.monotonic() - BOOT_MONOTONIC:.0f} s"),
            ('部署版本', build or '未知'),
            ('模式 / 状态', f"{status.get('mode')} / {status['state']}"),
            ('底盘 / 雷达', '{} / {}'.format(
                _yn(status.get('base_available')),
                _yn(status.get('lidar_available')))),
            ('地图 / AMCL', '{} / {}'.format(
                _yn(status.get('map_available')),
                _yn(status.get('amcl_available')))),
            ('活动地图', active_map),
            ('定位门控', gate),
            ('/cmd_vel 发布者', str(status.get('cmd_vel_publishers'))),
            ('自动启动模块', ', '.join(autostart_modules) or '无'),
            ('最近消息', status.get('last_message') or ''),
        ]
        body = ''.join(
            f'<tr><th>{html.escape(str(name))}</th>'
            f'<td>{html.escape(str(value))}</td></tr>'
            for name, value in rows
        )
        page = f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>S100 服务自检</title>
<style>
body{{font-family:system-ui,-apple-system,sans-serif;margin:24px;
     background:#f4f7f3;color:#20302a}}
h1{{font-size:20px;margin:0 0 4px}}
p.hint{{color:#6b7b70;font-size:13px;margin:0 0 16px}}
table{{border-collapse:collapse;background:#fff;border-radius:12px;
       overflow:hidden;min-width:320px;max-width:640px;width:100%}}
th,td{{text-align:left;padding:9px 12px;font-size:14px;
       border-bottom:1px solid #e3eae4}}
th{{width:38%;color:#4a5f52;font-weight:600;background:#f8faf7}}
tr:last-child th,tr:last-child td{{border-bottom:0}}
.ok{{color:#2f7d55;font-weight:700}}
a{{color:#244a39}}
</style></head><body>
<h1>S100 服务自检</h1>
<p class="hint">这一页不需要 JavaScript。完整工作台：
<a href="/">http://{html.escape(request.host)}/</a></p>
<table>{body}</table>
</body></html>"""
        return web.Response(text=page, content_type='text/html')

    async def create_task(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)

        route = str(payload.get('route', ''))
        station = str(payload.get('station', '')).lower()
        if route:
            try:
                route_loader(route_resolver(routes_dir, route))
            except RouteError as error:
                return _json_error(str(error), 400)
            action, value, accepted_name = 'route', route, route
        else:
            if station not in stations:
                available = '/'.join(sorted(stations)) or '（站点表为空）'
                return _json_error(f'未知站点，可用：{available}', 400)
            if not stations[station].get('enabled', True):
                return _json_error(
                    f'站点 {station.upper()} 还没在新地图上标定，'
                    f'先跑 station_teach 录点', 409)
            action, value, accepted_name = 'navigate', station, station
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)

        status = shared_status.get()
        if status['estop_active']:
            return _json_error('急停已锁定，请先复位', 423)
        if status['state'] in ACTIVE_ROBOT_STATES:
            return _json_error(
                f"当前状态为 {status['state']}，不能发起新任务", 409)
        if site_service is not None:
            if status.get('pose_required') and not status.get('pose_confirmed'):
                return _json_error(
                    '切图后需要新的初始定位并等待新的 AMCL 位姿', 409)
            required_mode = 'TOPOLOGY' if route else 'LEGACY_NAV'
            if status.get('mode') != required_mode:
                return _json_error(
                    f'当前模式 {status.get("mode")} 不允许此任务，'
                    f'需要 {required_mode}', 409)

        owner = 'topology' if route else 'legacy_nav'
        lease, error = claim_owner(owner)
        if error:
            return error
        command = submit(action, value)
        if isinstance(command, web.Response):
            arbiter.release(owner, lease.generation)
            shared_status.update({'control_owner': None})
            return command
        return accepted(command, accepted=accepted_name)

    async def fine_docking(request):
        debug = request.path == '/api/v1/docking/start'
        log = logging.getLogger('station_web.docking')

        def reject(message, status=409):
            if debug:
                log.warning('docking start rejected: %s', message)
            return _json_error(message, status)

        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        debug_revision = None
        allow_uncalibrated_near = False
        if debug:
            if docking_settings is None:
                return reject('精停调试未配置', 503)
            try:
                body = await request.json()
                if not isinstance(body, dict) or body.get('confirm_motion') is not True:
                    return reject('请确认现场具备运动测试条件', 400)
                strategy = body.get('strategy', FORWARD_STRATEGY)
                if strategy not in (FORWARD_STRATEGY, LINE_STRATEGY):
                    return reject('未知精停策略', 400)
                allow_uncalibrated_near = body.get('allow_uncalibrated_near', False)
                if not isinstance(allow_uncalibrated_near, bool):
                    return reject('近距调试确认必须为布尔值', 400)
                debug_revision = body.get('revision')
                if isinstance(debug_revision, bool) or not isinstance(debug_revision, int):
                    return reject('参数版本已变化，请刷新确认', 409)
                dock_id = body.get('dock_id', '')
                if not isinstance(dock_id, str) or len(dock_id) > 64:
                    return reject('码头 ID 无效', 400)
            except (ValueError, TypeError):
                return reject('请求格式无效', 400)
        if teleop.snapshot()['claimed']:
            return reject('手动驾驶已占用控制权，请先退出', 409)
        status = shared_status.get()
        if debug:
            runtime = status.get('docking') or {}
            active_dock = runtime.get('debug_dock_id', '')
            revision = (runtime.get('revision') if active_dock
                        else docking_settings.snapshot()['revision'])
            if dock_id != active_dock or debug_revision != revision:
                return reject('调试码头或参数版本已变化，请刷新确认', 409)
            if time.time() - runtime.get('updated_at', 0) > 2.:
                return reject('控制器状态已过期', 409)
            if status.get('state') not in ('IDLE', 'DOCKED'):
                return reject('车辆未空闲', 409)
            near_allowed = (allow_uncalibrated_near
                            and manual_near_entry(runtime.get('entry') or {}).get('can_start'))
            if not runtime or (runtime.get('start_blocked') and not near_allowed):
                return reject(runtime.get('start_blocked') or '等待调试状态', 409)
        if status['estop_active']:
            return reject('急停已锁定，请先复位', 423)
        if status['state'] in ACTIVE_ROBOT_STATES:
            return reject(
                f"当前状态为 {status['state']}，不能进入精停", 409)
        if not status['camera_available']:
            return reject('相机图像话题未就绪，请先启动相机', 409)
        if not status['aruco_available']:
            return reject('ArUco 检测节点未就绪', 409)
        if site_service is not None and status.get('mode') not in (
                'TOPOLOGY', 'LEGACY_NAV'):
            return reject(
                f'当前模式 {status.get("mode")} 不允许精停', 409)
        lease, error = claim_owner('fine')
        if error is not None:
            if debug:
                log.warning('docking start rejected: control owner busy')
            return error
        if debug:
            request_id = uuid.uuid4().hex[:12]
            start_payload = {
                'revision': debug_revision,
                'confirm_motion': True,
                'allow_uncalibrated_near': allow_uncalibrated_near,
                'request_id': request_id}
            if strategy == LINE_STRATEGY:
                start_payload['strategy'] = strategy
            if dock_id:
                start_payload['dock_id'] = dock_id
            command = submit('docking_start', json.dumps(
                start_payload, separators=(',', ':')))
        else:
            command = submit('fine')
        if isinstance(command, web.Response):
            arbiter.release('fine', lease.generation)
            shared_status.update({'control_owner': None})
            return command
        return (accepted(command, docking=True, request_id=request_id)
                if debug else accepted(command))

    async def cancel_task(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        command = submit('cancel')
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def emergency_stop(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        arbiter.revoke('estop')
        shared_status.update({'control_owner': None})
        command = submit('estop')
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def reset_emergency_stop(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        command = submit('reset_estop')
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def recheck_stop(request):
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        status = shared_status.get()
        fault_mission = (status.get('failure') or {}).get('mission_id')
        other_plc_job = plc_link.vehicle_locked() and (
            not fault_mission or plc_link.job.get('mission_id') != fault_mission)
        if (status.get('state') != 'FAULT' or status.get('estop_active')
                or status.get('mission_id') or status.get('teleop_claimed')
                or not status.get('base_fresh') or other_plc_job):
            return _json_error('请确认底盘在线、急停已复位、任务和 PLC 控制已释放', 409)
        command = submit('recheck_stop')
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def get_modules(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        payload = await asyncio.to_thread(
            gateway.modules_payload, shared_status.get)
        payload['server_time'] = time.time()
        return web.json_response(payload)

    async def control_module(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)
        name = request.match_info['name']
        action = request.match_info['action']
        try:
            result = await asyncio.to_thread(
                gateway.control, name, action, shared_status.get)
        except ModuleControlError as error:
            return _json_error(str(error), error.status)
        return web.json_response({'ok': True, 'module': result}, status=202)

    async def control_all_modules(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)
        action = request.match_info['action']
        try:
            results = await asyncio.to_thread(
                gateway.control_all, action, shared_status.get)
        except ModuleControlError as error:
            return _json_error(str(error), error.status)
        return web.json_response({'ok': True, 'modules': results}, status=202)

    async def get_module_logs(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        name = request.match_info['name']
        try:
            logs = await asyncio.to_thread(
                gateway.module_logs, name, request.query.get('lines', '120'))
        except ModuleControlError as error:
            return _json_error(str(error), error.status)
        return web.json_response({'ok': True, 'name': name, 'logs': logs})

    async def status_socket(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        socket = web.WebSocketResponse(heartbeat=15, receive_timeout=45)
        await socket.prepare(request)
        previous_revision = None
        last_sent_at = 0.0
        try:
            while not socket.closed:
                reconcile_arbiter()
                current = shared_status.get()
                now = time.monotonic()
                if (current['revision'] != previous_revision
                        or now - last_sent_at >= STATUS_HEARTBEAT_SECONDS):
                    await socket.send_json(current)
                    previous_revision = current['revision']
                    last_sent_at = now
                try:
                    message = await socket.receive(timeout=0.25)
                except asyncio.TimeoutError:
                    continue
                if message.type in (
                        WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                    break
        finally:
            await socket.close()
        return socket

    async def visual_socket(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if visual_clients['count'] >= MAX_VISUAL_CLIENTS:
            return _json_error('可视化客户端已满', 503)
        socket = web.WebSocketResponse(heartbeat=15, receive_timeout=45)
        await socket.prepare(request)
        visual_clients['count'] += 1
        scan_buffer.add_client()
        pose_buffer.add_client()
        previous_signature = None
        last_sent_at = 0.0
        min_interval = 1.0 / SCAN_SEND_HZ
        try:
            while not socket.closed:
                scan = scan_buffer.latest()
                pose = pose_buffer.latest()
                pairing = None
                if visual_feed is not None:
                    # The key is always present when pairing is enabled: the
                    # frontend uses its presence to decide "paired mode" versus
                    # the legacy hard-coded projection.  Omitting it would make
                    # a not-yet-paired frame look like an old backend and
                    # silently fall back to the lie this change removes.
                    pairing = visual_feed.latest()
                    if pairing is None:
                        pairing = visual_feed.waiting_payload()
                pairing_scan = None
                pairing_reason = None
                if pairing is not None:
                    # 'scan' is null in the waiting/error payloads.
                    pairing_scan = (pairing.get('scan') or {}).get('seq')
                    pairing_reason = pairing.get('drop_reason')
                signature = (
                    scan['seq'] if scan else None,
                    pose['seq'] if pose else None,
                    bool(pose and pose['stale']),
                    pairing_scan,
                    pairing_reason,
                )
                now = time.monotonic()
                if ((signature != previous_signature
                     and now - last_sent_at >= min_interval)
                        or now - last_sent_at >= 1.0):
                    payload = {
                        'type': 'visual',
                        'scan': scan,
                        'pose': pose,
                    }
                    if pairing is not None:
                        payload['visual'] = pairing
                    await socket.send_json(payload)
                    previous_signature = signature
                    last_sent_at = now
                try:
                    message = await socket.receive(timeout=0.05)
                except asyncio.TimeoutError:
                    continue
                if message.type in (
                        WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                    break
        finally:
            scan_buffer.remove_client()
            pose_buffer.remove_client()
            visual_clients['count'] = max(0, visual_clients['count'] - 1)
            await socket.close()
        return socket

    async def map_socket(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if map_buffer is None:
            return _json_error('地图流服务未启动', 503)
        busy_payload = {
            'type': 'error',
            'code': 'map_client_full',
            'message': '地图客户端已满（同时只允许 1 个），5 秒后重试',
        }
        if map_buffer.client_count >= 1:
            # Accept the handshake, explain, and close cleanly: a rejected
            # handshake shows up as a hard error in every browser console.
            busy = web.WebSocketResponse(heartbeat=15)
            await busy.prepare(request)
            try:
                await busy.send_json(busy_payload)
            finally:
                await busy.close(code=1013, message=b'busy')
            return busy
        socket = web.WebSocketResponse(heartbeat=15, receive_timeout=45)
        # Count the client only after the handshake succeeded.  Counting first
        # leaked the slot whenever prepare() raised (page reload / dropped
        # connection), and the board then reported "地图客户端已满" forever.
        await socket.prepare(request)
        if not map_buffer.add_client():
            await socket.send_json(busy_payload)
            await socket.close(code=1013, message=b'busy')
            return socket
        previous_seq = None
        try:
            while not socket.closed:
                frame = map_buffer.latest()
                if frame is not None and frame['seq'] != previous_seq:
                    # The PNG is what the browser draws; the raw occupancy
                    # tuple would add hundreds of KB per frame to the socket.
                    payload = {
                        key: value for key, value in frame.items()
                        if key not in ('data', 'shades')
                    }
                    await socket.send_json({'type': 'map', **payload})
                    previous_seq = frame['seq']
                try:
                    message = await socket.receive(timeout=0.2)
                except asyncio.TimeoutError:
                    continue
                if message.type in (
                        WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                    break
        finally:
            map_buffer.remove_client()
            await socket.close()
        return socket

    async def teleop_socket(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        socket = web.WebSocketResponse(
            heartbeat=15,
            max_msg_size=2048,
        )
        await socket.prepare(request)
        client_id = uuid.uuid4().hex
        claimed = False
        lease = None
        message_limiter = TeleopRateLimiter()

        async def send_event(event_type, **extra):
            payload = {
                'type': event_type,
                **teleop.snapshot(client_id),
                **extra,
            }
            await asyncio.wait_for(
                socket.send_json(payload),
                timeout=TELEOP_SEND_TIMEOUT_SECONDS,
            )

        async def close_with_error(code, message, close_code=4002):
            await send_event('error', code=code, message=message)
            await socket.close(code=close_code, message=code.encode('ascii'))

        try:
            try:
                first_message = await socket.receive(timeout=2.0)
            except asyncio.TimeoutError:
                await close_with_error(
                    'claim_timeout', '未在规定时间内申请控制权', 4008)
                return socket

            if first_message.type != WSMsgType.TEXT:
                await close_with_error(
                    'claim_required', '第一条消息必须申请控制权')
                return socket
            try:
                first_payload = json.loads(first_message.data)
            except (json.JSONDecodeError, TypeError):
                await close_with_error('invalid_json', '控制消息必须是 JSON')
                return socket
            if (not isinstance(first_payload, dict)
                    or first_payload.get('type') != 'claim'):
                await close_with_error(
                    'claim_required', '第一条消息必须申请控制权')
                return socket

            if (teleop.output_enabled
                    and first_payload.get('accept_output') is not True):
                await close_with_error(
                    'output_ack_required',
                    '实车控制必须明确确认速度输出')
                return socket
            if teleop.output_enabled:
                blocked = _live_teleop_block(shared_status.get())
                if blocked:
                    await close_with_error(*blocked, close_code=4003)
                    return socket

            if clock_busy:
                await close_with_error('clock_busy', '板卡正在校时', 4003)
                return socket
            if plc_link.vehicle_locked():
                await close_with_error('plc_link_busy', '请先结束 PLC 联动', 4003)
                return socket
            try:
                lease = arbiter.claim('teleop', client_id, ttl=30)
            except ControlError as error:
                await close_with_error(
                    error.code, str(error), 4003)
                return socket
            try:
                teleop.claim(client_id)
            except TeleopError as error:
                arbiter.release('teleop', lease.generation)
                lease = None
                await close_with_error(
                    error.code,
                    '另一个页面正在使用手动驾驶',
                    4003,
                )
                return socket
            shared_status.update({'control_owner': 'teleop'})

            claimed = True
            await send_event('claimed')

            while not socket.closed:
                if teleop.output_enabled:
                    blocked = _live_teleop_block(shared_status.get())
                    if blocked:
                        reason = blocked[0]
                        teleop.release(client_id, reason)
                        claimed = False
                        await send_event('released', reason=reason)
                        await socket.close(
                            code=4000, message=reason.encode('ascii'))
                        break
                if teleop.expire():
                    claimed = False
                    await send_event(
                        'released', reason='watchdog_timeout')
                    await socket.close(
                        code=4000, message=b'watchdog_timeout')
                    break

                try:
                    message = await socket.receive(timeout=0.05)
                except asyncio.TimeoutError:
                    continue

                if message.type in (
                        WSMsgType.CLOSE,
                        WSMsgType.CLOSED,
                        WSMsgType.ERROR,
                ):
                    break
                if message.type != WSMsgType.TEXT:
                    await close_with_error(
                        'invalid_message', '仅接受 JSON 文本控制消息')
                    break
                if not message_limiter.allow():
                    teleop.release(client_id, 'rate_limited')
                    claimed = False
                    await close_with_error(
                        'rate_limited',
                        '手动驾驶消息频率过高，控制已释放',
                        4008,
                    )
                    break
                try:
                    payload = json.loads(message.data)
                except (json.JSONDecodeError, TypeError):
                    await close_with_error(
                        'invalid_json', '控制消息必须是 JSON')
                    break
                if not isinstance(payload, dict):
                    await close_with_error(
                        'invalid_message', '控制消息必须是 JSON 对象')
                    break

                message_type = payload.get('type')
                try:
                    if message_type == 'input':
                        teleop.apply_input(
                            client_id,
                            payload.get('seq'),
                            payload.get('forward'),
                            payload.get('turn'),
                            payload.get('deadman'),
                        )
                        await send_event('state')
                    elif message_type == 'heartbeat':
                        teleop.heartbeat(client_id, payload.get('seq'))
                        await send_event('state')
                    elif message_type == 'release':
                        teleop.release(client_id, 'client_release')
                        claimed = False
                        await send_event(
                            'released', reason='client_release')
                        await socket.close()
                        break
                    else:
                        await close_with_error(
                            'unknown_message', '未知的手动驾驶消息')
                        break
                except TeleopError as error:
                    await close_with_error(error.code, str(error))
                    break
        except (asyncio.TimeoutError, ConnectionResetError):
            pass
        finally:
            if claimed:
                teleop.release(client_id, 'socket_closed')
            if lease is not None:
                arbiter.release('teleop', lease.generation)
                shared_status.update({'control_owner': None})
            if not socket.closed:
                await socket.close()
        return socket

    async def auth_login(request):
        if not security.enabled:
            return web.json_response({
                'ok': True,
                'enabled': False,
                'user': 'local',
                'role': 'admin',
                'csrf_token': '',
            })
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        try:
            session = security.login(
                str(payload.get('user', '')),
                str(payload.get('password', '')),
            )
        except SecurityError as error:
            return _json_error(str(error), error.status, error.code)
        response = web.json_response({
            'ok': True,
            'enabled': True,
            **security.session_payload(session),
        })
        response.set_cookie(
            security.cookie_name,
            session.token,
            max_age=int(security.session_ttl),
            httponly=True,
            samesite='Strict',
            secure=security.cookie_secure,
            path='/',
        )
        return response

    async def auth_logout(request):
        token = request.cookies.get(security.cookie_name)
        security.logout(token)
        response = web.json_response({'ok': True})
        response.del_cookie(security.cookie_name, path='/')
        return response

    async def auth_session(request):
        session = session_of(request)
        return web.json_response({
            'ok': True,
            'enabled': security.enabled,
            **security.session_payload(session),
        })

    async def list_maps(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        return web.json_response({
            'maps': await asyncio.to_thread(site_service.list_maps),
            'active': await asyncio.to_thread(
                site_service.store.active_map),
        })

    async def upload_map(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        if not str(request.content_type or '').startswith('multipart/'):
            return _json_error('地图上传必须使用 multipart/form-data', 400)
        name = None
        yaml_bytes = None
        pgm_bytes = None
        reader = await request.multipart()
        async for part in reader:
            if part.name == 'name':
                name = (await part.text()).strip()
            elif part.name in ('yaml', 'map_yaml'):
                yaml_bytes = await part.read(decode=False)
            elif part.name in ('pgm', 'map_pgm', 'image'):
                pgm_bytes = await part.read(decode=False)
        if not yaml_bytes or not pgm_bytes:
            return _json_error('需要同时上传 map YAML 和 PGM', 400)
        try:
            yaml_data = yaml.safe_load(yaml_bytes.decode('utf-8')) or {}
        except (UnicodeDecodeError, yaml.YAMLError):
            return _json_error('map YAML 无效', 400)
        if not isinstance(yaml_data, dict):
            return _json_error('map YAML 必须是对象', 400)
        yaml_data['image'] = 'map.pgm'
        with tempfile.TemporaryDirectory(prefix='s100-map-') as directory:
            root = Path(directory)
            (root / 'map.yaml').write_text(
                yaml.safe_dump(yaml_data, sort_keys=False),
                encoding='utf-8')
            (root / 'map.pgm').write_bytes(pgm_bytes)
            try:
                record = await asyncio.to_thread(
                    site_service.import_map,
                    root / 'map.yaml', name, session_of(request).user)
            except ApiError as error:
                return _api_error(error)
        return web.json_response(record, status=201)

    async def activate_map(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            revision = int(request.match_info['revision'])
            record = await asyncio.to_thread(
                site_service.activate_map,
                request.match_info['map_id'], revision,
                session_of(request).user)
        except (ValueError, ApiError) as error:
            return _api_error(error)
        return web.json_response({
            'ok': True,
            'map': record,
            'revision': shared_status.revision,
        })

    async def map_image(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            record = await asyncio.to_thread(
                site_service.store.get_map,
                request.match_info['map_id'],
                int(request.match_info['revision']))
        except Exception as error:
            return _api_error(error)
        response = web.FileResponse(record['image_path'])
        response.headers['Cache-Control'] = (
            'public, max-age=31536000, immutable')
        return response

    async def map_preview(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            png = await asyncio.to_thread(
                site_service.map_preview_png,
                request.match_info['map_id'],
                int(request.match_info['revision']))
        except (ValueError, ApiError) as error:
            return _api_error(error)
        response = web.Response(body=png, content_type='image/png')
        response.headers['Cache-Control'] = 'public, max-age=60'
        return response

    async def map_download(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            revision = int(request.match_info['revision'])
            archive = await asyncio.to_thread(
                site_service.map_archive,
                request.match_info['map_id'], revision)
        except (ValueError, ApiError) as error:
            return _api_error(error)
        map_id = re.sub(r'[^A-Za-z0-9_-]', '_',
                        request.match_info['map_id'])
        filename = f'{map_id}-r{revision}.zip'
        return web.Response(
            body=archive,
            content_type='application/zip',
            headers={
                'Content-Disposition': f'attachment; filename="{filename}"',
            },
        )

    async def get_graph(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            result = await asyncio.to_thread(site_service.get_graph)
        except ApiError as error:
            return _api_error(error)
        return web.json_response({
            'map': result['map'],
            'graph': graph_to_dict(result['graph']),
            'limits': {
                'robot_radius': DEFAULT_ROBOT_RADIUS,
                'clearance_margin': DEFAULT_CLEARANCE_MARGIN,
                'min_edge_length': DEFAULT_MIN_EDGE_LENGTH,
            },
        })

    async def put_graph(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        base = payload.get('base_graph_revision')
        if isinstance(base, bool) or not isinstance(base, int):
            return _json_error('必须提供整数 base_graph_revision', 400)
        try:
            saved = await asyncio.to_thread(
                site_service.save_graph,
                payload.get('graph'), base, session_of(request).user)
        except ApiError as error:
            return _api_error(error)
        return web.json_response({
            'ok': True,
            'graph': graph_to_dict(saved),
        })

    async def put_dock_plc(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await request.json()
        except (ValueError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        if not isinstance(payload, dict):
            return _json_error('请求体必须是对象', 400)
        try:
            result = await asyncio.to_thread(
                site_service.bind_dock_plc, request.match_info['node_id'],
                payload, session_of(request).user)
        except ApiError as error:
            return _api_error(error)
        return web.json_response(result)

    async def plan_route(request):
        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        if not isinstance(payload, dict):
            return _json_error('请求体必须是对象', 400)
        try:
            result = await asyncio.to_thread(
                site_service.plan_route, payload)
        except ApiError as error:
            return _api_error(error)
        return web.json_response(result)

    async def create_mission(request):
        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        if not isinstance(payload, dict):
            return _json_error('请求体必须是对象', 400)
        request_id = payload.get('request_id')
        if request_id is not None and (
                not isinstance(request_id, str) or not request_id
                or len(request_id) > 128):
            return _json_error('request_id 必须是不超过 128 字符的字符串', 400)
        linked = 'plc_link' in payload
        if linked:
            options = payload['plc_link']
            seconds = options.get('seconds') if isinstance(options, dict) else None
            if (type(seconds) not in (int, float) or not 1 <= seconds <= 55
                    or not math.isfinite(seconds) or not request_id
                    or payload.get('kind') != 'NAV_DOCK'):
                return _json_error('PLC 联动仅用于视觉精停任务，输送时间需为 1–55 秒', 400)
            if conveyor_store is None:
                return _json_error('车载传送带接口未启用', 503)
            try:
                plc_link.reserve(request_id, str(payload.get('goal_node') or ''),
                                 round(seconds, 3),
                                 sensor_cycle=options.get('sensor_cycle') is True)
            except ApiError as error:
                return _api_error(error)
        lease, error = claim_owner('topology', linked_mission=linked)
        if error is not None:
            if linked:
                plc_link.finish_queue()
            return error
        mission = None
        try:
            mission = await asyncio.to_thread(
                site_service.create_mission,
                payload, session_of(request).user, request_id)
        except ApiError as error:
            arbiter.release('topology', lease.generation)
            shared_status.update({'control_owner': None})
            return _api_error(error)
        finally:
            if linked:
                plc_link.finish_queue(mission)
        return web.json_response({
            'ok': True,
            'mission': mission,
            'operation_id': mission.get('operation_id'),
            'revision': shared_status.revision,
        }, status=202)

    async def external_transfer(request):
        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        try:
            body = await request.json()
        except (ValueError, TypeError):
            return _json_error('请求必须是 JSON', 400)
        command = body.get('action') if isinstance(body, dict) else None
        if command not in ('forward', 'backward', 'return'):
            return _json_error('交接动作无效', 400)
        ident = request.match_info['mission_id']
        status = shared_status.get()
        feedback = (status.get('conveyor') or {}).get('external_plc') or {}
        required = 'SENSOR_STOPPED' if command == 'return' else 'WAIT_DIRECTION'
        if (status.get('mission_id') != ident or feedback.get('mission_id') != ident
                or feedback.get('phase') != required or status.get('estop_active')
                or time.monotonic() - status.get('status_mono', 0) > 2):
            return _json_error('当前任务未到达对应的外部 PLC 交接阶段', 409)
        queued = submit('external_transfer', ident + ':' + command)
        if isinstance(queued, web.Response):
            return queued
        return accepted(queued)

    async def plc_link_status(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        result = plc_link.view()
        result['sensor_phase'] = (shared_status.get().get('conveyor') or {}).get('plc_sensor_phase')
        response = web.json_response(result)
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def plc_link_update(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        try:
            body = await request.json()
        except (ValueError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        if not isinstance(body, dict):
            return _json_error('请求体必须是对象', 400)
        action = request.match_info['action']
        try:
            if action == 'heartbeat':
                result = plc_link.heartbeat(body, shared_status.get())
            elif action == 'disconnect':
                result = plc_link.disconnect(body)
            elif action == 'return':
                def enqueue(mission_id):
                    try:
                        command_bus.submit('plc_handoff_finish', mission_id)
                    except CommandQueueFull as error:
                        raise ApiError(str(error), 429, 'PLC_RETURN_QUEUE_FULL') from error
                result = plc_link.request_return(body, shared_status.get(), enqueue)
            elif action == 'reset-confirmed':
                result = plc_link.confirm_reset(body, shared_status.get())
            elif action == 'second-pick':
                def enqueue(mission_id):
                    try:
                        command_bus.submit('plc_second_pick_ack', mission_id)
                    except CommandQueueFull as error:
                        raise ApiError(str(error), 429, 'PLC_SECOND_PICK_QUEUE_FULL') from error
                result = plc_link.second_pick(body, shared_status.get(), enqueue)
            elif action == 'second-pick-failed':
                result = plc_link.second_pick_failed(body)
            elif action == 'progress':
                mission = None
                if body.get('phase') == 'STARTING_AGV':
                    if site_service is None or not isinstance(body.get('mission_id'), str):
                        return _json_error('缺少到站任务编号', 400)
                    mission = await asyncio.to_thread(
                        site_service.get_mission, body['mission_id'])
                result = plc_link.progress(body, shared_status.get(), mission)
            else:
                result = plc_link.operator(action, body.get('mission_id'), shared_status.get())
        except ApiError as error:
            return _api_error(error)
        return web.json_response(result)

    async def motion_readiness(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        kind = request.query.get('kind', 'NAV_ONLY')
        try:
            result = await asyncio.to_thread(site_service.readiness, kind)
        except ApiError as error:
            return _api_error(error)
        response = web.json_response(result)
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def capabilities(request):
        """Plan 50: staged/activated, software_ready/site_ready, contracts."""

        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            result = await asyncio.to_thread(site_service.capabilities)
        except ApiError as error:
            return _api_error(error)
        response = web.json_response(result)
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def mission_evidence(request):
        """Export one mission's frozen route, events and stop summary."""

        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await asyncio.to_thread(
                site_service.mission_evidence,
                request.match_info['mission_id'])
        except ApiError as error:
            return _api_error(error)
        response = web.json_response(payload)
        response.headers['Content-Disposition'] = (
            'attachment; filename="mission-{}.json"'.format(
                request.match_info['mission_id']))
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def imu_calibration(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        if payload.get('stationary_confirmed') is not True:
            return _json_error(
                '必须显式确认车辆物理静止（stationary_confirmed=true）', 400)
        request_id = payload.get('request_id')
        if request_id is not None and (
                not isinstance(request_id, str) or len(request_id) > 128):
            return _json_error('request_id 必须是不超过 128 字符的字符串', 400)
        command = submit('imu_calibrate', request_id or '')
        if isinstance(command, web.Response):
            return command
        return accepted(command, mission=None)

    async def imu_calibration_cancel(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        command = submit('imu_cancel')
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def imu_residual(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        action = 'imu_residual_allow'
        if request.match_info['decision'] == 'revoke':
            action = 'imu_residual_revoke'
        command = submit(action)
        if isinstance(command, web.Response):
            return command
        return accepted(command)

    async def list_missions(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            limit = int(request.query.get('limit', '50'))
        except ValueError:
            return _json_error('limit 必须是整数', 400)
        return web.json_response({
            'missions': await asyncio.to_thread(
                site_service.list_missions, limit),
        })

    async def get_mission(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            mission = await asyncio.to_thread(
                site_service.get_mission, request.match_info['mission_id'])
        except ApiError as error:
            return _api_error(error)
        return web.json_response({'mission': mission})

    async def cancel_mission(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            result = await asyncio.to_thread(
                site_service.cancel_mission,
                request.match_info['mission_id'], session_of(request).user)
        except ApiError as error:
            return _api_error(error)
        return web.json_response({'ok': True, **result}, status=202)

    async def check_localization(request):
        blocked = require(request, 'operator')
        if blocked is not None:
            return blocked
        if localization_quality is None:
            return _json_error('定位检查服务未启动', 503)
        problem = localization_quality.request()
        if problem:
            return _json_error(problem, 409)
        return web.json_response({'accepted': True}, status=202)

    async def initial_pose(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        try:
            result = await asyncio.to_thread(
                site_service.initial_pose,
                payload, session_of(request).user)
        except ApiError as error:
            return _api_error(error)
        return web.json_response({'ok': True, **result}, status=202)

    async def get_profiles(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await asyncio.to_thread(site_service.profiles)
        except ApiError as error:
            return _api_error(error)
        return web.json_response(payload)

    async def save_map(request):
        blocked = require(request, 'operator')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)
        try:
            result = await asyncio.to_thread(
                site_service.save_map,
                payload.get('name'), session_of(request).user)
        except ApiError as error:
            return _api_error(error)
        return web.json_response({'ok': True, **result}, status=202)

    async def start_profile(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            state = await asyncio.to_thread(
                site_service.start_profile,
                request.match_info['profile'], session_of(request).user)
        except (ApiError, ControlError) as error:
            return _api_error(error)
        return web.json_response({
            'ok': True,
            'mode': state.mode,
            'profile': state.profile,
            'revision': shared_status.revision,
        }, status=202)

    async def stop_profile(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            state = await asyncio.to_thread(
                site_service.stop_profile, session_of(request).user)
        except (ApiError, ControlError) as error:
            return _api_error(error)
        return web.json_response({
            'ok': True,
            'mode': state.mode,
            'profile': state.profile,
            'revision': shared_status.revision,
        }, status=202)

    async def get_events(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            limit = int(request.query.get('limit', '100'))
            since = request.query.get('since')
            since = float(since) if since is not None else None
        except ValueError:
            return _json_error('limit/since 参数无效', 400)
        return web.json_response({
            'events': await asyncio.to_thread(
                site_service.events, limit, since),
        })

    async def diagnostics(request):
        blocked = require(request, 'viewer')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        status = shared_status.get()
        dock_config = (docking_settings.snapshot()
                       if docking_settings is not None else None)
        dock_runtime = status.get('docking') or {}
        dock_fresh = 0 <= time.time() - dock_runtime.get('updated_at', 0) < 2.
        busy_reason = _threshold_busy_reason(
            status, teleop, arbiter, command_bus, plc_link,
            docking_runtime_fresh=dock_fresh,
            docking_runtime=dock_runtime)
        coarse_threshold = capture_cross_threshold_status(
            getattr(site_service, 'ordinary_config_path', None))
        coarse_threshold['editable'] = bool(
            coarse_threshold.get('editable') and not busy_reason)
        coarse_value_available = coarse_threshold.get('value_m') is not None
        if busy_reason and coarse_threshold.get('configured'):
            coarse_threshold['reason'] = busy_reason
        docking_threshold = {
            'configured': dock_config is not None,
            'editable': bool(dock_config is not None and coarse_value_available
                             and not busy_reason),
            'value': ((dock_config or {}).get('config') or {}).get(
                'line_entry_lateral_limit_m', 0.05),
            'min': 0.03,
            'max': 0.10,
            'correction_limit_deg': 10.0,
            'revision': (dock_config or {}).get('revision'),
            'reason': busy_reason or (
                '' if dock_config is not None else '精停配置不可用'),
        }
        return web.json_response({
            'performance_monitor': {**await asyncio.to_thread(monitor.status),
                                    'editable': not busy_reason and not monitor_update_active},
            'resources': await asyncio.to_thread(
                resource_snapshot, site_service.store.root),
            'visual': {
                'clients': visual_clients['count'],
                'max_clients': MAX_VISUAL_CLIENTS,
                'scan_clients': scan_buffer.client_count,
                'pose_clients': pose_buffer.client_count,
                'map_clients': (
                    map_buffer.client_count if map_buffer is not None else 0),
                # V3 S1: scan-stamp pairing is read-only diagnostics.  Its
                # counters are the evidence that the page showed the truth
                # instead of "newest scan + newest pose".
                'pairing_enabled': visual_feed is not None,
                'pairing': (
                    visual_feed.snapshot()
                    if visual_feed is not None else None),
            },
            'status': status,
            'thresholds': {
                'docking_entry_lateral_m': docking_threshold,
                'docking_entry_yaw_deg': {
                    'value': (dock_config or {}).get('mission_entry_yaw_deg'),
                    'min': DOCK_FIELDS['entry_max_yaw_deg'].minimum,
                    'max': DOCK_FIELDS['entry_max_yaw_deg'].maximum,
                    'step': DOCK_FIELDS['entry_max_yaw_deg'].step,
                },
                'coarse_capture_cross_m': {
                    'configured': coarse_value_available,
                    'editable': coarse_threshold.get('editable', False),
                    'value': coarse_threshold.get('value_m'),
                    'min': coarse_threshold.get('min_m', CAPTURE_CROSS_MIN_M),
                    'max': coarse_threshold.get('max_m', CAPTURE_CROSS_MAX_M),
                    'terminal_cross_m': coarse_threshold.get('terminal_cross_m'),
                    'config_id': coarse_threshold.get('config_id'),
                    'config_hash': coarse_threshold.get('config_hash'),
                    'reason': coarse_threshold.get('reason', ''),
                },
            },
            'clock_sync': {'available': clock_helper.is_file()
                                       and clock_reader.is_file() and bool(clock_pc),
                           'source_pc': clock_pc,
                           'https_port': request.app.get('clock_https_port')},
            'mode': site_service.modes.snapshot(),
            'control': arbiter.snapshot(),
            'profiles': await asyncio.to_thread(site_service.profiles),
            'autostart_modules': list(autostart_modules),
            'build': build,
        })

    def _threshold_busy_reason(status, teleop_manager, control_arbiter,
                               bus, link, *, docking_runtime_fresh,
                               docking_runtime):
        state = status.get('state')
        if (state not in ('IDLE', 'DOCKED') or status.get('mission_id')
                or status.get('route_active')):
            return '车辆或任务运行中，门限暂不可修改'
        if teleop_manager.snapshot().get('claimed'):
            return '手动驾驶正在使用控制权，门限暂不可修改'
        if status.get('estop_active'):
            return '急停状态下不能修改门限'
        if control_arbiter.snapshot().get('owner'):
            return '运动控制权已被占用，门限暂不可修改'
        if bus.pending():
            return '控制命令队列非空，门限暂不可修改'
        if link.vehicle_locked():
            return 'PLC 联动尚未结束，门限暂不可修改'
        if docking_runtime_fresh and docking_runtime.get('active'):
            return '精停任务仍在运行，门限暂不可修改'
        return ''

    async def switch_performance_monitor(request):
        nonlocal monitor_update_active
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        try:
            data = await request.json()
        except ValueError:
            data = None
        if not isinstance(data, dict) or type(data.get('enabled')) is not bool:
            return _json_error('enabled 必须为布尔值', 400)
        if active_mutations != 1 or monitor_update_active:
            return _json_error('已有控制操作正在执行', 409)
        status = shared_status.get()
        dock = status.get('docking') or {}
        busy = _threshold_busy_reason(status, teleop, arbiter, command_bus, plc_link,
                                     docking_runtime_fresh=True, docking_runtime=dock)
        if busy or time.monotonic() - status.get('status_mono', 0) > 2:
            return _json_error('车辆未空闲或状态过期，请稍后切换监控', 409)
        monitor_update_active = True
        work = asyncio.create_task(asyncio.to_thread(monitor.change, data['enabled']))
        try:
            result = await asyncio.shield(work)
            return web.json_response(result)
        except asyncio.CancelledError:
            await work
            raise
        except (RuntimeError, OSError, subprocess.SubprocessError) as error:
            return _json_error(f'监控切换失败：{error}', 503)
        finally:
            monitor_update_active = False

    async def update_diagnostic_thresholds(request):
        nonlocal threshold_update_active
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        if site_service is None:
            return site_unavailable()
        try:
            if request.content_length and request.content_length > 2048:
                raise ValueError('请求过大')
            payload = await request.json()
            if (not isinstance(payload, dict)
                    or not {'docking_entry_lateral_m',
                            'coarse_capture_cross_m'}.issubset(payload)):
                raise ValueError('必须同时提交精停入口和粗导航捕获门限')
            yaw_value = payload.get('docking_entry_yaw_deg')
            if 'docking_entry_yaw_deg' in payload:
                validate_entry_yaw_limit(yaw_value)
            docking_value = payload['docking_entry_lateral_m']
            coarse_value = payload['coarse_capture_cross_m']
            if any(isinstance(value, bool)
                   or not isinstance(value, (int, float))
                   or not math.isfinite(value)
                   for value in (docking_value, coarse_value)):
                raise ValueError('门限必须为有限数值')
            docking_value = float(docking_value)
            coarse_value = float(coarse_value)
            if not 0.03 <= docking_value <= 0.10:
                raise ValueError('精停入口横差门限必须在 0.03–0.10 m')
            expected_config = capture_cross_threshold_status(
                getattr(site_service, 'ordinary_config_path', None))
            if not expected_config.get('configured'):
                raise OrdinaryStopError(
                    'ORDINARY_STOP_CONFIG_INVALID',
                    expected_config.get('reason') or '粗导航配置不可用')
            if (coarse_value < expected_config['min_m']
                    or coarse_value > expected_config['max_m']):
                raise ValueError(
                    '粗导航捕获横差门限超出当前配置允许范围 '
                    f'{expected_config["min_m"]:.3f}–'
                    f'{expected_config["max_m"]:.3f} m')
        except (ValueError, TypeError, KeyError, OrdinaryStopError) as error:
            return _json_error(str(error), 400,
                               getattr(error, 'code', 'INVALID_THRESHOLD'))

        if threshold_update_active or active_mutations != 1:
            return _json_error('当前有其它控制操作，请稍后重试', 409,
                               'MUTATION_BUSY')
        status = shared_status.get()
        dock_runtime = status.get('docking') or {}
        dock_fresh = 0 <= time.time() - dock_runtime.get('updated_at', 0) < 2.
        busy_reason = _threshold_busy_reason(
            status, teleop, arbiter, command_bus, plc_link,
            docking_runtime_fresh=dock_fresh,
            docking_runtime=dock_runtime)
        if busy_reason:
            return _json_error(busy_reason, 409, 'VEHICLE_BUSY')
        if docking_settings is None:
            return _json_error('精停参数存储不可用', 503)
        expected_revision = payload.get('docking_revision')
        expected_coarse_hash = payload.get('coarse_config_hash')
        if (type(expected_revision) is not int
                or not isinstance(expected_coarse_hash, str)
                or not expected_coarse_hash):
            return _json_error('门限配置已变化，请刷新后再保存', 409,
                               'THRESHOLD_STALE')
        if docking_settings.snapshot().get('revision') != expected_revision:
            return _json_error('精停参数已变化，请刷新门限后再保存', 409,
                               'THRESHOLD_STALE')
        request_id = uuid.uuid4().hex
        threshold_update_active = True
        try:
            coarse_result = await asyncio.to_thread(
                update_capture_cross_threshold, coarse_value,
                getattr(site_service, 'ordinary_config_path', None),
                expected_coarse_hash)
            try:
                docking_settings.update_fields(
                    {'line_entry_lateral_limit_m': docking_value},
                    request_id, expected_revision=expected_revision, mission_entry_yaw_deg=yaw_value)
            except (ValueError, OSError) as error:
                try:
                    await asyncio.to_thread(
                        update_capture_cross_threshold,
                        expected_config['value_m'],
                        getattr(site_service, 'ordinary_config_path', None),
                        coarse_result.get('config_hash'))
                except (OrdinaryStopError, OSError):
                    logging.getLogger(__name__).exception(
                        'Could not roll back coarse navigation threshold')
                raise error
        except OrdinaryStopError as error:
            if error.code == 'ORDINARY_STOP_CONFIG_STALE':
                return _json_error(str(error), 409, error.code)
            return _api_error(error)
        except (ValueError, OSError) as error:
            return _json_error(str(error), 409, 'THRESHOLD_UPDATE_FAILED')
        finally:
            threshold_update_active = False
        return web.json_response({
            'ok': True,
            'message': '门限已保存，新创建的任务将采用更新后的值。',
            'thresholds': {
                'docking_entry_lateral_m': docking_value,
                'docking_entry_yaw_deg': docking_settings.snapshot()['mission_entry_yaw_deg'],
                'coarse_capture_cross_m': coarse_result['value_m'],
            },
        })

    async def sync_clock(request):
        nonlocal clock_busy
        blocked = require(request, 'admin')
        if blocked is not None:
            return blocked
        if request.headers.get('Origin') != f'{request.scheme}://{request.host}':
            return _json_error('校时请求来源无效', 403)
        if not clock_helper.is_file() or not clock_reader.is_file() or not clock_pc:
            return _json_error('板端校时组件未安装', 503)
        if not request.content_length or request.content_length > 1024:
            return _json_error('校时请求大小无效', 400)
        try:
            body = await request.json()
        except (ValueError, TypeError):
            return _json_error('校时请求格式无效', 400)
        if body != {}:
            return _json_error('校时只使用已配置的站控电脑时间，请刷新页面', 400)
        if clock_busy or active_mutations != 1:
            return _json_error('板卡有操作正在处理，请稍后再试', 409)
        clock_busy = True

        async def set_clock():
            nonlocal clock_busy
            try:
                status = shared_status.get()
                if (status.get('state') not in ('IDLE', 'DOCKED')
                        or status.get('mode') != 'IDLE' or status.get('mission_id')
                        or status.get('route_active') or status.get('base_available')
                        or arbiter.snapshot().get('owner') or teleop.snapshot()['claimed']
                        or (status.get('docking') or {}).get('active') or command_bus.pending()):
                    return None, _json_error('请先退出运行模式并停止底盘、定位和传感器服务，再校时', 409)
                result = await asyncio.to_thread(
                    subprocess.run, ['/usr/bin/python3', '-I', clock_reader.as_posix(),
                                     clock_pc, '--manual'],
                    text=True, capture_output=True, timeout=16)
                return result, None
            finally:
                clock_busy = False

        try:
            result, rejection = await asyncio.shield(asyncio.create_task(set_clock()))
        except (OSError, subprocess.TimeoutExpired):
            return _json_error('无法确认校时结果，请刷新并核对板卡时间', 503)
        if rejection is not None:
            return rejection
        if result.returncode == 3:
            return _json_error('请先停止底盘、相机、雷达和导航相关服务，再校时', 409)
        if result.returncode == 5:
            return _json_error('系统时间已处理，但写入 RTC 失败；请检查硬件时钟', 503)
        if result.returncode != 0:
            return _json_error(f'校时失败，请检查站控电脑 {clock_pc} 的网络和板端校时组件', 503)
        return web.json_response({'ok': True, 'server_time': time.time()})

    async def export_snapshot(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        snapshot = await asyncio.to_thread(
            site_service.store.export_snapshot)
        return web.json_response(snapshot)

    async def import_legacy_stations(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        stations_path = Path(routes_dir) / 'stations.yaml'
        try:
            saved = await asyncio.to_thread(
                site_service.import_legacy_stations,
                stations_path, session_of(request).user)
        except ApiError as error:
            return _api_error(error)
        return web.json_response({
            'ok': True,
            'graph': graph_to_dict(saved),
        })

    async def backup_snapshot(request):
        blocked = require(request, 'admin')
        if blocked:
            return blocked
        if site_service is None:
            return site_unavailable()
        path = await asyncio.to_thread(
            site_service.store.backup, session_of(request).user)
        return web.json_response({'ok': True, 'path': path}, status=202)

    async def v1_estop(request):
        return await emergency_stop(request)

    async def v1_reset(request):
        return await reset_emergency_stop(request)

    app.router.add_get('/', index)
    app.router.add_get('/status', selfcheck)
    app.router.add_get('/api/health', health)
    app.router.add_get('/api/v1/health', health)
    app.router.add_get('/api/v1/status', get_status)
    app.router.add_get('/api/v1/auth/session', auth_session)
    app.router.add_post('/api/v1/auth/login', auth_login)
    app.router.add_post('/api/v1/auth/logout', auth_logout)
    app.router.add_get('/api/v1/maps', list_maps)
    app.router.add_post('/api/v1/maps', upload_map)
    app.router.add_post(
        '/api/v1/maps/{map_id}/{revision}/activate', activate_map)
    app.router.add_get(
        '/api/v1/maps/{map_id}/{revision}/image', map_image)
    app.router.add_get(
        '/api/v1/maps/{map_id}/{revision}/preview.png', map_preview)
    app.router.add_get(
        '/api/v1/maps/{map_id}/{revision}/download', map_download)
    app.router.add_get('/api/v1/graph', get_graph)
    app.router.add_put('/api/v1/graph', put_graph)
    app.router.add_put('/api/v1/docks/{node_id}/plc-binding', put_dock_plc)
    app.router.add_post('/api/v1/routes/plan', plan_route)
    app.router.add_get('/api/v1/missions', list_missions)
    app.router.add_post('/api/v1/missions', create_mission)
    app.router.add_get('/api/v1/plc-link', plc_link_status)
    app.router.add_post('/api/v1/plc-link/{action:heartbeat|progress|cancel|confirm-stop|disconnect|return|reset-confirmed|second-pick|second-pick-failed}',
                        plc_link_update)
    app.router.add_get('/api/v1/motion/readiness', motion_readiness)
    app.router.add_get('/api/v1/capabilities', capabilities)
    app.router.add_get(
        '/api/v1/missions/{mission_id}/evidence', mission_evidence)
    app.router.add_post('/api/v1/imu/calibration', imu_calibration)
    app.router.add_post(
        '/api/v1/imu/calibration/cancel', imu_calibration_cancel)
    app.router.add_post(
        '/api/v1/imu/residual/{decision}', imu_residual)
    app.router.add_post('/api/v1/missions/{mission_id}/external-transfer', external_transfer)
    app.router.add_get('/api/v1/missions/{mission_id}', get_mission)
    app.router.add_post(
        '/api/v1/missions/{mission_id}/cancel', cancel_mission)
    app.router.add_post(
        '/api/v1/localization/initial-pose', initial_pose)
    app.router.add_post('/api/v1/localization/check', check_localization)
    app.router.add_post('/api/v1/mapping/save', save_map)
    app.router.add_get('/api/v1/profiles', get_profiles)
    app.router.add_post(
        '/api/v1/profiles/{profile}/start', start_profile)
    app.router.add_post(
        '/api/v1/profiles/{profile}/stop', stop_profile)
    app.router.add_get('/api/v1/events', get_events)
    app.router.add_get('/api/v1/diagnostics', diagnostics)
    app.router.add_post('/api/v1/diagnostics/performance-monitor', switch_performance_monitor)
    app.router.add_post('/api/v1/diagnostics/thresholds',
                        update_diagnostic_thresholds)
    app.router.add_post('/api/v1/clock/sync', sync_clock)
    app.router.add_get('/api/v1/export', export_snapshot)
    app.router.add_post('/api/v1/backup', backup_snapshot)
    app.router.add_post(
        '/api/v1/legacy/stations/import', import_legacy_stations)
    app.router.add_post('/api/v1/estop', v1_estop)
    app.router.add_post('/api/v1/estop/reset', v1_reset)
    app.router.add_post('/api/v1/stop/recheck', recheck_stop)
    app.router.add_get('/api/status', get_status)
    app.router.add_post('/api/tasks', create_task)
    app.router.add_post('/api/v1/tasks', create_task)
    app.router.add_post('/api/tasks/fine', fine_docking)
    app.router.add_post('/api/tasks/cancel', cancel_task)
    app.router.add_post('/api/emergency-stop', emergency_stop)
    app.router.add_post('/api/emergency-stop/reset', reset_emergency_stop)
    app.router.add_get('/api/modules', get_modules)
    app.router.add_get('/api/v1/modules', get_modules)
    app.router.add_post('/api/modules/all/{action}', control_all_modules)
    app.router.add_post('/api/v1/modules/all/{action}', control_all_modules)
    app.router.add_post('/api/modules/{name}/{action}', control_module)
    app.router.add_post('/api/v1/modules/{name}/{action}', control_module)
    app.router.add_get('/api/modules/{name}/logs', get_module_logs)
    app.router.add_get('/api/v1/modules/{name}/logs', get_module_logs)
    app.router.add_get('/ws/status', status_socket)
    app.router.add_get('/ws/visual', visual_socket)
    app.router.add_get('/ws/map', map_socket)
    app.router.add_get('/ws/teleop', teleop_socket)
    register_docking_api(app, shared_status, docking_settings, camera_preview,
                         require, submit, accepted, fine_docking,
                         site_service=site_service)
    if conveyor_store is not None:
        register_conveyor_api(app, shared_status, conveyor_store,
                              require, submit, accepted, plc_link.allow_belt,
                              plc_link.handoff_id)
    app.router.add_static('/static', web_root, show_index=False)
    return app
