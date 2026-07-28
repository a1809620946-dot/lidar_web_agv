#!/usr/bin/env python3
"""HTTP/WebSocket control surface for the S100 station controller."""

import asyncio
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

from aiohttp import WSMsgType, web
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan

from simple_follower_ros2.station_demo import STATIONS, StationController
from simple_follower_ros2.teleop import (
    TeleopError,
    TeleopManager,
    TeleopRateLimiter,
)


DEFAULT_HOST = '0.0.0.0'
DEFAULT_PORT = 8088
SYSTEMCTL = '/usr/bin/systemctl'
JOURNALCTL = '/usr/bin/journalctl'
PGREP = '/usr/bin/pgrep'
MODULES = {
    'base': {
        'label': '底盘',
        'service': 's100-base.service',
        'ready_key': 'base_available',
        'process_pattern': 'turn_on_wheeltec_robot.launch.py',
    },
    'lidar': {
        'label': '雷达',
        'service': 's100-lidar.service',
        'ready_key': 'lidar_available',
        'process_pattern': 'wheeltec_lidar.launch.py',
    },
    'camera': {
        'label': '相机',
        'service': 's100-camera.service',
        'ready_key': 'camera_available',
        'process_pattern': 'wheeltec_camera.launch.py',
    },
}
MODULE_ORDER = ('base', 'lidar', 'camera')
MAX_SCAN_POINTS = 360
SCAN_SEND_HZ = 10
SCAN_STALE_SECONDS = 1.0
POSE_STALE_SECONDS = 5.0
TELEOP_SEND_TIMEOUT_SECONDS = 0.1
LIVE_TELEOP_ALLOWED_STATES = ('IDLE', 'DOCKED')
NO_STORE_WEB_PATHS = frozenset((
    '/',
    '/static/app.css',
    '/static/app.js',
    '/static/teleop.js',
    '/static/visualization.js',
))


class ModuleControlError(RuntimeError):
    def __init__(self, message, status=500):
        super().__init__(message)
        self.status = status


class ScanBuffer:
    """Thread-safe, single-frame scan cache for the browser-only data path."""

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = 0
        self._seq = 0
        self._frame = None

    def add_client(self):
        with self._lock:
            self._clients += 1

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    def update(self, message):
        with self._lock:
            if self._clients == 0:
                return

        source_count = len(message.ranges)
        stride = max(1, math.ceil(source_count / MAX_SCAN_POINTS))
        filtered_ranges = []
        for index in range(0, source_count, stride):
            distance = message.ranges[index]
            if (not math.isfinite(distance) or distance < message.range_min
                    or distance > message.range_max):
                filtered_ranges.append(None)
            else:
                filtered_ranges.append(round(float(distance), 4))

        stamp = message.header.stamp
        with self._lock:
            self._seq += 1
            self._frame = {
                'seq': self._seq,
                'received_at': time.monotonic(),
                'stamp': stamp.sec + stamp.nanosec / 1e9,
                'frame_id': message.header.frame_id or 'laser',
                'angle_min': float(message.angle_min),
                'angle_increment': float(message.angle_increment),
                'stride': stride,
                'range_min': float(message.range_min),
                'range_max': float(message.range_max),
                'ranges': tuple(filtered_ranges),
            }

    def latest(self):
        with self._lock:
            if (self._frame is None or
                    time.monotonic() - self._frame['received_at'] > SCAN_STALE_SECONDS):
                return None
            return dict(self._frame)


class PoseBuffer:
    """Latest AMCL pose only; no TF graph, history, or transform forwarding."""

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = 0
        self._seq = 0
        self._pose = None

    def add_client(self):
        with self._lock:
            self._clients += 1

    def remove_client(self):
        with self._lock:
            self._clients = max(0, self._clients - 1)

    def update(self, message):
        with self._lock:
            if self._clients == 0:
                return
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        position = message.pose.pose.position
        with self._lock:
            self._seq += 1
            self._pose = {
                'seq': self._seq,
                'received_at': time.monotonic(),
                'frame_id': message.header.frame_id or 'map',
                'x': round(float(position.x), 4),
                'y': round(float(position.y), 4),
                'yaw': round(yaw, 5),
            }

    def latest(self):
        with self._lock:
            if self._pose is None:
                return None
            pose = dict(self._pose)
        pose['stale'] = time.monotonic() - pose['received_at'] > POSE_STALE_SECONDS
        return pose


def _attach_visual_subscriptions(controller, scan_buffer, pose_buffer):
    sensor_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    controller.web_scan_subscription = controller.create_subscription(
        LaserScan, '/scan', scan_buffer.update, sensor_qos)
    controller.web_pose_subscription = controller.create_subscription(
        PoseWithCovarianceStamped, '/amcl_pose', pose_buffer.update, sensor_qos)


def _run_command(command, timeout=15):
    environment = os.environ.copy()
    environment['LC_ALL'] = 'C'
    return subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
        timeout=timeout,
        env=environment,
    )


def _service_properties(service):
    try:
        result = _run_command([
            SYSTEMCTL, 'show', service,
            '--property=ActiveState',
            '--property=SubState',
            '--property=MainPID',
        ], timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return {'ActiveState': 'unknown', 'SubState': 'unknown', 'MainPID': '0'}

    properties = {'ActiveState': 'unknown', 'SubState': 'unknown', 'MainPID': '0'}
    if result.returncode == 0:
        for line in result.stdout.splitlines():
            key, separator, value = line.partition('=')
            if separator and key in properties:
                properties[key] = value
    return properties


def _module_snapshot(name, status):
    config = MODULES[name]
    properties = _service_properties(config['service'])
    active_state = properties['ActiveState']
    managed = active_state in ('active', 'activating', 'deactivating')
    ready = bool(status.get(config['ready_key']))
    external = False
    if not managed and ready:
        if name in ('base', 'lidar') and status.get('nav_available'):
            external = True
        else:
            try:
                external = _run_command(
                    [PGREP, '-f', config['process_pattern']], timeout=3).returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                external = False

    if active_state == 'failed':
        state = 'failed'
    elif managed and ready:
        state = 'running'
    elif managed:
        state = 'starting'
    elif external:
        state = 'external'
    else:
        state = 'stopped'

    try:
        pid = int(properties['MainPID'])
    except ValueError:
        pid = 0
    return {
        'name': name,
        'label': config['label'],
        'service': config['service'],
        'state': state,
        'ready': ready,
        'managed': managed,
        'pid': pid,
    }


def _modules_payload(shared_status):
    status = shared_status.get()
    return {
        'modules': [_module_snapshot(name, status) for name in MODULE_ORDER],
        'nav_available': bool(status.get('nav_available')),
        'server_time': time.time(),
    }


def _control_module(name, action, shared_status):
    if name not in MODULES or action not in ('start', 'stop', 'restart'):
        raise ModuleControlError('未知模块或操作', 404)

    status = shared_status.get()
    snapshot = _module_snapshot(name, status)
    if action == 'start':
        if snapshot['managed']:
            return snapshot
        if snapshot['state'] == 'external':
            raise ModuleControlError(
                f"{snapshot['label']}由外部进程运行，未重复启动", 409)
    else:
        if not snapshot['managed']:
            raise ModuleControlError(
                f"{snapshot['label']}不是由网页服务启动，不能在此停止", 409)
        if name in ('base', 'lidar') and status.get('nav_available'):
            raise ModuleControlError('NAV2 正在运行，请先手动停止 NAV2', 409)

    try:
        result = _run_command(
            ['sudo', '-n', SYSTEMCTL, action, MODULES[name]['service']],
            timeout=25,
        )
    except subprocess.TimeoutExpired as error:
        raise ModuleControlError(f'{snapshot["label"]}操作超时') from error
    except OSError as error:
        raise ModuleControlError(f'{snapshot["label"]}控制命令不可用') from error
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip()
        raise ModuleControlError(detail or f'{snapshot["label"]}操作失败')
    return _module_snapshot(name, shared_status.get())


def _control_all(action, shared_status):
    if action not in ('start', 'stop'):
        raise ModuleControlError('未知批量操作', 404)
    status = shared_status.get()
    if action == 'stop' and status.get('nav_available'):
        raise ModuleControlError('NAV2 正在运行，请先手动停止 NAV2', 409)

    names = MODULE_ORDER if action == 'start' else tuple(reversed(MODULE_ORDER))
    results = []
    for name in names:
        snapshot = _module_snapshot(name, shared_status.get())
        if action == 'start' and (
                snapshot['managed'] or snapshot['state'] == 'external'):
            results.append(snapshot)
            continue
        if action == 'stop' and not snapshot['managed']:
            results.append(snapshot)
            continue
        results.append(_control_module(name, action, shared_status))
    return results


def _module_logs(name, lines):
    if name not in MODULES:
        raise ModuleControlError('未知模块', 404)
    line_count = max(20, min(int(lines), 300))
    try:
        result = _run_command([
            JOURNALCTL, '-u', MODULES[name]['service'],
            '-n', str(line_count), '--no-pager', '-o', 'short-iso',
        ], timeout=8)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ModuleControlError('读取模块日志失败') from error
    if result.returncode != 0:
        raise ModuleControlError((result.stderr or '读取模块日志失败').strip())
    return result.stdout[-64 * 1024:]


class SharedStatus:
    def __init__(self):
        self._lock = threading.Lock()
        self._data = {
            'state': 'STARTING',
            'target_station': None,
            'marker_distance': 0.0,
            'marker_offset': 0.0,
            'marker_visible': False,
            'fine_marker_seen': False,
            'dock_stable_count': 0,
            'estop_active': False,
            'nav_available': False,
            'base_available': False,
            'lidar_available': False,
            'camera_available': False,
            'aruco_available': False,
            'last_message': '服务启动中',
            'server_time': time.time(),
        }

    def update(self, data):
        snapshot = dict(data)
        snapshot['server_time'] = time.time()
        with self._lock:
            self._data = snapshot

    def get(self):
        with self._lock:
            return dict(self._data)


def _json_error(message, status):
    return web.json_response({'ok': False, 'message': message}, status=status)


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


def create_app(controller, shared_status, scan_buffer, pose_buffer,
               teleop_manager=None):
    app = web.Application(
        client_max_size=16 * 1024,
        middlewares=[_frontend_cache_control],
    )
    web_root = Path(__file__).resolve().parent / 'web'
    teleop = teleop_manager or TeleopManager.from_environment()

    async def index(_request):
        response = web.FileResponse(web_root / 'index.html')
        response.headers['Cache-Control'] = 'no-store'
        return response

    async def get_status(_request):
        return web.json_response(shared_status.get())

    async def health(_request):
        status = shared_status.get()
        return web.json_response({
            'ok': True,
            'state': status['state'],
            'nav_available': status['nav_available'],
        })

    async def create_task(request):
        try:
            payload = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            return _json_error('请求必须是 JSON', 400)

        station = str(payload.get('station', '')).lower()
        if station not in STATIONS:
            return _json_error('站点必须是 a、b 或 c', 400)
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)

        status = shared_status.get()
        if status['estop_active']:
            return _json_error('急停已锁定，请先复位', 423)
        if status['state'] in ('COARSE', 'FINE', 'CANCELING'):
            return _json_error(f"当前状态为 {status['state']}，不能发起新任务", 409)

        controller.enqueue_command('navigate', station)
        return web.json_response({'ok': True, 'accepted': station}, status=202)

    async def fine_docking(_request):
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)
        status = shared_status.get()
        if status['estop_active']:
            return _json_error('急停已锁定，请先复位', 423)
        if status['state'] in ('COARSE', 'FINE', 'CANCELING'):
            return _json_error(f"当前状态为 {status['state']}，不能进入精停", 409)
        if not status['camera_available']:
            return _json_error('相机图像话题未就绪，请先启动相机', 409)
        if not status['aruco_available']:
            return _json_error('ArUco 检测节点未就绪', 409)
        controller.enqueue_command('fine')
        return web.json_response({'ok': True}, status=202)

    async def cancel_task(_request):
        controller.enqueue_command('cancel')
        return web.json_response({'ok': True}, status=202)

    async def emergency_stop(_request):
        controller.enqueue_command('estop')
        return web.json_response({'ok': True}, status=202)

    async def reset_emergency_stop(_request):
        controller.enqueue_command('reset_estop')
        return web.json_response({'ok': True}, status=202)

    async def get_modules(_request):
        payload = await asyncio.to_thread(_modules_payload, shared_status)
        return web.json_response(payload)

    async def control_module(request):
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)
        name = request.match_info['name']
        action = request.match_info['action']
        try:
            result = await asyncio.to_thread(
                _control_module, name, action, shared_status)
        except ModuleControlError as error:
            return _json_error(str(error), error.status)
        return web.json_response({'ok': True, 'module': result}, status=202)

    async def control_all_modules(request):
        if teleop.snapshot()['claimed']:
            return _json_error('手动驾驶已占用控制权，请先退出', 409)
        action = request.match_info['action']
        try:
            results = await asyncio.to_thread(
                _control_all, action, shared_status)
        except ModuleControlError as error:
            return _json_error(str(error), error.status)
        return web.json_response({'ok': True, 'modules': results}, status=202)

    async def get_module_logs(request):
        name = request.match_info['name']
        try:
            logs = await asyncio.to_thread(
                _module_logs, name, request.query.get('lines', '120'))
        except (ValueError, ModuleControlError) as error:
            status = error.status if isinstance(error, ModuleControlError) else 400
            return _json_error(str(error), status)
        return web.json_response({'ok': True, 'name': name, 'logs': logs})

    async def status_socket(request):
        socket = web.WebSocketResponse(heartbeat=15, receive_timeout=45)
        await socket.prepare(request)
        previous = None
        try:
            while not socket.closed:
                current = shared_status.get()
                if current != previous:
                    await socket.send_json(current)
                    previous = current
                try:
                    message = await socket.receive(timeout=0.25)
                except asyncio.TimeoutError:
                    continue
                if message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                    break
        finally:
            await socket.close()
        return socket

    async def visual_socket(request):
        socket = web.WebSocketResponse(heartbeat=15, receive_timeout=45)
        await socket.prepare(request)
        scan_buffer.add_client()
        pose_buffer.add_client()
        previous_signature = None
        last_sent_at = 0.0
        min_interval = 1.0 / SCAN_SEND_HZ
        try:
            while not socket.closed:
                scan = scan_buffer.latest()
                pose = pose_buffer.latest()
                signature = (
                    scan['seq'] if scan else None,
                    pose['seq'] if pose else None,
                    bool(pose and pose['stale']),
                )
                now = time.monotonic()
                if ((signature != previous_signature and now - last_sent_at >= min_interval)
                        or now - last_sent_at >= 1.0):
                    await socket.send_json({'type': 'visual', 'scan': scan, 'pose': pose})
                    previous_signature = signature
                    last_sent_at = now
                try:
                    message = await socket.receive(timeout=0.05)
                except asyncio.TimeoutError:
                    continue
                if message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                    break
        finally:
            scan_buffer.remove_client()
            pose_buffer.remove_client()
            await socket.close()
        return socket

    async def teleop_socket(request):
        socket = web.WebSocketResponse(
            heartbeat=15,
            max_msg_size=2048,
        )
        await socket.prepare(request)
        client_id = uuid.uuid4().hex
        claimed = False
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

            try:
                teleop.claim(client_id)
            except TeleopError as error:
                await close_with_error(
                    error.code,
                    '另一个页面正在使用手动驾驶',
                    4003,
                )
                return socket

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
            if not socket.closed:
                await socket.close()
        return socket

    app.router.add_get('/', index)
    app.router.add_get('/api/health', health)
    app.router.add_get('/api/status', get_status)
    app.router.add_post('/api/tasks', create_task)
    app.router.add_post('/api/tasks/fine', fine_docking)
    app.router.add_post('/api/tasks/cancel', cancel_task)
    app.router.add_post('/api/emergency-stop', emergency_stop)
    app.router.add_post('/api/emergency-stop/reset', reset_emergency_stop)
    app.router.add_get('/api/modules', get_modules)
    app.router.add_post('/api/modules/all/{action}', control_all_modules)
    app.router.add_post('/api/modules/{name}/{action}', control_module)
    app.router.add_get('/api/modules/{name}/logs', get_module_logs)
    app.router.add_get('/ws/status', status_socket)
    app.router.add_get('/ws/visual', visual_socket)
    app.router.add_get('/ws/teleop', teleop_socket)
    app.router.add_static('/static', web_root, show_index=False)
    return app


async def _serve(controller, shared_status, scan_buffer, pose_buffer,
                 teleop_manager, stop_event, ready_event, host, port):
    runner = web.AppRunner(create_app(
        controller, shared_status, scan_buffer, pose_buffer,
        teleop_manager=teleop_manager))
    await runner.setup()
    site = web.TCPSite(runner, host, port)
    await site.start()
    ready_event.set()
    print(f'[station_web] Open http://192.168.100.1:{port}')
    try:
        while not stop_event.is_set():
            await asyncio.sleep(0.2)
    finally:
        await runner.cleanup()


def _run_server(controller, shared_status, scan_buffer, pose_buffer,
                teleop_manager, stop_event, ready_event, host, port):
    try:
        asyncio.run(_serve(
            controller, shared_status, scan_buffer, pose_buffer,
            teleop_manager, stop_event, ready_event, host, port))
    except Exception as error:
        shared_status.update({
            **shared_status.get(),
            'state': 'ERROR',
            'last_message': f'Web 服务启动失败: {error}',
        })
        ready_event.set()
        stop_event.set()
        print(f'[station_web] Server failed: {error}')


def _start_aruco():
    command = [
        'ros2', 'launch', 'aruco_ros', 'single.launch.py',
        'marker_size:=0.1', 'marker_id:=582',
    ]
    process = subprocess.Popen(command, start_new_session=True)
    time.sleep(2)
    if process.poll() is not None:
        raise RuntimeError(f'ArUco exited with code {process.returncode}')
    return process


def _stop_process_group(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)


def main():
    host = os.environ.get('STATION_WEB_HOST', DEFAULT_HOST)
    port = int(os.environ.get('STATION_WEB_PORT', DEFAULT_PORT))
    stop_event = threading.Event()
    ready_event = threading.Event()
    shared_status = SharedStatus()
    teleop_manager = TeleopManager.from_environment()
    aruco_process = None

    rclpy.init()
    controller = StationController(enable_keyboard=False)
    controller.configure_web_teleop(teleop_manager)
    scan_buffer = ScanBuffer()
    pose_buffer = PoseBuffer()
    _attach_visual_subscriptions(controller, scan_buffer, pose_buffer)

    try:
        aruco_process = _start_aruco()
        server_thread = threading.Thread(
            target=_run_server,
            args=(controller, shared_status, scan_buffer, pose_buffer,
                  teleop_manager, stop_event, ready_event, host, port),
            daemon=True,
        )
        server_thread.start()
        ready_event.wait(timeout=8)

        def stop(_signal=None, _frame=None):
            controller.shutdown()
            stop_event.set()

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)

        while controller.running and not stop_event.is_set():
            if aruco_process.poll() is not None:
                raise RuntimeError(
                    f'ArUco exited with code {aruco_process.returncode}')
            controller.spin_once()
            shared_status.update(controller.status_snapshot())
    except KeyboardInterrupt:
        pass
    finally:
        controller.shutdown()
        shared_status.update(controller.status_snapshot())
        stop_event.set()
        _stop_process_group(aruco_process)
        controller.destroy_node()
        rclpy.shutdown()
        print('[station_web] Stopped')


if __name__ == '__main__':
    main()
