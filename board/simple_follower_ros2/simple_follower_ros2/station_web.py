#!/usr/bin/env python3
"""HTTP/WebSocket control surface for the S100 station controller."""

import asyncio
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from aiohttp import WSMsgType, web
import rclpy

from simple_follower_ros2.station_demo import STATIONS, StationController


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


class ModuleControlError(RuntimeError):
    def __init__(self, message, status=500):
        super().__init__(message)
        self.status = status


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


def create_app(controller, shared_status):
    app = web.Application(client_max_size=16 * 1024)
    web_root = Path(__file__).resolve().parent / 'web'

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

        status = shared_status.get()
        if status['estop_active']:
            return _json_error('急停已锁定，请先复位', 423)
        if status['state'] in ('COARSE', 'FINE', 'CANCELING'):
            return _json_error(f"当前状态为 {status['state']}，不能发起新任务", 409)

        controller.enqueue_command('navigate', station)
        return web.json_response({'ok': True, 'accepted': station}, status=202)

    async def fine_docking(_request):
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
        name = request.match_info['name']
        action = request.match_info['action']
        try:
            result = await asyncio.to_thread(
                _control_module, name, action, shared_status)
        except ModuleControlError as error:
            return _json_error(str(error), error.status)
        return web.json_response({'ok': True, 'module': result}, status=202)

    async def control_all_modules(request):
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
    app.router.add_static('/static', web_root, show_index=False)
    return app


async def _serve(controller, shared_status, stop_event, ready_event, host, port):
    runner = web.AppRunner(create_app(controller, shared_status))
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


def _run_server(controller, shared_status, stop_event, ready_event, host, port):
    try:
        asyncio.run(_serve(
            controller, shared_status, stop_event, ready_event, host, port))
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
    aruco_process = None

    rclpy.init()
    controller = StationController(enable_keyboard=False)

    try:
        aruco_process = _start_aruco()
        server_thread = threading.Thread(
            target=_run_server,
            args=(controller, shared_status, stop_event, ready_event, host, port),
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
