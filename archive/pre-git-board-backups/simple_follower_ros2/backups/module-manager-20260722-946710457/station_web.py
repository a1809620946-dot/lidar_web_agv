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
