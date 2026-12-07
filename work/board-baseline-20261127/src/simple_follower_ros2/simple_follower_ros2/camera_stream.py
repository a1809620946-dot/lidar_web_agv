#!/usr/bin/env python3
"""Optional low-rate MJPEG camera stream, independent of station_web.

Subscribes to a CompressedImage topic (default
``/camera/color/image_raw/compressed``) and serves the latest frame to at most
two clients.  It never imports StationController and cannot publish /cmd_vel.
"""

import asyncio
import os
import signal
import threading

from aiohttp import web
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from simple_follower_ros2.web_backend.camera import FrameBuffer


DEFAULT_PORT = 8090
DEFAULT_TOPIC = '/camera/color/image_raw/compressed'
BOUNDARY = 'frame'


class CameraNode(Node):
    def __init__(self, buffer, topic):
        super().__init__('camera_stream')
        self._buffer = buffer
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            CompressedImage, topic, self._on_image, qos)

    def _on_image(self, message):
        self._buffer.update(bytes(message.data))


def create_app(buffer):
    app = web.Application(client_max_size=4096)

    async def health(_request):
        return web.json_response({
            'ok': True,
            'clients': buffer.clients,
            'seq': buffer.seq,
            'max_clients': 2,
        })

    async def stream(_request):
        if not buffer.add_client():
            return web.json_response(
                {'ok': False, 'message': '视频客户端已满'}, status=503)
        response = web.StreamResponse(
            headers={
                'Content-Type': (
                    f'multipart/x-mixed-replace; boundary={BOUNDARY}'),
                'Cache-Control': 'no-store',
            })
        await response.prepare(_request)
        last_seq = None
        try:
            while True:
                frame = buffer.latest(after_seq=last_seq)
                if frame is not None:
                    last_seq = frame['seq']
                    header = (
                        f'--{BOUNDARY}\r\n'
                        'Content-Type: image/jpeg\r\n'
                        f"Content-Length: {len(frame['data'])}\r\n\r\n"
                    ).encode('ascii')
                    await response.write(header + frame['data'] + b'\r\n')
                await asyncio.sleep(0.2)
        except (ConnectionResetError, asyncio.CancelledError):
            pass
        finally:
            buffer.remove_client()
        return response

    app.router.add_get('/health', health)
    app.router.add_get('/stream', stream)
    return app


async def _serve(buffer, host, port, stop):
    runner = web.AppRunner(create_app(buffer))
    await runner.setup()
    site = web.TCPSite(runner, host, port)
    await site.start()
    print(f'[camera_stream] http://{host}:{port}/stream')
    try:
        while not stop.is_set():
            await asyncio.sleep(0.2)
    finally:
        await runner.cleanup()


def main():
    host = os.environ.get('S100_CAMERA_HOST', '0.0.0.0')
    port = int(os.environ.get('S100_CAMERA_PORT', DEFAULT_PORT))
    topic = os.environ.get('S100_CAMERA_TOPIC', DEFAULT_TOPIC)
    buffer = FrameBuffer(max_clients=2)
    rclpy.init()
    node = CameraNode(buffer, topic)
    spin_thread = threading.Thread(
        target=_spin, args=(node,), daemon=True)
    spin_thread.start()
    stop = threading.Event()
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    for signum in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(signum, stop.set)
    try:
        loop.run_until_complete(_serve(buffer, host, port, stop))
    finally:
        node.destroy_node()
        rclpy.shutdown()
        loop.close()


def _spin(node):
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


if __name__ == '__main__':
    main()
