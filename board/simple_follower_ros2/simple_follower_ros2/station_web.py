#!/usr/bin/env python3
"""Composition root for the S100 station Web control surface.

ROS ownership stays here: this thread is the only writer of
``StationController``.  HTTP/WebSocket handlers live in ``web_backend`` and
submit commands through a bounded command bus. ArUco may run as a separate
service or an explicitly started, unprivileged commissioning child process.
Detector failure never terminates the Web service.
"""

import asyncio
import os
import signal
import threading
import time

from aiohttp import web
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan

from simple_follower_ros2.station_demo import (
    ROUTES_DIR,
    STATIONS,
    StationController,
)
from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.docking_debug import DockingSettings, CameraPreview
from simple_follower_ros2.docking_runtime import DockingRuntime
from simple_follower_ros2.teleop import TeleopManager
from simple_follower_ros2.web_backend.app import create_app
from simple_follower_ros2.web_backend.commands import CommandBus
from simple_follower_ros2.web_backend.control import (
    ControlArbiter,
    ModeManager,
)
from simple_follower_ros2.web_backend.modules import SystemdGateway
from simple_follower_ros2.web_backend.pose_gate import PoseGate
from simple_follower_ros2.web_backend.security import (
    SecurityConfigError,
    SecurityManager,
)
from simple_follower_ros2.web_backend.site_service import SiteService
from simple_follower_ros2.web_backend.state import SharedStatus
from simple_follower_ros2.web_backend.streams import (
    MapBuffer,
    PoseBuffer,
    ScanBuffer,
)


DEFAULT_HOST = '0.0.0.0'
DEFAULT_PORT = 8088

# The Web service owns the ROS module lifecycle.  s100-base / s100-lidar stay
# disabled in systemd; station_web starts them a few seconds after the HTTP
# server is up, so a power cycle gives a page that is already useful and one
# place (this service) that can still stop them.  Override with
# STATION_AUTOSTART_MODULES="" to disable, or e.g. "lidar" / "base,lidar,camera".
AUTOSTART_MODULES = tuple(
    item.strip()
    for item in os.environ.get(
        'STATION_AUTOSTART_MODULES', 'base,lidar').split(',')
    if item.strip()
)
AUTOSTART_DELAY_SECONDS = 3.0


def _build_stamp():
    """Deploy timestamp of the served page, for /api/v1/health."""
    try:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            'web', 'index.html')
        return time.strftime('%Y-%m-%d %H:%M',
                             time.localtime(os.path.getmtime(path)))
    except OSError:
        return ''


def _autostart_robot_modules(gateway, shared_status, stop_event):
    """Start the chassis and lidar through the workbench gateway.

    Runs in a daemon thread so a slow systemctl never delays HTTP.  ``control``
    is idempotent: a module that is already running is skipped.
    """
    if not AUTOSTART_MODULES:
        return
    if stop_event.wait(AUTOSTART_DELAY_SECONDS):
        return
    for name in AUTOSTART_MODULES:
        if stop_event.is_set():
            return
        try:
            snapshot = gateway.control(name, 'start', shared_status.get())
            print(f'[station_web] autostart {name}: {snapshot.get("state")}',
                  flush=True)
        except Exception as error:
            print(f'[station_web] autostart {name} failed: {error}', flush=True)


def _attach_visual_subscriptions(controller, scan_buffer, pose_buffer,
                                 map_buffer):
    sensor_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    map_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    controller.web_scan_subscription = controller.create_subscription(
        LaserScan, '/scan', scan_buffer.update, sensor_qos)
    controller.web_pose_subscription = controller.create_subscription(
        PoseWithCovarianceStamped, '/amcl_pose', pose_buffer.update,
        sensor_qos)
    controller.web_map_subscription = controller.create_subscription(
        OccupancyGrid, '/map', map_buffer.update, map_qos)


async def _serve(command_bus, shared_status, scan_buffer, pose_buffer,
                 map_buffer, teleop_manager, systemd_gateway, security,
                 site_service, arbiter, stop_event, ready_event, host, port,
                 docking_settings, camera_preview):
    runner = web.AppRunner(create_app(
        command_bus,
        shared_status,
        scan_buffer,
        pose_buffer,
        teleop_manager=teleop_manager,
        stations=STATIONS,
        routes_dir=ROUTES_DIR,
        systemd_gateway=systemd_gateway,
        security=security,
        site_service=site_service,
        arbiter=arbiter,
        map_buffer=map_buffer,
        autostart_modules=AUTOSTART_MODULES,
        build=_build_stamp(),
        docking_settings=docking_settings,
        camera_preview=camera_preview,
    ))
    await runner.setup()
    site = web.TCPSite(runner, host, port)
    await site.start()
    ready_event.set()
    print(f'[station_web] Open http://192.168.100.1:{port}', flush=True)
    threading.Thread(
        target=_autostart_robot_modules,
        args=(systemd_gateway, shared_status, stop_event),
        daemon=True,
    ).start()
    try:
        while not stop_event.is_set():
            await asyncio.sleep(0.2)
    finally:
        await runner.cleanup()


def _run_server(command_bus, shared_status, scan_buffer, pose_buffer,
                map_buffer, teleop_manager, systemd_gateway, security,
                site_service, arbiter, stop_event, ready_event, host, port,
                docking_settings, camera_preview):
    try:
        asyncio.run(_serve(
            command_bus, shared_status, scan_buffer, pose_buffer,
            map_buffer, teleop_manager, systemd_gateway, security,
            site_service, arbiter, stop_event, ready_event, host, port,
            docking_settings, camera_preview))
    except Exception as error:
        shared_status.update({
            **shared_status.get(),
            'state': 'ERROR',
            'last_message': f'Web 服务启动失败: {error}',
        })
        ready_event.set()
        stop_event.set()
        print(f'[station_web] Server failed: {error}')


def main():
    host = os.environ.get('STATION_WEB_HOST', DEFAULT_HOST)
    port = int(os.environ.get('STATION_WEB_PORT', DEFAULT_PORT))
    stop_event = threading.Event()
    ready_event = threading.Event()
    shared_status = SharedStatus()
    command_bus = CommandBus()
    systemd_gateway = SystemdGateway()
    teleop_manager = TeleopManager.from_environment()
    arbiter = ControlArbiter()
    mode_manager = ModeManager()
    pose_gate = PoseGate()
    try:
        security = SecurityManager.from_environment()
    except SecurityConfigError as error:
        print(f'[station_web] Auth config rejected, running without auth: {error}')
        security = SecurityManager({})
    site_store = None
    site_service = None
    try:
        site_store = SiteStore()
    except Exception as error:
        print(f'[station_web] Site data unavailable: {error}')

    rclpy.init()
    controller = StationController(enable_keyboard=False)
    controller.configure_web_teleop(teleop_manager)
    controller.configure_command_bus(command_bus)
    docking_settings = DockingSettings()
    camera_preview = CameraPreview()
    controller.docking = DockingRuntime(controller, docking_settings, camera_preview)
    if site_store is not None:
        controller.configure_site_store(site_store)
        site_service = SiteService(
            site_store,
            systemd_gateway,
            mode_manager,
            arbiter,
            pose_gate,
            command_bus,
            shared_status,
            stations_provider=lambda: controller.stations,
        )
    scan_buffer = ScanBuffer()
    pose_buffer = PoseBuffer()
    map_buffer = MapBuffer()
    _attach_visual_subscriptions(
        controller, scan_buffer, pose_buffer, map_buffer)

    try:
        server_thread = threading.Thread(
            target=_run_server,
            args=(command_bus, shared_status, scan_buffer, pose_buffer,
                  map_buffer, teleop_manager, systemd_gateway, security,
                  site_service, arbiter, stop_event, ready_event,
                  host, port, docking_settings, camera_preview),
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
            snapshot = controller.status_snapshot()
            shared_status.update(snapshot)
            pose_gate.observe(bool(snapshot.get('amcl_fresh')))
            shared_status.update(pose_gate.snapshot())
    except KeyboardInterrupt:
        pass
    finally:
        controller.shutdown()
        controller.docking.close()
        shared_status.update(controller.status_snapshot())
        stop_event.set()
        controller.destroy_node()
        rclpy.shutdown()
        if site_store is not None:
            site_store.close()
        print('[station_web] Stopped')


if __name__ == '__main__':
    main()
