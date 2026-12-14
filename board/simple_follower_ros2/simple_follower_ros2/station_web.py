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
import ssl
import threading
import time
from pathlib import Path

from aiohttp import web
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Float32

from simple_follower_ros2.station_demo import (
    ROUTES_DIR,
    STATIONS,
    StationController,
)
from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.docking_debug import DockingSettings, CameraPreview
from simple_follower_ros2.docking_runtime import DockingRuntime
from simple_follower_ros2.conveyor_hardware import ConveyorHardware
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
from simple_follower_ros2.web_backend.visual_feed import (
    VisualFeed,
    make_pairing_lookup,
)
from simple_follower_ros2.visual_tf import VisualPairer
from simple_follower_ros2.localization_quality import LocalizationQuality


DEFAULT_HOST = '0.0.0.0'
DEFAULT_PORT = 8088

# Plan section 6 target structure: one control tick every 50 ms, a status
# snapshot at 5 Hz and ROS graph queries at 1 Hz.  Before this the loop ran
# "as fast as possible", spending roughly one full core on publisher counting
# and snapshots while ``spin_once`` handled a single callback per pass.
# The control tick is an rclpy timer inside the controller, so this loop only
# has to keep the executor spinning.  Spinning is continuous on purpose: every
# spin_once rebuilds a WaitSet (~3.4 ms on this board), so a paced loop would
# cap callback throughput far below the sensor rate and starve /scan or /odom.
SNAPSHOT_PERIOD_SECONDS = 0.2
SYSTEM_TRACE_SECONDS = 1.0
SPIN_TIMEOUT_SECONDS = 0.2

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


def _env_flag(name, default=False):
    """Boolean environment switch, same acceptance as station_demo._env_flag."""

    raw = os.environ.get(name)
    if raw is None:
        return bool(default)
    text = str(raw).strip().lower()
    if text in ('1', 'on', 'true', 'yes', 'enabled'):
        return True
    if text in ('0', 'off', 'false', 'no', 'disabled'):
        return False
    return bool(default)


def _build_stamp():
    """Deploy timestamp of the served page, for /api/v1/health."""
    try:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            'web', 'index.html')
        return time.strftime('%Y-%m-%d %H:%M',
                             time.localtime(os.path.getmtime(path)))
    except OSError:
        return ''


#: Static/commissioning deployments must be able to publish this code without
#: the process touching the conveyor GPIO at all: ``ConveyorHardware()`` would
#: initialise DO4–DO7 and take the exclusive flock, which is real IO access.
#: Either ``STATION_CONVEYOR_IO=0`` in the unit environment or a flag file in
#: the data directory keeps the whole conveyor output path unbound; the API then
#: reports the belt as unavailable and refuses manual pulses instead of writing
#: pins.  Removing the flag (no service edit, no sudo) enables the hardware.
CONVEYOR_IO_ENABLE_ENV = 'STATION_CONVEYOR_IO'
CONVEYOR_IO_DISABLE_FLAG = 'conveyor_io_disabled'


def _conveyor_io_disabled_reason():
    """Return why conveyor GPIO must stay unbound, or '' to bind it."""

    raw = os.environ.get(CONVEYOR_IO_ENABLE_ENV)
    if raw is not None:
        text = str(raw).strip().lower()
        if text in ('0', 'off', 'false', 'no', 'disabled'):
            return '静态部署：传送带 GPIO 已通过 STATION_CONVEYOR_IO 禁用'
        return ''
    flag = Path.home() / 's100_data' / CONVEYOR_IO_DISABLE_FLAG
    try:
        if flag.exists():
            return ('静态部署：传送带 GPIO 已禁用（存在 '
                    f'{CONVEYOR_IO_DISABLE_FLAG}）')
    except OSError:
        return ''
    return ''


def _request_stop(stop_event, controller):
    """Request a graceful stop without touching ROS from a signal handler.

    Python invokes signal handlers on the thread that is currently inside
    ``spin_once``.  Calling ``controller.shutdown`` there can re-enter the
    executor and leave the process half-shut down.  The main loop observes
    these flags after ``spin_some`` returns and performs the full cleanup in
    its ``finally`` block.
    """

    stop_event.set()
    controller.running = False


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
    """Wire the browser buffers without adding a second reader per topic.

    The controller already subscribes to /scan and /amcl_pose.  A duplicate
    subscription doubles the message rate for the same data, and every extra
    message costs a full executor pass (~4 ms on this board).
    """

    map_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    controller.web_scan_buffer = scan_buffer
    controller.web_pose_buffer = pose_buffer
    controller.web_map_subscription = controller.create_subscription(
        OccupancyGrid, '/map', map_buffer.update, map_qos)


def _visual_pairing_enabled():
    """V3 S1 rollback switch: ``STATION_VISUAL_PAIRING=0`` turns pairing off."""

    mode = os.environ.get('STATION_VISUAL_PAIRING', '1').strip().lower()
    return mode not in ('0', 'off', 'false', 'no')


def _build_visual_feed(controller, scan_buffer, shared_status):
    """Start the read-only pairing worker, or return None when switched off."""

    if not _visual_pairing_enabled():
        print('[station_web] visual pairing disabled by environment',
              flush=True)
        return None

    def context():
        status = shared_status.get()
        return {
            'map_id': status.get('active_map_id'),
            'map_revision': status.get('active_map_revision'),
            'session': status.get('session_id'),
        }

    lookup = make_pairing_lookup(controller.tf_buffer)

    def ros_now():
        """ROS clock in seconds, or ``None`` when the node cannot supply it.

        Ages of ROS header stamps must be measured against this clock, never
        against ``time.monotonic`` (record 49: subtracting the two produced a
        large negative transform age that the page then clamped to 0).
        """
        try:
            return controller.get_clock().now().nanoseconds / 1e9
        except Exception:  # noqa: BLE001 - a missing clock is data, not a crash
            return None

    pairer = VisualPairer(lookup, ros_clock=ros_now)
    feed = VisualFeed(
        scan_buffer, pairer, context=context,
        composition=getattr(lookup, 'composition', None))
    feed.start()
    return feed


async def _serve(command_bus, shared_status, scan_buffer, pose_buffer,
                 map_buffer, teleop_manager, systemd_gateway, security,
                 site_service, arbiter, stop_event, ready_event, host, port,
                 docking_settings, camera_preview, visual_feed,
                 conveyor_store, localization_quality):
    app = create_app(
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
        visual_feed=visual_feed,
        conveyor_store=conveyor_store,
        localization_quality=localization_quality,
    )
    tls = None
    tls_dir = Path('/etc/s100/clock-tls')
    if (tls_dir / 'cert.pem').is_file() and (tls_dir / 'key.pem').is_file():
        try:
            tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            tls.load_cert_chain(tls_dir / 'cert.pem', tls_dir / 'key.pem')
        except (OSError, ssl.SSLError) as error:
            print(f'[station_web] Clock HTTPS certificate: {error}', flush=True)
            tls = None
    if tls is not None:
        app['clock_https_port'] = 8443
    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, host, port)
    await site.start()
    if tls is not None:
        await web.TCPSite(runner, host, 8443, ssl_context=tls).start()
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
                docking_settings, camera_preview, visual_feed,
                conveyor_store, localization_quality):
    try:
        asyncio.run(_serve(
            command_bus, shared_status, scan_buffer, pose_buffer,
            map_buffer, teleop_manager, systemd_gateway, security,
            site_service, arbiter, stop_event, ready_event, host, port,
            docking_settings, camera_preview, visual_feed, conveyor_store,
            localization_quality))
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
    controller.create_subscription(
        Float32, '/PowerVoltage',
        lambda msg: shared_status.update_battery_voltage(msg.data),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    conveyor_hardware = None
    conveyor_store = controller.conveyor_store
    disabled_reason = _conveyor_io_disabled_reason()
    if disabled_reason:
        # Do not import/initialise the GPIO backend at all for a static deploy.
        controller.configure_conveyor(None, conveyor_store, disabled_reason)
        print(f'[station_web] {disabled_reason}', flush=True)
    else:
        try:
            conveyor_hardware = ConveyorHardware()
            controller.configure_conveyor(conveyor_hardware.write_output,
                                          conveyor_store)
            print('[station_web] conveyor GPIO control ready', flush=True)
        except Exception as error:
            controller.configure_conveyor(None, conveyor_store)
            print(f'[station_web] conveyor GPIO unavailable: {error}', flush=True)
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
            # Report 60: the controller already honours this switch when it
            # re-checks an arrival snapshot, but the Web/API layer did not, so a
            # test-only evidence file could never be used from the page even on
            # an explicit test activation.  Off by default; when it is on, the
            # capability block still reports ``test_only_evidence: true`` and the
            # page shows it, so a test-only site can never look approved.
            allow_test_evidence=_env_flag(
                'STATION_LINE_STOP_V2_TEST_EVIDENCE', False),
            # Plan 72 P1: binding always reads the saved docking config, so the
            # service needs the same DockingSettings instance the debug page
            # and runtime use (one file, one revision counter).
            docking_settings=docking_settings,
        )
    scan_buffer = ScanBuffer()
    pose_buffer = PoseBuffer()
    map_buffer = MapBuffer()
    _attach_visual_subscriptions(
        controller, scan_buffer, pose_buffer, map_buffer)
    # V3 S1: read-only scan-stamp pairing.  It owns a thread, reads only the
    # scan slot and never publishes; the control path is untouched.
    visual_feed = _build_visual_feed(controller, scan_buffer, shared_status)
    controller.localization_quality = LocalizationQuality(
        map_buffer, make_pairing_lookup(controller.tf_buffer),
        controller._ros_now, controller._trace_event,
        map_tolerance=controller.loc_tracker.thresholds.amcl_future_tolerance)

    # P0 (2026-11-02): a controller-loop exception used to reach the shutdown
    # path as an anonymous "CANCELED / 控制器关闭", hiding a crashing stop state
    # machine behind a normal operator cancel.  Keep the exception, hand it to
    # ``shutdown`` so the mission is persisted as FAILED with the real cause,
    # then let the process exit non-zero instead of reporting success.
    fatal = None
    try:
        quality = getattr(controller, 'localization_quality', None)
        if quality is not None:
            quality.start()
        server_thread = threading.Thread(
            target=_run_server,
            args=(command_bus, shared_status, scan_buffer, pose_buffer,
                  map_buffer, teleop_manager, systemd_gateway, security,
                  site_service, arbiter, stop_event, ready_event,
                  host, port, docking_settings, camera_preview, visual_feed,
                  conveyor_store, quality),
            daemon=True,
        )
        server_thread.start()
        ready_event.wait(timeout=8)

        def stop(_signal=None, _frame=None):
            _request_stop(stop_event, controller)

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)

        next_system = time.monotonic()

        def publish_status():
            nonlocal next_system
            snapshot = controller.status_snapshot()
            if conveyor_hardware is not None:
                try:
                    conveyor_hardware.set_task_indicator(controller.output_indicator())
                except Exception as error:
                    controller.get_logger().error(
                        f'任务指示灯写入失败: {error}', throttle_duration_sec=5.0)
            pose_gate.observe(bool(snapshot.get('amcl_fresh')))
            snapshot.update(pose_gate.snapshot())
            quality.observe(
                snapshot, controller.last_scan, controller.last_amcl_message,
                controller.last_amcl_mono, controller.initial_pose_stamp,
                controller.last_motion_at)
            snapshot['localization_quality'] = quality.snapshot()
            shared_status.update(snapshot)
            now = time.monotonic()
            if now >= next_system:
                controller.trace_system()
                next_system = now + SYSTEM_TRACE_SECONDS

        # Runs inside the control thread, 5 Hz, outside the callback path.
        controller.status_hook = publish_status
        while controller.running and not stop_event.is_set():
            controller.spin_some(SPIN_TIMEOUT_SECONDS)
    except KeyboardInterrupt:
        pass
    except BaseException as error:  # noqa: BLE001 - keep the cause, do not fake success
        fatal = error
        print(f'[station_web] controller loop failed: {error}', flush=True)
        raise
    finally:
        try:
            controller.shutdown(error=fatal)
        except Exception as error:  # noqa: BLE001 - never mask the original fault
            print(f'[station_web] shutdown failed: {error}', flush=True)
        try:
            controller._all_conveyor_off()
            if conveyor_hardware is not None:
                conveyor_hardware.close()
        except Exception as error:
            print(f'[station_web] conveyor shutdown failed: {error}', flush=True)
        controller.docking.close()
        if quality is not None:
            quality.stop()
        if visual_feed is not None:
            visual_feed.stop()
        shared_status.update(controller.status_snapshot())
        stop_event.set()
        controller.destroy_node()
        rclpy.shutdown()
        if site_store is not None:
            site_store.close()
        print('[station_web] Stopped')


if __name__ == '__main__':
    main()
