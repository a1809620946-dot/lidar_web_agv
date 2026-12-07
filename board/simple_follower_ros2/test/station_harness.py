"""Plan 52 R5: run the *real* ``StationController`` on stubbed ROS.

Why this exists
---------------
The plan-50 browser test doubled the mission runner: it validated the snapshot,
created the pilot and wrote ``SUCCEEDED`` itself.  Green browser output therefore
never proved the production task path (``start_mission`` -> ``_queue_start`` ->
``_poll_pending_start`` -> ``_start_route_data`` -> ``_spin_route`` ->
``begin_stop``/``_tick_stop`` -> mission row/events/history).  That is exactly
why a ``V2 bypasses the V3 switch`` bug survived into the acceptance review
(plan 52 R2/R5).

This module builds the production object with *only* the boundaries replaced:

=================  ==========================================================
replaced           why
=================  ==========================================================
``rclpy``/ROS      PC has no ROS; the stub only provides the import surface
``_lookup_pose``   TF/localiser input (the plant's biased observation)
``loc_tracker``    fed through the real ``on_edge``/``on_query`` API
``get_clock``      simulated clock (station_demo's ``time`` is the sim clock)
``cmd_pub``        the one velocity exit writes into the plant model
``imu_health``     IMU bias readiness is an external sensor verdict
``imu_bridge``     the freeze handshake ACK is an external service
=================  ==========================================================

Everything else -- start gates, refusal codes, dispatch, pilot creation, stop
confirmation, state persistence, events, trace -- is the production code.

It never imports a real ROS runtime, never publishes to a robot and never starts
a service.  ``test_station_harness.py`` proves the wiring; the browser fixture
(``line_stop_ui_fixture.py``) uses it for the end-to-end task test.
"""

import math
import os
from pathlib import Path
import sys
import tempfile
import types
from concurrent.futures import Future

HERE = Path(__file__).resolve().parent
PACKAGE_PARENT = HERE.parent
if str(PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_PARENT))

#: ``station_demo`` is imported once per process; the stub modules must exist
#: before that import, and must stay installed afterwards (other test modules
#: rely on the same import succeeding).
STUBBED = False
_CLOCK = {'clock': None}
_PRESET = {}


class SimClock:
    """Monotonic-only clock used for every ``time``/ROS stamp in the harness."""

    def __init__(self, start=1000.0):
        self.now_s = float(start)

    def advance(self, seconds):
        self.now_s += float(seconds)
        return self.now_s

    # ``station_demo`` calls ``time.monotonic()`` / ``time.perf_counter()`` and
    # ``time.time()`` through its module-level import.
    def monotonic(self):
        return self.now_s

    def perf_counter(self):
        return self.now_s

    def time(self):
        return 1750000000.0 + self.now_s

    def now(self):
        return _Stamp(self.now_s)


class _Stamp:
    __slots__ = ('sec', 'nanosec', 'nanoseconds')

    def __init__(self, seconds):
        self.sec = int(seconds)
        self.nanosec = int(round((seconds - self.sec) * 1e9))
        self.nanoseconds = int(round(seconds * 1e9))


class _Param:
    def __init__(self, value):
        self.value = value


class _Logger:
    def __init__(self, sink):
        self._sink = sink

    def info(self, message):
        self._sink.append(('info', message))

    def warn(self, message):
        self._sink.append(('warn', message))

    def warning(self, message):
        self._sink.append(('warn', message))

    def error(self, message):
        self._sink.append(('error', message))

    def debug(self, message):
        self._sink.append(('debug', message))


class StubPublisher:
    def __init__(self, topic, sink=None):
        self.topic = topic
        self.published = []
        self._sink = sink

    def publish(self, message):
        self.published.append(message)
        if self._sink is not None:
            self._sink(message)


class StubSubscription:
    def __init__(self, topic, callback):
        self.topic = topic
        self.callback = callback


class StubTimer:
    def __init__(self, period, callback):
        self.period = period
        self.callback = callback


class StubClient:
    def __init__(self, name=''):
        self.name = name
        self.ready = name == '/request_nomotion_update'

    def server_is_ready(self):
        return self.ready

    def service_is_ready(self):
        return self.ready

    def wait_for_service(self, timeout_sec=None):
        return False

    def call_async(self, request):
        if self.name == '/request_nomotion_update' and self.ready:
            result = Future()
            result.set_result(types.SimpleNamespace())
            return result
        raise RuntimeError('stub client has no server')


class ClearScan:
    """A laser scan with no obstacle in any sector.

    The obstacle guard is production code (``scan_has_obstacle``); the harness
    only supplies the sensor message.  A test that needs a block perturbs
    ``ranges`` instead of stubbing the guard.
    """

    def __init__(self, ranges_m=6.0, points=360, angle_min=-math.pi,
                 angle_increment=None):
        self.angle_min = float(angle_min)
        self.angle_increment = float(
            angle_increment if angle_increment is not None
            else (2.0 * math.pi / points))
        self.range_min = 0.05
        self.range_max = 8.0
        self.ranges = [float(ranges_m)] * int(points)
        self.header = types.SimpleNamespace(frame_id='laser', stamp=_Stamp(0.0))


class HarnessOdometry:
    """The ``nav_msgs/Odometry`` surface the production ``odom_cb`` reads.

    Plan 54 G3 requires the real callback to receive a pose (not just twist), a
    frame and a source stamp, so the harness must not bypass it by assigning
    ``controller._odom_vx`` directly any more.
    """

    def __init__(self, stamp, pose, twist, frame_id='odom'):
        x, y, yaw = pose
        self.header = types.SimpleNamespace(
            frame_id=frame_id, stamp=_Stamp(stamp))
        self.child_frame_id = 'base_footprint'
        self.pose = types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=float(x), y=float(y), z=0.0),
            orientation=types.SimpleNamespace(
                x=0.0, y=0.0, z=math.sin(float(yaw) / 2.0),
                w=math.cos(float(yaw) / 2.0))))
        linear = types.SimpleNamespace(
            x=float(twist.vx), y=float(twist.vy), z=0.0)
        angular = types.SimpleNamespace(
            x=0.0, y=0.0, z=float(twist.wz))
        self.twist = types.SimpleNamespace(
            twist=types.SimpleNamespace(linear=linear, angular=angular))


class StubNode:
    """Import surface of ``rclpy.node.Node`` used by ``station_demo``."""

    LOG = []

    def __init__(self, name='stub_node', **kwargs):
        self.node_name = name
        self._params = dict(_PRESET)
        self.publishers = {}
        self.subscriptions = {}
        self.timers = []
        self.clients = {}
        self.services = {}
        self._logger = _Logger(self.LOG)

    # -- parameters -----------------------------------------------------
    def declare_parameter(self, name, default=None):
        self._params.setdefault(name, default)
        return _Param(self._params[name])

    def get_parameter(self, name):
        return _Param(self._params.get(name))

    def set_parameters(self, values):
        self._params.update(values)

    # -- graph ----------------------------------------------------------
    def create_publisher(self, msg_type, topic, qos=None):
        publisher = StubPublisher(topic)
        self.publishers[topic] = publisher
        return publisher

    def create_subscription(self, msg_type, topic, callback, qos=None):
        subscription = StubSubscription(topic, callback)
        self.subscriptions[topic] = subscription
        return subscription

    def create_timer(self, period, callback):
        timer = StubTimer(period, callback)
        self.timers.append(timer)
        return timer

    def create_client(self, service_type, name):
        client = StubClient(name)
        self.clients[name] = client
        return client

    def create_service(self, service_type, name, callback):
        self.services[name] = callback
        return name

    def count_publishers(self, topic):
        return 1

    def count_subscribers(self, topic):
        return 1

    def get_clock(self):
        return _CLOCK['clock'] or SimClock()

    def get_logger(self):
        return self._logger

    def destroy_node(self):
        return None

    def create_rate(self, hz):
        class _Rate:
            def sleep(self):
                return None
        return _Rate()


def _module(name, **attributes):
    module = types.ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    sys.modules[name] = module
    return module


class _StandIn:
    def __init__(self, *args, **kwargs):
        pass


class _ActionClient(_StandIn):
    """No action server: a ready check must answer False, never raise."""

    def server_is_ready(self):
        return False

    def wait_for_server(self, timeout_sec=None):
        return False

    def send_goal_async(self, goal, feedback_callback=None):
        raise RuntimeError('stub action client has no server')


class _DurabilityPolicy:
    TRANSIENT_LOCAL = 'transient_local'
    VOLATILE = 'volatile'
    UNKNOWN = 'unknown'


class _ReliabilityPolicy:
    BEST_EFFORT = 'best_effort'
    RELIABLE = 'reliable'
    UNKNOWN = 'unknown'


class _QosProfile(_StandIn):
    pass


def install_ros_stubs():
    """Minimal ROS import surface; only what ``station_demo`` imports."""

    global STUBBED
    if STUBBED:
        return
    _module('rclpy')
    _module('rclpy.node', Node=StubNode)
    _module('rclpy.executors', SingleThreadedExecutor=_StandIn,
            MultiThreadedExecutor=_StandIn)
    _module('rclpy.qos', DurabilityPolicy=_DurabilityPolicy,
            QoSProfile=_QosProfile,
            ReliabilityPolicy=_ReliabilityPolicy,
            QoSPresetProfiles=_StandIn,
            qos_profile_sensor_data=None)
    _module('rclpy.duration', Duration=_StandIn)
    _module('rclpy.time', Time=_StandIn)
    _module('rclpy.action', ActionClient=_ActionClient, ActionServer=_StandIn)
    _module('geometry_msgs')
    _module('geometry_msgs.msg', PoseWithCovarianceStamped=_StandIn,
            Twist=_Twist, PoseStamped=_StandIn, Quaternion=_StandIn,
            Point=_StandIn, Pose=_StandIn, Vector3=_StandIn)
    # Plan 72 P2: the dock mission uses the real DockingRuntime in the
    # harness, so its import surface (rcl_interfaces + camera messages) must
    # exist even though no service or camera is ever created.
    _module('rcl_interfaces')
    _module('rcl_interfaces.srv', GetParameters=_StandIn)
    _module('nav2_msgs')
    _module('nav2_msgs.action', NavigateToPose=_NavigateToPose)
    _module('nav2_msgs.srv', SaveMap=_StandIn)
    _module('nav_msgs')
    _module('nav_msgs.msg', Odometry=_StandIn, Path=_StandIn,
            OccupancyGrid=_StandIn)
    _module('tf2_msgs')
    _module('tf2_msgs.msg', TFMessage=_StandIn)
    _module('tf2_ros', Buffer=_Buffer, TransformListener=_StandIn)
    _module('visualization_msgs')
    _module('visualization_msgs.msg', Marker=_StandIn)
    _module('sensor_msgs')
    _module('sensor_msgs.msg', Imu=_StandIn, LaserScan=_StandIn,
            CameraInfo=_StandIn, CompressedImage=_StandIn)
    _module('std_msgs')
    _module('std_msgs.msg', Bool=_StandIn, String=_StandIn)
    _module('std_srvs')
    _module('std_srvs.srv', Trigger=_StandIn, Empty=type('Empty', (), {'Request': _StandIn}))
    STUBBED = True


class _Vector3:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class _Twist:
    def __init__(self):
        self.linear = _Vector3()
        self.angular = _Vector3()


class _NavigateToPose:
    class Goal(_StandIn):
        pass


class _Buffer:
    def set_transform(self, *args, **kwargs):
        return None

    def set_transform_static(self, *args, **kwargs):
        return None

    def lookup_transform(self, *args, **kwargs):
        raise RuntimeError('stub tf buffer: use the harness pose sensor')


class _ImuHealth:
    """External IMU-bias verdict; the real monitor needs a real IMU."""

    def __init__(self, healthy=True):
        self._healthy = healthy

    def snapshot(self, now):
        return types.SimpleNamespace(
            task_healthy=self._healthy,
            detail='stub imu health',
            code='' if self._healthy else 'IMU_NOT_CALIBRATED',
            describe=lambda: 'stub imu')

    def describe(self, now=None):
        return 'stub imu health'


class _ImuBridge:
    """External IMU policy/freeze service; ACK is what the harness 'receives'."""

    def __init__(self, healthy=True):
        self.mode = 'IDLE'
        self.last_ack = None
        self.session = 'stub-session'
        self._freeze = 'CONFIRMED' if healthy else 'PENDING'
        self.frozen = healthy

    def begin_freeze(self):
        self._freeze = 'CONFIRMED' if self.frozen else 'PENDING'
        return 1

    def freeze_status(self):
        return self._freeze

    def cancel_calibration(self):
        return False

    def allow_residual(self):
        return True, 'stub allow'

    def revoke_residual(self):
        return False

    def snapshot(self):
        return {'mode': self.mode, 'freeze': self._freeze,
                'session': self.session}


class _StationsConfig:
    """Temp stations.yaml: nodes are declared so ``load_site`` has a file."""

    def __init__(self, root, names):
        self.path = Path(root) / 'stations.yaml'
        rows = ['dock_mode: nav', 'dock_distance: 0.0', 'stations:']
        for name in names:
            rows.append(f'  - name: {name}')
            rows.append('    x: 0.0')
            rows.append('    y: 0.0')
            rows.append('    yaw: 0.0')
            rows.append('    enabled: true')
        self.path.write_text('\n'.join(rows) + '\n', encoding='utf-8')


def load_station_module():
    """Import ``station_demo`` against *this* module's ROS stubs.

    ``StationController`` inherits from the ``rclpy.node.Node`` that existed at
    import time, so a module imported earlier against real ROS (a Linux test VM
    has ``rclpy``) must be re-executed.  ``importlib.reload`` is used instead of a
    delete/re-import: the package attribute keeps pointing at the *same* module
    object, so every test module that already imported ``station_demo`` sees the
    same (stubbed) classes instead of silently keeping the real ones.
    """

    import importlib

    install_ros_stubs()
    module = sys.modules.get('simple_follower_ros2.station_demo')
    if module is None:
        return importlib.import_module('simple_follower_ros2.station_demo')
    if getattr(module, 'Node', None) is StubNode:
        return module
    return importlib.reload(module)


class StationHarness:
    """The production controller driven by a simulated chassis."""

    def __init__(self, store, config_path, *, seed=7, station_names=('n1', 'n2', 'n3'),
                 start_pose=(0.0, 0.0, 0.0), trace_root=None, imu_healthy=True):
        self.station_demo = load_station_module()
        from closed_loop_sim import DifferentialPlant

        self.store = store
        self.config_path = str(config_path)
        self.clock = SimClock()
        _CLOCK['clock'] = self.clock
        self.root = tempfile.mkdtemp(prefix='s100-station-harness-')
        self.stations = _StationsConfig(self.root, station_names)
        _PRESET.clear()
        _PRESET['stations_file'] = str(self.stations.path)
        os.environ[self.station_demo.ORDINARY_STOP_CONFIG_ENV] = str(config_path)
        os.environ[self.station_demo.TRACE_ENABLE_ENV] = '1'
        os.environ['S100_TRACE_ROOT'] = str(
            Path(trace_root or Path(self.root) / 'trace'))
        self.plant = DifferentialPlant(seed=seed)
        self.plant.place(*start_pose)
        self.scan = ClearScan()
        # Plan 76 R2: tests can keep the *receive* time fresh while making the
        # scan's own header stamp old, exactly like a driver replaying a backlog.
        self.scan_source_lag_s = 0.0
        self.messages = StubNode.LOG
        self.commands = []
        # Source stamps live in the same domain as ``_ros_now()`` (the sim clock),
        # otherwise the localization health sees a 1000 s old pose.
        self.odom_stamp = self.clock.now_s
        self.pose_stamp = self.clock.now_s
        self.sim_time = 0.0
        self.controller = self._build()
        self._patch_boundaries()

    # -- construction ---------------------------------------------------
    def _build(self):
        module = self.station_demo
        controller = module.StationController(enable_keyboard=False)
        return controller

    def _patch_boundaries(self):
        controller = self.controller
        self._message_count = len(self.messages)
        controller.cmd_pub = StubPublisher('/cmd_vel', sink=self._on_command)
        controller.imu_health = _ImuHealth(healthy=True)
        controller.imu_bridge = _ImuBridge(healthy=True)
        controller._lookup_pose = self._lookup_pose
        controller.localization_session = 'harness'
        # ``station_demo``'s own ``time`` is the simulated clock.  Only that
        # module is patched: the trace writer and the test runner keep the real
        # clock, so a stalled harness cannot look like a slow writer.  Every
        # harness installs its own clock: two harnesses in one process must never
        # share one, or the second one's sensors look seconds stale.
        module = self.station_demo
        module.time = self.clock

    def _lookup_pose(self, timeout=0.0, *, frame='map'):
        pose = self.plant.observed_pose()
        stamp = self.pose_stamp
        return self.station_demo.Pose2D(pose[0], pose[1], pose[2]), stamp

    def _on_command(self, twist):
        self.commands.append((self.clock.now_s, float(twist.linear.x),
                              float(twist.angular.z)))
        self.plant.command(self.sim_time, float(twist.linear.x),
                           float(twist.angular.z))

    # -- wiring ---------------------------------------------------------
    def configure(self, command_bus):
        self.controller.configure_command_bus(command_bus)
        self.controller.configure_site_store(self.store)

    # -- stepping -------------------------------------------------------
    def step(self, dt=0.05):
        """One 20 Hz production control tick plus one plant step."""

        controller = self.controller
        now = self.clock.now_s
        controller.last_scan = self.scan
        controller.last_scan_mono = now
        controller.last_scan_stamp = now - self.scan_source_lag_s
        for parent, child in self.station_demo.TF_REQUIRED_EDGES:
            controller.loc_tracker.on_edge(
                parent, child,
                now + (controller.loc_tracker.thresholds.amcl_future_tolerance
                       if parent == 'map' else 0.0),
                now, source=parent)
        motion = self.plant.motion_sample(now, self.odom_stamp)
        # Plan 54 G3: drive the *production* odometry callback with a message
        # that really contains a pose, frame and stamp.  Assigning the private
        # twist fields would keep the trace's odom_pose empty forever.
        controller.odom_cb(HarnessOdometry(
            self.odom_stamp, (self.plant.x, self.plant.y, self.plant.yaw),
            motion))
        # Nominal AMCL sensor boundary: fresh distinct poses are independent of
        # the service future. Fault tests can freeze/suppress this callback.
        controller.amcl_cb(types.SimpleNamespace(
            header=types.SimpleNamespace(stamp=_Stamp(self.pose_stamp))))
        controller._control_body()
        self.plant.step(dt)
        self.sim_time += dt
        self.odom_stamp += dt
        self.pose_stamp += dt
        self.clock.advance(dt)
        return self.controller.state

    def run_until(self, predicate, max_seconds=120.0, dt=0.05):
        steps = int(max_seconds / dt)
        for index in range(steps):
            self.step(dt)
            if predicate():
                return True
        return False

    def run_until_settled(self, max_seconds=180.0, dt=0.05):
        """Run until the controller has no mission and is parked (idle/docked).

        ``NAV_ONLY`` finishes as ``DOCKED`` (``_complete_coarse``), a failure as
        ``IDLE``/``FAULT``; all of them mean "the production chain is done".
        """

        return self.run_until(
            lambda: self.controller.mission_id is None
            and self.controller.state in ('IDLE', 'DOCKED', 'FAULT', 'ESTOP'),
            max_seconds=max_seconds, dt=dt)

    def run_until_idle(self, max_seconds=120.0, dt=0.05):
        return self.run_until(
            lambda: self.controller.state == 'IDLE'
            and self.controller.mission_id is None,
            max_seconds=max_seconds, dt=dt)

    # -- inspection -----------------------------------------------------
    def mission_row(self):
        return self.store.get_mission(str(self.controller.mission_id)) \
            if self.controller.mission_id else None

    def shutdown(self):
        try:
            self.controller.shutdown(reason='harness_end')
        except Exception:  # noqa: BLE001 - stub teardown only
            pass
