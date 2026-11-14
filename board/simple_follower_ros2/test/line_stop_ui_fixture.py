"""Plan 50 §10.4 / plan 52 R5: isolated application instance for the browser E2E.

This is the *production* stack, not a mock API:

* real ``create_app`` routing, auth middleware and static web assets,
* real ``SiteService`` (profile expansion, preview hash, idempotency),
* real ``SiteStore`` (SQLite schema 4, frozen route rows),
* real ``CommandBus``, real activity slot,
* and -- plan 52 R5 -- the real ``StationController`` from ``station_demo``
  driving the real ``LineCapturePilot`` through
  ``start_mission -> _queue_start -> _poll_pending_start -> _start_route_data ->
  _spin_route -> begin_stop/_tick_stop -> mission row + events``.

The plan-50 version of this file implemented its own ``MissionRunner`` (its own
snapshot check, its own pilot creation, its own ``SUCCEEDED`` write).  That is
why a defect in the production dispatch (the V2 branch skipping the V3 drive
interlock) could not be caught here.  Now only the boundaries are doubled:

* the chassis is ``closed_loop_sim.DifferentialPlant`` (an independent model
  with lag, delay and braking -- not the controller's own formula),
* the localiser is that plant's biased/noisy observation (TF boundary),
* the velocity exit is the plant's input (``/cmd_vel`` boundary),
* IMU bias readiness, the IMU freeze ACK and the systemd gateway are stubs.

It never connects to a robot, never starts ROS and never starts a service.
Both board switches (``STATION_PILOT_V3_ENABLE`` /
``STATION_LINE_STOP_V2_ACTIVATE``) are deliberately on: the isolated instance is
what plan section 10.4 asks for, and ``test_only_evidence`` stays true so nobody
can mistake it for an approved site.
"""

import asyncio
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from aiohttp import web  # noqa: E402

from simple_follower_ros2 import implementation_id as runtime_identity  # noqa: E402
from simple_follower_ros2.data_store import SiteStore  # noqa: E402
from simple_follower_ros2.topology import (  # noqa: E402
    Edge,
    GraphSnapshot,
    Node,
)
from simple_follower_ros2.web_backend.app import create_app  # noqa: E402
from simple_follower_ros2.web_backend.commands import CommandBus  # noqa: E402
from simple_follower_ros2.web_backend.control import (  # noqa: E402
    ControlArbiter,
    ModeManager,
)
from simple_follower_ros2.web_backend.pose_gate import PoseGate  # noqa: E402
from simple_follower_ros2.web_backend.site_service import SiteService  # noqa: E402
from simple_follower_ros2.web_backend.state import SharedStatus  # noqa: E402
from simple_follower_ros2.web_backend.streams import (  # noqa: E402
    PoseBuffer,
    ScanBuffer,
)

from station_harness import StationHarness  # noqa: E402

PORT = 18091
HERE = Path(__file__).resolve()
TEMPLATE = HERE.parents[1] / 'parameters' / 'line_stop_v2.template.json'
#: Where the mission starts: node n1 of the fixture graph.
START_POSE = (-2.0, 0.0, 0.0)


class Gateway:
    def control_unit(self, unit, action):
        return None

    def service_profiles(self):
        return []

    def service_properties(self, unit):
        return {'ActiveState': 'inactive', 'SubState': 'dead', 'MainPID': '0'}

    def profiles_payload(self, status):
        return {'profiles': []}


def write_map(root):
    (root / 'map.pgm').write_bytes(b'P5\n400 400\n255\n' + bytes([254]) * 160000)
    (root / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: 0.05\n'
        'origin: [-10,-10,0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8')
    return root / 'map.yaml'


def measured_config(map_id, map_revision, graph_revision):
    data = json.loads(TEMPLATE.read_text(encoding='utf-8'))
    data['enabled'] = True
    data['config_id'] = 'fixture-site'
    data['identity'].update({
        'map_id': map_id,
        'map_revision': map_revision,
        'graph_revision': graph_revision,
        'implementation_id': None,
    })
    data['site_measurements'].update({
        'reference_point_id': 'base_footprint',
        'robot_radius_m': 0.30,
        'clearance_margin_m': 0.05,
        'tau_bound_s': 0.25,
        'a_brake_min_m_s2': 0.12,
        'spin_envelope_radius_m': 0.45,
        'measured_at': '2026-11-04T12:00:00+08:00',
        'measured_by': 'fixture-operator',
    })
    data['evidence'] = {
        'id': 'fixture-evidence',
        'method': 'closed-loop fixture (test-only)',
        'recorded_at': '2026-11-04T12:00:00+08:00',
        'recorded_by': 'fixture-operator',
        'raw_data': 'fixture://closed-loop-sim',
        'test_only': True,
        'applicable_to': 'automated acceptance only',
    }
    data['permissions'] = {
        'ordinary_node_ids': ['n2', 'n3'],
        'spin_node_ids': ['n1', 'n2', 'n3'],
    }
    data['backup_checkpoint_id'] = 'cp-fixture'
    return data


class StationRunner:
    """Drives the real ``StationController`` in the aiohttp event loop.

    The controller drains ``CommandBus`` itself (``_process_commands``), so this
    class only steps the 20 Hz production tick and records what the *controller*
    did.  It never creates a pilot, never validates a snapshot and never writes a
    terminal state: those are production code paths now.
    """

    def __init__(self, harness, store, command_bus):
        self.harness = harness
        self.store = store
        self.bus = command_bus
        self.commands = []
        self.errors = []
        self.steps = 0
        self.runtimes = {}
        self._active_mission = None
        self._task = None
        self._instrument()

    def _instrument(self):
        """Observe ``CommandBus.submit`` without replacing the bus itself."""

        original = self.bus.submit

        def submit(action, value=None):
            self.commands.append(action)
            if action == 'mission':
                # The operator has driven the vehicle to the route's start
                # anchor before asking for the mission; the plant is placed there
                # for the same reason, *before* the controller starts PREPARING.
                self._place_at_start(value)
            return original(action, value)

        self.bus.submit = submit

    def _place_at_start(self, mission_id):
        try:
            mission = self.store.get_mission(str(mission_id))
            points = (mission.get('route') or {}).get('points') or []
            if len(points) < 2:
                return
            x = float(points[0]['x'])
            y = float(points[0]['y'])
            yaw = math.atan2(float(points[1]['y']) - y,
                             float(points[1]['x']) - x)
            self.harness.plant.place(x, y, yaw)
        except Exception:  # noqa: BLE001 - fixture placement only
            return

    def start(self, loop):
        self._task = loop.create_task(self._run())

    async def _run(self):
        controller = self.harness.controller
        while True:
            try:
                # A queued mission is not "active" yet: the controller only sees
                # it when ``_process_commands`` drains the bus, so the bus itself
                # is part of the "keep ticking fast" condition.
                active = (
                    controller.mission_id is not None
                    or controller.pending_start is not None
                    or controller.state in ('PREPARING', 'COARSE', 'STOPPING')
                    or self.bus.pending() > 0)
                self.harness.step()
                self.steps += 1
                self._record(controller)
                if active:
                    if self.steps % 8 == 0:
                        await asyncio.sleep(0)
                else:
                    await asyncio.sleep(0.05)
            except Exception as error:  # noqa: BLE001 - fixture log
                self.errors.append(f'{type(error).__name__}: {error}')
                await asyncio.sleep(0.05)

    def _record(self, controller):
        """Mirror *what the controller did*; never invent a terminal state.

        ``phase`` is the last controller state seen while the mission was
        running.  ``state`` is copied from the mission row the controller itself
        wrote through ``begin_stop``/``_finish_stop``; the runner does not decide
        success (the plan-50 fixture did, which is exactly what R5 removed).
        """

        mission_id = controller.mission_id
        if mission_id:
            self._active_mission = str(mission_id)
            entry = self.runtimes.setdefault(self._active_mission, {})
            entry.update({
                'phase': controller.state,
                'profile': controller.active_profile,
                'pilot': controller.pilot_mode,
                'arrival_policy': controller.arrival_policy,
                'permission_problem': controller._last_permission_problem,
            })
            return
        finished = self._active_mission
        if not finished:
            return
        entry = self.runtimes.get(finished)
        if entry is None or entry.get('state'):
            return
        try:
            row = self.store.get_mission(finished)
        except Exception:  # noqa: BLE001 - fixture only
            return
        if row.get('state') in ('SUCCEEDED', 'FAILED', 'CANCELED'):
            entry['state'] = row['state']
            entry['reason_code'] = row.get('reason_code')
            entry['stop_confirmed'] = row.get('stop_confirmed')
            entry['last_phase'] = entry.get('phase')


def enable_isolated_switches():
    """Turn on the three switches this isolated instance needs (plan 50 §6.2).

    Deliberately *not* done at import time: importing this module from a test
    must not silently activate the new profile for every other test in the
    process (that is how a fixture leaks state into production defaults).
    """

    os.environ.setdefault('STATION_LINE_STOP_V2_ACTIVATE', '1')
    os.environ.setdefault('STATION_PILOT_V3_ENABLE', '1')
    os.environ.setdefault('STATION_LINE_STOP_V2_TEST_EVIDENCE', '1')


def build():
    enable_isolated_switches()
    directory = tempfile.TemporaryDirectory(
        prefix='s100-plan50-ui-', ignore_cleanup_errors=True)
    root = Path(directory.name)
    store = SiteStore(root / 'data')
    map_record = store.import_map(write_map(root), name='warehouse')
    store.activate_map(map_record['id'], map_record['revision'])
    graph = GraphSnapshot(
        map_record['id'], map_record['revision'], 0,
        (Node('n1', 'station', 'N1', -2.0, 0.0),
         Node('n2', 'station', 'N2', 0.04, 0.0),
         Node('n3', 'station', 'N3', 0.04, 2.0)),
        (Edge('e12', 'n1', 'n2'), Edge('e23', 'n2', 'n3'),
         Edge('e32', 'n3', 'n2')),
    )
    saved = store.save_graph(graph, 0)
    config_path = root / 'line_stop_v2.json'
    config_path.write_text(
        json.dumps(measured_config(map_record['id'],
                                   map_record['revision'],
                                   saved.graph_revision), ensure_ascii=False),
        encoding='utf-8')
    status = SharedStatus({
        'state': 'IDLE', 'mode': 'TOPOLOGY', 'status_mono': time.monotonic(),
        'base_available': True, 'lidar_available': True,
        'amcl_available': True, 'imu_bias_ready': True,
        'imu_bias_fresh': True, 'imu_data_fresh': True,
        'tf_fresh': True, 'scan_fresh': True, 'base_fresh': True,
        'pose_required': False, 'pose_confirmed': True,
        'active_map_id': map_record['id'],
        'active_map_revision': map_record['revision'],
    })
    bus = CommandBus()
    arbiter = ControlArbiter()
    pose_gate = PoseGate()
    pose_gate.clear()
    service = SiteService(
        store, Gateway(), ModeManager(), arbiter, pose_gate, bus, status,
        ordinary_config_path=str(config_path),
        allow_test_evidence=True)
    harness = StationHarness(
        store, config_path, start_pose=START_POSE,
        trace_root=str(root / 'trace'))
    harness.configure(bus)
    run = StationRunner(harness, store, bus)
    app = create_app(bus, status, ScanBuffer(), PoseBuffer(),
                     site_service=service, arbiter=arbiter)
    app['store'] = store
    app['runner'] = run
    app['service'] = service
    app['controller'] = harness.controller
    app['harness'] = harness
    app['fixture_dir'] = directory

    async def context(_app):
        run.start(asyncio.get_running_loop())
        yield

    app.cleanup_ctx.append(context)

    async def fixture_status(_request):
        missions = {}
        for mission in store.list_missions(20):
            missions[mission['id']] = {
                'state': mission['state'],
                'phase': mission.get('phase'),
                'reason_code': mission.get('reason_code'),
                'profile': (mission.get('route') or {}).get(
                    'execution_profile'),
                'node_ids': mission.get('node_ids'),
                'stop_confirmed': mission.get('stop_confirmed'),
            }
        controller = harness.controller
        return web.json_response({
            'commands': list(run.commands),
            'errors': list(run.errors),
            'missions': missions,
            'runtimes': {key: dict(value) for key, value in run.runtimes.items()},
            'controller': {
                'state': controller.state,
                'mission_id': controller.mission_id,
                'active_profile': controller.active_profile,
                'requested_profile': controller.requested_profile,
                'pilot_mode': controller.pilot_mode,
                'arrival_policy': controller.arrival_policy,
                'imu_freeze': controller.imu_bridge.freeze_status(),
                'permission_problem': controller._last_permission_problem,
                'trace': controller.trace_health(),
            },
            'environment': {
                'activate': os.environ.get('STATION_LINE_STOP_V2_ACTIVATE'),
                'v3_enable': os.environ.get('STATION_PILOT_V3_ENABLE'),
                'test_evidence': os.environ.get(
                    'STATION_LINE_STOP_V2_TEST_EVIDENCE'),
            },
            'activated': service.line_stop_activated,
            'implementation_id': runtime_identity.implementation_id(),
            'profiles': service.capabilities()['line_stop_v2'],
        })

    async def fixture_mission(request):
        mission = store.get_mission(request.match_info['mission_id'])
        evidence = store.mission_evidence(mission['id'])
        return web.json_response({
            'mission': mission,
            'evidence': evidence,
        })

    async def fixture_plant(_request):
        return web.json_response({
            'truth': harness.plant.truth(),
            'commands': harness.commands[-40:],
            'steps': harness.sim_time,
        })

    app.router.add_get('/fixture-status', fixture_status)
    app.router.add_get('/fixture-mission/{mission_id}', fixture_mission)
    app.router.add_get('/fixture-plant', fixture_plant)
    return app, directory


if __name__ == '__main__':
    application, temp = build()
    web.run_app(application, host='127.0.0.1', port=PORT, print=None)
