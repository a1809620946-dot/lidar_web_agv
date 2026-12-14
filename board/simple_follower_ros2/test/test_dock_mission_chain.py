"""Plan 72 P2: one NAV_DOCK mission through the *real* controller.

The chain under test is the production one:

``start_mission`` -> ``_queue_start`` -> ``_poll_pending_start`` ->
``_start_route_data`` -> coarse pilot -> ``begin_stop`` (internal handover) ->
``DockMission`` (align / marker wait) -> ``DockingRuntime.start_for_mission`` ->
dock stop confirmation -> ``DockMission.begin_return`` -> reverse-only commands
-> final stop -> ``SUCCEEDED / AT_DOCK``.

Only sensor boundaries are simulated (the plant pose, odometry, camera info and
ArUco observations).  No ROS runtime, no robot, no camera and no network.
"""

import json
import math
import sys
import types
from pathlib import Path

import pytest

from simple_follower_ros2.data_store import SiteStore
from simple_follower_ros2.docking_debug import DEFAULTS as DOCKING_DEFAULTS
from simple_follower_ros2.docking_debug import CameraPreview, DockingSettings
from simple_follower_ros2.dock_mission import build_dock_snapshot, dock_sequence_hash
from simple_follower_ros2.topology import (
    DockConfig,
    DockReturn,
    Edge,
    GraphSnapshot,
    Node,
    compile_route,
)

MARKER_ID = 582
MARKER_SIZE = 0.10
TARGET_Z = 0.23
DOCK_X = 1.2
MARKER_X = 1.8
CAMERA_FRAME = 'camera_color_optical_frame'


def write_map(directory):
    root = Path(directory)
    (root / 'map.pgm').write_bytes(b'P5\n10 10\n255\n' + bytes([254] * 100))
    (root / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: 1.0\n'
        'origin: [0,0,0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8')
    return root / 'map.yaml'


def docking_params(**overrides):
    params = dict(DOCKING_DEFAULTS)
    params.update({'marker_id': MARKER_ID, 'marker_size': MARKER_SIZE,
                   'target_distance': TARGET_Z, 'target_gap': 0.0,
                   'stable_seconds': 1.0, 'max_duration': 30.0})
    params.update(overrides)
    return params


def marker_message(stamp, distance, lateral=0.0, marker_id=MARKER_ID,
                   normal_yaw_deg=None):
    """The ``visualization_msgs/Marker`` surface ``DockingRuntime.observe`` reads.

    ``normal_yaw_deg=None`` keeps the historical billboard tag (normal always
    faces the camera, so ``yaw_deg`` stays 0).  A wall-mounted tag keeps its
    world normal, so ``normal_yaw_deg`` must carry the camera yaw change; plan
    79's retreat needs that to separate a rotation from a lateral translation.
    """

    orientation = types.SimpleNamespace(x=0.0, y=1.0, z=0.0, w=0.0)
    if normal_yaw_deg is not None:
        # A rotation about the optical y axis: yaw_deg = atan2(nx, -nz).
        angle = math.pi - math.radians(normal_yaw_deg)
        orientation = types.SimpleNamespace(
            x=0.0, y=math.sin(angle / 2.0), z=0.0,
            w=math.cos(angle / 2.0))

    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(
                sec=int(stamp),
                nanosec=int(round((stamp - int(stamp)) * 1e9))),
            frame_id=CAMERA_FRAME),
        # Upstream aruco_ros/single uses a fixed RViz object ID, not tag 582.
        action=0, id=1,
        scale=types.SimpleNamespace(x=MARKER_SIZE, y=MARKER_SIZE),
        pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=lateral, y=0.0, z=distance),
            # Normal towards the camera -> yaw 0 in observe()'s convention.
            orientation=orientation))


@pytest.mark.parametrize('plc_sensor_cycle', [False, True])
def test_two_docks_use_distinct_frozen_targets_and_finish_in_one_mission(
        tmp_path, monkeypatch, plc_sensor_cycle):
    from test_line_stop_contract import measured_config
    from simple_follower_ros2 import implementation_id
    from simple_follower_ros2.ordinary_arrival import line_stop_config_from_dict

    monkeypatch.setenv('STATION_PILOT_V3_ENABLE', '1')
    monkeypatch.setenv('STATION_LINE_STOP_V2_ACTIVATE', '1')
    stack = DockStack(tmp_path)
    controller = stack.harness.controller
    try:
        active = stack.map
        first = stack.store.get_dock_profile('dock-c')
        second = stack.store.save_dock_profile(
            'd', docking_params(target_distance=.31), {}, 16, 'test-d', target_z=.31)
        graph = stack.store.save_graph(GraphSnapshot(
            active['id'], active['revision'], stack.graph.graph_revision,
            (*stack.graph.nodes, Node('d', 'dock', 'D', 2.6, 0., docking=DockConfig(
                profile_id=second['id'], profile_revision=second['revision'],
                handover_yaw=0., return_policy=DockReturn(**stack.policy)))),
            (*stack.graph.edges, Edge('cd', 'c', 'd'))), stack.graph.graph_revision)
        current = implementation_id.implementation_id()
        identity = {'map_id': active['id'], 'map_revision': active['revision'],
                    'graph_revision': graph.graph_revision, 'implementation_id': current}
        data = measured_config(identity=identity, permissions={
            'ordinary_node_ids': ['a', 'c', 'd'], 'spin_node_ids': ['a', 'c', 'd'],
        })
        Path(stack.harness.config_path).write_text(json.dumps(data), encoding='utf-8')
        config = line_stop_config_from_dict(data)

        def compile(nodes):
            return compile_route(graph, nodes[0], nodes[-1], active['id'], active['revision'],
                                 ordinary_config=config, execution_profile='nav_line_stop_v25',
                                 ordered_node_ids=nodes)

        legs = []
        for node, profile, path in zip(graph.nodes[1:], (first, second),
                                       (['a', 'c'], ['c', 'd'])):
            dock = build_dock_snapshot(
                node_id=node.id, node_x=node.x, node_y=node.y, profile=profile,
                handover_yaw=0., wait_timeout_s=5., return_policy=stack.policy,
                now=1234., **identity)
            legs.append({'route': compile(path).to_payload(), 'dock': dock})
        stack.store.claim_activity('mission', 'two-docks', 'test', 1)
        mission = stack.store.create_mission(
            compile(['a', 'c', 'd']), kind='NAV_DOCK', request_id='two-docks',
            dock_snapshot={'legs': legs, 'stop_indices': [1, 2],
                           'snapshot_hash': dock_sequence_hash(legs)},
            plc_handoff=plc_sensor_cycle, plc_sensor_cycle=plc_sensor_cycle)
        stack.store.retarget_activity('two-docks', mission['id'])
        levels = [0, 0]
        if plc_sensor_cycle:
            from simple_follower_ros2.plc_conveyor_sequence import PlcConveyorSequence

            controller.configure_conveyor(lambda *_: None)
            monkeypatch.setattr(controller, '_read_plc_sensors', lambda: levels)

            def open_sensors():
                controller._plc_sequence = PlcConveyorSequence(controller.conveyor_outputs)

            monkeypatch.setattr(controller, '_open_plc_sensors', open_sensors)
        stack.step()
        assert controller.start_mission(mission['id'])
        if plc_sensor_cycle:
            def in_phase(phase):
                return (controller._plc_sequence is not None
                        and controller._plc_sequence.phase == phase)

            assert stack.run_until(lambda: controller._plc_sensor_ready)
            assert not controller.conveyor_outputs.states[6]
            controller._plc_handoff_belt(json.dumps({
                'mission_id': mission['id'], 'pulse': 'unused'}), 'plc-first')
            assert stack.run_until(lambda: in_phase('REVERSE_TO_FRONT'))
            assert controller.conveyor_outputs.states[6]
            levels[0] = 1
            assert stack.run_until(lambda: in_phase('FRONT_PAUSE'))
            assert not controller.conveyor_outputs.states[6]
            until = controller._plc_sequence.deadline
            assert until == pytest.approx(stack.harness.clock.now_s + .45)
            assert stack.run_until(lambda: in_phase('REVERSE_TO_REAR'))
            levels[:] = [0, 1]
            assert stack.run_until(lambda: in_phase('LOADED'))
            assert not controller.conveyor_outputs.states[6]
            controller._finish_plc_handoff(mission['id'])
        assert stack.run_until(lambda: controller.dock_mission is not None
                               and controller.dock_mission.context.node_id == 'd')
        assert stack.store.get_mission(mission['id'])['state'] == 'RUNNING'
        stack.marker_x = 3.2
        if plc_sensor_cycle:
            assert stack.run_until(lambda: in_phase('FORWARD_TO_FRONT'))
            assert controller.conveyor_outputs.states[7]
            levels[:] = [1, 0]
            assert stack.run_until(lambda: in_phase('WAITING_SECOND_STATION_WORK'))
            assert not controller.conveyor_outputs.states[7]
            stack.run_until(lambda: False, max_seconds=.5)
            assert controller.state == 'CONVEYOR_TASK'
            assert stack.run_until(lambda: controller._plc_handoff['pick_ready'])
            assert stack.harness.clock.now_s - controller._plc_handoff['parked_at'] >= 1.0
            levels[0] = 0
            stack.run_until(lambda: False, max_seconds=.5)
            assert controller.state == 'CONVEYOR_TASK'
            assert not controller._plc_handoff['pick_ready']
            from simple_follower_ros2.web_backend.commands import CommandBus

            bus = CommandBus()
            controller.configure_command_bus(bus)
            bus.submit('plc_second_pick_ack', mission['id'])
            assert stack.run_until(lambda: controller._plc_handoff['pick_acked'])
            assert controller.state == 'CONVEYOR_TASK'
            levels[0] = 1
            assert stack.run_until(lambda: controller._plc_sequence.front_clear_since is None)
            levels[0] = 0
            assert stack.run_until(lambda: controller._plc_sequence.front_clear_since is not None)
            cleared_at = controller._plc_sequence.front_clear_since
            stack.run_until(lambda: False, max_seconds=.75)
            assert controller.state == 'CONVEYOR_TASK'
            assert stack.run_until(lambda: controller.state == 'RETURN')
            assert stack.harness.clock.now_s - cleared_at >= 1.0
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert (row['state'], row['phase'], row['stop_confirmed']) == ('SUCCEEDED', 'AT_DOCK', True)
        assert stack.start_count == 2
        controller._stop_trace()
        trace = read_trace(stack.root / 'trace')
        assert [r['node_id'] for r in trace if r['kind'] == 'dock_mission_success'] == ['c', 'd']
        evidence = stack.store.mission_evidence(mission['id'])
        checks = evidence['summary']['dock_pose_checks']
        assert [leg['node_id'] for leg in checks] == ['c', 'd']
        assert checks[0]['docking_run_id'] != checks[1]['docking_run_id']
        assert all(leg['round_trip'] for leg in checks)
        records = [json.loads(line) for line in
                   (stack.root / 'docking_runs.jsonl').read_text(encoding='utf-8').splitlines()]
        assert [r['effective_target_z'] for r in records] == [TARGET_Z, .31]
    finally:
        stack.close()


class DockStack:
    def __init__(self, tmp_path, *, handover_yaw=0.0, wait_timeout_s=5.0,
                 return_policy=None, max_distance=2.0, speed=0.03,
                 start_pose=(0.0, 0.0, 0.0), fixed_marker_normal=False,
                 forward_strategy=None, docking_overrides=None):
        import station_harness

        self.root = Path(tmp_path)
        self.store = SiteStore(self.root / 'data')
        self.closed = False
        self.fixed_marker_normal = fixed_marker_normal
        self.marker_yaw = 0.0
        self.map = self.store.import_map(write_map(self.root), name='warehouse')
        self.store.activate_map(self.map['id'], self.map['revision'])
        self.params = docking_params(**(docking_overrides or {}))
        profile = self.store.save_dock_profile(
            'c', self.params, {}, 16, '4e92760e26f62e5d', target_z=TARGET_Z)
        policy = dict(DockReturn(
            mode='reverse_only', max_distance_m=max_distance,
            speed_m_s=speed, tolerance_m=0.05, timeout_s=60.0,
            max_lateral_error_m=0.10).to_dict())
        if return_policy is not None:
            policy.update(return_policy)
        self.policy = policy
        graph = GraphSnapshot(
            self.map['id'], self.map['revision'], 0,
            (Node('a', 'normal', 'A', 0.0, 0.0),
             Node('c', 'dock', 'C', DOCK_X, 0.0,
                  docking=DockConfig(
                      profile_id=profile['id'],
                      profile_revision=profile['revision'],
                      handover_yaw=handover_yaw,
                      wait_timeout_s=wait_timeout_s,
                      return_policy=DockReturn(**policy)))),
            (Edge('ac', 'a', 'c'), Edge('ca', 'c', 'a')),
        )
        self.graph = self.store.save_graph(graph, 0)
        node = next(item for item in self.graph.nodes if item.id == 'c')
        self.snapshot = build_dock_snapshot(
            node_id='c', node_x=node.x, node_y=node.y,
            map_id=self.map['id'], map_revision=self.map['revision'],
            graph_revision=self.graph.graph_revision,
            profile=profile,
            handover_yaw=handover_yaw,
            wait_timeout_s=wait_timeout_s,
            return_policy=policy,
            implementation_id='impl-test', now=1234.0,
            **({'forward_strategy': forward_strategy} if forward_strategy else {}))

        self.harness = station_harness.StationHarness(
            self.store, self.root / 'unused_ordinary.json',
            start_pose=start_pose, station_names=('a', 'c'),
            trace_root=self.root / 'trace')
        self.harness.configure(None)
        self._install_docking_runtime()
        self.marker_x = MARKER_X
        self.marker_y = 0.0
        self.marker_id = MARKER_ID
        self.history = []

    # -- simulated sensors ---------------------------------------------
    def _install_docking_runtime(self):
        import simple_follower_ros2.docking_runtime as runtime_module
        from simple_follower_ros2.docking_runtime import DockingRuntime

        # ``DockingRun`` uses monotonic time for stability/duration; the
        # harness's simulated clock must drive it or a 20 Hz simulation would
        # never reach one second of "stable".
        self._original_docking_time = runtime_module.time
        runtime_module.time = self.harness.clock
        settings = DockingSettings(self.root / 'docking.json')
        self.runtime = DockingRuntime(
            self.harness.controller, settings, CameraPreview())
        self.runtime.camera = {
            'frame': CAMERA_FRAME, 'width': 640, 'height': 480,
            'calibrated': True, 'fx': 600.0, 'fy': 600.0,
            'cx': 320.0, 'cy': 240.0, 'distortion_nonzero': False}
        self.runtime.detector = {
            'marker_id': MARKER_ID, 'marker_size': MARKER_SIZE,
            'reference_frame': CAMERA_FRAME, 'camera_frame': CAMERA_FRAME,
            'image_is_rectified': True}
        self.harness.controller.docking = self.runtime
        # Simulate the paired fused TF input required by the deployed handover.
        # Keep source timestamps independent so stale-odometry tests still fail.
        def fused_pose(at=None):
            harness = self.harness
            return {
                'valid': True, 'x': harness.plant.x, 'y': harness.plant.y,
                'yaw': harness.plant.yaw, 'source_stamp': harness.odom_stamp,
                'stamp': harness.odom_stamp, 'source': 'tf:odom_combined',
                'age': harness.clock.now_s - harness.odom_stamp,
            }

        self.runtime.line_pose_sample = fused_pose
        lookup_pose = self.harness.controller._lookup_pose

        def lookup_with_stamp(*args, **kwargs):
            self.harness.controller._map_tf_stamp = self.harness.clock.now()
            return lookup_pose(*args, **kwargs)

        self.harness.controller._lookup_pose = lookup_with_stamp
        # Ordinary chain tests simulate the detector appearing only once the
        # post-alignment marker wait is reached. Process-boundary tests below
        # replace this graph query with the actual fake-child lifecycle.
        count_publishers = self.harness.controller.count_publishers
        self.harness.controller.count_publishers = lambda topic: (
            int(self.harness.controller.state in (
                'DOCK_WAIT', 'DOCKING', 'RETREAT_VISUAL', 'RETURN'))
            if topic == '/aruco_single/marker' else count_publishers(topic))
        self.start_count = 0
        original = self.runtime.start_for_mission

        def counted(context):
            self.start_count += 1
            return original(context)

        self.runtime.start_for_mission = counted

    def feed_sensors(self):
        clock = self.harness.clock.now_s
        self.runtime.camera_time = clock
        self.runtime.detector_time = clock
        x, y, yaw = self.harness.plant.x, self.harness.plant.y, \
            self.harness.plant.yaw
        dx, dy = self.marker_x - x, self.marker_y - y
        forward = dx * math.cos(yaw) + dy * math.sin(yaw)
        lateral = dx * math.sin(yaw) - dy * math.cos(yaw)
        if forward > 0.05:
            self.runtime.observe(
                marker_message(self.harness.pose_stamp, forward, lateral,
                               self.marker_id,
                               # A wall-mounted tag keeps its world normal, so
                               # the reported yaw is the inverse of the body yaw.
                               normal_yaw_deg=(math.degrees(self.marker_yaw - yaw)
                                               if self.fixed_marker_normal
                                               else None)))

    # -- mission --------------------------------------------------------
    def create_mission(self, execution_profile=None, kind='NAV_DOCK', plc_handoff=False):
        kwargs = {}
        if execution_profile is not None:
            # Exercise the same V2 snapshot/entry gate as the workbench, rather
            # than silently testing only the legacy coarse-navigation route.
            from test_line_stop_contract import measured_config
            from simple_follower_ros2 import implementation_id
            from simple_follower_ros2.ordinary_arrival import (
                line_stop_config_from_dict)

            runtime_id = implementation_id.implementation_id()
            data = measured_config(
                identity={'map_id': self.map['id'],
                          'map_revision': self.map['revision'],
                          'graph_revision': self.graph.graph_revision,
                          'implementation_id': runtime_id},
                permissions={'ordinary_node_ids': ['a', 'c'],
                             'spin_node_ids': ['a', 'c']})
            Path(self.harness.config_path).write_text(
                json.dumps(data), encoding='utf-8')
            kwargs = {'execution_profile': execution_profile,
                      'ordinary_config': line_stop_config_from_dict(data)}
        compiled = compile_route(
            self.graph, 'a', 'c', self.map['id'], self.map['revision'], **kwargs)
        # The production HTTP layer claims the single activity slot *before* the
        # mission exists and retargets it to the mission id.  The controller's
        # mission-mode health check requires that ownership (plan 72 F1), so the
        # harness must claim it the same way instead of driving a slot-less
        # mission that production can never produce.
        self.store.claim_activity('mission', 'dock-chain-1',
                                  'harness-session', 1,
                                  actor='station_harness')
        mission = self.store.create_mission(
            compiled, kind=kind,
            dock_snapshot=self.snapshot if kind == 'NAV_DOCK' else None,
            plc_handoff=plc_handoff,
            request_id='dock-chain-1')
        self.store.retarget_activity('dock-chain-1', mission['id'],
                                     actor='station_harness')
        return mission

    def start(self, execution_profile=None, kind='NAV_DOCK', plc_handoff=False):
        mission = self.create_mission(execution_profile, kind=kind, plc_handoff=plc_handoff)
        # One idle tick gives the controller the /scan and /odom samples a
        # running process already has; ``start_mission`` refuses a stale scan.
        self.step()
        assert self.harness.controller.start_mission(mission['id'])
        return mission

    def step(self):
        self.feed_sensors()
        state = self.harness.step()
        command = self.harness.commands[-1] if self.harness.commands else (
            None, 0.0, 0.0)
        self.history.append((state, float(command[1]), float(command[2])))
        return state

    def run_until(self, predicate, max_seconds=180.0):
        steps = int(max_seconds / 0.05)
        for _index in range(steps):
            self.step()
            if predicate():
                return True
        return False

    def run_until_settled(self, max_seconds=240.0):
        return self.run_until(
            lambda: self.harness.controller.mission_id is None
            and self.harness.controller.state in (
                'IDLE', 'DOCKED', 'FAULT', 'ESTOP'),
            max_seconds=max_seconds)

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.harness.shutdown()
        finally:
            import simple_follower_ros2.docking_runtime as runtime_module
            runtime_module.time = self._original_docking_time
            self.store.close()


@pytest.fixture
def stack(tmp_path):
    built = DockStack(tmp_path)
    try:
        yield built
    finally:
        built.close()


def test_full_chain_dock_then_reverse_back(stack):
    mission = stack.start()
    controller = stack.harness.controller

    # Phase 1: coarse navigation and the internal (non-terminal) handover.
    assert stack.run_until(lambda: controller.state in (
        'DOCK_ALIGN', 'DOCK_WAIT', 'DOCKING')), \
        controller.state
    assert mission['kind'] == 'NAV_DOCK'
    row = stack.store.get_mission(mission['id'])
    assert row['state'] == 'RUNNING', row['state']

    # Phase 2: gate alignment, bounded marker wait and one real docking run.
    assert stack.run_until(lambda: controller.state == 'DOCKING'), \
        controller.state
    assert stack.start_count == 1
    assert stack.run_until(lambda: controller.state == 'RETURN'), \
        controller.state
    assert stack.start_count == 1  # exactly one docking run
    row = stack.store.get_mission(mission['id'])
    assert row['state'] == 'RUNNING'  # docking success is *not* mission success
    assert math.isclose(float(row['dock_snapshot']['handover']['yaw']),
                        0.0, abs_tol=1e-9)

    # Phase 3: the reverse return completes and only then does the mission end.
    assert stack.run_until_settled()
    row = stack.store.get_mission(mission['id'])
    assert row['state'] == 'SUCCEEDED', row
    assert row['phase'] == 'AT_DOCK'
    assert row['stop_confirmed'] == 1
    assert controller.state == 'DOCKED'
    assert controller.dock_mission is None and controller.mission_id is None
    # The docking run reports the frozen profile identity it really executed.
    assert stack.runtime.result['mission_mode'] is True
    assert stack.runtime.result['config_revision'] == 16
    assert stack.runtime.result['config_hash'] == '4e92760e26f62e5d'
    assert row['dock_snapshot']['profile']['source_hash'] == \
        stack.runtime.result['config_hash']

    # The return segment is reverse-only and never rotates at standstill.
    return_rows = [item for item in stack.history if item[0] == 'RETURN']
    assert return_rows, 'no return segment observed'
    for _state, linear, angular in return_rows:
        assert linear <= 0.0
        if linear == 0.0:
            assert angular == 0.0
    assert any(linear < 0.0 for _state, linear, _angular in return_rows)

    # The distance comes from the recorded displacement, not from camera z.
    stack.harness.controller._stop_trace()
    trace = read_trace(stack.root / 'trace')
    begin = [row for row in trace if row.get('kind') == 'dock_return_begin']
    assert len(begin) == 1, begin
    assert begin[0]['mode'] in ('straight', 'path_follow')
    assert begin[0]['path_length_m'] > 0.20
    assert not math.isclose(begin[0]['path_length_m'], TARGET_Z, abs_tol=0.02)
    success = [row for row in trace
               if row.get('kind') == 'dock_mission_success']
    assert len(success) == 1
    assert success[0]['return_distance_m'] > 0.20
    assert success[0]['return_distance_m'] > TARGET_Z


@pytest.mark.parametrize('marker_travel_m', [0.33, 0.60])
def test_line_dock_returns_and_verifies_the_stop_on_short_and_long_paths(
        tmp_path, marker_travel_m):
    stack = DockStack(tmp_path, forward_strategy='line_v2',
                      docking_overrides={'v2_return_speed': 0.20,
                                         'max_duration': 120.0})
    try:
        stack.marker_x = DOCK_X + TARGET_Z + marker_travel_m
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert (row['state'], row['phase'], row['stop_confirmed']) == (
            'SUCCEEDED', 'AT_DOCK', 1), (
            row['reason_code'], row['reason_message'], row['phase'])
        stack.harness.controller._stop_trace()
        trace = read_trace(stack.root / 'trace')
        reverse = [event for event in trace if event['kind'] == 'dock_return']
        assert reverse[0]['mode'] == 'line_v2'
        assert all(event['v'] <= 0.0 for event in reverse)
        terminal = reverse[-1]
        assert terminal['return_stage'] == 'terminal'
        assert terminal['v'] == terminal['w'] == 0.0
        assert terminal['s_remaining_m'] <= terminal['terminal_stop_distance_m']
        verify = next(event for event in trace if event['kind'] == 'dock_return_verify')
        assert verify['ok'] and verify['map_error_m'] < 0.05
        assert verify['odom_error_m'] < 0.05
        evidence = stack.store.mission_evidence(mission['id'])
        check, = evidence['summary']['dock_pose_checks']
        assert check['transfer'] is None
        assert check['points']['before_reverse']['transfer'] == 'skipped'
        assert check['round_trip']['map']['distance_m'] == pytest.approx(
            verify['map_error_m'], abs=.0001)
        assert check['round_trip']['map']['yaw_deg'] == verify['map_yaw_error_deg']
        assert check['approach']['odom']['forward_m'] > 0.
        assert check['reverse']['odom']['forward_m'] < 0.
    finally:
        stack.close()


@pytest.mark.parametrize('on_axis', [True, False])
def test_handover_yaw_is_aligned_without_forward_motion(tmp_path, on_axis):
    yaw = 0.25
    stack = DockStack(tmp_path, handover_yaw=yaw, fixed_marker_normal=True,
                      forward_strategy='line_v2')
    try:
        if on_axis:
            # A wall perpendicular to the taught axis has both its centre and
            # its normal rotated around the handover, independently of the car.
            stack.marker_x = DOCK_X + (MARKER_X - DOCK_X) * math.cos(yaw)
            stack.marker_y = (MARKER_X - DOCK_X) * math.sin(yaw)
            stack.marker_yaw = yaw
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCK_ALIGN')
        # The gate alignment may rotate at the handover point; it must not
        # drive forward while doing so.
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        align_rows = [item for item in stack.history
                      if item[0] == 'DOCK_ALIGN']
        assert align_rows
        assert all(abs(linear) < 1e-9 for _state, linear, _angular in align_rows)
        assert any(abs(angular) > 0.0 for _state, _linear, angular in align_rows)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        if on_axis:
            assert row['state'] == 'SUCCEEDED'
            assert row['stop_confirmed']
        else:
            assert row['state'] == 'FAILED' and row['reason_code'] == 'DOCK_FAILED'
            assert '直线进站中止' in row['reason_message']
            assert not any(state == 'RETURN' for state, _, _ in stack.history)
    finally:
        stack.close()


def test_a_persistently_blocked_align_times_out_and_releases_the_slot(tmp_path):
    """Plan 81 P2: the scan gate must not suspend the alignment bound either."""

    stack = DockStack(tmp_path, handover_yaw=0.25)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCK_ALIGN'), \
            controller.state
        # An obstacle right next to the chassis never clears: the gate rotation
        # must still end by begin_align's 15 s bound instead of waiting forever.
        stack.harness.scan.ranges = [0.12] * len(stack.harness.scan.ranges)
        cut = len(stack.history)
        assert stack.run_until_settled(max_seconds=90.0), \
            'a blocked gate alignment waited forever'
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'DOCK_ALIGN_TIMEOUT', row
        assert row['phase'] == 'DOCK_GATE_ALIGN', row
        assert controller.state in ('IDLE', 'FAULT')
        assert stack.store.active_activity() is None
        wait_rows = stack.history[cut:]
        assert wait_rows
        assert all(abs(linear) <= 1e-9 and abs(angular) <= 1e-9
                   for _state, linear, angular in wait_rows)
    finally:
        stack.close()


def test_marker_wait_timeout_fails_without_motion(tmp_path):
    stack = DockStack(tmp_path, wait_timeout_s=1.0)
    try:
        stack.marker_x = 50.0  # never visible
        stack.marker_y = 50.0
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'WAIT_TIMEOUT'
        assert row['phase'] == 'WAIT_MARKER'
        check, = stack.store.mission_evidence(mission['id'])['summary']['dock_pose_checks']
        assert set(check['points']) == {'handover'}
        assert check['stop_code'] == 'WAIT_TIMEOUT' and check['round_trip'] is None
        assert stack.start_count == 0
        assert stack.harness.controller.dock_mission is None
        # A failed wait never starts the docking motion.
        docking_rows = [item for item in stack.history
                        if item[0] == 'DOCKING']
        assert not docking_rows
    finally:
        stack.close()


def test_cancel_during_return_stops_and_never_succeeds(tmp_path):
    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETURN')
        cut = len(stack.harness.commands)
        assert controller.cancel_current_task(mission['id'])
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'CANCELED'
        assert row['reason_code'] == 'OPERATOR_CANCEL'
        # Nothing after the cancel request may command motion.
        tail = stack.harness.commands[cut:]
        assert tail
        assert all(abs(item[1]) <= 1e-9 and abs(item[2]) <= 1e-9
                   for item in tail)
    finally:
        stack.close()


def test_estop_during_docking_fails_the_mission(tmp_path):
    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCKING')
        controller.emergency_stop()
        stack.run_until(lambda: controller.state in ('ESTOP', 'IDLE'),
                        max_seconds=5.0)
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'ESTOP'
        assert stack.start_count == 1
    finally:
        stack.close()


def test_wrong_detector_target_fails_before_motion(tmp_path):
    stack = DockStack(tmp_path)
    try:
        stack.runtime.detector['marker_id'] = 999
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'WRONG_MARKER'
        assert stack.start_count == 0
    finally:
        stack.close()


def test_rear_obstacle_blocks_the_return(tmp_path):
    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETURN')
        # The lidar sees something 0.12 m behind the vehicle: the reverse sweep
        # is not clear, so the mission must stop with RETURN_BLOCKED.
        block_rear(stack)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'RETURN_BLOCKED'
        assert '后方' in (row['reason_message'] or '')
        tail = [item for item in stack.history if item[0] == 'RETURN']
        assert tail
        assert all(linear <= 0.0 for _state, linear, _angular in tail)
    finally:
        stack.close()


@pytest.mark.parametrize('forward_strategy', [None, 'line_v2'])
def test_marker_loss_during_docking_fails_without_return(tmp_path, forward_strategy):
    stack = DockStack(tmp_path, forward_strategy=forward_strategy)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCKING')
        assert stack.run_until(lambda: stack.runtime.run and stack.runtime.run.moved)
        # The tag disappears after the run started: the controller must stop
        # (shared stop chain) and never start the return.
        stack.marker_x, stack.marker_y = 50.0, 50.0
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'DOCK_FAILED'
        assert controller.state in ('IDLE', 'FAULT')
        assert not [item for item in stack.history if item[0] == 'RETURN']
        assert not [item for item in stack.history if item[0] == 'CONVEYOR_TASK']
    finally:
        stack.close()


def test_cancel_during_marker_wait_releases_the_slot(tmp_path):
    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        stack.marker_x, stack.marker_y = 50.0, 50.0
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        assert controller.cancel_current_task(mission['id'])
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'CANCELED'
        assert stack.start_count == 0
        # The slot is free: the next task may be accepted (no stuck BUSY).
        assert stack.store.active_activity() is None
    finally:
        stack.close()


def test_coarse_localization_loss_never_enters_docking(tmp_path):
    stack = DockStack(tmp_path)
    try:
        stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'COARSE')

        def broken_pose(timeout=0.0):
            raise RuntimeError('tf unavailable')

        controller._lookup_pose = broken_pose
        assert stack.run_until_settled()
        row = stack.store.list_missions(1)[0]
        assert row['state'] == 'FAILED'
        assert row['reason_code'] == 'TF_UNAVAILABLE'
        assert stack.start_count == 0
        assert not [item for item in stack.history if item[0] == 'DOCKING']
    finally:
        stack.close()


@pytest.mark.parametrize('initially_running', [False, True])
@pytest.mark.parametrize('visual', [False, True])
def test_detector_runs_only_after_navigation_and_alignment_stop(
        tmp_path, monkeypatch, initially_running, visual):
    monkeypatch.setenv('STATION_PILOT_V3_ENABLE', '1')
    monkeypatch.setenv('STATION_LINE_STOP_V2_ACTIVATE', '1')
    stack = DockStack(
        tmp_path, handover_yaw=(0.0 if visual else 0.15),
        fixed_marker_normal=visual,
        return_policy=({'mode': 'visual_reverse_experiment',
                        'turn_yaw': 0.0} if visual else None))
    import simple_follower_ros2.docking_runtime as runtime_module
    controller, runtime = stack.harness.controller, stack.runtime
    children, launches, signals = [], [], []

    class Child:
        def __init__(self):
            self.pid = 10000 + len(children)
            self.returncode = None
            children.append(self)

        def poll(self):
            return self.returncode

        def wait(self, **_kwargs):
            self.returncode = 0
            return 0

    def spawn(argv, **_kwargs):
        launches.append((controller.state, controller.dock_mission.phase,
                         stack.harness.plant.v, stack.harness.plant.w, argv))
        return Child()

    def signal_child(pid, sig):
        signals.append((pid, sig))

    monkeypatch.setattr(runtime_module, 'subprocess', types.SimpleNamespace(
        Popen=spawn, DEVNULL=runtime_module.subprocess.DEVNULL))
    monkeypatch.setattr(runtime_module.os, 'killpg', signal_child, raising=False)
    count_publishers = controller.count_publishers
    controller.count_publishers = lambda topic: (
        sum(child.poll() is None for child in children)
        if topic == '/aruco_single/marker' else count_publishers(topic))
    detector_params = dict(runtime.detector)
    feed = stack.feed_sensors

    def feed_detector():
        feed()
        if any(child.poll() is None for child in children):
            runtime.detector = dict(detector_params)
        else:
            runtime.detector = {}
            runtime.sample = None
            runtime.entry.reset()

    stack.feed_sensors = feed_detector
    try:
        if initially_running:
            runtime.child = Child()
        mission = stack.start(execution_profile='nav_line_stop_v2')
        if initially_running:
            assert len(signals) == 1
            for _ in range(10):
                stack.step()
            assert len(signals) == 1  # one asynchronous stop request
            assert controller.state == 'PREPARING'
            assert controller.pilot is None
            assert all(v == 0.0 and w == 0.0 for _, v, w in stack.history)
            children[0].returncode = 0
        assert stack.run_until(lambda: controller.state == 'COARSE')
        assert runtime.child is None
        assert not launches
        assert stack.run_until(lambda: controller.state == 'DOCK_ALIGN')
        assert not launches
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        # The real start_detector() is called only after the shared stop proof.
        assert len(launches) == 1
        state, phase, v, w, argv = launches[0]
        assert (state, phase) == ('DOCK_WAIT', 'WAIT_MARKER')
        assert abs(v) < 0.01 and abs(w) < 0.02
        assert '/tf:=/aruco_single/tf' in argv
        assert stack.run_until(lambda: controller.state == 'DOCKING')
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row
        assert len(launches) == 1
        assert runtime._mission_detector_started is False
        assert signals[-1][0] == children[-1].pid  # task cleans up its child
    finally:
        for child in children:
            child.returncode = 0
        stack.close()


@pytest.mark.parametrize('cancel', [False, True])
@pytest.mark.parametrize('kind', ['NAV_DOCK', 'NAV_ONLY'])
def test_external_detector_holds_navigation_without_killing_it(stack, cancel, kind):
    controller = stack.harness.controller
    count_publishers = controller.count_publishers
    controller.count_publishers = lambda topic: (
        1 if topic == '/aruco_single/marker' else count_publishers(topic))
    mission = stack.start(kind=kind)
    assert controller.state == 'PREPARING'
    for _ in range(10):
        stack.step()
    assert controller.pilot is None
    assert stack.runtime.child is None
    if cancel:
        assert controller.cancel_current_task(mission['id'])
    assert stack.run_until_settled(max_seconds=15.0)
    row = stack.store.get_mission(mission['id'])
    assert row['state'] == ('CANCELED' if cancel else 'FAILED')
    if not cancel:
        assert row['reason_code'] == 'DETECTOR_ACTIVE_DURING_NAV'
    assert all(v == 0.0 and w == 0.0 for _, v, w in stack.history)
    assert stack.store.active_activity() is None


def test_nav_only_stops_owned_detector_and_waits_before_navigation(stack, monkeypatch):
    import simple_follower_ros2.docking_runtime as runtime_module
    runtime, controller = stack.runtime, stack.harness.controller
    child = types.SimpleNamespace(pid=12345, returncode=None)
    child.poll = lambda: child.returncode
    runtime.child = child
    signals = []
    monkeypatch.setattr(runtime_module.os, 'killpg', lambda *args: signals.append(args),
                        raising=False)
    count_publishers = controller.count_publishers
    controller.count_publishers = lambda topic: (
        int(child.returncode is None) if topic == '/aruco_single/marker'
        else count_publishers(topic))
    stack.start(kind='NAV_ONLY')
    for _ in range(10):
        stack.step()
    assert len(signals) == 1
    assert controller.state == 'PREPARING' and controller.pilot is None
    assert all(v == w == 0. for _state, v, w in stack.history)
    child.returncode = 0
    assert stack.run_until(lambda: controller.state == 'COARSE')
    assert runtime.child is None
    assert stack.run_until_settled()
    assert stack.start_count == 0


def block_rear(stack, distance=0.12):
    scan = stack.harness.scan
    for index in range(len(scan.ranges)):
        angle = scan.angle_min + index * scan.angle_increment
        if abs(math.atan2(math.sin(angle - math.pi),
                          math.cos(angle - math.pi))) <= math.radians(30.0):
            scan.ranges[index] = distance


class ReadyNavClient:
    """A NAV2 action server that is online, exactly like the real board.

    Plan 72 F1: the server being reachable is *normal* during a ``NAV_DOCK``
    mission -- its coarse leg used the same server.  Only a goal that is still
    executing is a motion source.
    """

    def server_is_ready(self):
        return True

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        raise AssertionError('a NAV_DOCK mission must not send a NAV2 goal')


def test_online_nav2_server_does_not_block_the_dock_mission(tmp_path):
    stack = DockStack(tmp_path)
    try:
        stack.harness.controller.nav_client = ReadyNavClient()
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCKING'), \
            controller.state
        assert stack.start_count == 1
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row
        assert row['phase'] == 'AT_DOCK'
        assert row['stop_confirmed'] == 1
        assert controller.state == 'DOCKED'
    finally:
        stack.close()


def test_online_server_without_a_goal_is_not_a_blocker(tmp_path):
    stack = DockStack(tmp_path)
    try:
        stack.marker_x, stack.marker_y = 50.0, 50.0
        stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        controller.nav_client = ReadyNavClient()
        evaluation = stack.runtime.evaluate()
        codes = {item['code'] for item in evaluation['blockers']}
        assert 'NAV_ACTIVE' not in codes, codes
        # A goal that is *still executing* is a real speed source and blocks.
        controller.goal_handle = object()
        try:
            evaluation = stack.runtime.evaluate()
            codes = {item['code'] for item in evaluation['blockers']}
            assert 'NAV_ACTIVE' in codes, codes
            assert not evaluation['can_start']
        finally:
            controller.goal_handle = None
    finally:
        stack.close()


def test_foreign_activity_slot_blocks_the_dock_start(tmp_path):
    stack = DockStack(tmp_path)
    try:
        stack.marker_x, stack.marker_y = 50.0, 50.0
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        # Somebody else takes the single slot while this mission still runs.
        stack.store.release_activity(mission['id'], reason='test_takeover')
        stack.store.claim_activity('mission', 'other-mission',
                                   'other-session', 2)
        evaluation = stack.runtime.evaluate()
        codes = {item['code'] for item in evaluation['blockers']}
        assert 'ACTIVITY_SLOT_OWNED' in codes, codes
        assert not evaluation['can_start']
    finally:
        stack.close()


def test_front_only_scan_refuses_the_return_before_docking(tmp_path):
    """Plan 72 F2: a field of view that never sees backwards is not clearance."""

    import station_harness

    stack = DockStack(tmp_path)
    try:
        stack.harness.scan = station_harness.ClearScan(
            points=180, angle_min=-math.pi / 2,
            angle_increment=math.pi / 180)
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_OBSERVATION_INVALID', row
        assert row['phase'] == 'DOCK_GATE_ALIGN'
        assert stack.start_count == 0
        assert not [item for item in stack.history if item[0] == 'DOCKING']
        assert '覆盖' in (row['reason_message'] or '')
    finally:
        stack.close()


def test_nan_rear_scan_refuses_the_return_before_docking(tmp_path):
    """A fresh message full of NaN is not a clear corridor."""

    import station_harness

    stack = DockStack(tmp_path)
    try:
        scan = station_harness.ClearScan()
        scan.ranges = [float('nan')] * len(scan.ranges)
        stack.harness.scan = scan
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_OBSERVATION_INVALID', row
        assert stack.start_count == 0
        assert not [item for item in stack.history if item[0] == 'DOCKING']
    finally:
        stack.close()


def test_rear_edge_only_scan_refuses_before_docking(tmp_path):
    """Plan-76 R1: a front FOV that only clips the rear sector edges."""

    import station_harness

    stack = DockStack(tmp_path)
    try:
        # 270 deg declared field of view: the beam step reaches 120..135 deg
        # and -135..-120 deg only, so the straight-back centre is unseen while
        # every beam that *is* in the sector is usable (the old rule passed).
        stack.harness.scan = station_harness.ClearScan(
            points=540, angle_min=-math.pi * 3.0 / 4.0,
            angle_increment=math.radians(0.5))
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_OBSERVATION_INVALID', row
        assert row['phase'] == 'DOCK_GATE_ALIGN'
        assert stack.start_count == 0
        assert '覆盖' in (row['reason_message'] or ''), row
        precheck = [item for item in read_trace(stack.root / 'trace')
                    if item.get('kind') == 'dock_return_precheck']
        assert precheck and precheck[-1]['ok'] is False, precheck
        assert precheck[-1]['rear_covered'] is False, precheck[-1]
        assert precheck[-1]['rear_coverage_gap_deg'] > 60.0, precheck[-1]
    finally:
        stack.close()


def test_central_rear_blind_arc_refuses_before_docking(tmp_path):
    """Plan-76 R1: 360 deg declared, +/-40 deg NaN, 34.7% usable overall."""

    import station_harness

    stack = DockStack(tmp_path)
    try:
        scan = station_harness.ClearScan(points=360,
                                         angle_increment=math.radians(1.0))
        scan.ranges = []
        for index in range(360):
            angle = -math.pi + index * math.radians(1.0)
            offset = math.degrees(math.atan2(math.sin(angle - math.pi),
                                             math.cos(angle - math.pi)))
            scan.ranges.append(
                float('nan') if abs(offset) <= 40.0 else 6.0)
        stack.harness.scan = scan
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_OBSERVATION_INVALID', row
        assert row['phase'] == 'DOCK_GATE_ALIGN'
        assert stack.start_count == 0
        assert '关键' in (row['reason_message'] or ''), row
        precheck = [item for item in read_trace(stack.root / 'trace')
                    if item.get('kind') == 'dock_return_precheck']
        assert precheck and precheck[-1]['rear_covered'] is True, precheck
        assert precheck[-1]['rear_usable_ratio'] > 0.25, precheck[-1]
        assert precheck[-1]['rear_key_blind_gap_deg'] >= 59.0, precheck[-1]
    finally:
        stack.close()


def test_stale_scan_source_stops_the_return(tmp_path):
    """Plan-76 R2: fresh receive time is not a fresh scan source time."""

    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'DOCK_WAIT')
        # The precheck above used a fresh frame.  From here on the driver keeps
        # delivering at 20 Hz, but every frame it delivers is five seconds old,
        # exactly like a backlog replay.
        stack.harness.scan_source_lag_s = 5.0
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_OBSERVATION_INVALID', row
        assert row['failure_phase'] == 'RETURN_REVERSE', row
        assert stack.start_count == 1
        assert '源时间' in (row['reason_message'] or ''), row
        status = controller._rear_status()
        assert status['ok'] is False, status
        assert '源时间' in status['reason'], status
        assert status['scan_source_age_s'] >= 4.9, status
        # Nothing may have been driven backwards on the stale frame.
        assert not [item for item in stack.history
                    if item[0] == 'RETURN' and item[1] < 0.0]
    finally:
        stack.close()


def test_stale_scan_source_refuses_the_handover_precheck(tmp_path):
    """Plan-76 R2 also applies *before* docking, not only during the return."""

    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'COARSE')
        # Start-condition scan freshness passed; the driver then falls behind
        # before the handover precheck, so the same joint rule must refuse here.
        stack.harness.scan_source_lag_s = 5.0
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_OBSERVATION_INVALID', row
        assert row['phase'] == 'DOCK_GATE_ALIGN', row
        assert stack.start_count == 0
        assert '源时间' in (row['reason_message'] or ''), row
        precheck = [item for item in read_trace(stack.root / 'trace')
                    if item.get('kind') == 'dock_return_precheck']
        assert precheck and precheck[-1]['ok'] is False, precheck
        assert precheck[-1]['scan_source_age_s'] >= 4.9, precheck[-1]
    finally:
        stack.close()


def test_blocked_rear_corridor_refuses_before_docking(tmp_path):
    stack = DockStack(tmp_path)
    try:
        # 0.28 m is outside the in-place-rotation guard (0.25 m) but inside the
        # reverse sweep limit (0.30 m): the coarse route is legal, the return is
        # not, and the mission must say so before entering the dock.
        block_rear(stack, distance=0.28)
        mission = stack.start()
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_BLOCKED', row
        assert stack.start_count == 0
        assert not [item for item in stack.history if item[0] == 'DOCKING']
    finally:
        stack.close()


def test_aligned_heading_is_the_return_reference(tmp_path):
    """Plan 72 F3: 90° handover must reverse along the post-rotation heading."""

    stack = DockStack(tmp_path, handover_yaw=math.pi / 2)
    try:
        # The taught handover faces +Y, so the tag is straight ahead of the car.
        stack.marker_x, stack.marker_y = DOCK_X, 0.9
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(lambda: controller.state == 'RETURN'), \
            controller.state
        frozen = [row for row in read_trace(stack.root / 'trace')
                  if row.get('kind') == 'dock_handover_frozen']
        assert len(frozen) == 1, frozen
        assert frozen[0]['source'] == 'aligned'
        assert math.isclose(frozen[0]['taught_yaw_deg'], 90.0, abs_tol=1e-6)
        # The frozen reference is the *measured* post-rotation heading (the align
        # band is 2°, so it need not be exactly 90°), never the arrival heading.
        assert math.isclose(frozen[0]['handover_odom'][2], math.pi / 2,
                            abs_tol=math.radians(2.5)), frozen[0]
        # The reverse reference must agree with the heading the vehicle really
        # has when it starts reversing.  Before the fix the recorded handover
        # was the pre-rotation yaw (0°) while the docked vehicle faced ~90°.
        begin = [row for row in read_trace(stack.root / 'trace')
                 if row.get('kind') == 'dock_return_begin']
        assert len(begin) == 1, begin
        docked_yaw = begin[0]['final_odom'][2]
        reference_yaw = frozen[0]['handover_odom'][2]
        yaw_gap = math.atan2(math.sin(docked_yaw - reference_yaw),
                             math.cos(docked_yaw - reference_yaw))
        assert abs(yaw_gap) <= math.radians(15.0), (docked_yaw, reference_yaw)
        assert stack.run_until(
            lambda: any(item[0] == 'RETURN' and item[1] < 0.0
                        for item in stack.history)), controller.state
        first_reverse = next(item for item in stack.history
                             if item[0] == 'RETURN' and item[1] < 0.0)
        assert abs(first_reverse[2]) < 0.15, first_reverse
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row
        assert row['phase'] == 'AT_DOCK'
    finally:
        stack.close()


def test_displacement_during_the_final_stop_is_not_success(tmp_path):
    """Plan 72 F4: a proven stop is not a proven position."""

    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(
            lambda: controller.state == 'STOPPING'
            and (controller._stop or {}).get('phase') == 'AT_DOCK'), \
            controller.state
        handover = stack.store.get_mission(mission['id'])['dock_snapshot']
        del handover
        plant = stack.harness.plant
        # Someone pushes the vehicle out of the handover envelope while the stop
        # confirmation window is running.
        plant.place(plant.x, plant.y + 0.40, plant.yaw)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'FAILED', row
        assert row['reason_code'] == 'RETURN_POSE_INVALID', row
        assert row['stop_confirmed'] == 1
        assert row['failure_phase'] == 'AT_DOCK'
        assert controller.state in ('IDLE', 'FAULT')
        verify = [item for item in read_trace(stack.root / 'trace')
                  if item.get('kind') == 'dock_return_verify']
        assert verify and verify[-1]['ok'] is False, verify
        assert verify[-1]['map_error_m'] >= 0.35, verify[-1]
        check, = stack.store.mission_evidence(mission['id'])['summary']['dock_pose_checks']
        assert check['stop_code'] == 'RETURN_POSE_INVALID'
        assert check['round_trip']['map']['left_m'] > .35
    finally:
        stack.close()


def test_small_final_stop_drift_is_still_accepted(tmp_path):
    """The envelope must not turn a normal stop into a failure."""

    stack = DockStack(tmp_path)
    try:
        mission = stack.start()
        controller = stack.harness.controller
        assert stack.run_until(
            lambda: controller.state == 'STOPPING'
            and (controller._stop or {}).get('phase') == 'AT_DOCK')
        plant = stack.harness.plant
        plant.place(plant.x, plant.y + 0.02, plant.yaw)
        assert stack.run_until_settled()
        row = stack.store.get_mission(mission['id'])
        assert row['state'] == 'SUCCEEDED', row
        assert row['phase'] == 'AT_DOCK'
        verify = [item for item in read_trace(stack.root / 'trace')
                  if item.get('kind') == 'dock_return_verify']
        assert verify and verify[-1]['ok'] is True, verify
    finally:
        stack.close()


def read_trace(directory):
    """All JSONL rows of the controller trace after a clean shutdown."""

    rows = []
    for path in sorted(Path(directory).rglob('controller*.jsonl')):
        for line in path.read_text('utf-8').splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    return rows
