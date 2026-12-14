"""Application service for maps, graphs, missions, modes, and initial pose.

This module has no aiohttp dependency.  It coordinates the SQLite store, pure
topology compiler, mode state machine, command bus, and systemd profile
gateway.  HTTP handlers are thin adapters over these methods.
"""

import io
import math
import os
import time
from dataclasses import replace
from pathlib import Path
import uuid
import zipfile

import yaml

from simple_follower_ros2 import implementation_id as runtime_identity
from simple_follower_ros2.data_store import Conflict, NotFound
from simple_follower_ros2.docking_debug import (
    DEFAULTS as DOCKING_DEFAULTS, FIELDS as DOCKING_FIELDS, FORWARD_STRATEGY,
    LINE_FIELDS, LINE_STRATEGY,
)
from simple_follower_ros2.docking_geometry import target_from_gap
from simple_follower_ros2.map_data import MAP_ID_PATTERN, read_pgm
from simple_follower_ros2.motion_supervisor import (
    LEGACY_STATE_MAP,
    evaluate_readiness,
)
from simple_follower_ros2.ordinary_arrival import (
    EXECUTION_PROFILE_INCOMING_HEADING_V1,
    EXECUTION_PROFILE_LEGACY,
    EXECUTION_PROFILE_NAV_LINE_STOP_V2,
    EXECUTION_PROFILE_NAV_LINE_STOP_V25,
    LINE_STOP_PROFILES,
    EXECUTION_PROFILES,
    FAIL_CONFIG_INVALID,
    FAIL_CONFIG_STALE,
    FAIL_CONTRACT_UNSUPPORTED,
    FAIL_IMPLEMENTATION_MISMATCH,
    FAIL_POLICY_UNSUPPORTED,
    FAIL_PREVIEW_STALE,
    FAIL_PROFILE_MISMATCH,
    FAIL_PROFILE_REQUIRED,
    FAIL_PROFILE_UNSUPPORTED,
    FAIL_REQUEST_CONFLICT,
    OrdinaryStopError,
    POLICY_INCOMING_HEADING_V2,
    PROFILE_LABELS,
    SUPPORTED_CONTRACTS,
    bind_line_stop_config,
    check_profile_consistency,
    expand_execution_profile,
    line_stop_software_readiness,
    load_config,
    normalize_arrival_policy,
    unconfigured_readiness,
)
from simple_follower_ros2.dock_mission import (
    DockMissionError,
    LINE_RETURN_NEAR_DISTANCE_M,
    LINE_RETURN_NEAR_SPEED_M_S,
    build_dock_snapshot,
    dock_snapshot_hash,
    dock_sequence_hash,
    validate_dock_snapshot,
)
from simple_follower_ros2.topology_entry import ENTRY_TOLERANCE, entry_paths
from simple_follower_ros2.waypoint_pilot import Waypoint
from simple_follower_ros2.topology import (
    CompiledRoute, hash_route_payload,
    DEFAULT_CLEARANCE_MARGIN,
    DEFAULT_ROBOT_RADIUS,
    DOCK_RETURN_MODES,
    DockConfig,
    TopologyError,
    compile_route,
    dijkstra,
    graph_from_dict,
    validate_dock_stations,
    validate_route_geometry,
)
from simple_follower_ros2.web_backend.commands import CommandError
from simple_follower_ros2.web_backend.control import (
    PROFILE_UNITS,
    ControlError,
    profile_ready,
)
from simple_follower_ros2.web_backend.map_image import pgm_to_png
from simple_follower_ros2.web_backend.modules import ModuleControlError


PROFILE_TO_MODE = {
    'mapping': 'MAPPING',
    'localization': 'LOCALIZATION',
    'topology': 'TOPOLOGY',
    'legacy_nav': 'LEGACY_NAV',
}

MISSION_KINDS = ('NAV_ONLY', 'NAV_DOCK', 'DOCK_DEBUG')
#: Controllers a mission snapshot may request (S2).  ``legacy`` and "no field"
#: both mean the V2 pilot, so an old client keeps the old behaviour.
PILOT_VERSIONS = ('legacy', 'navigation_v3', 'navigation_v3_shadow')
READINESS_SCHEMA_VERSION = 4
DEFAULT_LINE_STOP_PROFILE = EXECUTION_PROFILE_NAV_LINE_STOP_V25
#: Plan 50: the new profile runs only after a deliberate maintenance step.
#: Default false keeps every existing fleet on the historical behaviour, so a
#: code deployment alone can never move a vehicle under a new control law.
LINE_STOP_ACTIVATE_ENV = 'STATION_LINE_STOP_V2_ACTIVATE'
LINE_STOP_CHECKPOINT_ENV = 'STATION_LINE_STOP_V2_CHECKPOINT'
PROFILE_LABEL_LEGACY = PROFILE_LABELS[EXECUTION_PROFILE_LEGACY]
# A status snapshot older than this is not evidence of health: the page and the
# accept path must say UNKNOWN/STALE instead of reusing it (plan 5.1).
STATUS_MAX_AGE_SECONDS = 0.5
# Blockers that mean "do not even create the task"; the rest are short-lived
# health waits the controller handles in PREPARING.
HARD_MISSION_BLOCKERS = (
    'ESTOP', 'IMU_NOT_CALIBRATED', 'CALIBRATION_ACTIVE', 'TASK_BUSY',
    'CONTROL_SOURCE_CONFLICT', 'POSE_UNCONFIRMED', 'MAP_REVISION_STALE',
    'CONFIG_INVALID', 'DOCKING_NOT_AVAILABLE', 'DOCK_EXIT_REQUIRED',
    'PROCESS_RESTARTED',
)
#: Plan 72 P2 wires the mission chain.  A NAV_DOCK task is accepted only when
#: the dock data is complete, its frozen snapshot hash matches the preview, and
#: the return policy is executable; a code deployment alone never starts motion
#: (the vehicle still needs an operator to create the task).
DOCK_MISSION_ENABLED = True


def _env_flag(name, default=False):
    raw = os.environ.get(name)
    if raw is None:
        return bool(default)
    return str(raw).strip().lower() in ('1', 'true', 'yes', 'on')


def _status_age(status):
    """Age of the controller snapshot, in seconds, or ``None``.

    The value comes from ``time.monotonic`` inside the controller process, so it
    is only comparable within this process.  HTTP ``server_time`` is a
    transport detail and must never refresh an old snapshot's lifetime.
    """

    produced = status.get('status_mono')
    if not isinstance(produced, (int, float)):
        return None
    return max(0.0, time.monotonic() - float(produced))


def _motion_state_name(status):
    state = (status or {}).get('state') or 'IDLE'
    mapped = LEGACY_STATE_MAP.get(state)
    return mapped.value if mapped is not None else state


class ApiError(RuntimeError):
    def __init__(self, message, status=400, code='bad_request'):
        super().__init__(message)
        self.status = status
        self.code = code


def node_by_id(graph, node_id):
    for node in graph.nodes:
        if node.id == node_id:
            return node
    return None


class SiteService:
    def __init__(self, store, gateway, mode_manager, arbiter, pose_gate,
                 command_bus, shared_status, stations_provider=None,
                 clock=None, ordinary_config_path=None,
                 allow_test_evidence=False, docking_settings=None):
        self.store = store
        self.gateway = gateway
        self.modes = mode_manager
        self.arbiter = arbiter
        self.pose_gate = pose_gate
        self.command_bus = command_bus
        self.shared_status = shared_status
        #: Plan 72: the already-saved docking config is the only binding source.
        #: ``None`` keeps this service usable in tests that never touch a dock.
        self.docking_settings = docking_settings
        self.stations_provider = stations_provider or (lambda: {})
        self._clock = clock
        # Report 44: absolute path override; ``None`` means "read the
        # STATION_ORDINARY_STOP_CONFIG environment variable".  The service never
        # writes this file and never invents permissions.
        self.ordinary_config_path = ordinary_config_path
        # Plan 50: staged by default.  Activation is a separate, explicit
        # maintenance decision; a normal deployment must not flip it.
        self.line_stop_activated = _env_flag(LINE_STOP_ACTIVATE_ENV)
        #: Only the isolated acceptance instance sets this.  It lets a
        #: ``test_only`` evidence file become site-ready *there*, and the
        #: capability block keeps saying ``test_only_evidence: true``.
        self.allow_test_evidence = bool(allow_test_evidence)
        self.line_stop_checkpoint = (
            str(os.environ.get(LINE_STOP_CHECKPOINT_ENV) or '').strip() or None)
        # A fresh process owns a fresh task session: interrupted missions are
        # closed with their real reason instead of being replayed.
        self.session_id = uuid.uuid4().hex[:16]
        self._generation = 0
        try:
            recovered = store.recover_interrupted_missions(actor='system')
        except Exception:  # pragma: no cover - stores without the method
            recovered = []
        self.recovered_missions = tuple(recovered)
        # The gate is memory-only: re-arm it on start so a restarted station_web
        # cannot treat the active map as localized without a fresh /initialpose.
        try:
            active = store.active_map()
        except Exception:
            active = None
        if active is not None:
            self.pose_gate.require(active['id'], active['revision'])
            self.shared_status.update({
                'active_map_id': active['id'],
                'active_map_revision': active['revision'],
            })
        self._restore_mode_from_units()

    def _restore_mode_from_units(self):
        """Recover the mode a restarted station_web lost from memory.

        The mode lives in this process; systemd keeps running the profile unit.
        Without this, a restart leaves the UI on IDLE while s100-slam or
        s100-localization is still active, so the next start request plans from
        the wrong state and the readiness/ownership checks lie.
        """
        if self.modes.mode != 'IDLE':
            return
        probe = getattr(self.gateway, 'service_properties', None)
        if probe is None:
            return
        for profile in ('mapping', 'localization', 'legacy_nav'):
            units = PROFILE_UNITS.get(profile, ())
            states = []
            for unit in units:
                try:
                    states.append(probe(unit).get('ActiveState'))
                except Exception:
                    states = []
                    break
            if states and all(
                    state in ('active', 'activating') for state in states):
                mode = PROFILE_TO_MODE[profile]
                self.modes.commit(mode, profile)
                self.shared_status.update(
                    {'mode': mode, 'profile': profile})
                try:
                    self.store.add_event(
                        'info', 'mode_restored', 'system', None,
                        {'profile': profile})
                except Exception:
                    pass
                return

    def _status(self):
        return self.shared_status.get()

    def _active(self):
        active = self.store.active_map()
        if active is None:
            raise ApiError('没有活动地图', 409, 'no_active_map')
        return active

    def _active_graph(self):
        active = self._active()
        return active, self.store.get_graph(active['id'], active['revision'])

    def _require_mode(self, modes):
        mode = self._status().get('mode')
        if mode not in modes:
            raise ApiError(
                f'当前模式 {mode} 不允许此操作，需要 {"/".join(modes)}',
                409, 'mode_denied')

    def _require_pose(self):
        status = self._status()
        if status.get('pose_required') and not status.get('pose_confirmed'):
            raise ApiError(
                '需要新的初始定位并等待新的 AMCL 位姿'
                '（切图或重启 localization 后必须重新定位）',
                409, 'pose_required')

    def _require_single_cmd_vel(self):
        publishers = self._status().get('cmd_vel_publishers', 0)
        if publishers > 1:
            raise ApiError(
                f'检测到 {publishers} 个 /cmd_vel publisher，'
                '拓扑任务要求只有 StationController', 409,
                'duplicate_cmd_vel')

    def _sync_map_status(self, active):
        self.shared_status.update({
            'active_map_id': active['id'],
            'active_map_revision': active['revision'],
        })

    def _rearm_pose_gate(self, reason):
        """A restarted localization loses AMCL's pose; the gate must follow.

        Without this, ``pose_confirmed`` stays true from the previous AMCL
        process, the UI offers "创建并启动", and the controller fails later with
        a raw tf2 extrapolation error because there is no map pose any more.
        """
        try:
            active = self.store.active_map()
        except Exception:
            active = None
        if active is None:
            return
        self.pose_gate.require(active['id'], active['revision'])
        self.shared_status.update({
            **self.pose_gate.snapshot(),
            'active_map_id': active['id'],
            'active_map_revision': active['revision'],
        })
        try:
            self.store.add_event(
                'warn', 'pose_gate_rearmed', 'system', None,
                {'reason': reason,
                 'map_id': active['id'], 'map_revision': active['revision']})
        except Exception:
            pass

    # Maps -----------------------------------------------------------------

    def list_maps(self):
        active = self.store.active_map()
        maps = self.store.list_maps()
        for item in maps:
            item['active'] = bool(
                active and item['id'] == active['id']
                and item['revision'] == active['revision'])
        return maps

    def import_map(self, yaml_path, name=None, actor='system'):
        try:
            record = self.store.import_map(
                yaml_path, name=name, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 400, 'map_invalid') from error
        return record

    def map_record(self, map_id, revision=None):
        try:
            return self.store.get_map(map_id, revision)
        except Exception as error:
            raise ApiError(str(error), 404, 'map_not_found') from error

    def map_preview_png(self, map_id, revision=None):
        """Render a stored map as PNG so the browser needs no PGM parser."""
        record = self.map_record(map_id, revision)
        image = read_pgm(record['image_path'])
        return pgm_to_png(image)

    def map_archive(self, map_id, revision=None):
        """Return a zip holding map.yaml + map.pgm, ready to keep locally."""
        record = self.map_record(map_id, revision)
        thresholds = record.get('thresholds') or {}
        descriptor = {
            'image': 'map.pgm',
            'mode': thresholds.get('mode', 'trinary'),
            'resolution': record['resolution'],
            'origin': [record['origin_x'], record['origin_y'],
                       record['origin_yaw']],
            'negate': thresholds.get('negate', 0),
            'occupied_thresh': thresholds.get('occupied', 0.65),
            'free_thresh': thresholds.get('free', 0.25),
        }
        buffer = io.BytesIO()
        with zipfile.ZipFile(buffer, 'w', zipfile.ZIP_DEFLATED) as archive:
            archive.writestr(
                'map.yaml', yaml.safe_dump(descriptor, sort_keys=False))
            archive.writestr(
                'map.pgm', Path(record['image_path']).read_bytes())
        return buffer.getvalue()

    def activate_map(self, map_id, revision, actor='system'):
        status = self._status()
        if status.get('state') in ('COARSE', 'FINE', 'CANCELING'):
            raise ApiError('车辆有活动任务，不能切换地图', 409, 'robot_busy')
        if self.arbiter.snapshot().get('owner'):
            raise ApiError('运动控制被占用，不能切换地图', 409, 'control_busy')
        mode = status.get('mode')
        if mode not in ('IDLE', 'LOCALIZATION'):
            # TOPOLOGY shares the localization unit but also owns the pilot;
            # restarting it behind the operator's back would silently drop the
            # mode.  Make the operator stop the profile explicitly instead.
            raise ApiError(
                '切图前先停止当前 profile（MAPPING/TOPOLOGY/LEGACY_NAV）'
                '，回到 IDLE 或 LOCALIZATION 再激活',
                409, 'profile_running')
        try:
            active = self.store.activate_map(map_id, revision, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 400, 'map_activate_failed') from error
        self._sync_map_status(active)
        self.pose_gate.require(active['id'], active['revision'])
        self.shared_status.update({
            **self.pose_gate.snapshot(),
            'active_map_id': active['id'],
            'active_map_revision': active['revision'],
        })
        # map_server reads the map once at start, so an activation while
        # localization is already running must reload the unit, otherwise the
        # running map keeps answering /map and /initialpose is judged against
        # the old image.
        if mode == 'LOCALIZATION':
            try:
                self.stop_profile(actor)
                self.start_profile('localization', actor)
            except (ApiError, ControlError) as error:
                self.store.add_event(
                    'warn', 'localization_reload_failed', actor, None,
                    {'message': str(error)})
                raise ApiError(
                    f'地图已激活，但 localization 重载失败：{error}。'
                    '请手动停止并重新启动 localization',
                    500, 'localization_reload_failed') from error
        elif (status.get('mode') == 'IDLE'
                and status.get('base_available')
                and status.get('lidar_available')):
            try:
                self.start_profile('localization', actor)
            except ApiError as error:
                self.store.add_event(
                    'warn', 'localization_autostart_failed', actor, None,
                    {'message': str(error)})
        return active

    # Graph ----------------------------------------------------------------

    def get_graph(self):
        active, graph = self._active_graph()
        return {
            'map': active,
            'graph': graph,
        }

    def save_graph(self, payload, base_graph_revision, actor='system'):
        try:
            graph = graph_from_dict(payload)
            validate_dock_stations(graph)
        except TopologyError as error:
            raise ApiError(str(error), 400, 'graph_invalid') from error
        active = self._active()
        if (graph.map_id != active['id']
                or graph.map_revision != active['revision']):
            raise ApiError('图与活动地图不一致', 409, 'map_mismatch')
        try:
            saved = self.store.save_graph(
                graph, base_graph_revision, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 409, 'graph_conflict') from error
        return saved

    # Docks ----------------------------------------------------------------

    def bind_dock_plc(self, node_id, payload, actor='system'):
        """Save the station IP on the active map without contacting the PLC."""
        base = payload.get('base_graph_revision')
        if type(base) is not int or 'plc_ip' not in payload:
            raise ApiError('必须提供整数 base_graph_revision 和 plc_ip',
                           400, 'invalid_plc_binding')
        active, graph = self._active_graph()
        if (payload.get('map_id') != active['id']
                or payload.get('map_revision') != active['revision']):
            raise ApiError('活动地图已更改，请重新加载', 409, 'map_mismatch')
        if base != graph.graph_revision:
            raise ApiError('拓扑图已更新，请重新加载后再绑定', 409, 'graph_conflict')
        node = next((item for item in graph.nodes if item.id == node_id), None)
        if node is None or node.kind != 'dock':
            raise ApiError('请先将该节点保存为码头', 404, 'dock_not_found')
        try:
            config = replace(node.docking or DockConfig(), plc_ip=payload['plc_ip'])
            if config.plc_ip == (node.docking.plc_ip if node.docking else None):
                return {'plc_ip': config.plc_ip, 'graph_revision': base}
            updated = replace(node, docking=config)
            graph = replace(graph, nodes=tuple(
                updated if item.id == node_id else item for item in graph.nodes))
            validate_dock_stations(graph)
        except TopologyError as error:
            raise ApiError(str(error), 400, 'invalid_plc_binding') from error
        try:
            saved = self.store.save_graph(graph, base, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 409, 'graph_conflict') from error
        return {'plc_ip': config.plc_ip, 'graph_revision': saved.graph_revision}

    def _dock_profile_record(self, node):
        """The bound profile, or ``None`` when it was never bound/vanished."""

        dock = node.docking
        if dock is None or not dock.profile_id:
            return None
        try:
            return self.store.get_dock_profile(
                dock.profile_id, dock.profile_revision)
        except NotFound:
            try:
                # Pinned revision gone: report the latest so the blocker can
                # say "stale" instead of hiding the real record.
                return self.store.get_dock_profile(dock.profile_id)
            except NotFound:
                return None

    def _dock_snapshot(self, node):
        """Freeze everything one NAV_DOCK mission executes (plan 70 §5).

        Built only from server-side data: the bound profile record (which is
        itself a copy of the *saved* docking settings), the taught handover and
        the return policy.  The browser never supplies parameters.
        """

        if node is None or node.kind != 'dock' or node.docking is None:
            raise ApiError('码头配置不完整，无法生成任务快照', 422,
                           'DOCK_PROFILE_MISSING')
        profile = self._dock_profile_record(node)
        if profile is None:
            raise ApiError(f'码头 {node.id} 绑定的精停配置不存在', 422,
                           'DOCK_PROFILE_MISSING')
        settings = ({} if self.docking_settings is None else
                    self.docking_settings.snapshot())
        params = dict(profile.get('params') or {})
        if (node.docking.forward_strategy == LINE_STRATEGY
                and profile.get('params') is not None
                and 'line_entry_lateral_limit_m' in DOCKING_FIELDS):
            params['line_entry_lateral_limit_m'] = (
                settings.get('config') or {}).get(
                    'line_entry_lateral_limit_m',
                    DOCKING_DEFAULTS['line_entry_lateral_limit_m'])
            profile = {**profile, 'params': params}
        active, graph = self._active_graph()
        try:
            return build_dock_snapshot(
                node_id=node.id, node_x=node.x, node_y=node.y,
                map_id=active['id'], map_revision=active['revision'],
                graph_revision=graph.graph_revision,
                profile=profile,
                handover_yaw=node.docking.handover_yaw,
                entry_yaw_limit_deg=settings.get('mission_entry_yaw_deg'),
                wait_timeout_s=node.docking.wait_timeout_s,
                return_policy=node.docking.return_policy.to_dict(),
                forward_strategy=node.docking.forward_strategy,
                implementation_id=runtime_identity.implementation_id(),
                now=time.time())
        except DockMissionError as error:
            raise ApiError(str(error), 422, 'DOCK_CONFIG_INVALID') from error

    def dock_blockers(self, node):
        """Everything that makes this dock unusable for NAV_DOCK, in order."""

        blockers = []
        if node is None or node.kind != 'dock':
            return [{
                'code': 'DOCK_GOAL_REQUIRED',
                'message': 'NAV_DOCK 的终点必须是码头节点'}]
        dock = node.docking
        if dock is None or not dock.profile_id:
            blockers.append({
                'code': 'DOCK_PROFILE_MISSING',
                'message': f'码头 {node.id} 尚未绑定已保存的精停配置'})
        if dock is not None and dock.handover_yaw is None:
            blockers.append({
                'code': 'DOCK_HANDOVER_UNTRAINED',
                'message': f'码头 {node.id} 尚未示教交接朝向'})
        if dock is not None and dock.return_policy.mode not in DOCK_RETURN_MODES:
            blockers.append({
                'code': 'DOCK_RETURN_MODE_INVALID',
                'message': '返航方式只能是 ' + ' 或 '.join(DOCK_RETURN_MODES)})
        if (dock is not None and dock.forward_strategy != LINE_STRATEGY
                and dock.return_policy.mode == 'visual_reverse_experiment'):
            if dock.return_policy.scene != 'lab_clear_corridor':
                blockers.append({
                    'code': 'DOCK_RETURN_SCENE_INVALID',
                    'message': '视觉退出实验只允许 lab_clear_corridor 场景：'
                               '退出通道须由现场保证空闲'})
            if dock.return_policy.rotation_policy != 'lab_taught_clear_area':
                blockers.append({
                    'code': 'DOCK_RETURN_ROTATION_INVALID',
                    'message': '交接区转向前提必须是 lab_taught_clear_area'})
        if self.docking_settings is None:
            blockers.append({
                'code': 'DOCK_SETTINGS_UNAVAILABLE',
                'message': '精停参数服务不可用，无法校验码头绑定'})
            return blockers
        if dock is not None and dock.profile_id:
            profile = self._dock_profile_record(node)
            if profile is None:
                blockers.append({
                    'code': 'DOCK_PROFILE_MISSING',
                    'message': f'绑定的精停配置 {dock.profile_id} 不存在'})
            else:
                if profile.get('node_id') != node.id:
                    blockers.append({
                        'code': 'DOCK_PROFILE_NODE_MISMATCH',
                        'message': '绑定的精停配置属于其它码头'})
                if (dock.profile_revision is not None
                        and int(profile.get('revision') or 0)
                        != int(dock.profile_revision)):
                    blockers.append({
                        'code': 'DOCK_PROFILE_STALE',
                        'message': '码头引用的配置版本不是最近一次绑定：请重新绑定'})
                params = profile.get('params') or {}
                if ('marker_id' not in params
                        or 'marker_size' not in params):
                    blockers.append({
                        'code': 'DOCK_CONFIG_INVALID',
                        'message': '绑定的精停配置缺少标签 ID／边长，请重新绑定'})
                missing = sorted(
                    set(DOCKING_FIELDS) - set(params)
                    - {'v2_return_speed', 'line_entry_lateral_limit_m'})
                if missing:
                    blockers.append({
                        'code': 'DOCK_CONFIG_INVALID',
                        'message': '绑定的精停配置不完整（缺少 '
                                   + '、'.join(missing[:4]) + '），请重新绑定'})
        return blockers

    def dock_preview(self, node):
        """Read-only dock block for preview; never raises on missing data."""

        if node is None:
            return None
        snapshot = ({} if self.docking_settings is None
                    else self.docking_settings.snapshot())
        profile = self._dock_profile_record(node)
        dock = node.docking
        blockers = self.dock_blockers(node)
        dock_snapshot_value = None
        snapshot_hash = None
        if not blockers:
            try:
                dock_snapshot_value = self._dock_snapshot(node)
                snapshot_hash = dock_snapshot_value['snapshot_hash']
            except ApiError as error:
                blockers = blockers + [{
                    'code': error.code,
                    'message': str(error)}]
        line_return = dock is not None and dock.forward_strategy == LINE_STRATEGY
        return_policy = None if dock is None else dock.return_policy.to_dict()
        if line_return:
            return_policy.update(
                mode=LINE_STRATEGY, scene=None, rotation_policy=None,
                turn_yaw=None, speed_m_s=(profile or {}).get('params', {}).get(
                    'v2_return_speed', DOCKING_DEFAULTS['v2_return_speed']))
            return_policy['near_distance_m'] = LINE_RETURN_NEAR_DISTANCE_M
            return_policy['near_speed_m_s'] = min(
                return_policy['speed_m_s'], LINE_RETURN_NEAR_SPEED_M_S)
        experimental_return = bool(
            return_policy and return_policy['mode'] == 'visual_reverse_experiment')
        return {
            'node_id': node.id,
            'kind': node.kind,
            'profile': (None if profile is None else {
                'id': profile.get('id'),
                'revision': profile.get('revision'),
                'source_revision': profile.get('source_revision'),
                'source_hash': profile.get('source_hash'),
                'target_z': profile.get('target_z'),
                'marker_id': (profile.get('params') or {}).get('marker_id'),
                'marker_size': (profile.get('params') or {}).get('marker_size'),
            }),
            'handover_yaw': None if dock is None else dock.handover_yaw,
            'forward_strategy': LINE_STRATEGY if dock is None else dock.forward_strategy,
            'handover_yaw_deg': (None if dock is None
                                 or dock.handover_yaw is None
                                 else round(math.degrees(dock.handover_yaw), 3)),
            'wait_timeout_s': None if dock is None else dock.wait_timeout_s,
            'return': return_policy,
            'return_mode': return_policy and return_policy['mode'],
            'experimental_return': experimental_return,
            'rear_observation_available': False if experimental_return else None,
            'rear_policy': ('lidar' if line_return else
                            'lab_clear_corridor' if experimental_return else None),
            'rotation_policy': return_policy and return_policy['rotation_policy'],
            'turn_yaw': return_policy and return_policy['turn_yaw'],
            'turn_yaw_deg': (
                None if return_policy is None or return_policy['turn_yaw'] is None
                else round(math.degrees(return_policy['turn_yaw']), 3)),
            'mode_notice': (
                f'V2 沿交接轴线倒车，剩 {LINE_RETURN_NEAR_DISTANCE_M:.2f} m'
                f' 切到低速（{return_policy["near_speed_m_s"]:.3f} m/s），使用后方雷达保护'
                if line_return else
                '视觉倒退实验模式，后方不探测；退出通道须由现场保持空闲'
                if experimental_return else None),
            'snapshot_hash': snapshot_hash,
            'snapshot_ready': dock_snapshot_value is not None,
            'entry_yaw_limit_deg': (None if dock_snapshot_value is None else
                                    dock_snapshot_value['handover'].get(
                                        'entry_yaw_limit_deg',
                                        dock_snapshot_value['profile']['params']['entry_max_yaw_deg'])),
            'current_settings': {
                'revision': snapshot.get('revision'),
                'config_hash': snapshot.get('config_hash'),
            },
            'ready': not blockers,
            'blockers': blockers,
        }

    def bind_dock_profile(self, node_id, payload, actor='system'):
        """Bind the *saved* docking config to one dock node (plan 70 §5).

        The browser never supplies parameters: it names the source revision and
        hash it saw, so a config edited in another tab is refused instead of
        being silently bound.  Binding also writes the profile reference into
        the graph (a new revision), keeping the node and the record consistent.
        """

        if self.docking_settings is None:
            raise ApiError('精停参数服务不可用，无法绑定', 503,
                           'DOCK_SETTINGS_UNAVAILABLE')
        active, graph = self._active_graph()
        node = node_by_id(graph, node_id)
        if node is None:
            raise ApiError(f'节点不存在: {node_id}', 404, 'not_found')
        if node.kind != 'dock':
            raise ApiError(
                f'节点 {node.id} 不是码头：请先把节点类型改为码头并保存图',
                422, 'DOCK_GOAL_REQUIRED')
        # Plan 72 P2: a running NAV_DOCK task owns its frozen profile.  Rebinding
        # the same dock mid-run would confuse the operator about what executes;
        # the mission itself already ignores the new record.
        activity = self.store.active_activity()
        if activity is not None and activity.get('kind') == 'mission':
            try:
                running = self.store.get_mission(str(activity.get('ident')))
            except Exception:  # noqa: BLE001 - an unknown activity is not ours
                running = None
            snapshots = (running or {}).get('dock_snapshot') or {}
            selected_nodes = {leg['dock']['node_id'] for leg in snapshots.get('legs', [])
                              if leg.get('dock') is not None}
            if (running is not None
                    and running.get('kind') == 'NAV_DOCK'
                    and node.id in (selected_nodes or {str(running.get('goal_node'))})
                    and running.get('state') in (
                        'ACCEPTED', 'PREPARING', 'RUNNING')):
                raise ApiError(
                    f'码头 {node.id} 的 NAV_DOCK 任务正在执行或等待启动，'
                    '拒绝修改绑定', 409, 'DOCK_MISSION_ACTIVE')
        snapshot = self.docking_settings.snapshot()
        previous = node.docking
        if payload.get('forward_strategy', LINE_STRATEGY) not in (FORWARD_STRATEGY, LINE_STRATEGY):
            raise ApiError('未知精停策略', 422, 'DOCK_CONFIG_INVALID')
        if snapshot.get('error') or snapshot.get('review'):
            raise ApiError(
                '已保存的精停参数需要人工复核后重新保存，不能绑定', 409,
                'DOCK_CONFIG_INVALID')
        expected_revision = payload.get('expected_source_revision')
        if expected_revision not in (None, ''):
            try:
                expected_revision = int(expected_revision)
            except (TypeError, ValueError) as error:
                raise ApiError('expected_source_revision 必须是整数', 422,
                               'invalid_source') from error
            if expected_revision != int(snapshot.get('revision') or 0):
                raise ApiError(
                    f'精停参数已从 revision {expected_revision} 变为 '
                    f'{snapshot.get("revision")}：请刷新后重新绑定', 409,
                    'DOCK_SETTINGS_STALE')
        expected_hash = str(payload.get('expected_source_hash') or '')
        if expected_hash and expected_hash != str(
                snapshot.get('config_hash') or ''):
            raise ApiError(
                '精停参数内容已变化（hash 不一致）：请刷新后重新绑定', 409,
                'DOCK_SETTINGS_STALE')
        calibration = self.docking_settings.calibration_snapshot()
        model = calibration.get('model') or {}
        target_z = None
        if calibration.get('status') == 'valid':
            target_z = target_from_gap(snapshot.get('config') or {}, model)
        if target_z is None:
            target_z = (snapshot.get('config') or {}).get('target_distance')
        base = payload.get('base_graph_revision')
        if base is None:
            base = graph.graph_revision
        if isinstance(base, bool) or not isinstance(base, int):
            raise ApiError('base_graph_revision 必须是整数', 422,
                           'invalid_base_revision')
        params = dict(snapshot.get('config') or {})
        if not LINE_FIELDS.issubset(params):
            raise ApiError('当前精停配置缺少 V2 动力参数', 422, 'DOCK_CONFIG_INVALID')
        profile = self.store.save_dock_profile(
            node.id, params, calibration,
            int(snapshot.get('profile_revision', snapshot.get('revision')) or 0),
            str(snapshot.get('profile_hash', snapshot.get('config_hash')) or ''),
            target_z=target_z, actor=actor)
        updated = replace(node, docking=replace(previous or DockConfig(),
            profile_id=profile['id'],
            profile_revision=profile['revision'],
            forward_strategy=LINE_STRATEGY))
        new_graph = replace(
            graph,
            nodes=tuple(updated if item.id == node.id else item
                        for item in graph.nodes))
        try:
            saved = self.store.save_graph(new_graph, int(base), actor=actor)
        except Exception as error:
            raise ApiError(
                f'码头配置已生成 revision {profile["revision"]}，但图保存失败：'
                f'{error}', 409, 'graph_conflict') from error
        return {'profile': profile, 'graph': saved, 'node_id': node.id}

    def get_dock_profile(self, profile_id, revision=None):
        try:
            return self.store.get_dock_profile(profile_id, revision)
        except NotFound as error:
            raise ApiError(str(error), 404, 'not_found') from error

    # Readiness ------------------------------------------------------------

    def _readiness_snapshot(self, kind):
        """Collect the boolean facts the pure readiness rules consume."""

        status = self._status()
        try:
            activity = self.store.active_activity()
        except Exception:
            activity = None
        try:
            active_map = self.store.active_map()
        except Exception:
            active_map = None
        pose_required = bool(status.get('pose_required'))
        status_age = _status_age(status)
        return {
            'estop': bool(status.get('estop_active')),
            'calibration_active': bool(
                activity is not None and activity.get('kind') == 'calibration'),
            'task_busy': activity is not None,
            'control_conflict': int(
                status.get('cmd_vel_publishers') or 0) > 1,
            'stopping': status.get('state') == 'CANCELING',
            'restart_recovery': False,
            'imu_ready': bool(
                status.get('imu_bias_ready')
                and status.get('imu_bias_fresh')),
            'imu_heartbeat_fresh': bool(status.get('imu_bias_fresh')),
            'imu_data_fresh': bool(status.get('imu_data_fresh')),
            # The freeze handshake belongs to PREPARING and is enforced by the
            # control thread (it can only be verified after the policy for this
            # task has been published), so it must not block task *creation*.
            'freeze_ack': True,
            'pose_confirmed': (
                (not pose_required) or bool(status.get('pose_confirmed'))),
            # Availability is not freshness: a publisher can exist while its
            # last message is 3 s old.  These come from the controller's own
            # health model, and an old snapshot blocks a start instead of
            # turning into a green badge (plan 5.1).
            'tf_fresh': bool(status.get('tf_fresh')),
            'map_current': active_map is not None,
            'scan_fresh': bool(status.get('scan_fresh')),
            'base_fresh': bool(status.get('base_fresh')),
            'status_fresh': (
                status_age is not None
                and status_age <= STATUS_MAX_AGE_SECONDS),
            'config_ok': bool(status.get('docking_config_ok', True)),
            'dock_exit_done': not bool(status.get('docked_lock', False)),
            # Plan 72 P2 opens the mission chain: a dock with a complete,
            # bound snapshot is executable.  Missing dock data is still
            # refused by the specific DOCK_* code in ``_prepare_route``.
            'dock_enabled': True,
            'dock_tag_fresh': bool(status.get('marker_visible')),
            'dock_envelope_ok': bool(
                status.get('docking_envelope_ok', True)),
        }

    def readiness(self, kind='NAV_ONLY'):
        if kind not in MISSION_KINDS:
            raise ApiError(f'未知任务类型: {kind}', 422, 'invalid_kind')
        status = self._status()
        activity = self.store.active_activity()
        blockers = evaluate_readiness(kind, self._readiness_snapshot(kind))
        localization = status.get('tf') or {}
        return {
            'schema_version': READINESS_SCHEMA_VERSION,
            'default_profile': self._default_execution_profile(),
            'kind': kind,
            'can_start': not blockers,
            'motion_state': _motion_state_name(status),
            'blockers': [item.to_dict() for item in blockers],
            'localization': {
                'healthy': localization.get('healthy'),
                'code': localization.get('code'),
                'detail': localization.get('detail'),
                'age_s': localization.get('combined_age_s'),
                'progress_silence_s': localization.get('progress_silence_s'),
                'session': localization.get('session'),
                'edges': localization.get('edges'),
            },
            'scan': {
                'fresh': bool(status.get('scan_fresh')),
                'age_s': status.get('scan_age'),
                'source_age_s': status.get('scan_source_age'),
            },
            'base': {
                'fresh': bool(status.get('base_fresh')),
                'age_s': status.get('base_age'),
            },
            'status_age_s': _status_age(status),
            'imu': {
                'state': status.get('imu_bias_state'),
                'ready': bool(status.get('imu_bias_ready')),
                'heartbeat_fresh': bool(status.get('imu_bias_fresh')),
                'data_fresh': bool(status.get('imu_data_fresh')),
                'bias_epoch': status.get('imu_bias_epoch'),
            },
            'active_operation': activity,
            'session_id': self.session_id,
            # Report 44: the ordinary-node stop permission is an *additional*
            # gate for the new policy only; it never blocks legacy missions.
            'ordinary_stop': self._ordinary_readiness(),
            # Plan 50: staged/activated plus software_ready/site_ready.
            'line_stop_v2': self._line_stop_block(),
            'execution_profiles': list(EXECUTION_PROFILES),
            'pilot_versions': list(PILOT_VERSIONS),
        }

    # Routes and missions --------------------------------------------------

    def _pilot_version(self, payload):
        """Validate the requested controller; ``None`` means the V2 pilot.

        An unknown value is rejected instead of falling back: a typo must not
        silently run the old controller while the task claims the new one.
        """

        value = payload.get('pilot_version')
        if value in (None, ''):
            return None
        text = str(value).strip().lower()
        if text not in PILOT_VERSIONS:
            raise ApiError(
                'pilot_version 只能是 '
                + '/'.join(PILOT_VERSIONS), 422, 'invalid_pilot_version')
        return None if text == 'legacy' else text

    def _mission_kind(self, payload):
        kind = payload.get('kind')
        if kind in (None, ''):
            dock = payload.get('dock')
            if dock in ('nav', 'none'):
                return 'NAV_ONLY'
            if dock in ('aruco', 'dock', 'fine'):
                return 'NAV_DOCK'
            raise ApiError(
                '必须显式指定任务类型 kind（NAV_ONLY 或 NAV_DOCK）',
                422, 'KIND_REQUIRED')
        kind = str(kind).upper()
        if kind == 'TRANSFER_CYCLE':
            raise ApiError(
                '传送带交接/退站功能尚未提供', 422, 'FEATURE_NOT_AVAILABLE')
        if kind not in MISSION_KINDS:
            raise ApiError(f'未知任务类型: {kind}', 422, 'invalid_kind')
        return kind

    def _arrival_policy(self, payload):
        """Report 44 policy of this request; ``None`` means the legacy route."""

        try:
            return normalize_arrival_policy(payload.get('arrival_policy'))
        except OrdinaryStopError as error:
            raise ApiError(error.message, 422, error.code) from error

    def ordinary_config(self):
        """Current on-site permission file, or ``None`` when unconfigured."""

        try:
            return load_config(self.ordinary_config_path)
        except OrdinaryStopError as error:
            raise ApiError(error.message, 409, error.code) from error

    def _ordinary_readiness(self):
        """Non-raising readiness block for the topology page."""

        try:
            config = self.ordinary_config()
        except ApiError as error:
            data = unconfigured_readiness(str(error))
            data['reason_code'] = error.code
            return data
        if config is None:
            return unconfigured_readiness()
        return config.readiness()

    # Plan 50: two-level capability -------------------------------------
    def _line_stop_block(self):
        """``software_ready`` / ``site_ready`` / ``ready`` as separate claims.

        Plan section 3.1 is explicit: "the code is wired" and "the site is
        measured" are different facts, and neither may be reported as the
        other.  ``activated`` is a third, deliberate maintenance flag.
        """

        current_impl = runtime_identity.implementation_id()
        software = line_stop_software_readiness(
            current_impl, SUPPORTED_CONTRACTS,
            missing_files=runtime_identity.missing_files())
        blockers = list(software['blockers'])
        site = None
        config = None
        declared_impl = None
        try:
            config = self.ordinary_config()
            declared_impl = getattr(config, 'implementation_id', None)
            if config is not None and hasattr(config, 'guidance_params'):
                active, graph = self._active_graph()
                config = bind_line_stop_config(
                    config, active['id'], active['revision'],
                    graph.graph_revision, current_impl,
                    allow_test_evidence=self.allow_test_evidence)
                if (config.map_id != active['id']
                        or config.map_revision != active['revision']
                        or config.graph_revision != graph.graph_revision):
                    blockers.append({
                        'code': FAIL_CONFIG_STALE,
                        'message': '现场配置的地图/拓扑版本已过期，请更新配置',
                    })
        except ApiError as error:
            site = unconfigured_readiness(str(error))
            site['reason_code'] = error.code
            blockers.append({'code': error.code, 'message': str(error)})
        except Exception as error:  # noqa: BLE001 - the card must still render
            # A configuration that cannot even be parsed is "not ready", never
            # a 500: the page has to show the reason (plan 52 R9).
            site = unconfigured_readiness(f'现场配置无法读取: {error}')
            site['reason_code'] = FAIL_CONFIG_INVALID
            blockers.append({'code': FAIL_CONFIG_INVALID,
                             'message': str(site['message'])})
        if site is None:
            if config is None:
                site = unconfigured_readiness()
                blockers.append({
                    'code': site['reason_code'],
                    'message': site['message'],
                })
            else:
                site = config.readiness(
                    allow_test_evidence=self.allow_test_evidence)
                for item in site.get('blockers', []):
                    blockers.append({'code': item['code'],
                                     'message': item['message']})
        if config is not None:
            declared = getattr(config, 'implementation_id', None)
            if declared and declared != current_impl:
                blockers.append({
                    'code': FAIL_IMPLEMENTATION_MISMATCH,
                    'message': ('现场配置声明的实现版本'
                                f' {declared} 与运行软件 {current_impl} 不一致'),
                })
            contract = getattr(config, 'contract_version', None)
            if contract and contract not in SUPPORTED_CONTRACTS:
                blockers.append({
                    'code': FAIL_CONTRACT_UNSUPPORTED,
                    'message': f'现场配置的契约 {contract} 不受支持',
                })
        site_ready = bool(site.get('site_ready', site.get('ready', False)))
        ready = bool(not blockers and site_ready and self.line_stop_activated)
        if not self.line_stop_activated and not blockers:
            blockers.append({
                'code': FAIL_PROFILE_UNSUPPORTED,
                'message': ('新版尚未激活（staged）：需要维护步骤设置 '
                            f'{LINE_STOP_ACTIVATE_ENV}=1 后才允许新建任务'),
            })
        return {
            'execution_profile': EXECUTION_PROFILE_NAV_LINE_STOP_V2,
            'profile_label': PROFILE_LABELS[EXECUTION_PROFILE_NAV_LINE_STOP_V2],
            'supported': True,
            'staged': not self.line_stop_activated,
            'activated': bool(self.line_stop_activated),
            'software_ready': bool(software['software_ready']),
            'site_ready': bool(site_ready),
            'ready': ready,
            'blockers': blockers,
            'supported_contracts': list(software['supported_contracts']),
            'contract_version': (None if not site_ready
                                 else site.get('contract_version')),
            'implementation_id': current_impl,
            'declared_implementation_id': declared_impl,
            'runtime_binding': ((getattr(config, 'evidence', None) or {})
                                .get('runtime_binding')),
            'production_ready': ready and not bool(
                (getattr(config, 'evidence', None) or {}).get('test_only')),
            'backup_checkpoint_id': (self.line_stop_checkpoint
                                     or getattr(config, 'backup_checkpoint_id',
                                                None)),
            'test_only_evidence': bool(
                (getattr(config, 'evidence', None) or {}).get('test_only')
            ) if config is not None else False,
            'config_id': site.get('config_id'),
            'config_hash': site.get('config_hash'),
            'site': site,
        }

    def _default_execution_profile(self):
        return (DEFAULT_LINE_STOP_PROFILE if self.line_stop_activated
                else EXECUTION_PROFILE_LEGACY)

    def capabilities(self):
        """Everything the page needs to decide what to offer (plan 3.1)."""

        default_profile = self._default_execution_profile()
        return {
            'schema_version': READINESS_SCHEMA_VERSION,
            'line_stop_v2': self._line_stop_block(),
            'execution_profiles': [{
                'name': name,
                'label': PROFILE_LABELS[name],
                'legacy_compat': name not in LINE_STOP_PROFILES,
                'default': name == default_profile,
            } for name in EXECUTION_PROFILES],
            'external_plc_dock': 1,
            'default_profile': default_profile,
            'implementation_id': runtime_identity.implementation_id(),
            'contract_version': (None if not self.line_stop_activated
                                 else SUPPORTED_CONTRACTS[0]),
        }

    def _execution_profile(self, payload, kind, dock_goal=False):
        """Expand/validate the requested profile; ``None`` = historical request.

        After activation a new NAV_ONLY mission *must* name a profile: an old
        cached page that omits it would otherwise run the historical law while
        the operator believes the new one is in force (plan section 3.1).

        ``dock_goal`` is the one case where the V2 arrival policy coexists with
        a non-NAV_ONLY mission: the coarse segment still stops by incoming
        heading, and the dock handover alignment is a separate later phase
        (plan 70 section 6.1).  It is not a general relaxation.
        """

        requested = payload.get('execution_profile')
        activated = self.line_stop_activated
        if requested in (None, ''):
            if activated and kind == 'NAV_ONLY':
                raise ApiError(
                    '新版已激活：新建仅导航任务必须显式提交 execution_profile'
                    f'（{DEFAULT_LINE_STOP_PROFILE}、{EXECUTION_PROFILE_NAV_LINE_STOP_V2} 或 '
                    f'{EXECUTION_PROFILE_LEGACY}）',
                    422, FAIL_PROFILE_REQUIRED)
            return None
        try:
            expanded = expand_execution_profile(requested)
            check_profile_consistency(requested, payload)
        except OrdinaryStopError as error:
            raise ApiError(error.message, 422, error.code) from error
        if expanded is None:
            return None
        if expanded['arrival_policy'] == POLICY_INCOMING_HEADING_V2:
            if kind != 'NAV_ONLY' and not dock_goal:
                raise ApiError(
                    '路径引导与正向停车 V2 只支持仅导航任务（NAV_ONLY）或码头终点',
                    422, FAIL_PROFILE_UNSUPPORTED)
            if not activated:
                raise ApiError(
                    '新版当前处于 staged（未激活）：不能新建 V2 任务，'
                    '请用维护步骤显式激活',
                    409, FAIL_PROFILE_UNSUPPORTED)
        return expanded

    def _profile_policies(self, expanded):
        """What ``plan_route`` echoes back for one profile."""

        if expanded is None:
            return {
                'execution_profile': None,
                'profile_label': None,
                'pilot_version': None,
                'guidance_policy': None,
                'arrival_policy': None,
                'contract_version': None,
                'legacy_compat': True,
            }
        return dict(expanded)

    def _route_request_fingerprint(self, payload, kind, profile,
                                   preview_hash, dock_hash=None):
        """Stable request identity for ``request_id`` idempotency.

        Only the fields that change *what will be executed* are included: a
        network retry has all of them, and any real change produces a conflict
        instead of silently returning the old mission.
        """

        import hashlib
        import json

        payload_id = {
            'start_node': str(payload.get('start_node')
                              or payload.get('start') or ''),
            'goal_node': str(payload.get('goal_node')
                             or payload.get('goal') or ''),
            'kind': kind,
            'execution_profile': (None if profile is None
                                  else profile['execution_profile']),
            'preview_route_hash': preview_hash,
            'preview_dock_hash': dock_hash,
        }
        if payload.get('ordered_node_ids') is not None:
            payload_id['ordered_node_ids'] = payload['ordered_node_ids']
        if 'dock_stop_indices' in payload:
            payload_id['dock_stop_indices'] = payload['dock_stop_indices']
        encoded = json.dumps(payload_id, sort_keys=True,
                             separators=(',', ':')).encode('utf-8')
        return hashlib.sha256(encoded).hexdigest()

    def _dock_indices(self, payload, graph, kind):
        indices = payload.get('dock_stop_indices')
        if 'dock_stop_indices' not in payload:
            return None
        ordered = payload.get('ordered_node_ids')
        if (not isinstance(ordered, list) or not isinstance(indices, list)
                or any(type(index) is not int or not 0 < index < len(ordered)
                       for index in indices) or indices != sorted(set(indices))
                or bool(indices) != (kind == 'NAV_DOCK')):
            raise ApiError('精停选项必须对应自定义路线中的非起点码头', 422,
                           'DOCK_STOPS_INVALID')
        for index in indices:
            node = node_by_id(graph, ordered[index])
            if node is None or node.kind != 'dock':
                raise ApiError('只有码头节点可以勾选精准停靠', 422, 'DOCK_STOPS_INVALID')
        if (indices and indices != [len(ordered) - 1]
                and payload.get('execution_profile') not in LINE_STOP_PROFILES):
            raise ApiError('自定义逐站精停需要 V2 或 V2.5 执行配置', 422,
                           FAIL_PROFILE_UNSUPPORTED)
        if ('plc_link' in payload and not self._plc_sensor_cycle(payload)
                and indices != [len(ordered) - 1]):
            raise ApiError('本机 PLC 桥接只支持终点单次精停，请取消 PLC 联动或只勾选终点',
                           422, 'DOCK_SEQUENCE_PLC_UNSUPPORTED')
        return indices

    @staticmethod
    def _plc_sensor_cycle(payload):
        options = payload.get('plc_link')
        return isinstance(options, dict) and options.get('sensor_cycle') is True

    def _plc_route(self, payload, graph, start, first):
        first_node = node_by_id(graph, first)
        if first_node is None or first_node.kind != 'dock':
            raise ApiError('请选择首站码头', 422, 'DOCK_GOAL_REQUIRED')
        docks = [node for node in graph.nodes if node.enabled and node.kind == 'dock']
        station_bindings = {node.docking.plc_ip: node.id for node in docks if node.docking}
        pickup = station_bindings.get('192.168.10.10')
        dropoff = station_bindings.get('192.168.10.20')
        if (pickup is not None and first != pickup) or first == dropoff:
            message = (f'PLC联动取货站为 {pickup}，请以该码头作为首站'
                       if pickup is not None else f'{dropoff} 已绑定为 PLC 放货站，请选择取货站')
            raise ApiError(message, 422, 'PLC_PICKUP_DOCK_REQUIRED')
        ordered = payload.get('ordered_node_ids')
        if ordered is not None and self._dock_indices(payload, graph, 'NAV_DOCK') != [len(ordered) - 1]:
            raise ApiError('PLC 联动自定义路线只需勾选首站码头', 422, 'DOCK_STOPS_INVALID')
        others = [node for node in docks
                  if node.id != first and (dropoff is None or node.id == dropoff)]
        if not others:
            return payload
        if len(others) != 1:
            raise ApiError('地图上有多个可用第二码头，无法确定卸料站', 422, 'PLC_SECOND_DOCK_AMBIGUOUS')
        second = others[0].id
        try:
            first_path = list(dijkstra(graph, start, first)[0]) if ordered is None else ordered
            second_path = list(dijkstra(graph, first, second)[0])
        except TopologyError as error:
            raise ApiError(str(error), 409, 'route_unreachable') from error
        nodes = first_path + second_path[1:]
        return {**payload, 'goal_node': second, 'ordered_node_ids': nodes,
                'dock_stop_indices': [len(first_path) - 1, len(nodes) - 1]}

    def _prepare_auto_route(self, payload):
        allowed = {'auto_entry', 'kind', 'goal_node', 'execution_profile', 'origin',
                   'start_node', 'preview_route_hash', 'request_id', 'graph_revision',
                   'map_id', 'map_revision'}
        external = payload.get('external_plc') is True
        kind = 'NAV_DOCK' if external else 'NAV_ONLY'
        if external:
            allowed.update(('external_plc', 'preview_dock_hash'))
        if payload.get('kind') != kind or set(payload) - allowed:
            raise ApiError('自导航仅支持选择活动拓扑中的一个目标节点', 422, 'AUTO_ENTRY_INVALID')
        self._require_mode(('TOPOLOGY',))
        status = self._status()
        tf = status.get('tf') or {}
        live = tf.get('map_pose')
        if (not status.get('pose_confirmed') or not all(status.get(k) for k in
                ('tf_fresh', 'scan_fresh', 'base_fresh')) or not live
                or time.monotonic() - (tf.get('pose_query_mono') or 0) > STATUS_MAX_AGE_SECONDS):
            raise ApiError('自导航需要新鲜的地图位姿、激光和轮速', 409, 'POSE_UNAVAILABLE')
        origin = payload.get('origin', live[:2])
        if (not isinstance(origin, (tuple, list)) or len(origin) != 2
                or not all(type(x) in (float, int) and math.isfinite(x) for x in origin)
                or math.dist(origin, live[:2]) > ENTRY_TOLERANCE):
            raise ApiError('车体位置已变化，请重新规划自导航', 409, FAIL_PREVIEW_STALE)
        active, graph = self._active_graph()
        if (payload.get('map_id'), payload.get('map_revision'), payload.get('graph_revision')) != (
                graph.map_id, graph.map_revision, graph.graph_revision):
            raise ApiError('活动地图或拓扑已变化，请刷新', 409, FAIL_PREVIEW_STALE)
        target = payload.get('goal_node')
        if not isinstance(target, str):
            raise ApiError('请选择目标节点', 422)
        if external:
            dock = node_by_id(graph, target)
            if dock is None or dock.kind != 'dock':
                raise ApiError('外部 PLC 交接目标须为码头', 422)
            blockers = self.dock_blockers(dock)
            if blockers:
                raise ApiError(blockers[0]['message'], 409, blockers[0]['code'])
        expanded = self._execution_profile(payload, kind, dock_goal=external)
        radius = DEFAULT_ROBOT_RADIUS + DEFAULT_CLEARANCE_MARGIN
        config_for_spin = None
        if expanded and expanded['arrival_policy']:
            config = self.ordinary_config()
            if external and hasattr(config, 'allow_graph_stops'):
                config_for_spin = config
            if config:
                measured = getattr(config, 'measurements', None)
                if measured:
                    radius = max(radius, measured['robot_radius_m'] + measured['clearance_margin_m'],
                                 measured['spin_envelope_radius_m'])
                else:
                    radius = max(radius, config.robot_radius_m + config.clearance_margin_m)
        grid = self.store.read_grid(active['id'], active['revision'])
        # A browser serializes integral coordinates as integers and -0 as 0.
        # Keep the route hash stable across that JSON round trip.
        position = tuple(float(value) if value else 0.0 for value in origin)
        candidates = entry_paths(graph, grid, position, target, radius)
        try:
            for anchor, entry, onward in candidates:
                if anchor == target:
                    node = node_by_id(graph, anchor)
                    compiled = CompiledRoute(graph.map_id, graph.map_revision, graph.graph_revision,
                        anchor, target, (anchor,), (), (Waypoint(node.x, node.y),), 0.,
                        'nav', None, '', execution_profile=EXECUTION_PROFILE_LEGACY)
                    if external and config_for_spin is not None and not config_for_spin.allow_graph_stops and target not in config_for_spin.spin_node_ids:
                        raise ApiError('码头不在原地转向许可内', 409)
                    plan = dict(active=active, graph=graph, policy=None, config=None, kind=kind,
                                profile=None, safe=True, errors=[], dock_sequence=None)
                else:
                    plan = self._prepare_route(dict(kind=kind, start_node=anchor,
                        goal_node=target, execution_profile=payload.get('execution_profile'),
                        ordered_node_ids=onward), kind, active_graph=(active, graph))
                    compiled = plan['compiled']
                    if not plan['safe']:
                        continue
                if external:
                    entry['external_plc'] = True
                entry['requested_profile'] = expanded['execution_profile'] if expanded else None
                entry['length'] = round(sum(math.dist(a,b) for a,b in
                                            zip(entry['points'], entry['points'][1:])), 6)
                compiled = replace(compiled, topology_entry=entry,
                                   total_length=round(compiled.total_length + entry['length'], 6))
                plan['compiled'] = replace(compiled, route_hash=hash_route_payload(compiled.to_payload()))
                return plan
        except TopologyError as error:
            raise ApiError(str(error), 409, 'AUTO_ENTRY_UNREACHABLE') from error
        raise ApiError('从当前位置没有可安全接入且沿有向边通往目标的路线', 409, 'AUTO_ENTRY_UNREACHABLE')

    def _prepare_route(self, payload, kind=None, *, plc_leg=False, active_graph=None):
        """Validate, load the permission file **once**, compile, verify.

        Planning and creation must not compile twice against two different
        configuration reads: the preview and the queued mission would then be
        able to disagree (plan section 4.3).  ``create_mission`` reuses the
        compiled object from this call.
        """

        if 'external_plc' in payload and payload.get('auto_entry') is not True:
            raise ApiError('外部 PLC 交接必须从自导航入口创建', 422)
        if payload.get('auto_entry') is True:
            return self._prepare_auto_route(payload)
        active, graph = active_graph if active_graph is not None else self._active_graph()
        start = str(payload.get('start_node') or payload.get('start') or '')
        goal = str(payload.get('goal_node') or payload.get('goal') or '')
        if not start or not goal:
            raise ApiError('必须指定 start_node 和 goal_node', 400)
        if kind is None:
            # Preview keeps working without an explicit kind (the historical
            # behaviour); a mission always passes its validated kind in.
            kind = (self._mission_kind(payload)
                    if (payload.get('kind') or payload.get('dock'))
                    else 'NAV_ONLY')
        if kind == 'NAV_DOCK' and not plc_leg and self._plc_sensor_cycle(payload):
            payload = self._plc_route(payload, graph, start, goal)
            goal = payload.get('goal_node') or goal
        goal_node = node_by_id(graph, goal)
        dock_goal = goal_node is not None and goal_node.kind == 'dock'
        indices = self._dock_indices(payload, graph, kind)
        if kind == 'NAV_DOCK' and goal_node is not None and not indices:
            if not dock_goal:
                raise ApiError(
                    f'NAV_DOCK 的终点必须是码头节点（{goal} 目前是普通节点）',
                    422, 'DOCK_GOAL_REQUIRED')
            blockers = self.dock_blockers(goal_node)
            if blockers:
                first = blockers[0]
                status = (409 if first['code'] in (
                    'DOCK_PROFILE_STALE', 'DOCK_CONFIG_INVALID',
                    'DOCK_SETTINGS_UNAVAILABLE') else 422)
                raise ApiError(first['message'], status, first['code'])
        expanded = self._execution_profile(payload, kind, dock_goal=dock_goal or bool(indices))
        # Always validate an explicitly requested controller, even when no
        # policy is involved: an unknown value must be refused, never ignored.
        requested_pilot = self._pilot_version(payload)
        policies = self._profile_policies(expanded)
        policy = policies['arrival_policy']
        pilot_version = (policies['pilot_version'] if expanded is not None
                         else requested_pilot)
        if (policy is None and payload.get('arrival_policy') not in (None, '')
                and expanded is None):
            # No profile: report 44's explicit opt-in is still allowed so an
            # operator can run the V1 policy deliberately; it is labelled as
            # compatibility, never as "this version accepted".
            policy = self._arrival_policy(payload)
            pilot_version = requested_pilot
        config = None
        if policy:
            if pilot_version != 'navigation_v3':
                raise ApiError(
                    '普通节点按驶入方向停车必须显式选择 navigation_v3 '
                    '控制器（当前为旧控制器或影子模式）',
                    422, FAIL_POLICY_UNSUPPORTED)
            if kind != 'NAV_ONLY' and not (dock_goal or indices):
                raise ApiError(
                    '普通节点按驶入方向停车只支持仅导航任务（NAV_ONLY）'
                    '或码头终点',
                    422, FAIL_POLICY_UNSUPPORTED)
            config = self.ordinary_config()
            is_v2 = policy == POLICY_INCOMING_HEADING_V2
            if is_v2:
                if expanded is None:
                    raise ApiError(
                        '选择 incoming_heading_v2 时必须提交 execution_profile',
                        422, FAIL_PROFILE_REQUIRED)
                if config is None or not hasattr(config, 'guidance_params'):
                    raise ApiError(
                        '选择的 V2 策略需要 schema_version=2 的现场配置，'
                        '当前读取到的不是 V2 配置文件',
                        409, FAIL_PROFILE_UNSUPPORTED)
                declared = getattr(config, 'implementation_id', None)
                current = runtime_identity.implementation_id()
                config = bind_line_stop_config(
                    config, active['id'], active['revision'],
                    graph.graph_revision, current,
                    allow_test_evidence=self.allow_test_evidence)
                declared = config.implementation_id
                if declared and declared != current:
                    raise ApiError(
                        '现场配置绑定的实现版本与当前运行软件不一致，'
                        '请重新生成配置并预览',
                        409, FAIL_IMPLEMENTATION_MISMATCH)
            try:
                compiled = compile_route(
                    graph, start, goal, active['id'], active['revision'],
                    pilot_version=pilot_version, arrival_policy=policy,
                    ordinary_config=config,
                    execution_profile=policies['execution_profile'],
                    implementation_id=(runtime_identity.implementation_id()
                                       if is_v2 else None),
                    allow_test_evidence=self.allow_test_evidence,
                    ordered_node_ids=payload.get('ordered_node_ids'))
            except OrdinaryStopError as error:
                raise ApiError(error.message, 409, error.code) from error
            except TopologyError as error:
                message = str(error)
                code = ('EXECUTION_PROFILE_REQUIRED'
                        if 'execution_profile' in message
                        else 'route_unreachable')
                raise ApiError(message, 409, code) from error
        else:
            try:
                compiled = compile_route(
                    graph, start, goal, active['id'], active['revision'],
                    pilot_version=pilot_version,
                    execution_profile=policies['execution_profile'],
                    ordered_node_ids=payload.get('ordered_node_ids'))
            except TopologyError as error:
                raise ApiError(str(error), 409, 'route_unreachable') from error

        grid = self.store.read_grid(active['id'], active['revision'])
        spin_radius = None
        if config is not None and policy:
            measurements = getattr(config, 'measurements', None)
            if measurements:
                # The new profile's geometry basis comes from the verified
                # measurements; a client must not be able to submit a smaller
                # radius than the site recorded.
                robot_radius = float(measurements.get('robot_radius_m'))
                margin = float(measurements.get('clearance_margin_m'))
                if config.allow_graph_stops:
                    spin_radius = float(measurements['spin_envelope_radius_m'])
            else:
                robot_radius = config.robot_radius_m
                margin = config.clearance_margin_m
        else:
            try:
                robot_radius = float(
                    payload.get('robot_radius', DEFAULT_ROBOT_RADIUS))
                margin = float(
                    payload.get('clearance_margin',
                                DEFAULT_CLEARANCE_MARGIN))
            except (TypeError, ValueError) as error:
                raise ApiError(
                    'robot_radius / clearance_margin 必须是数值', 422,
                    'invalid_clearance') from error
        try:
            validate_route_geometry(
                grid, compiled, robot_radius=robot_radius,
                clearance_margin=margin, spin_radius=spin_radius)
            safe = True
            errors = []
        except (TopologyError, ValueError) as error:
            safe = False
            errors = [str(error)]
        dock_sequence = None
        if indices and indices != [len(compiled.node_ids) - 1]:
            legs = []
            start_index = 0
            final_index = len(compiled.node_ids) - 1
            for end_index in indices + ([final_index] if indices[-1] != final_index else []):
                node_ids = list(compiled.node_ids[start_index:end_index + 1])
                docking = end_index in indices
                leg = self._prepare_route({
                    **{key: value for key, value in payload.items() if key != 'dock_stop_indices'},
                    'start_node': node_ids[0], 'goal_node': node_ids[-1],
                    'ordered_node_ids': node_ids,
                }, kind='NAV_DOCK' if docking else 'NAV_ONLY', plc_leg=True)
                safe = safe and leg['safe']
                errors.extend(leg['errors'])
                legs.append({'route': leg['compiled'].to_payload(),
                             'dock': self._dock_snapshot(node_by_id(graph, node_ids[-1]))
                             if docking else None})
                start_index = end_index
            dock_sequence = {'legs': legs, 'stop_indices': indices,
                             'snapshot_hash': dock_sequence_hash(legs)}
        elif indices:
            blockers = self.dock_blockers(goal_node)
            if blockers:
                raise ApiError(blockers[0]['message'], 422, blockers[0]['code'])
        return {
            'compiled': compiled,
            'active': active,
            'graph': graph,
            'policy': policy,
            'config': config,
            'kind': kind,
            'profile': policies,
            'safe': safe,
            'errors': errors,
            'dock_sequence': dock_sequence,
        }

    def plan_route(self, payload):
        prepared = self._prepare_route(payload)
        compiled = prepared['compiled']
        profile = prepared['profile']
        config = prepared['config']
        measurements = getattr(config, 'measurements', None) if config else None
        reference = None
        if measurements:
            reference = {
                'reference_point_id': measurements.get('reference_point_id'),
                'offset_m': measurements.get('reference_point_offset_m'),
                'robot_radius_m': measurements.get('robot_radius_m'),
                'clearance_margin_m': measurements.get('clearance_margin_m'),
                'spin_envelope_radius_m': measurements.get(
                    'spin_envelope_radius_m'),
            }
        result = {
            'route': compiled.to_payload(),
            'safe': prepared['safe'],
            'errors': prepared['errors'],
            # Creation compares this with the previewed hash instead of
            # re-compiling something the operator never saw.
            'preview_route_hash': compiled.route_hash,
            'execution_profile': compiled.execution_profile,
            'profile_label': compiled.profile_label,
            'effective_profile': compiled.execution_profile,
            'pilot_version': compiled.pilot_version,
            'guidance_policy': compiled.guidance_policy,
            'arrival_policy': compiled.arrival_policy,
            'contract_version': compiled.contract_version,
            'config_hash': compiled.config_hash,
            'implementation_id': compiled.implementation_id,
            'legacy_compat': bool(compiled.legacy_compat),
            'kind': prepared['kind'],
            'ordinary_stop': self._ordinary_readiness(),
            'line_stop_v2': self._line_stop_block(),
            'arrival_points': [
                {
                    'node_id': point.node_id,
                    'stop_role': point.stop_role,
                    'yaw_source': point.yaw_source,
                    'yaw': point.yaw,
                    'yaw_deg': (None if point.yaw is None
                                else round(math.degrees(point.yaw), 3)),
                    'spin_allowed': bool(point.spin_allowed),
                    'incoming_edge_deg': (None if point.yaw is None
                                          else round(math.degrees(point.yaw),
                                                     3)),
                }
                for point in compiled.points
            ],
            'segment_capabilities': list(compiled.segment_capabilities),
            'reference_point': reference,
            # Plan 52 R1: the operator sees the numbers this preview was checked
            # against, and they are the same frozen values the controller and the
            # export use (measured brake delay/deceleration, not candidates).
            'effective_control': dict(getattr(config, 'effective', {}) or {}),
            'control_binding': dict(getattr(config, 'control_binding', {}) or {}),
            'permissions': {
                'allow_graph_stops': bool(getattr(config, 'allow_graph_stops', False)),
                'ordinary_node_ids': list(getattr(
                    config, 'ordinary_node_ids', ()) or ()),
                'spin_node_ids': list(getattr(
                    config, 'spin_node_ids', ()) or ()),
            },
        }
        if profile and profile.get('execution_profile'):
            result['blockers'] = [
                item for item in self._line_stop_block()['blockers']]
        goal_node = node_by_id(prepared['graph'], compiled.goal_node)
        result['dock'] = (self.dock_preview(goal_node)
                          if goal_node is not None
                          and goal_node.kind == 'dock' else None)
        # Plan 72 P2: creation must quote the hash of the dock half it saw, so
        # a rebind/property edit between preview and create is a conflict, not
        # a silently different task.
        result['preview_dock_hash'] = (
            (result['dock'] or {}).get('snapshot_hash')
            if result['dock'] else None)
        if prepared['dock_sequence']:
            sequence = prepared['dock_sequence']
            result['preview_dock_hash'] = sequence['snapshot_hash']
            result['dock_stops'] = [
                self.dock_preview(node_by_id(prepared['graph'], leg['dock']['node_id']))
                for leg in sequence['legs'] if leg['dock'] is not None]
        elif 'dock_stop_indices' in payload:
            result['dock_stops'] = [result['dock']] if payload['dock_stop_indices'] else []
        return result

    def _request_identity(self, payload, kind, profile, preview_hash,
                          dock_hash=None):
        return {
            'start_node': str(payload.get('start_node')
                              or payload.get('start') or ''),
            'goal_node': str(payload.get('goal_node')
                             or payload.get('goal') or ''),
            'kind': kind,
            'execution_profile': (None if profile is None
                                  else profile['execution_profile']),
            'preview_route_hash': preview_hash,
            'preview_dock_hash': dock_hash,
            'ordered_node_ids': payload.get('ordered_node_ids'),
            'auto_entry': payload.get('auto_entry') is True,
            'dock_stop_indices': payload.get('dock_stop_indices'),
        }

    def _mission_matches_request(self, mission, identity):
        """Does an already-created mission answer exactly this request?"""

        route = mission.get('route') or {}
        dock = mission.get('dock_snapshot') or {}
        return (mission.get('start_node') == identity['start_node']
                and mission.get('goal_node') == identity['goal_node']
                and mission.get('kind') == identity['kind']
                and (route.get('topology_entry') is not None) == identity['auto_entry']
                and ((route.get('topology_entry') or {}).get('requested_profile', route.get('execution_profile'))
                     == identity['execution_profile'])
                and (identity['ordered_node_ids'] is None
                     or route.get('node_ids') == identity['ordered_node_ids'])
                and (not identity['preview_route_hash']
                     or mission.get('route_hash')
                     == identity['preview_route_hash'])
                and (not identity.get('preview_dock_hash')
                     or str(dock.get('snapshot_hash') or '')
                     == identity['preview_dock_hash'])
                and (identity['dock_stop_indices'] is None
                     or identity['dock_stop_indices'] == dock.get(
                         'stop_indices', [len(route.get('node_ids', [])) - 1]
                         if dock else [])))

    def create_mission(self, payload, actor='system', request_id=None):
        """Create and queue one mission with atomic acceptance semantics.

        Order matters: hard readiness blockers are rejected *before* a row
        exists (no doomed task), the single activity slot is claimed before the
        mission is written (no two missions can both believe they own the
        robot), and a queue failure closes the row and frees the slot.
        """

        kind = self._mission_kind(payload)
        if request_id is None:
            # HTTP passes it separately; internal callers (scripts, tests, the
            # runner) may put it in the body, and both must behave the same.
            request_id = payload.get('request_id')
        # The kind alone is not enough to expand a profile: V2 is allowed for a
        # NAV_DOCK whose goal is a dock (plan 70 §6.1), so the goal type is
        # resolved before the profile gate instead of defaulting to "not dock".
        preview_goal = str(payload.get('goal_node') or payload.get('goal') or '')
        try:
            _active_now, graph_now = self._active_graph()
            goal_now = node_by_id(graph_now, preview_goal)
        except Exception:  # noqa: BLE001 - preview/creation checks below report
            goal_now = None
        dock_goal_now = goal_now is not None and goal_now.kind == 'dock'
        profile = self._execution_profile(
            payload, kind, dock_goal=dock_goal_now or bool(payload.get('dock_stop_indices')))
        preview_hash = payload.get('preview_route_hash')
        preview_hash = (str(preview_hash)
                        if preview_hash not in (None, '') else None)
        if payload.get('ordered_node_ids') is not None and not preview_hash:
            raise ApiError('自定义路线请先预览', 409, FAIL_PREVIEW_STALE)
        dock_preview_hash = payload.get('preview_dock_hash')
        dock_preview_hash = (str(dock_preview_hash)
                             if dock_preview_hash not in (None, '')
                             else None)
        identity = self._request_identity(
            payload, kind, profile, preview_hash, dock_preview_hash)
        if request_id:
            existing = self.store.mission_by_request(request_id)
            if existing is not None:
                if 'plc_link' in payload:
                    raise ApiError('该任务编号已使用，请新建 PLC 联动任务',
                                   409, FAIL_REQUEST_CONFLICT)
                if self._mission_matches_request(existing, identity):
                    return self._annotate_profile(existing)
                raise ApiError(
                    'REQUEST_ID_CONFLICT: 该 request_id 已用于另一份不同的任务'
                    '请求（起终点/类型/执行配置/预览不同），请使用新的 '
                    'request_id', 409, FAIL_REQUEST_CONFLICT)
        self._require_mode(('TOPOLOGY',))
        snapshot = self._readiness_snapshot(kind)
        blockers = [
            item for item in evaluate_readiness(kind, snapshot)
            if item.code in HARD_MISSION_BLOCKERS
        ]
        if blockers:
            first = blockers[0]
            raise ApiError(first.message, 409, first.code)
        prepared = self._prepare_route(payload, kind=kind)
        plan = {'safe': prepared['safe'], 'errors': prepared['errors']}
        if not plan['safe']:
            raise ApiError(
                '路线静态几何校验未通过，禁止启动: '
                + '; '.join(plan['errors']), 409, 'route_unsafe')
        compiled = prepared['compiled']
        is_v2 = compiled.arrival_policy == POLICY_INCOMING_HEADING_V2
        if compiled.topology_entry is not None and (not preview_hash or
                payload.get('start_node') != compiled.start_node or 'origin' not in payload):
            raise ApiError('请先预览当前位姿至目标的自导航路线', 409, FAIL_PREVIEW_STALE)
        if is_v2 or payload.get('ordered_node_ids') is not None:
            # Plan section 3.2: a new-profile mission must be created from a
            # preview the operator actually saw.  "Compile again and hope" is
            # exactly how the old page kept executing V2 while claiming V2-stop.
            if not preview_hash:
                raise ApiError(
                    '新建 V2 或自定义路线任务必须携带 preview_route_hash（请先预览路线）',
                    409, FAIL_PREVIEW_STALE)
            if preview_hash != compiled.route_hash:
                raise ApiError(
                    '路线或配置在预览后已变化（hash 不一致），请重新预览后再创建',
                    409, FAIL_PREVIEW_STALE)
        elif preview_hash not in (None, '') and preview_hash != compiled.route_hash:
            raise ApiError(
                '路线或配置在预览后已变化（hash 不一致），请重新预览后再创建',
                409, FAIL_PREVIEW_STALE)
        dock_snapshot = None
        if kind == 'NAV_DOCK':
            # Plan 72 P2: the dock half of the preview is frozen too.  The
            # snapshot embeds the bound profile parameters and the return
            # bounds, so a later edit of the debug page cannot change an
            # already created task (plan 70 §5).
            goal_node = node_by_id(prepared['graph'], compiled.goal_node)
            dock_snapshot = prepared['dock_sequence'] or self._dock_snapshot(goal_node)
            if not dock_preview_hash:
                raise ApiError(
                    '新建 NAV_DOCK 必须携带 preview_dock_hash（请先预览路线）',
                    409, 'DOCK_PREVIEW_STALE')
            if dock_preview_hash != dock_snapshot['snapshot_hash']:
                raise ApiError(
                    '码头配置/返航参数在预览后已变化，请重新预览后再创建',
                    409, 'DOCK_PREVIEW_STALE')
        fingerprint = self._route_request_fingerprint(
            payload, kind, profile, preview_hash,
            (None if dock_snapshot is None
             else dock_snapshot['snapshot_hash']))
        self._generation += 1
        generation = self._generation
        ident = str(request_id) if request_id else uuid.uuid4().hex[:12]
        try:
            self.store.claim_activity(
                'mission', ident, self.session_id, generation)
        except Conflict as error:
            raise ApiError(str(error), 409, 'TASK_BUSY') from error
        try:
            mission = self.store.create_mission(
                compiled, actor=actor, kind=kind, request_id=request_id,
                session_id=self.session_id, generation=generation,
                config_hash=(compiled.arrival_config or {}).get('config_hash'),
                request_fingerprint=fingerprint,
                dock_snapshot=dock_snapshot,
                plc_handoff='plc_link' in payload,
                plc_sensor_cycle=self._plc_sensor_cycle(payload))
        except Conflict as error:
            self.store.release_activity(ident, reason='create_conflict')
            if 'REQUEST_ID_CONFLICT' in str(error):
                raise ApiError(str(error), 409, FAIL_REQUEST_CONFLICT) from error
            raise ApiError(str(error), 409, 'mission_conflict') from error
        except Exception:
            self.store.release_activity(ident, reason='create_failed')
            raise
        self.store.retarget_activity(ident, mission['id'])
        try:
            command = self.command_bus.submit('mission', mission['id'])
        except CommandError as error:
            self.store.update_mission_state(
                mission['id'], 'FAILED', actor=actor, message=str(error),
                reason_code='QUEUE_FULL', phase='REJECTED')
            self.store.release_activity(mission['id'], reason='queue_full')
            raise ApiError(str(error), 429, error.code) from error
        mission['operation_id'] = command.operation_id
        mission['revision'] = self.shared_status.revision
        return self._annotate_profile(mission)

    def _annotate_profile(self, mission):
        """Show the frozen profile of the mission, never the page's selection."""

        route = mission.get('route') or {}
        profile = route.get('execution_profile')
        mission['requested_profile'] = profile
        mission['profile_label'] = (
            PROFILE_LABELS.get(profile, PROFILE_LABEL_LEGACY)
            if profile else PROFILE_LABEL_LEGACY)
        mission['active_profile'] = None
        mission['legacy_compat'] = profile not in LINE_STOP_PROFILES
        return mission

    def mission_evidence(self, mission_id):
        """Export one mission's frozen route, events and node-stop summary."""

        try:
            evidence = self.store.mission_evidence(str(mission_id))
        except Exception as error:
            raise ApiError(str(error), 404, 'not_found') from error
        from simple_follower_ros2.return_timing import attach_windows
        return attach_windows(evidence, os.environ.get('S100_RETURN_TIMING_DIR'), str(mission_id))

    def list_missions(self, limit=50):
        return self.store.list_missions(limit)

    def get_mission(self, mission_id):
        try:
            return self.store.get_mission(mission_id)
        except Exception as error:
            raise ApiError(str(error), 404, 'not_found') from error

    def cancel_mission(self, mission_id, actor='system'):
        mission = self.get_mission(mission_id)
        if mission['state'] in ('SUCCEEDED', 'CANCELED', 'FAILED'):
            raise ApiError('任务已经结束', 409, 'mission_finished')
        self.store.update_mission_state(
            mission_id, 'CANCELING', actor=actor, phase='CANCELING',
            reason_code='OPERATOR_CANCEL')
        activity = self.store.active_activity()
        owns = activity is not None and activity.get('ident') == mission_id
        if not owns:
            # Nobody can be executing it (no slot), so close it now instead of
            # leaving a CANCELING ghost that needs a controller round-trip.
            self.store.update_mission_state(
                mission_id, 'CANCELED', actor=actor,
                message='任务尚未启动，已直接取消',
                reason_code='OPERATOR_CANCEL', phase='CANCELED')
            return {
                'mission_id': mission_id,
                'state': 'CANCELED',
                'operation_id': None,
                'revision': self.shared_status.revision,
            }
        try:
            command = self.command_bus.submit('cancel', mission_id)
        except CommandError as error:
            raise ApiError(str(error), 409, 'mission_cancel_failed') from error
        except Exception as error:
            raise ApiError(str(error), 409, 'mission_cancel_failed') from error
        return {
            'mission_id': mission_id,
            'state': 'CANCELING',
            'operation_id': command.operation_id,
            'revision': self.shared_status.revision,
        }

    def initial_pose(self, payload, actor='operator'):
        self._require_mode(('LOCALIZATION', 'TOPOLOGY'))
        status = self._status()
        if not status.get('amcl_available'):
            raise ApiError('AMCL 未就绪，不能设置初始位姿',
                           409, 'amcl_unavailable')
        active = self._active()
        if (str(payload.get('map_id')) != active['id']
                or int(payload.get('map_revision', -1)) != active['revision']):
            raise ApiError('初始位姿必须绑定活动地图和 revision',
                           409, 'map_mismatch')
        if payload.get('confirm') is not True:
            raise ApiError('必须显式确认初始位姿', 400, 'confirmation_required')
        try:
            x = float(payload.get('x'))
            y = float(payload.get('y'))
            yaw = float(payload.get('yaw'))
        except (TypeError, ValueError) as error:
            raise ApiError('初始位姿必须是有限数值', 400) from error
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ApiError('初始位姿必须是有限数值', 400)
        value = f'{x},{y},{yaw}'
        # The controller can publish between submit() and mark_sent().
        requested_at = time.monotonic()
        try:
            command = self.command_bus.submit('initial_pose', value)
        except CommandError as error:
            raise ApiError(str(error), 409, error.code) from error
        self.pose_gate.mark_sent(now=requested_at)
        self.shared_status.update({
            **self.pose_gate.snapshot(),
            'pose_required': True,
            'pose_confirmed': False,
        })
        self.store.add_event('info', 'initial_pose_requested', actor, None, {
            'map_id': active['id'],
            'map_revision': active['revision'],
            'x': x, 'y': y, 'yaw': yaw,
        })
        return {
            'operation_id': command.operation_id,
            'revision': self.shared_status.revision,
            'pose': {'x': x, 'y': y, 'yaw': yaw},
        }

    # Profiles -------------------------------------------------------------

    def profiles(self):
        payload = self.gateway.profiles_payload(self._status())
        payload['mode'] = self.modes.snapshot()
        return payload

    def start_profile(self, profile, actor='admin'):
        if profile not in PROFILE_TO_MODE:
            raise ApiError('未知 profile', 404)
        target = PROFILE_TO_MODE[profile]
        try:
            plan = self.modes.plan(
                target, self._status(),
                self.arbiter.snapshot().get('owner'))
        except ControlError as error:
            raise ApiError(str(error), error.status, error.code) from error
        try:
            for unit in plan.stop_units:
                self.gateway.control_unit(unit, 'stop')
            for unit in plan.start_units:
                self.gateway.control_unit(unit, 'start')
        except ModuleControlError as error:
            for started_unit in plan.start_units:
                try:
                    self.gateway.control_unit(started_unit, 'stop')
                except ModuleControlError:
                    pass
            self.modes.commit('IDLE')
            self.shared_status.update({
                'mode': 'IDLE', 'profile': None, 'profile_ready': False,
            })
            raise ApiError(str(error), error.status) from error
        state = self.modes.commit(target, plan.profile)
        self.shared_status.update({
            'mode': state.mode,
            'profile': state.profile,
            'profile_ready': profile_ready(plan.profile, self._status()),
        })
        self.store.add_event('info', 'profile_started', actor, None, {
            'profile': profile,
            'profile_mode': target,
            'start_units': list(plan.start_units),
            'stop_units': list(plan.stop_units),
        })
        if 's100-localization.service' in (
                set(plan.stop_units) | set(plan.start_units)):
            self._rearm_pose_gate(f'启动 {profile} profile 时重启了 localization')
        if profile == 'mapping':
            # Clear the previous session's "saved" state so the UI warns before
            # stopping an unsaved map.
            try:
                self.command_bus.submit('mapping_started')
            except CommandError:
                pass
        return state

    def stop_profile(self, actor='admin'):
        try:
            plan = self.modes.plan(
                'IDLE', self._status(),
                self.arbiter.snapshot().get('owner'))
        except ControlError as error:
            raise ApiError(str(error), error.status, error.code) from error
        try:
            for unit in plan.stop_units:
                self.gateway.control_unit(unit, 'stop')
        except ModuleControlError as error:
            raise ApiError(str(error), error.status) from error
        state = self.modes.commit('IDLE')
        self.shared_status.update({
            'mode': 'IDLE', 'profile': None, 'profile_ready': False,
        })
        if 's100-localization.service' in plan.stop_units:
            self._rearm_pose_gate('停止 profile 后 localization 已关闭')
        self.store.add_event('info', 'profile_stopped', actor, None, {
            'previous': plan.previous,
        })
        return state

    # Events and legacy ----------------------------------------------------

    def events(self, limit=100, since=None):
        return self.store.list_events(limit=limit, since=since)

    def import_legacy_stations(self, stations_path, actor='admin'):
        try:
            saved = self.store.import_legacy_stations(
                stations_path, actor=actor)
        except Exception as error:
            raise ApiError(str(error), 409) from error
        return saved

    def save_map(self, name, actor='operator'):
        self._require_mode(('MAPPING',))
        name = str(name or '').strip()
        if not name:
            raise ApiError('缺少地图名称', 400)
        if not MAP_ID_PATTERN.fullmatch(name):
            raise ApiError(
                '地图名称只能包含字母、数字、下划线和连字符，'
                '并以字母或数字开头（最长 64）', 400, 'invalid_name')
        try:
            command = self.command_bus.submit('save_map', name)
        except CommandError as error:
            raise ApiError(str(error), 409, error.code) from error
        self.store.add_event('info', 'map_save_requested', actor, None, {
            'name': name,
        })
        return {
            'operation_id': command.operation_id,
            'revision': self.shared_status.revision,
        }
