import math
import os
import re
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Sequence, Tuple

import yaml


ROUTE_NAME_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')


class RouteError(ValueError):
    pass


class PilotState(str, Enum):
    ALIGN = 'ALIGN'
    DRIVE = 'DRIVE'
    HOLD = 'HOLD'
    FINAL_ALIGN = 'FINAL_ALIGN'
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'
    CANCELED = 'CANCELED'


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: Optional[float] = None


@dataclass(frozen=True)
class RouteData:
    name: str
    points: Tuple[Waypoint, ...]
    station: Optional[str]
    dock: Optional[str]
    dock_distance: Optional[float]


@dataclass(frozen=True)
class PilotLimits:
    waypoint_tolerance: float = 0.08
    align_tolerance: float = 0.06
    drive_heading_tolerance: float = 0.12
    corridor_tolerance: float = 0.12
    align_stable_time: float = 0.35
    point_hold_time: float = 0.25
    segment_timeout: float = 90.0
    angular_gain: float = 1.8
    min_angular_speed: float = 0.08
    max_angular_speed: float = 0.45
    linear_gain: float = 0.8
    cruise_speed: float = 0.12
    approach_speed: float = 0.04
    slow_radius: float = 0.35


@dataclass(frozen=True)
class PilotOutput:
    linear: float
    angular: float
    state: PilotState
    point_index: int
    point_count: int
    event: str = ''
    message: str = ''


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def scan_has_obstacle(ranges, angle_min, angle_increment, range_min, range_max,
                      driving, drive_distance=0.45, rotate_distance=0.25,
                      forward_half_angle=math.radians(40.0)):
    threshold = drive_distance if driving else rotate_distance
    for index, distance in enumerate(ranges):
        if (not math.isfinite(distance) or distance < range_min
                or distance > range_max or distance > threshold):
            continue
        if driving:
            angle = angle_min + index * angle_increment
            if abs(wrap_angle(angle)) > forward_half_angle:
                continue
        return True
    return False


def resolve_route_file(routes_dir, name):
    if not isinstance(name, str) or not ROUTE_NAME_PATTERN.fullmatch(name):
        raise RouteError('路线名只能包含字母、数字、下划线和连字符')
    return os.path.join(os.path.abspath(routes_dir), f'{name}.yaml')


def load_route(path):
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError) as error:
        raise RouteError(f'读取路线失败: {error}') from error
    if not isinstance(data, dict):
        raise RouteError('路线文件必须是 YAML 对象')
    if str(data.get('frame_id', 'map')) != 'map':
        raise RouteError('路径点必须使用 map 坐标系')
    raw_points = data.get('points')
    if not isinstance(raw_points, list) or len(raw_points) < 2:
        raise RouteError('路线至少需要 2 个路径点')

    points = []
    for index, item in enumerate(raw_points):
        try:
            x = float(item['x'])
            y = float(item['y'])
            yaw = float(item['yaw']) if 'yaw' in item else None
        except (KeyError, TypeError, ValueError) as error:
            raise RouteError(f'路径点 {index + 1} 坐标无效') from error
        values = (x, y) if yaw is None else (x, y, yaw)
        if not all(math.isfinite(value) for value in values):
            raise RouteError(f'路径点 {index + 1} 必须是有限数值')
        points.append(Waypoint(x, y, yaw))

    dock = data.get('dock')
    dock = str(dock).lower() if dock else None
    if dock not in (None, 'nav', 'aruco'):
        raise RouteError('dock 只能是 nav 或 aruco')
    dock_distance = data.get('dock_distance')
    try:
        dock_distance = float(dock_distance) if dock_distance is not None else None
    except (TypeError, ValueError) as error:
        raise RouteError('dock_distance 必须是正数') from error
    if dock_distance is not None and (
            not math.isfinite(dock_distance) or dock_distance <= 0.0):
        raise RouteError('dock_distance 必须是正数')
    station = data.get('station')
    station = str(station).lower() if station else None
    name = str(data.get('route') or os.path.splitext(os.path.basename(path))[0])
    return RouteData(name, tuple(points), station, dock, dock_distance)


class WaypointPilot:
    def __init__(self, points: Sequence[Waypoint], limits: Optional[PilotLimits] = None):
        if len(points) < 2:
            raise RouteError('路线至少需要 2 个路径点')
        self.points = tuple(points)
        self.limits = limits or PilotLimits()
        self.state = PilotState.ALIGN
        self.index = 0
        self._aligned_since = None
        self._hold_since = None
        self._segment_started_at = None
        self._segment_origin = None
        self._segment_bearing = 0.0

    @property
    def active(self):
        return self.state in (
            PilotState.ALIGN,
            PilotState.DRIVE,
            PilotState.HOLD,
            PilotState.FINAL_ALIGN,
        )

    def _output(self, linear=0.0, angular=0.0, event='', message=''):
        return PilotOutput(
            linear,
            angular,
            self.state,
            self.index,
            len(self.points),
            event,
            message,
        )

    def _fail(self, message):
        self.state = PilotState.FAILED
        return self._output(event='route_failed', message=message)

    def cancel(self):
        if self.active:
            self.state = PilotState.CANCELED
        return self._output(event='route_canceled')

    def _begin_align(self):
        self.state = PilotState.ALIGN
        self._aligned_since = None
        self._segment_origin = None

    def _reach_point(self, now):
        self.state = PilotState.HOLD
        self._hold_since = now
        self._aligned_since = None
        return self._output(
            event='point_reached',
            message=f'到达路径点 {self.index + 1}/{len(self.points)}',
        )

    def _align(self, pose, target_yaw, now, final=False):
        error = wrap_angle(target_yaw - pose.yaw)
        if abs(error) <= self.limits.align_tolerance:
            self._aligned_since = now if self._aligned_since is None else self._aligned_since
            if now - self._aligned_since >= self.limits.align_stable_time:
                if final:
                    self.state = PilotState.SUCCEEDED
                    return self._output(event='route_finished', message='全部路径点完成')
                self.state = PilotState.DRIVE
                self._segment_origin = pose
                target = self.points[self.index]
                self._segment_bearing = math.atan2(
                    target.y - pose.y, target.x - pose.x)
                return self._output(
                    event='segment_aligned',
                    message=f'车头已对准路径点 {self.index + 1}/{len(self.points)}',
                )
            return self._output()

        self._aligned_since = None
        speed = min(
            self.limits.max_angular_speed,
            max(self.limits.min_angular_speed,
                abs(error) * self.limits.angular_gain),
        )
        return self._output(angular=math.copysign(speed, error))

    def update(self, pose, now):
        if not self.active:
            return self._output()
        values = (pose.x, pose.y, pose.yaw)
        if not all(math.isfinite(value) for value in values):
            return self._fail('定位位姿不是有限数值')
        if self._segment_started_at is None:
            self._segment_started_at = now
        if (self.state in (PilotState.ALIGN, PilotState.DRIVE)
                and now - self._segment_started_at > self.limits.segment_timeout):
            return self._fail(f'路径点 {self.index + 1} 执行超时')

        if self.state == PilotState.FINAL_ALIGN:
            target_yaw = self.points[-1].yaw
            if target_yaw is None:
                self.state = PilotState.SUCCEEDED
                return self._output(event='route_finished', message='全部路径点完成')
            return self._align(pose, target_yaw, now, final=True)

        target = self.points[self.index]
        dx = target.x - pose.x
        dy = target.y - pose.y
        distance = math.hypot(dx, dy)

        if self.state == PilotState.HOLD:
            if now - self._hold_since < self.limits.point_hold_time:
                return self._output()
            if self.index + 1 < len(self.points):
                self.index += 1
                self._segment_started_at = now
                self._begin_align()
                return self._output(
                    event='next_point',
                    message=f'转向路径点 {self.index + 1}/{len(self.points)}',
                )
            if target.yaw is None:
                self.state = PilotState.SUCCEEDED
                return self._output(event='route_finished', message='全部路径点完成')
            self.state = PilotState.FINAL_ALIGN
            self._aligned_since = None
            return self._output(event='final_align', message='调整终点姿态')

        if distance <= self.limits.waypoint_tolerance:
            return self._reach_point(now)

        if self.state == PilotState.ALIGN:
            return self._align(pose, math.atan2(dy, dx), now)

        heading_error = wrap_angle(math.atan2(dy, dx) - pose.yaw)
        origin = self._segment_origin or pose
        cross_track = abs(
            -(pose.x - origin.x) * math.sin(self._segment_bearing)
            + (pose.y - origin.y) * math.cos(self._segment_bearing)
        )
        if (abs(heading_error) > self.limits.drive_heading_tolerance
                or cross_track > self.limits.corridor_tolerance):
            self._begin_align()
            return self._output(
                event='realign',
                message=f'偏离直行段，重新对准路径点 {self.index + 1}',
            )

        speed = min(
            self.limits.cruise_speed,
            max(self.limits.approach_speed, distance * self.limits.linear_gain),
        )
        if distance < self.limits.slow_radius:
            speed = min(speed, self.limits.approach_speed)
        return self._output(linear=speed)
