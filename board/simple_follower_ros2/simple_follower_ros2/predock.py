"""Pure pre-dock target model and validation (S3 prep).

doc 36 section 8.1/8.2/8.3: a pre-dock goal must carry its own semantics, a
yaw, an approach segment, a calibration id and the revisions it was taught
with.  Older waypoints keep their old meaning and must NOT silently become
pre-dock goals.  Nothing here touches ROS or the running controller.
"""
import math
from dataclasses import dataclass

GOAL_WAYPOINT = 'waypoint'
GOAL_PRE_DOCK = 'pre_dock'
REFERENCE_BODY = 'B'
REFERENCE_DRIVE = 'C'
VALID_REFERENCES = (REFERENCE_BODY, REFERENCE_DRIVE)
VALID_STANCES = ('front', 'rear')

BLOCK_MISSING_YAW = 'PREDOCK_YAW_MISSING'
BLOCK_MISSING_APPROACH = 'PREDOCK_APPROACH_MISSING'
BLOCK_APPROACH_RANGE = 'PREDOCK_APPROACH_OUT_OF_RANGE'
BLOCK_MISSING_CALIBRATION = 'PREDOCK_CALIBRATION_MISSING'
BLOCK_UNKNOWN_CALIBRATION = 'PREDOCK_CALIBRATION_UNKNOWN'
BLOCK_REVISION_MISMATCH = 'PREDOCK_REVISION_MISMATCH'
BLOCK_FRAME_INVALID = 'PREDOCK_FRAME_INVALID'
BLOCK_REFERENCE_INVALID = 'PREDOCK_REFERENCE_INVALID'
BLOCK_GOAL_FRAME_UNSUPPORTED = 'PREDOCK_GOAL_FRAME_UNSUPPORTED'


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _finite(*values):
    return all(isinstance(value, (int, float)) and math.isfinite(value)
               for value in values)


@dataclass(frozen=True)
class PreDockTarget:
    """One goal, with everything needed to reproduce its meaning later."""

    x: float = float('nan')
    y: float = float('nan')
    yaw: float = None                 # radians, required for pre_dock
    goal_semantics: str = GOAL_WAYPOINT
    goal_frame: str = 'map'
    approach_length: float = None     # metres, required for pre_dock
    stance: str = 'front'
    reference: str = REFERENCE_BODY
    calibration_id: str = None
    geometry_revision: str = None
    map_id: str = None
    map_revision: int = None
    graph_revision: int = None
    long_tolerance_m: float = 0.05
    lat_tolerance_m: float = 0.05
    yaw_tolerance_rad: float = math.radians(3.0)

    @property
    def is_pre_dock(self):
        return self.goal_semantics == GOAL_PRE_DOCK


def validate_target(target, *, map_id=None, map_revision=None,
                    graph_revision=None, calibrations=None,
                    approach_min_m=0.2, approach_max_m=2.0):
    """Return ``(ok, blockers)``; every blocker is a stable code.

    A plain waypoint keeps the historical behaviour: only the frame and the
    reference are checked, so old missions are not refused.
    """

    blockers = []
    if target.goal_frame != 'map':
        blockers.append(BLOCK_GOAL_FRAME_UNSUPPORTED)
    if target.reference not in VALID_REFERENCES:
        blockers.append(BLOCK_REFERENCE_INVALID)
    if target.stance not in VALID_STANCES:
        blockers.append(BLOCK_GOAL_FRAME_UNSUPPORTED)
    if not _finite(target.x, target.y):
        blockers.append(BLOCK_FRAME_INVALID)
    if not target.is_pre_dock:
        return (not blockers, blockers)

    if target.yaw is None or not _finite(target.yaw):
        blockers.append(BLOCK_MISSING_YAW)
    if target.approach_length is None or not _finite(target.approach_length):
        blockers.append(BLOCK_MISSING_APPROACH)
    elif not (approach_min_m <= target.approach_length <= approach_max_m):
        blockers.append(BLOCK_APPROACH_RANGE)
    if not target.calibration_id:
        blockers.append(BLOCK_MISSING_CALIBRATION)
    elif calibrations is not None and target.calibration_id not in calibrations:
        blockers.append(BLOCK_UNKNOWN_CALIBRATION)

    current = {'map_id': map_id, 'map_revision': map_revision,
               'graph_revision': graph_revision}
    taught = {'map_id': target.map_id, 'map_revision': target.map_revision,
              'graph_revision': target.graph_revision}
    for key, value in current.items():
        if value is None:
            continue
        if taught[key] is not None and taught[key] != value:
            blockers.append(BLOCK_REVISION_MISMATCH)
            break
    return (not blockers, blockers)


def approach_axis(target):
    """Unit vector pointing from the entry point towards the goal."""

    yaw = target.yaw if target.yaw is not None else 0.0
    if target.stance == 'rear':
        yaw += math.pi
    return (math.cos(yaw), math.sin(yaw))


def entry_point(target):
    """Point ``E = G - L * u`` and the unit vector ``u`` of the approach."""

    ux, uy = approach_axis(target)
    length = float(target.approach_length or 0.0)
    return (target.x - ux * length, target.y - uy * length), (ux, uy)


def approach_segment(target):
    """Segment that must exist, be free and be validated before docking."""

    entry, unit = entry_point(target)
    return {'start': entry, 'end': (target.x, target.y), 'unit': unit,
            'length': float(target.approach_length or 0.0)}


def final_errors(pose, target, reference_offset=(0.0, 0.0), yaw_offset=0.0):
    """Longitudinal / lateral / yaw error of the *configured* reference point.

    ``reference_offset`` is the position of the target reference point
    relative to the pose reference (e.g. B relative to C when the controller
    estimates C).  It is a calibration input, never a guessed URDF constant.
    """

    ux, uy = approach_axis(target)
    nx, ny = -uy, ux
    ox, oy = reference_offset
    cos_yaw, sin_yaw = math.cos(pose[2]), math.sin(pose[2])
    px = pose[0] + cos_yaw * ox - sin_yaw * oy
    py = pose[1] + sin_yaw * ox + cos_yaw * oy
    dx, dy = target.x - px, target.y - py
    e_long = dx * ux + dy * uy
    e_lat = dx * nx + dy * ny
    e_yaw = wrap_angle((target.yaw or 0.0) - (pose[2] + yaw_offset))
    return {'e_long_m': e_long, 'e_lat_m': e_lat, 'e_yaw_rad': e_yaw}


def final_check(errors, target):
    """Three simultaneous inequalities from doc 36 section 8.3."""

    inside_long = abs(errors['e_long_m']) <= target.long_tolerance_m
    inside_lat = abs(errors['e_lat_m']) <= target.lat_tolerance_m
    inside_yaw = abs(errors['e_yaw_rad']) <= target.yaw_tolerance_rad
    return {'inside': bool(inside_long and inside_lat and inside_yaw),
            'long': inside_long, 'lat': inside_lat, 'yaw': inside_yaw}


def requires_spin(target, current_yaw, tolerance_rad):
    """True when reaching the goal would need an in-place rotation.

    Used to refuse ``FINAL_ALIGN`` style spin inside a ``no_spin_zone``:
    the caller decides the zone, this only answers the geometry question.
    """

    if target.yaw is None:
        return False
    return abs(wrap_angle(target.yaw - current_yaw)) > tolerance_rad
