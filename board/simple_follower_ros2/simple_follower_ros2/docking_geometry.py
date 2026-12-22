"""Docking geometry: marker frame, camera projection and gap calibration.

Pure functions with no ROS dependency.  The board, the web backend and the
offline tests all use this one definition of "where the tag is", so the
camera overlay, the entry evaluation and the controller cannot disagree.

Frames and signs (plan 5.2):

* camera optical: x right, y down, z forward;
* a positive yaw is a marker normal pointing right of the camera axis;
* ``lateral`` is the marker centre x offset in the camera frame, right
  positive, and ``distance`` is its axial z. With a distance profile,
  ``raw_distance`` retains the detector z for pixel projection;
* the base/AGV frame adds the measured camera mounting offset and yaw.
"""

import math

CAMERA_OFFSET_LIMIT = 0.30
YAW_OFFSET_LIMIT = 15.0

ASTRA_PRO_PROFILE = 'astra_pro_zsy11_v1'


def astra_pro_distance(z, *, inverse=False):
    """ZSY11, 60 mm tag. Tape origin is the front surface of the lens.

    The measured pairs (detector, tape) in metres are (.112, .112) and
    (.600, .630). Hold the endpoint corrections outside this interval.
    Use the inverse only to project a corrected target back into pixels.
    """
    near = .112
    raw_far, measured_far = .600, .630
    start, end = (measured_far, raw_far) if inverse else (raw_far, measured_far)
    fraction = min(1., max(0., (z - near) / (start - near)))
    return z + fraction * (end - start)


def matches_astra_pro_projection(camera, projection):
    """The deployed ArUco node uses CameraInfo.P on the rectified path."""
    expected = (570.342205, 570.342205, 319.5, 239.5)
    if (camera.get('width') != 640 or camera.get('height') != 480
            or camera.get('distortion_nonzero') or len(projection) != 12):
        return False
    k = (camera['fx'], camera['fy'], camera['cx'], camera['cy'])
    p = (projection[0], projection[5], projection[2], projection[6])
    return all(math.isclose(value, target, abs_tol=1e-3)
               for matrix in (k, p) for value, target in zip(matrix, expected))


def _finite(*values):
    return all(isinstance(v, (int, float)) and math.isfinite(v)
               for v in values)


def range_of(distance, lateral):
    """True camera-to-marker distance rho; never the optical z."""
    if not _finite(distance, lateral):
        return float('nan')
    return math.hypot(distance, lateral)


def marker_corners_camera(distance, lateral, yaw_deg, size):
    """Four marker corners (TL, TR, BR, BL) in the camera optical frame.

    The marker is a planar square of ``size`` whose centre is at
    ``(lateral, 0, distance)`` and whose normal is the camera direction
    rotated by ``yaw_deg`` to the right.  This reconstructs the corners from
    the pose the detector already publishes; it never guesses pixels from a
    scaled JPEG.
    """

    if not _finite(distance, lateral, yaw_deg, size) or distance <= 0:
        return []
    yaw = math.radians(yaw_deg)
    half = size / 2.0
    # Marker plane axes: right and down, both perpendicular to its normal.
    right = (math.cos(yaw), 0.0, math.sin(yaw))
    down = (0.0, 1.0, 0.0)
    center = (lateral, 0.0, distance)
    corners = []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        corners.append(tuple(
            center[i] + half * (sx * right[i] + sy * down[i])
            for i in range(3)))
    return corners


def project_point(point, intrinsics):
    """Pinhole projection; returns ``None`` for points behind the camera."""

    if not point or not intrinsics:
        return None
    fx = intrinsics.get('fx', 0.0)
    fy = intrinsics.get('fy', 0.0)
    if not _finite(fx, fy) or fx <= 0 or fy <= 0:
        return None
    x, y, z = point
    if not _finite(x, y, z) or z <= 1e-6:
        return None
    return (intrinsics['cx'] + fx * x / z,
            intrinsics['cy'] + fy * y / z)


def project_corners(distance, lateral, yaw_deg, size, intrinsics):
    """Pixel corners for one observation, or ``[]`` when unavailable."""

    corners = marker_corners_camera(distance, lateral, yaw_deg, size)
    if len(corners) != 4:
        return []
    pixels = []
    for point in corners:
        projected = project_point(point, intrinsics)
        if projected is None:
            return []
        pixels.append(projected)
    return pixels


def fov_margin(points, width, height):
    """Smallest fraction of image width/height between a point and an edge.

    ``0.05`` means the point is at least 5% of the image size away from the
    closest border.  Returns ``None`` when the frame size is unusable.
    """

    if not points or not _finite(width, height) or width <= 0 or height <= 0:
        return None
    margins = []
    for x, y in points:
        if not _finite(x, y):
            return None
        margins.extend((x / width, 1.0 - x / width,
                        y / height, 1.0 - y / height))
    return min(margins)


def corners_visible(points, width, height):
    """True only when every corner is inside the image rectangle."""

    if len(points) != 4 or not _finite(width, height):
        return False
    return all(0.0 <= x <= width and 0.0 <= y <= height for x, y in points)


def camera_to_base(lateral, yaw_deg, config):
    """Add the measured camera mounting offset and yaw (plan 1.3, 5.2).

    ``camera_offset_x`` is where the camera sits relative to the AGV axis,
    right positive; ``camera_offset_yaw_deg`` is how far its axis points
    right of the AGV axis.  A target centred in the camera therefore sits
    ``camera_offset_x`` to the right of the AGV axis.
    """

    offset = float(config.get('camera_offset_x', 0.0))
    yaw_offset = float(config.get('camera_offset_yaw_deg', 0.0))
    return lateral + offset, yaw_deg + yaw_offset


def base_to_camera(lateral, yaw_deg, config):
    offset = float(config.get('camera_offset_x', 0.0))
    yaw_offset = float(config.get('camera_offset_yaw_deg', 0.0))
    return lateral - offset, yaw_deg - yaw_offset


def gap_distance(gap_m, offset_m):
    """Camera optical z at which the mechanical gap equals ``gap_m``."""

    return gap_m + offset_m


def mechanical_gap(z, offset_m):
    """Invert :func:`gap_distance`; unknown calibration returns nan."""

    if not _finite(z, offset_m):
        return float('nan')
    return z - offset_m


def fit_calibration(points, config_hash='', now=0.0, max_residual_m=0.012):
    """Least-squares gap offset from stationary (gap, z) measurements.

    Each point is ``{'gap_m': mechanical gap, 'z_m': optical z}``.  The
    model is ``z = gap + offset``.  Three points are the documented minimum;
    a larger spread means the tag size, extrinsics or the mechanical
    measurements disagree, so the record is stored but marked invalid
    instead of silently averaging a wrong number.
    """

    usable = []
    for point in points or ():
        try:
            gap = float(point['gap_m'])
            z = float(point['z_m'])
        except (KeyError, TypeError, ValueError):
            continue
        if _finite(gap, z) and z > 0 and gap >= 0:
            usable.append((gap, z))
    if len(usable) < 3:
        return {
            'valid': False, 'error': '至少需要 3 个已量取间隙的观测点',
            'offset_m': None, 'residual_std_m': None,
            'validated_min_z_m': None, 'points': list(points or ()),
            'config_hash': config_hash, 'created_at': now}
    offsets = [z - gap for gap, z in usable]
    mean = sum(offsets) / len(offsets)
    variance = sum((value - mean) ** 2 for value in offsets) / len(offsets)
    std = math.sqrt(variance)
    valid = std <= max_residual_m
    residuals = [value - mean for value in offsets]
    points_out = [{
        'gap_m': round(gap, 4), 'z_m': round(z, 4),
        'offset_m': round(offset, 4), 'residual_m': round(residual, 4),
    } for (gap, z), offset, residual in zip(usable, offsets, residuals)]
    worst = max(range(len(residuals)), key=lambda index: abs(residuals[index]))
    return {
        'valid': valid,
        'error': '' if valid else (
            f'标定点离散度 {std * 1000:.1f} mm 超过 '
            f'{max_residual_m * 1000:.0f} mm：先看残差最大的第 '
            f'{worst + 1} 点，是否量错间隙、标签尺寸不对或姿态不平行'),
        'offset_m': round(mean, 4),
        'residual_std_m': round(std, 4),
        'validated_min_z_m': round(min(z for _gap, z in usable), 4),
        'points': points_out,
        'worst_point': worst,
        'config_hash': config_hash,
        'created_at': now,
    }


def calibration_status(model, config_hash):
    """``none`` / ``stale`` / ``invalid`` / ``valid`` for the UI."""

    if not model:
        return 'none'
    if not model.get('valid'):
        return 'invalid'
    if model.get('config_hash') and model.get('config_hash') != config_hash:
        return 'stale'
    return 'valid'


def target_from_gap(config, model):
    """Effective target optical z, or ``None`` when no gap mode is active."""

    if not model or not model.get('valid'):
        return None
    offset = model.get('offset_m')
    if offset is None:
        return None
    gap = float(config.get('target_gap', 0.0) or 0.0)
    if gap <= 0:
        return None
    return gap_distance(gap, offset)
