"""Read-only docking checkpoints, using the pose pairs already used by control.

Map and odom poses are [x_m, y_m, yaw_rad]. Signed displacement is measured
in the starting pose's axes (forward, left, positive counterclockwise).
Marker measurements stay in camera coordinates, never fused with body poses.
"""

import math

from simple_follower_ros2.localization_quality import MAX_RESULT_AGE


def pose_delta(start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    cos_yaw, sin_yaw = math.cos(start[2]), math.sin(start[2])
    return {
        'forward_m': round(dx * cos_yaw + dy * sin_yaw, 5),
        'left_m': round(dy * cos_yaw - dx * sin_yaw, 5),
        'distance_m': round(math.hypot(dx, dy), 5),
        'yaw_deg': round(math.degrees(math.remainder(end[2] - start[2], math.tau)), 3),
    }


def marker_observation(runtime, context, now):
    """The runtime releases its mission at touchdown. Verify the detector
    against the frozen dock profile again, including during the return.
    """
    try:
        sample = runtime.observation()
        if not sample:
            return {'reason': 'target_not_seen'}
        age = float(sample['age'])
        params = context.profile_params
        if not 0 <= age <= min(.5, float(params['lost_timeout'])):
            return {'reason': 'observation_stale'}
        detector = runtime.detector
        if not detector or not 0 <= now - runtime.detector_time <= 5.:
            return {'reason': 'detector_stale'}
        if (detector['marker_id'] != context.marker_id
                or not math.isclose(detector['marker_size'], context.marker_size, abs_tol=1e-6)
                or not math.isclose(sample['size'], context.marker_size, abs_tol=1e-6)
                or runtime.camera['frame'] != sample['frame']
                or detector['camera_frame'] != sample['frame']
                or detector['reference_frame'] not in ('', sample['frame'])):
            return {'reason': 'detector_mismatch'}
        if not all(math.isfinite(sample[key]) for key in ('distance', 'lateral', 'yaw_deg')):
            return {'reason': 'observation_invalid'}
        result = {
            'marker_id': context.marker_id, 'stamp_ns': str(int(sample['stamp'])),
            'age_s': round(age, 4), 'distance_m': round(sample['distance'], 5),
            'lateral_m': round(sample['lateral'], 5),
            'normal_deg': round(sample['yaw_deg'], 3),
            'distance_error_m': round(sample['distance'] - context.target_z, 5),
            'lateral_error_m': round(sample['lateral'] - params['target_lateral'], 5),
            'normal_error_deg': round(math.remainder(
                sample['yaw_deg'] - params['target_yaw_deg'], 360.), 3),
        }
        if 'raw_distance' in sample:
            result['raw_distance_m'] = round(sample['raw_distance'], 5)
            result['distance_profile'] = sample['distance_profile']
        return result
    except Exception:  # A marker reader fault must not discard the pose pair.
        return {'reason': 'observation_invalid'}


def recent_quality(reader, mission_id, pose):
    """Only retain a cached check taken here, during this mission."""
    if reader is None or pose is None:
        return {'level': 'unknown', 'reason': 'check_unavailable'}
    try:
        result = reader.snapshot()
        age = result.get('age_s')
        # snapshot() also invalidates the result after motion or a map or
        # initial-pose change. A conveyor dwell may span most of one interval.
        if (not mission_id or result.get('mission_id') != mission_id
                or not result.get('pose') or age is None or not 0 <= age <= MAX_RESULT_AGE):
            return {'level': 'unknown', 'reason': 'no_recent_check'}
        diff = pose_delta(result['pose'], [pose.x, pose.y, pose.yaw])
        if not (diff['distance_m'] <= .03 and abs(diff['yaw_deg']) <= 2.):
            return {'level': 'unknown', 'reason': 'check_at_other_pose'}
        fields = ('level', 'score', 'checked_at', 'age_s', 'pose', 'initial_pose_stamp',
                  'baseline_score', 'delta', 'reason')
        check = {key: result.get(key) for key in fields}
        if check['level'] not in ('good', 'fair', 'poor'):
            check['score'] = None
        return check
    except Exception:
        return {'level': 'unknown', 'reason': 'check_unavailable'}


def checkpoint(stage, pose, odom, stamp, reason, marker, quality):
    point = {
        'stage': stage, 'marker': marker, 'localization': quality,
        'map_stamp_ros': stamp, 'odom_source': odom.get('source', '/odom'),
        'odom_stamp_ros': odom.get('source_stamp'),
        'pair_delta_s': odom.get('stamp_delta_s'),
    }
    if reason or pose is None or not odom.get('valid'):
        for field in ('map_stamp_ros', 'odom_stamp_ros', 'pair_delta_s'):
            if point[field] is not None and not math.isfinite(point[field]):
                point[field] = None
        point['reason'] = (reason or odom.get('rejection') or odom.get('reason')
                           or 'pose_unavailable')
        return point
    map_pose = [pose.x, pose.y, pose.yaw]
    odom_pose = [odom['x'], odom['y'], odom['yaw']]
    if not all(map(math.isfinite, map_pose + odom_pose)):
        point['reason'] = 'pose_nonfinite'
        return point
    point.update(map_pose=map_pose, odom_pose=odom_pose)
    return point


def compare(first, last, *, same_location=False):
    if not first or not last or first.get('reason') or last.get('reason'):
        return None
    delta = {'map': pose_delta(first['map_pose'], last['map_pose'])}
    if first['odom_source'] == last['odom_source']:
        delta['odom'] = pose_delta(first['odom_pose'], last['odom_pose'])
    else:
        delta['odom_reason'] = 'source_changed'
    # Compare optical readings only at the two nominally stationary pairs:
    # before/after transfer and before/after a complete approach + reverse.
    # This is image evidence, not a lateral displacement of the chassis.
    if same_location:
        start, end = first['marker'], last['marker']
        if not start.get('reason') and not end.get('reason'):
            if int(end['stamp_ns']) > int(start['stamp_ns']):
                delta['marker'] = {
                    'distance_m': round(end['distance_m'] - start['distance_m'], 5),
                    'lateral_m': round(end['lateral_m'] - start['lateral_m'], 5),
                    'normal_deg': round(math.remainder(
                        end['normal_deg'] - start['normal_deg'], 360.), 3),
                }
            else:
                delta['marker_reason'] = 'no_new_observation'
    return delta


def dock_check(mission):
    """Summarize one leg, retaining missing stages on interrupted missions."""
    points = getattr(mission, '_dock_checkpoints', None)
    if not points:
        return None
    context = mission.context
    handover = points.get('handover')
    docked = points.get('docked')
    before = points.get('before_reverse')
    returned = points.get('returned')
    taught = [context.node_x, context.node_y, context.handover_yaw]
    transfer = before.get('transfer') if before else None
    entry_pose = (handover or {}).get('map_pose')
    return_pose = (returned or {}).get('map_pose')
    return {
        'mission_id': context.mission_id, 'node_id': context.node_id,
        'docking_run_id': mission.docking_run_id,
        'return_run_id': mission.return_run_id,
        'points': points, 'taught_map_pose': taught,
        'entry_vs_taught': pose_delta(taught, entry_pose) if entry_pose else None,
        'return_vs_taught': pose_delta(taught, return_pose) if return_pose else None,
        'approach': compare(handover, docked),
        'transfer': compare(docked, before, same_location=True) if transfer != 'skipped' else None,
        'reverse': compare(before, returned),
        'round_trip': compare(handover, returned, same_location=True),
    }
