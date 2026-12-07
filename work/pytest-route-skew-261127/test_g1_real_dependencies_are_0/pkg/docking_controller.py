"""Short-horizon candidate-trajectory selection for docking.

The schema-1 controller steers laterally and only checks yaw when it decides
"docked"; it cannot trade centring against the final mechanical direction.
This module predicts a small set of bounded ``(v, w)`` arcs with the unicycle
model, projects the marker corners through the camera intrinsics at every
predicted step and scores the surviving candidates on final lateral/yaw/
distance error, image centring and control smoothness.

It is deliberately **not** on the motion path yet.  D3 of plan 33 runs it in
shadow mode and records its choice next to the commanded one; a candidate is
never published to the chassis until the site approves the envelope and the
offline convergence matrix.  All functions are pure and ROS-free.
"""

import math

from simple_follower_ros2 import docking_geometry as geometry


CONTROL_DT = 0.1
HORIZON_SECONDS = 2.0
# Provisional sweep envelope: provisional until measured on the vehicle.
# The plan forbids in-place rotation, so angular speed is capped by the
# speed/radius relation below instead of only by ``max_angular``.
MIN_TURN_RADIUS_M = 0.12
SPEED_FRACTIONS = (1.0, 0.6, 0.3)
ANGULAR_SAMPLES = 4

W_LATERAL = 4.0
W_YAW = 4.0
W_DISTANCE = 2.0
W_CENTRE = 0.6
W_SMOOTH = 0.4
W_PROGRESS = 1.2
W_FINAL_ZONE = 2.0
OVERSHOOT_PENALTY = 200.0

REASON_OK = 'BEST_CANDIDATE'
REASON_NO_SOLUTION = 'NO_FEASIBLE_CANDIDATE'
REASON_CANNOT_ALIGN = 'CANNOT_ALIGN_BEFORE_TARGET'
REASON_INVALID = 'INVALID_OBSERVATION'


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def target_pose(config, intrinsics=None):
    """Target (lateral, axial z, heading error) in the docking frame.

    ``heading`` is right-positive relative to the target normal, so it is
    ``-target_yaw_deg``.  The lateral value includes the measured camera
    mounting offset because the vehicle, not the camera, is what must line
    up with the conveyor axis (plan 5.1).
    """

    lateral, yaw = geometry.camera_to_base(
        config['target_lateral'], config['target_yaw_deg'], config)
    return {'lateral': lateral, 'distance': config['target_distance'],
            'heading_deg': -yaw}


def _candidates(config, current_v=0.0, current_w=0.0):
    vmax = float(config['max_linear'])
    wmax = float(config['max_angular'])
    speeds = {0.0}
    for fraction in SPEED_FRACTIONS:
        speeds.add(round(vmax * fraction, 6))
    if current_v > 0:
        speeds.add(round(min(current_v, vmax), 6))
    commands = [(0.0, 0.0)]
    for speed in sorted(speeds):
        if speed <= 0:
            continue
        limit = min(wmax, speed / MIN_TURN_RADIUS_M)
        for index in range(-ANGULAR_SAMPLES, ANGULAR_SAMPLES + 1):
            commands.append((speed,
                             round(limit * index / ANGULAR_SAMPLES, 6)))
    unique = []
    for command in commands:
        if command not in unique:
            unique.append(command)
    return unique


def simulate(start, command, config, dt=CONTROL_DT,
             horizon=HORIZON_SECONDS):
    """Predict the docking-frame state for one ``(v, w)`` under unicycle.

    ``start`` is ``(lateral, distance, heading_rad)`` with lateral and
    heading right-positive.  ``w`` is the ROS command (left positive).
    The step model is ``e -= v*sin(psi)*dt``, ``z -= v*cos(psi)*dt`` and
    ``psi -= w*dt``; the last sign is why a right turn (negative ``w``)
    increases a right-positive heading error.
    """

    lateral, distance, heading = start
    v, w = command
    steps = max(1, int(round(horizon / dt)))
    path = []
    for _index in range(steps):
        lateral = lateral - v * math.sin(heading) * dt
        distance = distance - v * math.cos(heading) * dt
        heading = heading - w * dt
        path.append((lateral, distance, heading))
    return path


def _project(path, config, intrinsics):
    """Corner pixels and centre margin for every predicted step."""

    if not intrinsics:
        return None
    samples = []
    for lateral, distance, heading in path:
        camera_lateral, camera_yaw = geometry.base_to_camera(
            lateral, -math.degrees(heading), config)
        corners = geometry.project_corners(
            distance, camera_lateral, camera_yaw,
            config['marker_size'], intrinsics)
        samples.append(corners)
    return samples


def _visibility_cost(samples, width, height, config, target_u):
    """Penalty per projected step; ``None`` means the candidate is invalid."""

    if samples is None:
        return 0.0
    total = 0.0
    for corners in samples:
        if len(corners) != 4:
            return None
        margin = geometry.fov_margin(corners, width, height)
        if margin is None or margin < config['fov_margin']:
            return None
        centre_u = sum(point[0] for point in corners) / 4.0
        offset = abs(centre_u - target_u) / max(width, 1.0)
        band = config['centering_band']
        if offset > band:
            total += W_CENTRE * ((offset - band) / band) ** 2
    return total


def _wrap_radians(value):
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def _rollout(state, config, target, dt=0.2, max_steps=80):
    """Continue with a bounded pursuit policy until the target plane.

    The 2 s horizon alone cannot see a 15 cm lateral offset being recovered:
    it only sees the first few centimetres of the turn.  Rolling the
    candidate out with a stabilising base policy (turn toward the docking
    point, speed limited by the remaining distance, curvature capped) gives
    the score the terminal state it actually cares about.  The policy is
    deterministic and only used for prediction; the coarser 0.2 s step keeps
    the shadow computation inside its budget.
    """

    lateral, distance, heading = state
    target_lateral = target['lateral']
    target_distance = target['distance']
    vmax = float(config['max_linear'])
    wmax = float(config['max_angular'])
    path = []
    for _index in range(max_steps):
        remaining = distance - target_distance
        if remaining <= 1e-3:
            break
        desired = math.atan2(lateral - target_lateral,
                             max(remaining, 1e-3))
        error = _wrap_radians(desired - heading)
        v = min(vmax, max(.005, .5 * remaining))
        v = max(v, min(.005, vmax))
        angular = -2.0 * error
        limit = v / MIN_TURN_RADIUS_M
        angular = max(-min(wmax, limit), min(min(wmax, limit), angular))
        lateral = lateral - v * math.sin(heading) * dt
        distance = distance - v * math.cos(heading) * dt
        heading = heading - angular * dt
        path.append((lateral, distance, heading))
    return (lateral, distance, heading), path


def _score(terminal, config, target, visibility, command, current,
           start_distance):
    lateral, distance, heading = terminal
    lateral_error = lateral - target['lateral']
    heading_error = math.degrees(heading) - target['heading_deg']
    distance_error = distance - target['distance']
    lateral_scale = max(config['lateral_tolerance'], 0.01)
    yaw_scale = max(config['yaw_tolerance_deg'], 0.5)
    distance_scale = max(config['distance_tolerance'], 0.005)
    cost = W_LATERAL * (lateral_error / lateral_scale) ** 2
    cost += W_YAW * (heading_error / yaw_scale) ** 2
    if distance_error >= 0:
        cost += W_DISTANCE * (distance_error / distance_scale) ** 2
    else:
        cost += OVERSHOOT_PENALTY * (distance_error / distance_scale) ** 2
    if distance <= config['final_zone']:
        cost += W_FINAL_ZONE * (heading_error / yaw_scale) ** 2
        cost += W_FINAL_ZONE * (lateral_error / lateral_scale) ** 2
    cost -= W_PROGRESS * (start_distance - distance) / max(distance_scale, 0.01)
    cost += visibility
    vmax = max(config['max_linear'], 1e-6)
    wmax = max(config['max_angular'], 1e-6)
    cost += W_SMOOTH * ((command[0] - current[0]) / vmax) ** 2
    cost += W_SMOOTH * ((command[1] - current[1]) / wmax) ** 2
    return cost


def plan(config, observation, intrinsics=None, width=None, height=None,
         target_z=None, current_command=(0.0, 0.0), dt=CONTROL_DT,
         horizon=HORIZON_SECONDS):
    """Choose one bounded command, or stop with an explicit reason.

    ``observation`` carries the camera-frame ``lateral``, ``distance`` and
    ``yaw_deg``.  When intrinsics/width/height are provided every candidate
    must keep all four corners inside the image with the configured margin
    along the horizon *and* the extrapolated approach to the target plane;
    without them the selection still runs but reports ``visibility_checked``
    false and the page must not claim a view-safe trajectory.

    The score has two parts: the 2 s horizon (progress, smoothness, final
    zone) and the straight continuation to the target plane (lateral and
    heading error where the two conveyors would actually meet).  Candidates
    that would leave the camera field at either part are discarded, never
    slowed down and accepted.
    """

    if not observation:
        return {'solution': False, 'reason': REASON_INVALID, 'v': 0.0,
                'w': 0.0, 'cost': None, 'candidates': 0,
                'visibility_checked': False}
    values = (observation.get('distance'), observation.get('lateral'),
              observation.get('yaw_deg'))
    if not all(_finite(value) for value in values) or values[0] <= 0:
        return {'solution': False, 'reason': REASON_INVALID, 'v': 0.0,
                'w': 0.0, 'cost': None, 'candidates': 0,
                'visibility_checked': False}
    effective_config = dict(config)
    if target_z is not None and _finite(target_z):
        effective_config['target_distance'] = float(target_z)
    lateral, yaw = geometry.camera_to_base(
        observation['lateral'], observation['yaw_deg'], effective_config)
    start = (lateral, float(observation['distance']),
             -math.radians(yaw))
    target = target_pose(effective_config, intrinsics)
    visibility_checked = bool(intrinsics and width and height)
    target_u = (intrinsics['cx'] + intrinsics['fx']
                * target['lateral'] / max(target['distance'], 1e-6)
                if visibility_checked else None)
    current = (float(current_command[0]), float(current_command[1]))
    best = None
    feasible = 0
    for command in _candidates(effective_config, *current):
        path = simulate(start, command, effective_config, dt, horizon)
        if command == (0.0, 0.0):
            # A stop command has no continuation: scoring it with the
            # stabilising rollout would credit it with a future it will
            # never execute, and the controller would stop mid-recovery.
            terminal, full_path = start, [start]
        else:
            terminal, continuation = _rollout(
                path[-1], effective_config, target)
            full_path = path[::2] + continuation[::8]
        samples = _project(full_path, effective_config, intrinsics)
        visibility = _visibility_cost(
            samples, width, height, effective_config, target_u)
        if visibility is None:
            continue
        cost = _score(terminal, effective_config, target, visibility,
                      command, current, start[1])
        feasible += 1
        if best is None or cost < best['cost']:
            best = {
                'v': command[0], 'w': command[1], 'cost': round(cost, 4),
                'predicted': {
                    'lateral': round(path[-1][0], 4),
                    'distance': round(path[-1][1], 4),
                    'heading_deg': round(math.degrees(path[-1][2]), 2)},
            }
    if best is None:
        return {'solution': False, 'reason': REASON_NO_SOLUTION, 'v': 0.0,
                'w': 0.0, 'cost': None, 'candidates': 0,
                'visibility_checked': visibility_checked,
                'target': target}
    if best['v'] == 0.0 and abs(best['w']) == 0.0:
        lateral_error = start[0] - target['lateral']
        heading_error = math.degrees(start[2]) - target['heading_deg']
        inside = (abs(lateral_error) <= config['lateral_tolerance']
                  and abs(heading_error) <= config['yaw_tolerance_deg'])
        if not inside:
            # At the target plane, off-axis and with no forward distance
            # left to correct: reversing/rotating in place is forbidden, so
            # this entry pose is simply not reachable (plan V08/V11).
            return {'solution': False, 'reason': REASON_CANNOT_ALIGN,
                    'v': 0.0, 'w': 0.0, 'cost': best['cost'],
                    'candidates': feasible,
                    'visibility_checked': visibility_checked,
                    'target': target}
    return {'solution': True, 'reason': REASON_OK,
            'v': best['v'], 'w': best['w'], 'cost': best['cost'],
            'candidates': feasible,
            'visibility_checked': visibility_checked,
            'predicted': best['predicted'], 'target': target}


def shadow_plan(config, observation, intrinsics=None, width=None,
                height=None, target_z=None, current_command=(0.0, 0.0)):
    """Convenience wrapper used by the runtime; never publishes."""

    if not observation:
        return None
    result = plan(config, observation, intrinsics, width, height, target_z,
                  current_command)
    result['at'] = observation.get('received')
    return result
