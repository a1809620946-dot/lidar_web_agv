"""Forward-only terminal-pose paths in the actual optical marker frame.

The detector publishes x right, z forward, alpha=atan2(nx,-nz). For a left
ROS turn dtheta: x'=cos(dtheta)*x+sin(dtheta)*z,
z'=-sin(dtheta)*x+cos(dtheta)*z, alpha'=alpha-dtheta.
The old shadow model used a lateral error state instead of these coordinates;
it is intentionally not used as the runtime motion model here.
"""
import math

from simple_follower_ros2 import docking_geometry as geometry
from simple_follower_ros2.cubic_capture import CubicCapture

MAX_CURVATURE = 4.0
MAX_PATH_HEADING = math.radians(25.)
POLICY = 'terminal_pose_cubic_v1'


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c*x-s*y, s*x+c*y


def relative_goal(config, distance, lateral, yaw, target_lateral, target_yaw):
    """Desired base pose in the current base frame (forward, left, left yaw).

    Include the camera's lateral lever arm and mounting yaw using SE(2),
    rather than adding angles/offsets to an optical distance.
    """
    delta = math.radians(math.remainder(yaw-target_yaw, 360.))
    # Desired camera position: p_now - Q(-delta)*p_target.
    zt = config['target_distance']
    xr = lateral-(math.cos(delta)*target_lateral-math.sin(delta)*zt)
    zf = distance-(math.sin(delta)*target_lateral+math.cos(delta)*zt)
    beta = math.radians(config.get('camera_offset_yaw_deg', 0.))
    gx, gy = rotate(zf, -xr, -beta)
    lever = -config.get('camera_offset_x', 0.)
    rx, ry = rotate(0., lever, delta)
    return gx-rx, gy+lever-ry, delta


def observation_at(config, observation, x, y, heading):
    """Predict marker observation after a base pose, with camera lever arm."""
    beta = math.radians(config.get('camera_offset_yaw_deg', 0.))
    lever = -config.get('camera_offset_x', 0.)
    mx, my = rotate(observation['distance'], -observation['lateral'], -beta)
    my += lever
    bx, by = rotate(mx-x, my-y, -heading)
    cz, cleft = rotate(bx, by-lever, beta)
    return cz, -cleft, math.remainder(observation['yaw_deg']-math.degrees(heading), 360.)


def plan(config, distance, lateral, yaw, *, view=None):
    """Choose a complete feasible path to an interior point of the same box.

    The target centre is preferred. Tolerance-interior alternatives avoid
    demanding an impossible exact pose in the last centimetres. Acceptance
    tolerances and the saved mechanical target are never changed.
    """
    observation = dict(distance=distance, lateral=lateral, yaw_deg=yaw)
    base = dict(policy=POLICY, solution=False, reason='NO_REACHABLE_TERMINAL_POSE',
                v=0., w=0., visibility_checked=bool(view))
    dz = distance-config['target_distance']
    if dz <= config['distance_tolerance']:
        return base
    desired_yaws = [config['target_yaw_deg']+f*config['yaw_tolerance_deg'] for f in (0., -.65, .65)]
    desired_lats = [config['target_lateral']+f*config['lateral_tolerance'] for f in (0., -.65, .65)]
    # An already aligned straight continuation is also a valid box-interior
    # candidate, so late replanning cannot force a last-moment S turn.
    dyaw = math.remainder(yaw-config['target_yaw_deg'], 360.)
    straight_accepted = (abs(dyaw) <= config['yaw_tolerance_deg']
            and abs(lateral-config['target_lateral']) <= config['lateral_tolerance'])
    if straight_accepted:
        desired_yaws.append(yaw)
        desired_lats.append(lateral)
    best = None
    for target_yaw in desired_yaws:
        for target_lat in desired_lats:
            priority_straight = (straight_accepted and dz <= .05
                                 and target_yaw == yaw and target_lat == lateral)
            endpoint_cost = ((target_yaw-config['target_yaw_deg'])/config['yaw_tolerance_deg'])**2
            endpoint_cost += ((target_lat-config['target_lateral'])/config['lateral_tolerance'])**2
            if priority_straight:
                endpoint_cost = -1.
            # Curvature adds a nonnegative penalty. A candidate whose lower
            # bound already loses cannot win, regardless of its feasibility.
            # This preserves the exhaustive choice without projecting every
            # losing path through the camera on the ARM control thread.
            if best is not None and endpoint_cost >= best['cost']:
                continue
            gx, gy, gh = relative_goal(config, distance, lateral, yaw, target_lat, target_yaw)
            path = CubicCapture.between(gx, 0., 0., gy, gh)
            if path is None or not path.feasible(curvature=MAX_CURVATURE,
                    heading=MAX_PATH_HEADING, lateral=config['entry_max_lateral']):
                continue
            samples = path.samples(17)
            valid = True
            for x, y, heading, _ in samples:
                z, right, angle = observation_at(config, observation, x, y, heading)
                if (z < config['target_distance']-config['distance_tolerance']
                        or abs(math.remainder(angle-config['target_yaw_deg'], 360.)) > config['entry_max_yaw_deg']
                        or abs(right-config['target_lateral']) > config['entry_max_lateral']
                        or geometry.range_of(z, right) > config['entry_max_range']):
                    valid = False
                    break
                if view:
                    corners = geometry.project_corners(z, right, angle,
                        config['marker_size'], view['intrinsics'])
                    margin = geometry.fov_margin(corners, view['width'], view['height'])
                    if len(corners) != 4 or margin is None or margin < config['fov_margin']:
                        valid = False
                        break
            if not valid:
                continue
            curvature = path.at(0.)[2]
            cost = endpoint_cost
            if priority_straight:
                # In the last 5 cm, an already accepted straight continuation
                # takes priority over refitting a tiny, noise-sensitive S turn.
                cost = -1.
            else:
                cost += .002*max(abs(s[3]) for s in samples)**2
            if best is None or cost < best['cost']:
                best = dict(path=path, curvature=curvature, cost=cost,
                            target_yaw_deg=target_yaw, target_lateral=target_lat,
                            forward_m=gx, left_m=gy, heading_rad=gh)
    if best is None:
        return base
    v = min(config['max_linear'], config['linear_gain']*dz)
    if dz <= config['final_zone']:
        v = min(v, config['final_max_linear'])
    v = max(v, min(config.get('min_linear', .005), config['max_linear'], config['final_max_linear']))
    # Slow the whole path when its curvature reaches the angular limit;
    # clipping yaw alone would make the checked terminal pose unattainable.
    maximum_curvature = max(abs(s[3]) for s in best['path'].samples(17))
    if maximum_curvature:
        v = min(v, config['max_angular']/maximum_curvature)
    if v < min(config.get('min_linear', .005), config['max_linear'], config['final_max_linear'])-1e-9:
        return dict(base, reason='PATH_REQUIRES_UNCOMMISSIONED_LOW_SPEED')
    return dict(base, solution=True, reason='TERMINAL_POSE_PATH', v=v,
                w=v*best['curvature'], curvature_m_inv=best['curvature'],
                target={k: best[k] for k in ('target_yaw_deg', 'target_lateral',
                        'forward_m', 'left_m', 'heading_rad')}, cost=best['cost'])
