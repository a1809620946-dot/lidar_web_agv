"""Plan 50 §10.2: differential-drive closed-loop simulator for the V2 pilot.

Why a simulator with real dynamics
---------------------------------
A test that replays the controller's own formula as the "plant" proves nothing:
the controller would be measuring itself.  This module integrates an *independent*
truth state under a parameterisable plant, then hands the controller a noisy,
delayed, biased observation:

* ``v``/``w`` follow a first-order response (``tau_v``, ``tau_w``),
* commands are delayed by ``command_delay_s``,
* a zero command decelerates at ``a_brake`` instead of snapping to zero,
* an angular deadband models a chassis that ignores tiny rate commands,
* a wheel asymmetry scales ``w`` (or adds a fixed yaw drift),
* pose and odometry are observed with noise and an optional fixed bias,
* both observation streams have their own stamps, so the "5 distinct stamps"
  windows can be exercised honestly.

No ROS import, no sleeping: the caller drives it at a fixed ``dt`` so results are
deterministic for a fixed seed.
"""

import math
import random

from simple_follower_ros2.ordinary_arrival import MotionSample


class DifferentialPlant:
    """Independent truth model; the controller never sees its state directly."""

    def __init__(self, *, tau_v=0.25, tau_w=0.18, a_brake=0.30,
                 command_delay_s=0.08, w_deadband=0.0,
                 w_deadband_positive=None, w_deadband_negative=None,
                 w_scale=1.0, yaw_drift_rate=0.0, seed=7,
                 pose_noise_xy=0.002, pose_noise_yaw=0.002,
                 odom_noise_v=0.002, odom_noise_w=0.002,
                 pose_bias_xy=(0.0, 0.0), pose_bias_yaw=0.0):
        self.tau_v = float(tau_v)
        self.tau_w = float(tau_w)
        self.a_brake = float(a_brake)
        self.command_delay_s = max(0.0, float(command_delay_s))
        self.w_deadband = max(0.0, float(w_deadband))
        self.w_deadband_positive = (
            None if w_deadband_positive is None
            else max(0.0, float(w_deadband_positive)))
        self.w_deadband_negative = (
            None if w_deadband_negative is None
            else max(0.0, float(w_deadband_negative)))
        self.w_scale = float(w_scale)
        self.yaw_drift_rate = float(yaw_drift_rate)
        self.pose_noise_xy = float(pose_noise_xy)
        self.pose_noise_yaw = float(pose_noise_yaw)
        self.odom_noise_v = abs(float(odom_noise_v))
        self.odom_noise_w = abs(float(odom_noise_w))
        self.pose_bias_xy = (float(pose_bias_xy[0]), float(pose_bias_xy[1]))
        self.pose_bias_yaw = float(pose_bias_yaw)
        self._random = random.Random(seed)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self._queue = []
        self._applied = (0.0, 0.0)
        self._steps = 0
        #: Extra measured yaw once the vehicle has "stopped" (caster drag).
        self.caster_bias_rad = 0.0

    def place(self, x, y, yaw):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        self.v = 0.0
        self.w = 0.0
        self._queue.clear()
        self._applied = (0.0, 0.0)

    def command(self, now, linear, angular):
        self._queue.append((now + self.command_delay_s, float(linear),
                            float(angular)))

    def step(self, dt):
        now = self._steps * dt
        while self._queue and self._queue[0][0] <= now + 1e-9:
            _at, linear, angular = self._queue.pop(0)
            self._applied = (linear, angular)
        target_v, target_w = self._applied
        directional_deadband = (self.w_deadband_positive if target_w >= 0.0
                                else self.w_deadband_negative)
        deadband = (self.w_deadband if directional_deadband is None
                    else directional_deadband)
        if abs(target_w) < deadband:
            target_w = 0.0
        target_w *= self.w_scale
        # Body response.
        if target_v <= 0.0 and self.v > 0.0:
            self.v = max(0.0, self.v - self.a_brake * dt)
        else:
            alpha = dt / max(self.tau_v, 1e-6)
            alpha = min(1.0, alpha)
            self.v += (target_v - self.v) * alpha
        alpha = min(1.0, dt / max(self.tau_w, 1e-6))
        self.w += (target_w - self.w) * alpha
        # Integrate the unicycle.
        yaw_rate = self.w + self.yaw_drift_rate
        self.yaw = math.atan2(
            math.sin(self.yaw + yaw_rate * dt),
            math.cos(self.yaw + yaw_rate * dt))
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self._steps += 1
        return self.v, self.w

    # -- observations ---------------------------------------------------
    def truth(self):
        return {
            'x': self.x, 'y': self.y, 'yaw': self.yaw,
            'v': self.v, 'w': self.w,
        }

    def observed_pose(self):
        """``(x, y, yaw)`` as the localiser would report it, bias included."""

        return (
            self.x + self.pose_bias_xy[0]
            + self._random.gauss(0.0, self.pose_noise_xy),
            self.y + self.pose_bias_xy[1]
            + self._random.gauss(0.0, self.pose_noise_xy),
            math.atan2(
                math.sin(self.yaw + self.pose_bias_yaw
                         + self.caster_bias_rad
                         + self._random.gauss(0.0, self.pose_noise_yaw)),
                math.cos(self.yaw + self.pose_bias_yaw
                         + self.caster_bias_rad
                         + self._random.gauss(0.0, self.pose_noise_yaw))),
        )

    def motion_sample(self, now, stamp):
        vx = self.v + self._random.gauss(0.0, self.odom_noise_v)
        wz = self.w + self._random.gauss(0.0, self.odom_noise_w)
        return MotionSample(vx=vx, vy=0.0, wz=wz,
                            source_stamp=float(stamp),
                            received_mono=float(now))


class _Pose:
    """Minimal pose object: the pilot reads ``x``/``y``/``yaw`` only."""

    __slots__ = ('x', 'y', 'yaw')

    def __init__(self, x, y, yaw):
        self.x = x
        self.y = y
        self.yaw = yaw


def _per_axis_errors(truth, goal, unit):
    """``e_long``/``e_lat`` in the ArrivalJudge (target-pose) convention."""

    ux, uy = unit
    nx, ny = -uy, ux
    dx, dy = goal[0] - truth['x'], goal[1] - truth['y']
    return dx * ux + dy * uy, dx * nx + dy * ny


def run_case(pilot, plant, *, dt=0.05, max_seconds=90.0, pose_rate=0.05,
             odom_rate=0.02, goal_truth=None, command_callback=None,
             stop_condition=None):
    """Step the pilot against the plant until it stops being active.

    Returns a dict with the truth-vs-observation result, the command history and
    summary numbers used by the acceptance tables.  ``command_callback`` may
    veto/scale the command (used for fault injection).
    """

    pilot.note_pose(_Pose(*plant.observed_pose()))
    steps = int(max_seconds / dt)
    now = 0.0
    pose_stamp = 0.0
    odom_stamp = 0.0
    history = []
    output = None
    last_linear = 0.0
    last_angular = 0.0
    for step in range(steps):
        now = step * dt
        if step % max(1, int(round(pose_rate / dt))) == 0:
            pose_stamp = now
        if step % max(1, int(round(odom_rate / dt))) == 0:
            odom_stamp = now
        if output is None or output.state.value not in (
                'SUCCEEDED', 'FAILED', 'CANCELED'):
            observed = plant.observed_pose()
            motion = plant.motion_sample(now, odom_stamp)
            output = pilot.update(_Pose(*observed), now, pose_stamp,
                                  motion=motion)
            linear, angular = output.linear, output.angular
            if command_callback is not None:
                linear, angular = command_callback(step, now, linear, angular,
                                                   output)
            plant.command(now, linear, angular)
            last_linear, last_angular = linear, angular
            history.append({
                't': round(now, 4),
                'phase': pilot.snapshot().get('arrival_phase'),
                'index': output.point_index,
                'v_cmd': round(linear, 6),
                'w_cmd': round(angular, 6),
                'truth_x': round(plant.x, 6),
                'truth_y': round(plant.y, 6),
                'truth_yaw': round(plant.yaw, 6),
                'truth_v': round(plant.v, 6),
                'phase_state': output.state.value,
            })
        plant.step(dt)
        if output is not None and output.state.value in (
                'SUCCEEDED', 'FAILED', 'CANCELED'):
            break
        if stop_condition is not None and stop_condition(plant, now):
            break
    truth = plant.truth()
    result = {
        'state': None if output is None else output.state.value,
        'reason': None if output is None else output.reason,
        'message': None if output is None else output.message,
        'truth': truth,
        'last_command': [last_linear, last_angular],
        'duration_s': round(now, 3),
        'steps': step + 1,
        'history': history,
    }
    if goal_truth is not None:
        unit = goal_truth[3] if len(goal_truth) > 3 else (
            math.cos(goal_truth[2]), math.sin(goal_truth[2]))
        e_long, e_lat = _per_axis_errors(truth, goal_truth[:2], unit)
        e_yaw = math.atan2(math.sin(goal_truth[2] - truth['yaw']),
                           math.cos(goal_truth[2] - truth['yaw']))
        result.update({
            'e_long': e_long, 'e_lat': e_lat, 'e_yaw': e_yaw,
            'e_yaw_deg': math.degrees(e_yaw),
            'position_ok': abs(e_long) <= 0.05 and abs(e_lat) <= 0.05,
            'yaw_ok': abs(e_yaw) <= math.radians(3.0),
            'still': abs(truth['v']) <= 0.01 and abs(truth['w']) <= 0.01,
        })
        result['arrival_ok'] = bool(result['position_ok'] and result['yaw_ok']
                                    and result['still'])
    return result


def summary_row(name, result, *, seed=None, mirrored=False):
    """One row of the acceptance table (CSV/JSON friendly)."""

    return {
        'case': name,
        'seed': seed,
        'mirrored': bool(mirrored),
        'state': result.get('state'),
        'reason': result.get('reason'),
        'duration_s': result.get('duration_s'),
        'e_long_m': None if result.get('e_long') is None
        else round(result['e_long'], 5),
        'e_lat_m': None if result.get('e_lat') is None
        else round(result['e_lat'], 5),
        'e_yaw_deg': None if result.get('e_yaw_deg') is None
        else round(result['e_yaw_deg'], 4),
        'position_ok': result.get('position_ok'),
        'yaw_ok': result.get('yaw_ok'),
        'still': result.get('still'),
        'arrival_ok': result.get('arrival_ok'),
    }
