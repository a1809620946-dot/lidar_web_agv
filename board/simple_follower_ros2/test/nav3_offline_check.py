"""Offline closed-loop check for the S2 (navigation_v3) controller.

No ROS, no vehicle: a kinematic unicycle plant is driven by the same controller
``station_demo._spin_route`` will call.  The point is not to prove the vehicle
is stable (it cannot); it is to make the numbers in the S2 record reproducible
on a laptop or on the board's Python, and to fail loudly when the stop
contract, the limits or the corridor invariant regress.

    python3 test/nav3_offline_check.py [--json out.json]

Exit code 0 = every scenario passed its invariants.
"""

import argparse
import json
import math
import os
import sys

# Runnable from the package root without an installed overlay, like the other
# standalone probes in this directory.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from simple_follower_ros2.navigation_pilot import NavigationPilotV3, V3Limits
from simple_follower_ros2.waypoint_pilot import (
    PilotState,
    Pose2D,
    Waypoint,
)

DT = 0.05
LIMITS = V3Limits()


def run(points, start, limit=9000, kick=None):
    pilot = NavigationPilotV3(points)
    pose = Pose2D(*start)
    stamps = 0
    max_cross = 0.0
    max_linear = 0.0
    max_angular = 0.0
    violations = []
    previous = None
    output = None
    for step in range(limit):
        now = step * DT
        stamps += 1
        geometry = pilot.planned_errors(pose)
        output = pilot.update(pose, now, stamps)
        cross = geometry.get('cross')
        if cross is not None:
            max_cross = max(max_cross, abs(cross))
        if not (math.isfinite(output.linear) and math.isfinite(output.angular)):
            violations.append(f'非有限输出 step={step}')
        if abs(output.linear) > LIMITS.max_linear_m_s + 1e-9:
            violations.append(f'线速度超限 step={step}')
        if abs(output.angular) > LIMITS.max_angular_rad_s + 1e-9:
            violations.append(f'角速度超限 step={step}')
        if previous is not None:
            if output.linear != 0.0 and previous.linear != 0.0:
                if abs(output.linear - previous.linear) > (
                        LIMITS.max_linear_accel_m_s2 * DT + 1e-9):
                    violations.append(f'线加速度超限 step={step}')
            if output.angular != 0.0 and previous.angular != 0.0:
                if abs(output.angular - previous.angular) > (
                        LIMITS.max_angular_accel_rad_s2 * DT + 1e-9):
                    violations.append(f'角加速度超限 step={step}')
        max_linear = max(max_linear, abs(output.linear))
        max_angular = max(max_angular, abs(output.angular))
        previous = output
        if abs(output.linear) > 1e-12 or abs(output.angular) > 1e-12:
            pose = Pose2D(
                pose.x + output.linear * math.cos(pose.yaw) * DT,
                pose.y + output.linear * math.sin(pose.yaw) * DT,
                pose.yaw + output.angular * DT)
        if kick is not None and step == kick[0]:
            pose = Pose2D(pose.x + kick[1], pose.y + kick[2],
                          pose.yaw + kick[3])
        if output.state in (PilotState.SUCCEEDED, PilotState.FAILED):
            break
    final = points[-1]
    e_long = None
    e_lat = None
    if pilot._start_point is not None and pilot._unit is not None:
        dx, dy = final.x - pose.x, final.y - pose.y
        e_long = dx * pilot._unit[0] + dy * pilot._unit[1]
        e_lat = dx * -pilot._unit[1] + dy * pilot._unit[0]
    return {
        'state': output.state.value,
        'reason': output.reason,
        'duration_s': round(step * DT, 2),
        'final_pose': {'x': round(pose.x, 4), 'y': round(pose.y, 4),
                       'yaw_deg': round(math.degrees(pose.yaw), 2)},
        'final_long_error_m': (None if e_long is None else round(e_long, 4)),
        'final_lat_error_m': (None if e_lat is None else round(e_lat, 4)),
        'max_cross_m': round(max_cross, 4),
        'max_linear_m_s': round(max_linear, 4),
        'max_angular_rad_s': round(max_angular, 4),
        'violations': violations[:5],
    }


def scenario_straight():
    return run([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0)], (0.0, 0.0, 0.0))


def scenario_corner():
    return run([Waypoint(0.0, 0.0), Waypoint(2.0, 0.0),
                Waypoint(2.0, 2.0)], (0.0, 0.0, 0.0))


def scenario_kick():
    return run([Waypoint(0.0, 0.0), Waypoint(3.0, 0.0)], (0.0, 0.0, 0.0),
               kick=(200, 0.0, 0.03, 0.0))


def scenario_yaw():
    return run([Waypoint(0.0, 0.0),
                Waypoint(1.0, 0.0, math.radians(90.0))], (0.0, 0.0, 0.0))


SCENARIOS = (
    ('straight', scenario_straight),
    ('corner', scenario_corner),
    ('lateral_kick_3cm', scenario_kick),
    ('final_yaw_90deg', scenario_yaw),
)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--json', default=None)
    args = parser.parse_args(argv)
    results = {}
    ok = True
    print(f'{"scenario":<18}{"result":<10}{"time_s":>8}{"cross_max":>10}'
          f'{"e_long":>9}{"e_lat":>9}  note')
    for name, runner in SCENARIOS:
        result = runner()
        results[name] = result
        note = result['reason'] or ''
        if result['violations']:
            note = '; '.join(result['violations'])
        passed = (result['state'] == PilotState.SUCCEEDED.value
                  and not result['violations']
                  and abs(result['final_lat_error_m'] or 0.0) <= 0.05
                  and abs(result['final_long_error_m'] or 0.0) <= 0.05)
        ok = ok and passed
        print(f'{name:<18}{"PASS" if passed else "FAIL":<10}'
              f'{result["duration_s"]:>7.2f}{result["max_cross_m"]:>9.4f}'
              f'{str(result["final_long_error_m"]):>10}'
              f'{str(result["final_lat_error_m"]):>10}  {note}')
    payload = {'dt_s': DT, 'scenarios': results,
               'all_passed': ok,
               'note': ('kinematic plant only; this is not a vehicle stability '
                        'or accuracy claim')}
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as handle:
            json.dump(payload, handle, ensure_ascii=False, indent=2)
            handle.write('\n')
        print(f'JSON: {args.json}')
    print('ALL PASS' if ok else 'FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
