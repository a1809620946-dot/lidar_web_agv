"""Offline closed-loop A/B: python work/docking-smooth-20261123/simulate.py."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]
                      / 'board' / 'simple_follower_ros2'))

from simple_follower_ros2.docking_debug import DEFAULTS, DockingRun
from docking_debug_baseline import DockingRun as Baseline


DT = .05
POSE_LATENCY = .035
WORKING_CONFIG = dict(
    DEFAULTS, marker_size=.06, target_distance=.120, distance_tolerance=.005,
    max_linear=.020, final_max_linear=.020, min_linear=.020, final_zone=.10,
    front_stop_distance=.15, max_duration=90.,
)
TERMINAL = {'docked', 'lost', 'stalled', 'too_close', 'alignment_required',
            'outside_entry', 'timeout'}


@dataclass
class Chassis:
    forward: float = .680
    right: float = .004
    heading: float = 0.
    vx: float = 0.
    wz: float = 0.
    min_drive: float = 0.
    stop_tau: float = .055
    speed_response: float = .725
    heading_offset_deg: float = 1.1

    def pose(self):
        forward = self.forward * math.cos(self.heading) - self.right * math.sin(self.heading)
        right = self.forward * math.sin(self.heading) + self.right * math.cos(self.heading)
        return forward, right, self.heading_offset_deg + math.degrees(self.heading)

    def advance(self, linear, angular):
        # Scale the responding speed to match 1.45 cm/s at a 2 cm/s command.
        # The time constants are simulation assumptions.
        responds = linear > 0. and linear >= self.min_drive
        tau = .14 if responds else self.stop_tau
        target = linear * self.speed_response if responds else 0.
        self.vx += (target - self.vx) * (1. - math.exp(-DT / tau))
        self.wz += (angular - self.wz) * (1. - math.exp(-DT / tau))
        self.heading += self.wz * DT
        self.forward -= self.vx * math.cos(self.heading) * DT
        self.right += self.vx * math.sin(self.heading) * DT


def simulate(controller, speed, scenario, *, pose_stride=1,
             start_distance=.680, noise_phase=0., profile=None, trace=None,
             min_drive=0., stop_tau=.055, recorded_config=None, chassis=None,
             pose_latency=POSE_LATENCY, yaw_disturbance=None):
    config = dict(recorded_config or WORKING_CONFIG, max_linear=speed)
    run = controller(config, 0.)
    car = Chassis(forward=start_distance, min_drive=min_drive, stop_tau=stop_tau,
                  **(chassis or {}))
    last_frame = None
    wait_ticks = pauses = holds = 0
    previous_quality = None
    near_speed = 0.
    fault_commands = []
    fault_tick = 60
    for tick in range(2000):
        now = tick * DT
        z, x, yaw = car.pose()
        yaw += .4 * math.sin(tick * .65 + noise_phase) + .2 * math.cos(tick * 1.17)
        if yaw_disturbance is not None:
            yaw += yaw_disturbance(z, tick)
        # All variants get the same time-indexed perturbations. These
        # isolated outliers are injected only at medium or long distance.
        if (scenario == 'isolated' and 22 <= tick <= 572 and z > .35
                and (tick - 22) % 22 == 0):
            yaw += 4.3 * (-1 if tick % 44 == 0 else 1)
        if scenario == 'sustained_jump' and tick >= fault_tick:
            yaw += 4.3
        if scenario == 'hard_yaw' and tick == fault_tick:
            yaw += 35.
        if scenario == 'radar' and tick == fault_tick:
            yaw += 4.3
        drop_frame = scenario == 'lost_marker' and tick > fault_tick
        if tick % pose_stride == 0 and not drop_frame:
            last_frame = dict(
                stamp=tick, distance=z + car.vx * pose_latency
                + .0007 * math.sin(tick * .79 + noise_phase),
                lateral=x + .0004 * math.cos(tick * .57),
                yaw_deg=yaw, age=pose_latency,
            )
            if scenario == 'lost_marker' and tick == fault_tick:
                last_frame['yaw_deg'] += 4.3
        sample = dict(last_frame, age=pose_latency + (tick-last_frame['stamp']) * DT)
        radar_range = .14 if scenario == 'radar' and tick > fault_tick else .8
        phase, linear, angular = run.step(
            sample, now, ready=radar_range > config['front_stop_distance'],
            motion=dict(vx=car.vx, wz=car.wz, age=.01),
        )
        quality = run.control.get('quality')
        if profile is not None:
            linear = profile(config, sample, phase, linear)
        if trace is not None:
            trace.append(dict(time_s=now, remaining_m=z-config['target_distance'],
                              command_m_s=linear, model_speed_m_s=car.vx, phase=phase))
        if phase == 'waiting' and quality == 'orientation_jump_wait':
            wait_ticks += 1
            pauses += previous_quality != quality
        if phase == 'approaching' and quality == 'orientation_jump_hold':
            holds += previous_quality != quality
        previous_quality = quality
        if fault_tick <= tick <= fault_tick + 8:
            fault_commands.append(round(linear * 100., 2))
        if sample['distance'] - config['target_distance'] <= config['final_zone']:
            near_speed = max(near_speed, linear)
        if phase in TERMINAL:
            return dict(
                phase=phase, time_s=round(now, 2), pauses=pauses, holds=holds,
                pause_s=round(wait_ticks * DT, 2),
                distance_mm=round(z * 1000., 2), lateral_mm=round(x * 1000., 2),
                yaw_deg=round(car.pose()[2], 2), near_max_cm_s=round(near_speed * 100., 2),
                fault_commands_cm_s=fault_commands,
            )
        car.advance(linear, angular)
    raise AssertionError('Run did not finish')


if __name__ == '__main__':
    variants = {
        'baseline_2': (Baseline, .02), 'candidate_2': (DockingRun, .02),
        'candidate_2_5': (DockingRun, .025), 'candidate_3': (DockingRun, .03),
    }
    results = {
        scenario: {name: simulate(*variant, noise, pose_stride=stride)
                   for name, variant in variants.items()}
        for scenario, noise, stride in [('clean', 'clean', 1),
                                        ('isolated', 'isolated', 1),
                                        ('isolated_10hz', 'isolated', 2)]
    }
    for scenario in ('sustained_jump', 'lost_marker', 'radar', 'hard_yaw'):
        results[scenario] = simulate(DockingRun, .025, scenario)
    sweep = {}
    for name, variant in variants.items():
        runs = [
            dict(start_m=start, pose_hz=round(1 / (stride * DT)), noise_phase=offset,
                 **simulate(*variant, 'isolated', pose_stride=stride,
                            start_distance=start, noise_phase=offset))
            for stride in (1, 2)
            for start in (.64, .68, .72)
            for offset in (0., 1.5, 3., 4.5)
        ]
        sweep[name] = dict(
            successes=sum(run['phase'] == 'docked' for run in runs),
            attempts=len(runs),
            runs=runs,
        )
    results['sweep'] = sweep
    for scenario in ('clean', 'isolated', 'isolated_10hz'):
        for name, result in results[scenario].items():
            if name != 'candidate_3':
                assert result['phase'] == 'docked', (scenario, name, result)
            assert result['near_max_cm_s'] <= 2.
            if result['phase'] == 'docked':
                assert abs(result['distance_mm'] - 120.) <= 5.
    assert results['isolated']['candidate_2']['pauses'] < results['isolated']['baseline_2']['pauses']
    assert results['sustained_jump']['fault_commands_cm_s'][1] == 0.
    assert results['lost_marker']['phase'] == results['radar']['phase'] == 'lost'
    assert results['radar']['fault_commands_cm_s'][1] == 0.
    assert results['hard_yaw']['fault_commands_cm_s'][0] == 0.
    print(json.dumps(results, indent=2))
