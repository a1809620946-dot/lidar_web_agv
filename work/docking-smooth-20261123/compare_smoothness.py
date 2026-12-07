"""Compare longitudinal speed profiles offline, without changing board code."""

import csv
import json
from pathlib import Path
from statistics import median

from simulate import Baseline, simulate
from docking_debug_debounce import DockingRun


def smoothstep(value):
    fraction = max(0., min(1., value))
    return fraction * fraction * (3. - 2. * fraction)


def profile(*, terminal_speed=.02):
    def cap(config, sample, phase, speed):
        if phase != 'approaching':
            return speed
        remaining = sample['distance'] - config['target_distance']
        near = config['final_max_linear']
        approach_limit = near + (config['max_linear'] - near) * smoothstep(
            (remaining - config['final_zone']) / .10)
        terminal_limit = terminal_speed + (near - terminal_speed) * smoothstep(
            (remaining - config['distance_tolerance']) / .02)
        limit = approach_limit if remaining > config['final_zone'] else terminal_limit
        return min(speed, limit)
    return cap


def metrics(trace):
    steps = list(zip(trace, trace[1:]))
    moving_steps = [
        abs(current['command_m_s'] - previous['command_m_s']) * 100
        for previous, current in steps
        if previous['command_m_s'] > 0. and current['command_m_s'] > 0.
    ]
    zone_crossings = [
        abs(current['command_m_s'] - previous['command_m_s']) * 100
        for previous, current in steps
        if previous['remaining_m'] > .10 >= current['remaining_m']
    ]
    stops = [previous for previous, current in steps
             if previous['command_m_s'] > 0. and current['command_m_s'] == 0.]
    return dict(
        intermediate_stop_commands=max(0, len(stops) - 1),
        largest_moving_step_cm_s=round(max(moving_steps, default=0.), 3),
        zone_crossing_step_cm_s=round(max(zone_crossings, default=0.), 3),
        final_stop_from_command_cm_s=round(stops[-1]['command_m_s'] * 100., 3) if stops else None,
    )


if __name__ == '__main__':
    variants = {
        'original_2': (Baseline, .02, None),
        'debounce_2': (DockingRun, .02, None),
        'step_3': (DockingRun, .03, None),
        'ramp_3': (DockingRun, .03, profile()),
        'ramp_3_5': (DockingRun, .035, profile()),
        'ramp_4': (DockingRun, .04, profile()),
        'ramp_3_soft_stop': (DockingRun, .03, profile(terminal_speed=.015)),
    }
    results, traces = {}, []
    for name, (controller, speed, shape) in variants.items():
        runs = []
        for stride in (1, 2):
            for start in (.64, .68, .72):
                for offset in (0., 1.5, 3., 4.5):
                    trace = []
                    result = simulate(controller, speed, 'isolated', pose_stride=stride,
                                      start_distance=start, noise_phase=offset,
                                      profile=shape, trace=trace)
                    runs.append(dict(result, **metrics(trace)))
                    if (stride, start, offset) == (1, .68, 0.):
                        traces.extend(dict(variant=name, **point) for point in trace)
        stress = {
            'slower_braking': simulate(controller, speed, 'isolated', profile=shape, stop_tau=.16),
            'min_drive_1_75': simulate(controller, speed, 'isolated', profile=shape, min_drive=.0175),
            'min_drive_2': simulate(controller, speed, 'isolated', profile=shape, min_drive=.02),
        }
        results[name] = dict(
            success=sum(run['phase'] == 'docked' for run in runs),
            median_seconds=median(run['time_s'] for run in runs),
            median_intermediate_stops=median(run['intermediate_stop_commands'] for run in runs),
            worst_moving_step_cm_s=max(run['largest_moving_step_cm_s'] for run in runs),
            worst_zone_crossing_step_cm_s=max(run['zone_crossing_step_cm_s'] for run in runs),
            median_final_stop_from_cm_s=median(run['final_stop_from_command_cm_s'] for run in runs),
            distance_mm_range=[min(run['distance_mm'] for run in runs),
                               max(run['distance_mm'] for run in runs)],
            stress=stress,
        )
    for scenario, fault_index in [('radar', 1), ('sustained_jump', 1),
                                  ('hard_yaw', 0), ('lost_marker', 3)]:
        for shape in (profile(), profile(terminal_speed=.015)):
            result = simulate(DockingRun, .03, scenario, profile=shape)
            assert result['fault_commands_cm_s'][fault_index] == 0., (scenario, result)
    directory = Path(__file__).parent
    (directory / 'smoothness-results.json').write_text(json.dumps(results, indent=2), 'utf-8')
    with (directory / 'speed-traces.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=traces[0].keys())
        writer.writeheader()
        writer.writerows(traces)
    for name, result in results.items():
        print(name, {k: v for k, v in result.items() if k != 'stress'},
              {k: (v['phase'], v['distance_mm']) for k, v in result['stress'].items()})
