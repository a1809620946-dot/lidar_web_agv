"""Compare a board log and a closed-loop simulation calibrated from that log."""

from collections import Counter
import json
from pathlib import Path
from statistics import median
import sys
from time import perf_counter

from simulate import DockingRun, TERMINAL, simulate
from board_original import DockingRun as Original
from docking_debug_debounce import DockingRun as Debounce


def sampled_replay(controller, config, points):
    run = controller(config, 0.)
    phases, commands = Counter(), []
    for event in points:
        pose, odom = event['observation'], event['odom']
        elapsed = event['elapsed'] - points[0]['elapsed']
        observation = dict(pose, stamp=int(pose['stamp_str']))
        motion = dict(vx=odom['linear_m_s'], wz=odom['angular_rad_s'], age=odom['age'])
        phase, linear, _ = run.step(observation, elapsed, motion=motion)
        phases[phase] += 1
        commands.append(linear)
        if phase in TERMINAL:
            break
    return dict(phases=dict(phases), sampled_positive_ticks=sum(v > 0 for v in commands),
                peak_command_cm_s=round(max(commands) * 100, 3),
                final_sampled_phase=phase, last_elapsed_s=round(elapsed, 3))


def disturbance(events, frame_count):
    pending = iter(events)
    current = next(pending, None)
    resume_tick, amplitude = 0, 0.

    def yaw_delta(distance, tick):
        nonlocal current, resume_tick, amplitude
        if current and distance <= current[0] and tick >= resume_tick:
            _, amplitude = current
            current = next(pending, None)
            resume_tick = tick + frame_count
        return amplitude if tick < resume_tick else 0.

    return yaw_delta


def summarize(result, trace):
    moving_steps = [abs(b['command_m_s']-a['command_m_s']) * 100
                    for a, b in zip(trace, trace[1:])
                    if a['command_m_s'] > 0 and b['command_m_s'] > 0]
    return dict(result, largest_moving_step_cm_s=round(max(moving_steps, default=0.), 4))


def main(path):
    started = perf_counter()
    record = json.loads(path.read_text('utf-8'))
    config = dict(record['config'], target_distance=record['effective_target_z'])
    points = [event for event in record['events'] if event['kind'] == 'progress']
    first = points[0]['observation']
    last_pause = max(event['elapsed'] for event in points
                     if event['terminal_pose_control'].get('quality') == 'orientation_jump_wait')
    tail = [event for event in points if event['phase'] == 'approaching'
            and event['elapsed'] > last_pause]
    closure_m_s = ((tail[0]['observation']['distance']-tail[-1]['observation']['distance'])
                   / (tail[-1]['elapsed']-tail[0]['elapsed']))
    latency = median(event['observation']['age'] for event in points)
    logged_pauses = [event for event in points
                     if event['terminal_pose_control'].get('quality') == 'orientation_jump_wait']
    jumps = []
    last_count = None
    for previous, event in zip(points, points[1:]):
        quality = event['terminal_pose_control']
        count = quality.get('quality_pauses')
        if quality.get('quality') != 'orientation_jump_wait' or count == last_count:
            continue
        last_count = count
        pose = event['observation']
        jumps.append((pose['distance'], pose['yaw_deg']-previous['observation']['yaw_deg']))
    jumps.sort(reverse=True)
    variants = {
        'original_2': (Original, config['max_linear']),
        'debounce_2': (Debounce, config['max_linear']),
        'candidate_2': (DockingRun, config['max_linear']),
        'candidate_3': (DockingRun, .03),
    }
    output = dict(
        run_id=record['run_id'], reported_seconds=record['result']['duration'],
        sampled_points=len(points), sampled_pause_points=len(logged_pauses),
        reported_pause_count=max(e['terminal_pose_control']['quality_pauses'] for e in logged_pauses),
        median_log_interval_s=round(median(b['elapsed']-a['elapsed'] for a, b in zip(points, points[1:])), 3),
        patterned_disturbances=len(jumps), median_visual_age_s=round(latency, 4),
        closure_cm_s=round(closure_m_s * 100, 4), sampled_replay={}, closed_loop={},
    )
    for name, (controller, speed) in variants.items():
        output['sampled_replay'][name] = sampled_replay(controller, dict(config, max_linear=speed), points)
        variants_results = output['closed_loop'][name] = {}
        for frame_count in (1, 3):
            trace = []
            result = simulate(
                controller, speed, 'historical', trace=trace, recorded_config=config,
                start_distance=first['distance'], pose_latency=latency,
                chassis=dict(right=first['lateral'], heading_offset_deg=first['yaw_deg'],
                             speed_response=closure_m_s/config['max_linear']),
                yaw_disturbance=disturbance(jumps, frame_count),
            )
            variants_results[f'{frame_count}_frame_disturbances'] = summarize(result, trace)
    output['stop_checks'] = {}
    for scenario, fault_index in [('radar', 1), ('sustained_jump', 1),
                                  ('hard_yaw', 0), ('lost_marker', 3)]:
        result = simulate(DockingRun, .03, scenario)
        stopped = result['fault_commands_cm_s'][fault_index] == 0.
        assert stopped, (scenario, result)
        output['stop_checks'][scenario] = stopped
    for result in output['closed_loop']['candidate_3'].values():
        assert result['phase'] == 'docked', result
        assert abs(result['distance_mm'] * .001 - config['target_distance']) <= config['distance_tolerance']
        assert result['near_max_cm_s'] <= config['final_max_linear'] * 100.
    output['wall_seconds'] = round(perf_counter() - started, 4)
    print(json.dumps(output, indent=2))


if __name__ == '__main__':
    main(Path(sys.argv[1]))
