import json
import math
import sqlite3
from pathlib import Path
from types import SimpleNamespace

from simple_follower_ros2 import docking_debug, docking_runtime
from simple_follower_ros2 import implementation_id


with sqlite3.connect('file:/home/wheeltec/s100_data/state.db?mode=ro', uri=True) as db:
    row = db.execute("select dock_snapshot_json from missions where id=?",
                     ('mission-cea6611ebfb14062',)).fetchone()
profile = json.loads(row[0])['profile']
params = profile['params']
target = profile['target_z']
runtime = SimpleNamespace(
    _settings_view=lambda: {'config': params},
    _calibration_view=lambda: profile['calibration'],
    _mission={'target_z': target, 'calibration_valid': False},
    intrinsics=lambda: None,
    camera={},
)
info = docking_runtime.DockingRuntime.geometry_info(runtime)
pose = dict(distance=.60, lateral=params['target_lateral'],
            yaw_deg=params['target_yaw_deg'], age=.02, stamp=1)
entry = docking_debug.evaluate_docking_entry(params, pose, geometry_info=info)
assert entry['can_start'], entry
assert any(w['code'] == 'MISSION_NEAR_DIRECT_DISTANCE' for w in entry['warnings'])
obstacle = docking_debug.evaluate_docking_entry(
    params, pose, {'blockers': [{'code': 'OBSTACLE'}]}, info)
assert not obstacle['can_start'] and obstacle['code'] == 'OBSTACLE'
manual = docking_debug.evaluate_docking_entry(
    params, pose, geometry_info={**info, 'frozen_direct_distance': False})
assert manual['code'] == 'TARGET_NEAR_UNVALIDATED', manual
assert docking_debug.manual_near_entry(manual)['can_start']

ramp = docking_debug.DockingRun({**params, 'max_linear': .03}, 0.)
far = ramp.step({**pose, 'distance': target + params['final_zone'] + .12}, 0.)
mid = ramp.step({**pose, 'stamp': 2, 'distance': target + params['final_zone'] + .05}, .05)
near = ramp.step({**pose, 'stamp': 3, 'distance': target + params['final_zone'] - .01}, .10)
assert all(v[0] == 'approaching' for v in (far, mid, near))
assert all(math.isclose(v[1], desired, abs_tol=1e-9)
           for v, desired in zip((far, mid, near), (.03, .025, .02)))
assert ramp.step(pose, .15, ready=False)[1:] == (0., 0.)
impl = implementation_id.compute_implementation_id()
assert impl == implementation_id.load_declared()['implementation_id']
print(json.dumps({'implementation': impl, 'profile': [profile['id'], profile['revision']],
                  'target_m': target, 'near_mission': entry['code'],
                  'radar_gate': obstacle['code'], 'manual_gate': manual['code'],
                  'ramp_cm_s': [round(v[1] * 100., 2) for v in (far, mid, near)],
                  'module': str(Path(docking_debug.__file__).resolve())}))
