import json

from simple_follower_ros2 import implementation_id
from simple_follower_ros2.conveyor_control import WorkPermit
from simple_follower_ros2.conveyor_manual import manual_payload, parse_manual_payload

now = [10.]
permit = WorkPermit(clock=lambda: now[0])
for direction in ('forward', 'backward'):
    assert parse_manual_payload(manual_payload(direction, 60)) == (direction, 60.)
assert not permit.grant_manual('check', 60.1)
assert permit.grant_manual('check', 60)
now[0] = 69.99
assert permit.check('check')[0]
now[0] = 70.
assert not permit.check('check')[0]
assert implementation_id.compute_implementation_id() == implementation_id.load_declared()['implementation_id']
print(json.dumps({'manual_max_seconds': 60, 'expires': True,
                  'implementation': implementation_id.compute_implementation_id()}))
