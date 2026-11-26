"""Early proportional forward servo, restored as an isolated strategy.

Provenance (2026-11-16 limited rollback of fine docking):

* source file
  ``lidar_web/docs/2026-11-14/110_evidence/before-nov13/docking_debug.py``,
  the backup taken on 2026-11-13 before the first new-strategy deployment;
* SHA256 ``acaaecce6e1d9f4d253271759c23c9034efdd094cb16f6b7230d658bd16cfc30``;
* manifest ``impl-c6dc1d1941707102``, ``built_at=2026-11-12T17:28:29+08:00``.

Only the forward ``approach`` function is restored, verbatim.  That backup also
held the visual retreat controller and the old sampled shadow trajectory
planner; neither is copied here, and the sampler is never started.

What this strategy is:

* forward speed is proportional to the optical range error with the near-end
  speed cap and the commissioned minimum speed;
* turn rate is the lateral proportional servo;
* the tag yaw is *not* a controlled degree of freedom: it stays an admission
  and final-acceptance gate, so a run can still end in
  ``alignment_required`` even when the range band is reached.

What this strategy is not: it does not search for a terminal-pose path, it has
no curvature bound, no retry budget and no stop-and-revalidate window.  Its
phase vocabulary is the pre-2026-11-13 one and is kept unsimplified so historic
runs and records stay comparable.

Every gain, tolerance, speed and hold time still comes from the current saved
configuration; nothing here introduces a new tunable.
"""

import math

from simple_follower_ros2 import docking_geometry as geometry


#: Strategy identity fixed at run creation; never switched during a run.
POLICY = 'legacy_lateral_servo_20261112'


def _wrap_deg(value):
    return (value + 180.) % 360. - 180.


def approach(config, distance, lateral, yaw, *, require_entry_yaw=True):
    """Return (phase, forward m/s, turn rad/s); never rotate at standstill.

    This is the schema-1 lateral servo with configurable admission, a near-end
    speed cap and the real 1 m range limit.  Yaw remains an acceptance gate,
    not a controlled degree of freedom: the centred/parallel controller is the
    candidate-trajectory module, which runs in shadow mode until approved
    (plan 5.3, D3).
    """

    if (not all(math.isfinite(v) for v in (distance, lateral, yaw))
            or distance <= 0):
        return 'invalid', 0., 0.
    dz = distance - config['target_distance']
    dx = lateral - config['target_lateral']
    dyaw = _wrap_deg(yaw - config['target_yaw_deg'])
    if dz < -config['distance_tolerance']:
        return 'too_close', 0., 0.
    if (abs(dz) <= config['distance_tolerance']
            and abs(dx) <= config['lateral_tolerance']
            and abs(dyaw) <= config['yaw_tolerance_deg']):
        return 'settling', 0., 0.
    if dz <= config['distance_tolerance']:
        return 'alignment_required', 0., 0.
    if (abs(dx) > config['entry_max_lateral']
            or (require_entry_yaw and abs(dyaw) > config['entry_max_yaw_deg'])
            or geometry.range_of(distance, lateral)
            > config['entry_max_range']):
        return 'outside_entry', 0., 0.
    v = min(config['max_linear'], config['linear_gain'] * dz)
    if dz <= config['final_zone']:
        v = min(v, config['final_max_linear'])
    # The lowest responding command is commissioned explicitly, never raised
    # automatically in response to a stall (which may be mechanical contact).
    v = max(v, min(config.get('min_linear', .005), config['max_linear'],
                   config['final_max_linear']))
    w = max(-config['max_angular'],
            min(config['max_angular'], -config['angular_gain'] * dx))
    return 'approaching', v, w
