"""Plan 112 regression for the stop-and-revalidate search anchor.

The expanded search must be built from the first fresh marker frame observed
while stationary. A frame captured while the chassis is still moving can keep
the bounded zero-speed window alive, but must never become the search input.
These tests use a deterministic planner/search seam and do not publish motion.
"""

import pytest

from simple_follower_ros2 import docking_debug
from simple_follower_ros2 import docking_pose_control as planner


CONFIG = {
    'target_distance': 0.377, 'target_lateral': 0.0036,
    'target_yaw_deg': 6.5, 'distance_tolerance': 0.005,
    'lateral_tolerance': 0.02, 'yaw_tolerance_deg': 5.0,
    'lost_timeout': 0.3, 'abort_timeout': 5.0, 'max_duration': 45.0,
    'max_angular': 0.15, 'entry_max_range': 1.0,
}

#: Production now runs the restored early servo (plan 2026-11-16).  These
#: stop-and-revalidate regressions belong to the cubic candidate, so they pin it
#: explicitly and keep it covered as the source of the undo candidate.
CUBIC_STRATEGY = 'terminal_pose_cubic_v1'


def cubic_run(config, now, run_id=''):
    return docking_debug.DockingRun(config, now, run_id=run_id,
                                    strategy=CUBIC_STRATEGY)


def sample(stamp, distance=0.84):
    return {'stamp': stamp, 'age': 0.02, 'distance': distance,
            'lateral': -0.005, 'yaw_deg': -2.25}


MOVING = {'vx': 0.01, 'wz': 0.0, 'age': 0.0}
STILL = {'vx': 0.0, 'wz': 0.0, 'age': 0.0}


def install_failed_planner(monkeypatch):
    def failed_approach(_config, _distance, _lateral, _yaw, *,
                        view=None, detail=None, previous=None,
                        endpoint=None, search_budget=None):
        detail.update(solution=False, reason=planner.REASON_SEARCH_NOT_FOUND,
                      detail='test planning failure')
        return 'alignment_required', 0.0, 0.0

    monkeypatch.setattr(docking_debug, 'approach', failed_approach)


class NeverDoneSearch:
    anchors = []

    def __init__(self, _config, observation, *, view=None, previous=None,
                 limits=None):
        self.observation = dict(observation)
        self.done = False
        self.anchors.append(self.observation)

    def advance(self, _budget):
        return None

    def stats(self):
        return {
            'layer': 'coarse', 'candidates_checked': 1,
            'candidate_cap': 4600, 'elapsed_s': 0.001,
            'total_limit_s': 0.15, 'budget_exhausted': False,
            'done': False, 'stop_reason': '', 'hits': 0,
            'rejection': {},
        }


def test_search_is_anchored_on_first_fresh_stopped_frame(monkeypatch):
    install_failed_planner(monkeypatch)
    NeverDoneSearch.anchors = []
    monkeypatch.setattr(docking_debug.docking_pose_control,
                        'ExpandedSearch', NeverDoneSearch)
    run = cubic_run(CONFIG, 0.0)

    phase, v, w = run.step(sample(1, distance=0.90), 0.0,
                            motion=MOVING)
    assert phase == 'waiting'
    assert (v, w) == (0.0, 0.0)
    assert NeverDoneSearch.anchors == []
    assert run._revalidate['start'] == pytest.approx(0.0)

    phase, v, w = run.step(sample(2, distance=0.80), 0.05,
                            motion=STILL)
    assert phase == 'waiting'
    assert (v, w) == (0.0, 0.0)
    assert NeverDoneSearch.anchors == [{
        'distance': 0.80, 'lateral': -0.005, 'yaw_deg': -2.25}]
    assert run._revalidate['search_anchor_stamp'] == 2
    assert run._revalidate['start'] == pytest.approx(0.0)


def test_stale_marker_does_not_create_search_or_move(monkeypatch):
    install_failed_planner(monkeypatch)
    NeverDoneSearch.anchors = []
    monkeypatch.setattr(docking_debug.docking_pose_control,
                        'ExpandedSearch', NeverDoneSearch)
    run = cubic_run(CONFIG, 0.0)

    run.step(sample(1), 0.0, motion=MOVING)
    phase, v, w = run.step(sample(1, distance=0.78), 0.05,
                            motion=STILL)
    assert phase == 'waiting'
    assert (v, w) == (0.0, 0.0)
    assert NeverDoneSearch.anchors == []
    assert run._expanded_search is None


def test_missing_odometry_and_window_timeout_never_create_search(monkeypatch):
    install_failed_planner(monkeypatch)
    NeverDoneSearch.anchors = []
    monkeypatch.setattr(docking_debug.docking_pose_control,
                        'ExpandedSearch', NeverDoneSearch)
    run = cubic_run(CONFIG, 0.0)

    phase, v, w = run.step(sample(1), 0.0, motion=None)
    assert phase == 'alignment_required'
    assert (v, w) == (0.0, 0.0)
    assert run._revalidate is None

    run = cubic_run(CONFIG, 0.0)
    run.step(sample(1), 0.0, motion=MOVING)
    phase, v, w = run.step(sample(2), 2.01, motion=MOVING)
    assert phase == 'alignment_required'
    assert (v, w) == (0.0, 0.0)
    assert run._expanded_search is None
    assert NeverDoneSearch.anchors == []
