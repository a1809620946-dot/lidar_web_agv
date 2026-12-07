"""Plan 112 S0/S2/S3 regression: field cases from the plan-110 evidence.

The three terminal observations are the *saved* last frames of the three
plan-110 failures (run ids ``9d02b8853fc7``, ``8ff635c3bb2f``,
``06201429e516``) with their frozen docking configuration and the post-hoc
read camera intrinsics (explicitly not the historical per-frame CameraInfo).
They are fixed, desensitized regression samples: raw logs/images stay in the
external evidence directory.

What is asserted, and what is not:

* the pre-112 nine-candidate search reproduces the field refusal (the defect is
  demonstrably in the candidate coverage, not in the observation);
* the bounded acceptance-box expansion finds endpoints that pass the *full*
  17-point envelope/FOV check and reports how many candidates it inspected;
* an independent brute-force grid (written here, not calling the planner
  search) reproduces the plan-110 candidate counts, so the planner cannot
  "prove itself";
* refusals are explicit and always zero speed, never an unconditional
  "physically unreachable";
* the resumable stop-and-revalidate search (plan 112 S3) restores motion only
  after a full confirmation on the current observation, needs valid fresh
  stationary odometry, and is bounded in time/windows.

These are offline geometry checks. They do not prove any vehicle can execute
the path, and margin figures are reported rather than turned into a motion
permission (plan 111 section 3.3: the noise margin was never measured).
"""
import math

import pytest

from simple_follower_ros2 import docking_geometry as geometry
from simple_follower_ros2 import docking_pose_control as planner
from simple_follower_ros2.cubic_capture import CubicCapture
from simple_follower_ros2.docking_debug import (
    DockingRun,
    REVALIDATE_BUDGET_SECONDS,
    REVALIDATE_MAX_WINDOWS,
)

#: Production now runs the restored early servo (plan 2026-11-16).  The
#: stop-and-revalidate search belongs to the cubic candidate, so these
#: regressions pin that strategy explicitly and keep it covered as the source
#: of the undo candidate.
CUBIC_STRATEGY = 'terminal_pose_cubic_v1'


def cubic_run(config, now, run_id=''):
    return DockingRun(config, now, run_id=run_id, strategy=CUBIC_STRATEGY)


#: Frozen docking configuration of all three failed runs (config hash
#: 34b59d6c600f40c9 in the plan-110 evidence).
CONFIG = {
    'marker_id': 582, 'marker_size': 0.1, 'camera_offset_x': 0.0,
    'camera_offset_yaw_deg': 0.0, 'entry_max_range': 1.0,
    'entry_max_lateral': 0.15, 'entry_max_yaw_deg': 15.0,
    'entry_stable_seconds': 0.8, 'linear_gain': 0.3, 'angular_gain': 0.5,
    'max_linear': 0.02, 'max_angular': 0.15, 'final_max_linear': 0.02,
    'min_linear': 0.02, 'final_zone': 0.15, 'target_distance': 0.377,
    'target_lateral': 0.0036, 'target_yaw_deg': 6.5, 'target_gap': 0.0,
    'distance_tolerance': 0.005, 'lateral_tolerance': 0.02,
    'yaw_tolerance_deg': 5.0, 'stable_seconds': 1.2, 'lost_timeout': 0.3,
    'abort_timeout': 5.0, 'max_duration': 45.0, 'front_stop_distance': 0.3,
    'fov_margin': 0.05, 'centering_band': 0.05,
}

#: Post-hoc read intrinsics (320x240) from the plan-110 status snapshot.  The
#: plan-110 report keeps the no-FOV comparison as the primary evidence.
VIEW = {'intrinsics': {'fx': 285.1711, 'fy': 285.1711,
                       'cx': 159.5, 'cy': 119.5},
        'width': 320, 'height': 240}

#: run_id -> (distance, lateral, yaw_deg) of the final observation, plus the
#: off-line expanded-search candidate count recorded by the plan-110 report.
FIELD_CASES = (
    ('9d02b8853fc7', 0.8440886735916138, -0.005095904227346182,
     -2.2514923160711002, 153),
    ('8ff635c3bb2f', 0.781934380531311, 0.006516586523503065,
     -3.259625656077767, 71),
    ('06201429e516', 0.8267053365707397, 0.02092912793159485,
     -4.521100306129271, 56),
)


def field_params(run_id):
    for case in FIELD_CASES:
        if case[0] == run_id:
            return {'distance': case[1], 'lateral': case[2],
                    'yaw_deg': case[3], 'expected_candidates': case[4]}
    raise KeyError(run_id)


def plan_for(case, *, view=None, **kwargs):
    return planner.plan(CONFIG, case['distance'], case['lateral'],
                        case['yaw_deg'], view=view, **kwargs)


def brute_force_candidates(case, *, view=None, yaw_points=101,
                           lateral_points=41):
    """Independent acceptance-box grid, written separately from the planner.

    This mirrors the plan-110 offline ``dense_search.py`` reference: it walks
    the whole acceptance box, applies the frozen curvature/heading/lateral
    bounds and the same 17-point observation envelope, and returns the count of
    feasible endpoints.  It deliberately does not call the planner's search,
    screening or ranking code.
    """

    config = CONFIG
    good = 0
    yaw_low = config['target_yaw_deg']-config['yaw_tolerance_deg']
    yaw_high = config['target_yaw_deg']+config['yaw_tolerance_deg']
    lat_low = config['target_lateral']-config['lateral_tolerance']
    lat_high = config['target_lateral']+config['lateral_tolerance']
    observation = {key: case[key] for key in ('distance', 'lateral', 'yaw_deg')}
    for yaw_index in range(yaw_points):
        fraction = 0.001+0.998*yaw_index/(yaw_points-1)
        target_yaw = yaw_low+fraction*(yaw_high-yaw_low)
        for lateral_index in range(lateral_points):
            fraction = 0.001+0.998*lateral_index/(lateral_points-1)
            target_lateral = lat_low+fraction*(lat_high-lat_low)
            goal = planner.relative_goal(
                config, observation['distance'], observation['lateral'],
                observation['yaw_deg'], target_lateral, target_yaw)
            path = CubicCapture.between(goal[0], 0., 0., goal[1], goal[2])
            if path is None:
                continue
            if not path.feasible(curvature=planner.MAX_CURVATURE,
                                 heading=planner.MAX_PATH_HEADING,
                                 lateral=config['entry_max_lateral']):
                continue
            feasible = True
            for x, y, heading, _curvature in path.samples(17):
                z, right, angle = planner.observation_at(
                    config, observation, x, y, heading)
                if (z < config['target_distance']-config['distance_tolerance']
                        or abs(math.remainder(angle-config['target_yaw_deg'],
                                              360.)) > config['entry_max_yaw_deg']
                        or abs(right-config['target_lateral'])
                        > config['entry_max_lateral']
                        or geometry.range_of(z, right)
                        > config['entry_max_range']):
                    feasible = False
                    break
                if view:
                    corners = geometry.project_corners(
                        z, right, angle, config['marker_size'],
                        view['intrinsics'])
                    margin = geometry.fov_margin(
                        corners, view['width'], view['height'])
                    if (len(corners) != 4 or margin is None
                            or margin < config['fov_margin']):
                        feasible = False
                        break
            if feasible:
                good += 1
    return good


# ---------------------------------------------------------------------------
# S0: the defect is reproduced, and the offline reference count is independent
# ---------------------------------------------------------------------------
@pytest.mark.parametrize('run_id', [case[0] for case in FIELD_CASES])
def test_narrow_search_reproduces_the_field_refusal(run_id):
    """The pre-112 finite candidate set refuses each saved field observation."""

    case = field_params(run_id)
    result = plan_for(case, view=VIEW, budget={'enabled': False})
    assert result['solution'] is False
    assert result['status'] == planner.STATUS_SEARCH_NOT_FOUND
    assert result['v'] == 0. and result['w'] == 0.
    assert result['search']['candidates_checked'] == 9


@pytest.mark.parametrize('run_id', [case[0] for case in FIELD_CASES])
def test_independent_grid_reproduces_the_plan110_candidate_count(run_id):
    """A separately written grid search matches the plan-110 evidence counts.

    The plan-110 report recorded 153 / 71 / 56 feasible endpoints without FOV.
    A deliberately independent implementation must reproduce the same order of
    magnitude; a planner that only agreed with its own search would be invalid
    evidence (plan 110 section 8.2 / plan 111 section 6.1).
    """

    case = field_params(run_id)
    count = brute_force_candidates(case)
    expected = case['expected_candidates']
    assert expected*0.8 <= count <= expected*1.2, (run_id, count, expected)
    count_with_fov = brute_force_candidates(case, view=VIEW)
    assert expected*0.8 <= count_with_fov <= expected*1.2, (
        run_id, count_with_fov, expected)


# ---------------------------------------------------------------------------
# S2: expanded search finds full-check candidates with explicit diagnostics
# ---------------------------------------------------------------------------
@pytest.mark.parametrize('run_id', [case[0] for case in FIELD_CASES])
@pytest.mark.parametrize('use_view', [False, True])
def test_expanded_search_finds_a_confirmed_field_candidate(run_id, use_view):
    case = field_params(run_id)
    result = plan_for(case, view=VIEW if use_view else None,
                      budget={'max_seconds': 5.0})
    assert result['solution'] is True, result
    assert result['status'] == planner.STATUS_PLAN_READY
    search = result['search']
    # More than the original nine endpoints must have been considered.
    assert search['candidates_checked'] > 9
    assert search['rejection']['geometry'] >= 0
    assert search['elapsed_ms'] >= 0.
    assert result['v'] > 0.
    assert abs(result['w']) <= CONFIG['max_angular']+1e-9
    assert abs(result['w']) <= result['v']*planner.MAX_CURVATURE+1e-9
    target = result['target']
    assert (abs(target['target_yaw_deg']-CONFIG['target_yaw_deg'])
            <= CONFIG['yaw_tolerance_deg']+1e-6)
    assert (abs(target['target_lateral']-CONFIG['target_lateral'])
            <= CONFIG['lateral_tolerance']+1e-6)
    # Plan 111 section 3.3: margins are reported, not hidden.
    margin = result['margin']
    assert 0. <= margin['min'] <= 1.
    assert 0. <= margin['yaw'] <= 1.
    assert 0. <= margin['lateral'] <= 1.
    assert margin['envelope'] >= 0.
    if use_view:
        assert margin['fov'] is not None


def test_expanded_search_screens_layer_before_confirming_top_two(monkeypatch):
    """A thin first hit cannot be handed off before the whole layer is ranked."""

    clock = ManualPerfClock()
    monkeypatch.setattr(planner.time, 'perf_counter', clock)
    search = planner.ExpandedSearch(
        CONFIG, field_params('9d02b8853fc7'), view=VIEW,
        limits={'total_seconds': 0.15, 'slice_confirm_top_candidates': 2})
    # Treat this synthetic layer as the final layer so the test isolates the
    # screen/rank/confirm ordering without changing production search bounds.
    search.layer = 'fine'
    search.pending = [
        (0.0, 0.0, False, False),
        (1.0, 0.001, False, False),
        (2.0, 0.002, False, False),
        (3.0, 0.003, False, False),
    ]
    scores = {0.0: 0.02, 1.0: 0.90, 2.0: 0.80, 3.0: 0.70}
    events = []

    def screen(_config, _observation, _predict, target_yaw, target_lat,
               _view, _envelope, _rejection):
        events.append(('screen', target_yaw))
        clock.advance(.001)
        return {
            'target_yaw_deg': target_yaw,
            'target_lateral': target_lat,
            'screen_score': scores[target_yaw],
            'cost': 0.0,
            'max_curvature': 0.1,
            'priority_straight': False,
            'sticky': False,
        }

    def confirm(_config, _observation, _predict, item, _view, _rejection):
        events.append(('confirm', item['screen_score']))
        clock.advance(.001)
        score = item['screen_score']
        return dict(item, margin={
            'min': score, 'yaw': score, 'lateral': score,
            'envelope': score, 'curvature': score, 'heading': score,
            'fov': score,
        })

    monkeypatch.setattr(planner, '_screen_candidate', screen)
    monkeypatch.setattr(planner, '_confirm_candidate', confirm)
    best = search.advance(0.15)
    stats = search.stats()

    assert best is not None
    assert search.done
    assert [kind for kind, _value in events[:4]] == ['screen'] * 4
    assert [value for kind, value in events if kind == 'confirm'] == [0.90, 0.80]
    assert stats['candidate_ready'] is True
    assert stats['pending_candidates'] == 0
    assert stats['pending_confirmations'] == 0
    assert stats['hits'] == 2
    assert stats['best_margin']['min'] == pytest.approx(0.90)


@pytest.mark.parametrize('run_id', [case[0] for case in FIELD_CASES])
def test_previous_endpoint_is_kept_while_still_feasible(run_id):
    """Endpoint hysteresis: a re-plan with the same observation keeps it."""

    case = field_params(run_id)
    first = plan_for(case, view=VIEW, budget={'max_seconds': 5.0})
    assert first['solution']
    second = plan_for(case, view=VIEW,
                      previous=first['target'],
                      budget={'max_seconds': 5.0})
    assert second['solution']
    assert second['target']['target_yaw_deg'] == pytest.approx(
        first['target']['target_yaw_deg'], abs=1e-9)
    assert second['target']['target_lateral'] == pytest.approx(
        first['target']['target_lateral'], abs=1e-9)


def test_exhausted_budget_is_reported_and_never_commands_motion():
    case = field_params('9d02b8853fc7')
    result = plan_for(case, view=VIEW, budget={'max_seconds': 0.0})
    assert result['solution'] is False
    assert result['status'] == planner.STATUS_SEARCH_BUDGET_EXHAUSTED
    assert result['v'] == 0. and result['w'] == 0.
    assert result['search']['budget_exhausted'] is True
    # The message must not claim physical unreachability; it says the budget
    # ran out and that no unreachable conclusion may be drawn from it.
    assert '预算' in result['detail']
    assert '不能据此判定物理不可达' in result['detail']


def test_untrusted_observation_is_rejected_explicitly():
    for values in ((float('nan'), 0., 0.), (0.6, float('inf'), 0.)):
        result = planner.plan(CONFIG, *values)
        assert result['solution'] is False
        assert result['status'] == planner.STATUS_OBSERVATION_UNTRUSTED
        assert result['v'] == 0. and result['w'] == 0.


def test_endpoint_override_is_revalidated_not_trusted():
    # A box-exterior endpoint must be refused even when passed directly.
    endpoint = {'target_yaw_deg': CONFIG['target_yaw_deg']
                + CONFIG['yaw_tolerance_deg']+1.0,
                'target_lateral': CONFIG['target_lateral']}
    result = planner.plan(CONFIG, 0.84, 0.0, -2.0, endpoint=endpoint)
    assert result['solution'] is False
    assert result['v'] == 0. and result['w'] == 0.


def test_expansion_is_skipped_when_too_little_room_remains():
    # Plan 111 section 3.3: a last-centimetre S-turn must not become a motion
    # permission; the deterministic pre-112 refusal is kept.
    result = planner.plan(CONFIG, CONFIG['target_distance']+0.043, 0.0036, 0.5)
    assert result['solution'] is False
    assert result['status'] == planner.STATUS_SEARCH_NOT_FOUND
    assert result['search'].get('expansion_skipped') == 'remaining_distance'
    assert result['v'] == 0. and result['w'] == 0.


def test_field_yaw_quarter_degree_jitter_does_not_pause_quality_gate(monkeypatch):
    """Replay the observed 3.67 degree approach with plus/minus 0.25 degree jitter."""

    case = {
        'distance': 0.7673453092575073,
        'lateral': 0.010537778958678246,
        'yaw_deg': 3.6687862621656997,
    }
    yaws = [3.6688, 3.9188, 3.4188, 3.8688, 3.4688, 3.8188]
    clock = ManualPerfClock()
    monkeypatch.setattr(planner.time, 'perf_counter', clock)
    run = cubic_run(CONFIG, clock())
    phases = []
    commands = []
    for tick, yaw in enumerate(yaws):
        if tick:
            clock.advance(0.05)
        sample = stationary(tick, case, yaw_deg=yaw)
        phase, v, w = run.step(sample, clock(), view=VIEW, motion=STILL)
        phases.append(phase)
        commands.append((v, w))

    assert run.revalidations == 0
    assert 'orientation_jump_wait' not in run.control
    assert all(phase != 'alignment_required' for phase in phases)
    assert any(v > 0.0 for v, _w in commands)
    assert all(v >= 0.0 for v, _w in commands)


# ---------------------------------------------------------------------------
# S3: resumable stop-and-revalidate search in the docking state machine
# ---------------------------------------------------------------------------
class ManualPerfClock:
    """Separate active computation from the real control loop's idle gaps."""

    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


@pytest.fixture
def timed_expanded_search(monkeypatch):
    clock = ManualPerfClock()
    monkeypatch.setattr(planner.time, 'perf_counter', clock)

    def screen_without_hit(*_args, **_kwargs):
        # Deterministic real work per candidate; no hits can end the search
        # before its computation budget, independent of host CPU speed.
        clock.advance(.001)
        return None

    monkeypatch.setattr(planner, '_screen_candidate', screen_without_hit)
    search = planner.ExpandedSearch(
        CONFIG, field_params('9d02b8853fc7'), view=VIEW)
    return clock, search


def test_sliced_search_wait_before_first_call_preserves_compute_budget(
        timed_expanded_search):
    clock, search = timed_expanded_search
    # Creating the search precedes stationary/fresh-frame readiness.
    clock.advance(.200)
    search.advance(.004)
    stats = search.stats()
    assert stats['candidates_checked'] > 0
    assert stats['elapsed_s'] == pytest.approx(.004, abs=.001)
    assert stats['wall_elapsed_s'] >= .204
    assert not stats['budget_exhausted']
    assert not search.done


def test_sliced_search_50ms_control_gaps_do_not_spend_compute_budget(
        timed_expanded_search):
    clock, search = timed_expanded_search
    for _tick in range(20):
        clock.advance(.050)
        assert search.advance(.004) is None
    stats = search.stats()
    # Each 4 ms slice may overshoot by one atomic 1 ms candidate.
    assert .080 <= stats['elapsed_s'] <= .100
    assert stats['elapsed_s'] < stats['total_limit_s']
    assert stats['wall_elapsed_s'] >= 1.080
    assert stats['candidates_checked'] >= 80
    assert not stats['budget_exhausted']
    assert not search.done


def test_sliced_search_accumulated_compute_budget_really_terminates(
        timed_expanded_search):
    clock, search = timed_expanded_search
    for _tick in range(100):
        clock.advance(.050)
        assert search.advance(.004) is None
        if search.done:
            break
    stats = search.stats()
    assert search.done
    assert stats['budget_exhausted']
    assert stats['stop_reason'] == planner.STATUS_SEARCH_BUDGET_EXHAUSTED
    # A candidate is atomic, so crossing the budget costs at most one item.
    assert .150 <= stats['elapsed_s'] <= .151
    assert stats['wall_elapsed_s'] > 1.5
    checked = stats['candidates_checked']
    elapsed = stats['elapsed_s']
    clock.advance(5.)
    assert search.advance(.004) is None
    assert search.stats()['candidates_checked'] == checked
    assert search.stats()['elapsed_s'] == elapsed


def dock_run():
    return cubic_run(CONFIG, 0.)


def stationary(stamp, case, **overrides):
    sample = {'stamp': stamp, 'age': 0.02, 'distance': case['distance'],
              'lateral': case['lateral'], 'yaw_deg': case['yaw_deg']}
    sample.update(overrides)
    return sample


STILL = {'vx': 0.0, 'wz': 0.0, 'age': 0.0}


@pytest.mark.parametrize('run_id', [case[0] for case in FIELD_CASES])
def test_sliced_search_restores_motion_only_after_full_reconfirmation(run_id):
    case = field_params(run_id)
    run = dock_run()
    phases = []
    for tick in range(200):
        phase, v, w = run.step(stationary(tick, case), tick*0.05,
                               view=VIEW, motion=STILL)
        phases.append((phase, v, w))
        if phase == 'approaching':
            break
    else:  # pragma: no cover - diagnosis output on failure
        pytest.fail(f'{run_id}: never restored motion: {phases[-5:]}')
    # Every stopped tick published exactly zero velocity.
    assert all(v == w == 0. for _phase, v, w in phases[:-1])
    assert phases[-1][1] > 0.
    assert run.revalidations == 1
    assert run.revalidate_seconds <= REVALIDATE_BUDGET_SECONDS+1e-9
    endpoint = run._endpoint_override
    assert endpoint is not None
    plan = planner.plan(CONFIG, case['distance'], case['lateral'],
                        case['yaw_deg'], view=VIEW, endpoint=endpoint)
    assert plan['solution'] is True
    assert plan['v'] > 0.


def test_docking_run_20hz_wait_preserves_budget_and_zero_speed(monkeypatch):
    """The complete runtime path survives more than 150 ms before searching."""

    case = field_params('9d02b8853fc7')
    clock = ManualPerfClock()
    real_screen = planner._screen_candidate
    real_confirm = planner._confirm_candidate

    def timed_screen(*args, **kwargs):
        result = real_screen(*args, **kwargs)
        clock.advance(.00025)
        return result

    confirmations = []

    def timed_confirm(*args, **kwargs):
        result = real_confirm(*args, **kwargs)
        clock.advance(.001)
        if result is not None:
            confirmations.append(clock())
        return result

    monkeypatch.setattr(planner.time, 'perf_counter', clock)
    monkeypatch.setattr(planner, '_screen_candidate', timed_screen)
    monkeypatch.setattr(planner, '_confirm_candidate', timed_confirm)
    started = clock()
    run = cubic_run(CONFIG, started)
    history = []
    search_stats = None
    for tick in range(40):
        if tick:
            clock.advance(.050)
        now = clock()
        # The vehicle takes four genuine 50 ms control gaps to stop. Waiting
        # for feedback must consume the 2 s wall window, not the 150 ms compute
        # allowance. The old search-start wall deadline fails on the first
        # advance() after this wait, with zero candidates checked.
        motion = dict(STILL, vx=.01) if tick in (0, 1, 2, 3) else STILL
        phase, v, w = run.step(stationary(tick, case), now,
                               view=VIEW, motion=motion)
        history.append((phase, v, w))
        if run.control.get('stopped_search'):
            search_stats = dict(run.control['stopped_search'])
        if phase in ('approaching', 'alignment_required'):
            break

    assert history[-1][0] == 'approaching', run.last
    assert all(v == w == 0. for _phase, v, w in history[:-1])
    assert history[-1][1] > 0.
    assert confirmations, 'motion resumed without a full real confirmation'
    assert clock()-started > .150
    assert run.revalidations == 1
    assert run.revalidate_seconds <= REVALIDATE_BUDGET_SECONDS
    assert search_stats is not None
    assert search_stats['candidates_checked'] > 0
    assert search_stats['elapsed_s'] < search_stats['total_limit_s']
    assert search_stats['wall_elapsed_s'] > .150
    assert search_stats['window'] == 1
    assert search_stats['windows_limit'] == REVALIDATE_MAX_WINDOWS
    assert search_stats['budget_exhausted'] is False
    assert search_stats['hits'] > 0
    assert run._endpoint_override is not None
    # Candidate handoff waits for a subsequent control tick and validates the
    # exact endpoint again on that tick; finding it never directly drives.
    assert history[-2][0] == 'waiting'
    assert len(confirmations) >= 2


def test_provisional_search_hit_is_not_handed_off_before_done(monkeypatch):
    """A provisional best from a live slice cannot restore motion early."""

    case = field_params('9d02b8853fc7')
    clock = ManualPerfClock()
    monkeypatch.setattr(planner.time, 'perf_counter', clock)
    candidate = {
        'target_yaw_deg': CONFIG['target_yaw_deg'],
        'target_lateral': CONFIG['target_lateral'],
    }

    def provisional_advance(self, _budget):
        self._provisional_calls = getattr(self, '_provisional_calls', 0) + 1
        return candidate

    def provisional_stats(self):
        return {
            'layer': 'coarse', 'candidates_checked': 4,
            'candidate_cap': 4600, 'elapsed_s': .004,
            'wall_elapsed_s': .050, 'total_limit_s': .150,
            'budget_exhausted': False, 'done': False,
            'candidate_ready': False, 'stop_reason': '',
            'hits': 1, 'best_margin': {'min': .02},
            'pending_candidates': 7, 'pending_confirmations': 0,
            'rejection': {'box': 0, 'geometry': 0, 'heading': 0,
                          'envelope': 0, 'fov': 0},
        }

    monkeypatch.setattr(planner.ExpandedSearch, 'advance',
                        provisional_advance)
    monkeypatch.setattr(planner.ExpandedSearch, 'stats', provisional_stats)
    run = cubic_run(CONFIG, clock())
    phases = []
    for tick in range(8):
        if tick:
            clock.advance(.050)
        phase, v, w = run.step(stationary(tick, case), clock(),
                               view=VIEW, motion=STILL)
        phases.append((phase, v, w))
        assert (v, w) == (0., 0.)
        assert run._endpoint_override is None
        if phase == 'alignment_required':
            break

    assert phases[-1][0] == 'waiting'
    assert run.revalidations == 1
    assert run.control['stopped_search']['candidate_ready'] is False


def test_rejected_endpoints_stop_and_cannot_renew_two_windows(monkeypatch):
    """A rejected next-frame endpoint never drives or renews task budgets."""

    case = field_params('9d02b8853fc7')
    clock = ManualPerfClock()
    real_plan = planner.plan
    endpoint_attempts = []

    def reject_endpoint(*args, **kwargs):
        result = real_plan(*args, **kwargs)
        if kwargs.get('endpoint') is not None:
            # Fault injection at the full current-frame endpoint validation
            # boundary, after real geometry/FOV evaluation. A transient sensor
            # change may invalidate an earlier candidate; the run must stop.
            endpoint_attempts.append(dict(kwargs['endpoint']))
            result.update(solution=False, v=0., w=0.,
                          status=planner.STATUS_SEARCH_NOT_FOUND,
                          reason=planner.REASON_SEARCH_NOT_FOUND,
                          detail='test: next-frame endpoint rejected')
        return result

    monkeypatch.setattr(planner.time, 'perf_counter', clock)
    monkeypatch.setattr(planner, 'plan', reject_endpoint)
    run = cubic_run(CONFIG, clock())
    windows = []
    search_stats = []
    for tick in range(20):
        if tick:
            clock.advance(.050)
        phase, v, w = run.step(stationary(tick, case), clock(),
                               view=VIEW, motion=STILL)
        assert (v, w) == (0., 0.)
        windows.append(run.revalidations)
        if run.control.get('stopped_search'):
            search_stats.append(dict(run.control['stopped_search']))
        if phase == 'alignment_required':
            break
    else:
        pytest.fail('invalidated endpoints renewed the stopped search forever')

    assert len(endpoint_attempts) == REVALIDATE_MAX_WINDOWS
    assert run.revalidations == REVALIDATE_MAX_WINDOWS
    assert set(windows) == set(range(1, REVALIDATE_MAX_WINDOWS+1))
    assert run.revalidate_seconds <= REVALIDATE_BUDGET_SECONDS
    assert run._revalidate is None
    assert run._endpoint_override is None
    assert run.control['solution'] is False
    assert run.control['reason'] == planner.REASON_SEARCH_NOT_FOUND
    assert search_stats
    assert all('candidate_ready' in stats for stats in search_stats)
    assert any(stats['candidate_ready'] for stats in search_stats)


def test_missing_odometry_never_starts_revalidation():
    """H04: no motion feedback means "unknown", not "stopped"."""

    case = field_params('9d02b8853fc7')
    run = dock_run()
    phase, v, w = run.step(stationary(0, case), 0., view=VIEW, motion=None)
    assert phase == 'alignment_required'
    assert (v, w) == (0., 0.)
    assert run.revalidations == 0
    assert run._revalidate is None
    assert '里程计' in run.last['detail']


def test_revalidation_budget_expires_without_renewal(monkeypatch):
    """A search that never finishes still ends at the bounded window budget."""

    case = field_params('9d02b8853fc7')

    def never_done(self, _budget):
        # A search that never reports a candidate and never reports "done".
        return None

    clock = ManualPerfClock()
    monkeypatch.setattr(planner.time, 'perf_counter', clock)
    monkeypatch.setattr(planner.ExpandedSearch, 'advance', never_done)
    run = cubic_run(CONFIG, clock())
    terminal = None
    elapsed = 0.
    for tick in range(400):
        if tick:
            clock.advance(0.05)
        elapsed = clock()
        phase, v, w = run.step(stationary(tick, case), elapsed,
                               view=VIEW, motion=STILL)
        assert (v, w) == (0., 0.)
        if phase == 'alignment_required':
            terminal = run.last['detail']
            break
    assert terminal is not None, 're-validation never terminated'
    assert elapsed - run.started <= REVALIDATE_BUDGET_SECONDS+1.0
    assert run.revalidations == 1
    assert '预算用完' in terminal
    assert run.control['solution'] is False
    assert run.control['reason'] == planner.REASON_SEARCH_NOT_FOUND
    # Windows are not renewable: no second window once the budget is spent.
    assert run.revalidations <= REVALIDATE_MAX_WINDOWS
