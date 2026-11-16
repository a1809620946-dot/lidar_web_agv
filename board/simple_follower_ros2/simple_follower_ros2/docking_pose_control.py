"""Forward-only terminal-pose paths in the actual optical marker frame.

The detector publishes x right, z forward, alpha=atan2(nx,-nz). For a left
ROS turn dtheta: x'=cos(dtheta)*x+sin(dtheta)*z,
z'=-sin(dtheta)*x+cos(dtheta)*z, alpha'=alpha-dtheta.
The old shadow model used a lateral error state instead of these coordinates;
it is intentionally not used as the runtime motion model here.

Plan 112 (fixes plan 111 H01/H02, evidence plan 110): a finite search can never
prove that no path exists.  The planner therefore keeps the original nine
terminal-pose candidates as a fast path, and when they all fail it runs a
bounded, deterministic expansion *inside the unchanged acceptance box* with an
explicit candidate/time budget.  The refusal codes now say what was actually
established: ``SEARCH_NOT_FOUND`` / ``SEARCH_BUDGET_EXHAUSTED`` /
``OBSERVATION_UNTRUSTED`` instead of the unconditional
``NO_REACHABLE_TERMINAL_POSE``.  The saved mechanical target and every
acceptance/entry limit are never relaxed.
"""
import math
import time

from simple_follower_ros2 import docking_geometry as geometry
from simple_follower_ros2.cubic_capture import CubicCapture

MAX_CURVATURE = 4.0
MAX_PATH_HEADING = math.radians(25.)
POLICY = 'terminal_pose_cubic_v1'

#: Plan 112 S2 search bounds.  These are *provisional* engineering limits, not
#: board measurements: 111 section 3.2 requires the real worst-case cost to be
#: measured on the board (G2) before the expansion is relied on.  The time
#: budget is checked before every candidate, so an overrun returns
#: ``SEARCH_BUDGET_EXHAUSTED`` (zero speed, explicit reason) instead of blocking
#: the 20 Hz control tick indefinitely.
SEARCH_LIMITS = {
    'enabled': True,
    'coarse_yaws': 21,
    'coarse_laterals': 11,
    'refine_yaws': 9,
    'refine_laterals': 7,
    'refine_top_candidates': 1,
    'refine_yaw_span_deg': 0.6,
    'refine_lateral_span_m': 0.004,
    'fine_yaws': 101,
    'fine_laterals': 41,
    'max_candidates': 4600,
    #: Synchronous (offline/test/commissioning) budget of :func:`plan`.  The
    #: production failure path uses :class:`ExpandedSearch` slices instead.
    'max_seconds': 0.020,
    #: Total compute a resumable :class:`ExpandedSearch` may spend, accumulated
    #: over its per-tick slices while the vehicle is stopped.  Sized from the
    #: plan-112 G2 static measurement (~250 us per screened candidate on the
    #: board) so coarse+refine+confirmation fit inside the 2 s re-validation
    #: window; a full 4141 sweep intentionally does not fit and is reported as
    #: ``SEARCH_BUDGET_EXHAUSTED``.
    'total_seconds': 0.150,
    #: Full 17-point (and FOV) confirmation is paid by at most this many best
    #: screened candidates per layer; the accepted one is always fully checked.
    'confirm_top_candidates': 4,
    #: The sliced production search confirms fewer candidates per layer, so one
    #: control tick never pays several expensive FOV confirmations at once.
    'slice_confirm_top_candidates': 2,
    #: Plan 112: below this remaining approach distance (dz = observed z minus
    #: the saved target z) only the original candidates run.  A 101x41 box sweep
    #: at the last centimetres can only produce S-turn geometry that is
    #: dominated by tag noise; 111 section 3.3 forbids turning such edge
    #: solutions into a motion permission.  The deterministic pre-112 rejection
    #: ("insufficient space, alignment required") is kept instead.  Provisional
    #: boundary, independent of the field-case dz (~0.40-0.47 m).
    'min_remaining_distance_m': 0.05,
    #: Plan 112: candidates are ranked by their normalized minimum hard-constraint
    #: margin (111 section 3.2 item 4).  This floor is disabled (0.0) until a
    #: measured sensor/actuation error bound exists; the margin is always
    #: reported so G3 can decide.  A positive value turns a thin-margin plan into
    #: ``INSUFFICIENT_MARGIN`` instead of silently driving an edge solution.
    'margin_floor': 0.0,
    #: Plan 111 section 3.2 item 4: keep the previous endpoint while it is still
    #: valid unless another candidate is clearly better (no left/right chatter).
    'previous_margin_bonus': 0.02,
}

#: Normalized box interpolation used by the expansion layers.  A candidate must
#: stay strictly inside the saved acceptance box; the small inset is the same
#: convention as the plan-110 offline reference search.
_BOX_INSET = 0.002

STATUS_PLAN_READY = 'plan_ready'
STATUS_SEARCH_NOT_FOUND = 'search_not_found'
STATUS_SEARCH_BUDGET_EXHAUSTED = 'search_budget_exhausted'
STATUS_INSUFFICIENT_MARGIN = 'insufficient_margin'
STATUS_OBSERVATION_UNTRUSTED = 'observation_untrusted'
STATUS_EXECUTION_INFEASIBLE = 'execution_infeasible'
STATUS_NOT_APPLICABLE = 'not_applicable'

REASON_READY = 'TERMINAL_POSE_PATH'
REASON_SEARCH_NOT_FOUND = 'SEARCH_NOT_FOUND'
REASON_SEARCH_BUDGET_EXHAUSTED = 'SEARCH_BUDGET_EXHAUSTED'
REASON_INSUFFICIENT_MARGIN = 'INSUFFICIENT_MARGIN'
REASON_OBSERVATION_UNTRUSTED = 'OBSERVATION_UNTRUSTED'
REASON_EXECUTION_INFEASIBLE = 'EXECUTION_INFEASIBLE'
REASON_NOT_APPLICABLE = 'NOT_AT_APPROACH_DISTANCE'

#: Human-readable explanation appended to the state-machine message so a field
#: log says what the finite search established (111 section 7.3 / 110 section 8.5).
REASON_MESSAGES = {
    REASON_SEARCH_NOT_FOUND: '在当前搜索预算与候选集合内未找到满足约束的路径',
    REASON_SEARCH_BUDGET_EXHAUSTED: '搜索预算用完，未能在预算内找到满足约束的路径',
    REASON_INSUFFICIENT_MARGIN: '找到的候选余量低于当前要求，不能按边缘方案下发运动',
    REASON_OBSERVATION_UNTRUSTED: '当前标签观测不可信，不能作为终点规划输入',
    REASON_EXECUTION_INFEASIBLE: '候选路径需要低于已批准的最低速度，执行不可行',
}


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c*x-s*y, s*x+c*y


def relative_goal(config, distance, lateral, yaw, target_lateral, target_yaw):
    """Desired base pose in the current base frame (forward, left, left yaw).

    Include the camera's lateral lever arm and mounting yaw using SE(2),
    rather than adding angles/offsets to an optical distance.
    """
    delta = math.radians(math.remainder(yaw-target_yaw, 360.))
    # Desired camera position: p_now - Q(-delta)*p_target.
    zt = config['target_distance']
    xr = lateral-(math.cos(delta)*target_lateral-math.sin(delta)*zt)
    zf = distance-(math.sin(delta)*target_lateral+math.cos(delta)*zt)
    beta = math.radians(config.get('camera_offset_yaw_deg', 0.))
    gx, gy = rotate(zf, -xr, -beta)
    lever = -config.get('camera_offset_x', 0.)
    rx, ry = rotate(0., lever, delta)
    return gx-rx, gy+lever-ry, delta


def observation_at(config, observation, x, y, heading):
    """Predict marker observation after a base pose, with camera lever arm."""
    beta = math.radians(config.get('camera_offset_yaw_deg', 0.))
    lever = -config.get('camera_offset_x', 0.)
    mx, my = rotate(observation['distance'], -observation['lateral'], -beta)
    my += lever
    bx, by = rotate(mx-x, my-y, -heading)
    cz, cleft = rotate(bx, by-lever, beta)
    return cz, -cleft, math.remainder(observation['yaw_deg']-math.degrees(heading), 360.)


def observed_angle_band(config, observation):
    """Heading band implied by the entry-angle checks, in radians.

    Plan 111 section 3.1: keep both named quantities instead of replacing one
    with the other.  The first version uses the *intersection* of the absolute
    entry envelope ``|yaw| <= entry_max_yaw`` and the target-relative path
    bound ``|wrap(yaw - target_yaw)| <= entry_max_yaw``; it never widens the
    existing permission set.  Because the predicted observed angle is
    ``observation yaw - base heading``, a bound on the angle is a bound on the
    path heading.

    Returns ``(lo, hi)`` in radians, or ``None`` when the observation itself
    cannot satisfy both checks.
    """
    yaw = float(observation['yaw_deg'])
    target = float(config['target_yaw_deg'])
    limit = math.radians(float(config['entry_max_yaw_deg']))
    observed = math.radians(yaw)
    target_rad = math.radians(target)
    lo = max(observed - limit, observed + target_rad - limit)
    hi = min(observed + limit, observed + target_rad + limit)
    if lo > hi:
        return None
    return lo, hi


def plan(config, distance, lateral, yaw, *, view=None, previous=None,
         budget=None, endpoint=None):
    """Choose a complete feasible path to an interior point of the same box.

    The target centre is still preferred.  Tolerance-interior alternatives avoid
    demanding an impossible exact pose in the last centimetres.  Acceptance
    tolerances and the saved mechanical target are never changed.

    ``previous`` is the endpoint selected by the last accepted plan; it is
    re-validated against the current observation and kept while it stays
    feasible and competitive (endpoint hysteresis).  ``budget`` overrides
    :data:`SEARCH_LIMITS` for tests/commissioning; production uses the module
    limits.  ``endpoint`` evaluates exactly one already-selected endpoint on
    the current observation (used to consume a candidate found by the bounded
    :class:`ExpandedSearch` without searching again).
    """
    observation = dict(distance=distance, lateral=lateral, yaw_deg=yaw)
    limits = dict(SEARCH_LIMITS, **(budget or {}))
    search = dict(budget=limits, quick=0, candidates_checked=0,
                  elapsed_ms=0.0, budget_exhausted=False, layers=[],
                  visibility_checked=bool(view),
                  rejection={'box': 0, 'geometry': 0, 'heading': 0,
                             'envelope': 0, 'fov': 0})
    base = dict(policy=POLICY, solution=False, status=STATUS_NOT_APPLICABLE,
                reason=REASON_NOT_APPLICABLE, v=0., w=0.,
                visibility_checked=bool(view), search=search)
    if not _finite_positive(distance) or not _finite(lateral) or not _finite(yaw):
        return dict(base, status=STATUS_OBSERVATION_UNTRUSTED,
                    reason=REASON_OBSERVATION_UNTRUSTED,
                    detail='当前标签观测数值无效，不能生成终点路径')
    dz = distance-config['target_distance']
    if dz <= config['distance_tolerance']:
        return base

    started = time.perf_counter()
    deadline = started + max(0., float(limits['max_seconds']))
    envelope = observed_angle_band(config, observation)
    if envelope is None:
        return dict(base, status=STATUS_OBSERVATION_UNTRUSTED,
                    reason=REASON_OBSERVATION_UNTRUSTED,
                    detail=('当前观测角度同时越过绝对入口包络与目标相对包络，'
                            '不能作为终点规划输入'))
    predict = _make_predictor(config, observation)
    if endpoint is not None:
        item = _evaluate_candidate(
            config, observation, predict,
            float(endpoint['target_yaw_deg']),
            float(endpoint['target_lateral']), view, envelope,
            search['rejection'], 'margin', limits)
        if item is None:
            search['elapsed_ms'] = (time.perf_counter()-started)*1000.
            return _failure_result(
                base, STATUS_SEARCH_NOT_FOUND, REASON_SEARCH_NOT_FOUND, search,
                '先前搜索到的终点在当前观测下不再可行，需要重新搜索')
        return _ready_result(config, item, search, started)

    # -- layer 0: the original nine candidates (unchanged fast path) ---------
    desired_yaws = [config['target_yaw_deg']+f*config['yaw_tolerance_deg'] for f in (0., -.65, .65)]
    desired_lats = [config['target_lateral']+f*config['lateral_tolerance'] for f in (0., -.65, .65)]
    # An already aligned straight continuation is also a valid box-interior
    # candidate, so late replanning cannot force a last-moment S turn.
    dyaw = math.remainder(yaw-config['target_yaw_deg'], 360.)
    straight_accepted = (abs(dyaw) <= config['yaw_tolerance_deg']
            and abs(lateral-config['target_lateral']) <= config['lateral_tolerance'])
    if straight_accepted:
        desired_yaws.append(yaw)
        desired_lats.append(lateral)
    quick = [(ty, tl, straight_accepted and dz <= .05
              and ty == yaw and tl == lateral, False)
             for ty in desired_yaws for tl in desired_lats]
    search['quick'] = len(quick)
    quick_hits = _search_candidates(config, observation, predict, quick, view,
                                    envelope, search, deadline=None,
                                    mode='legacy')
    if quick_hits:
        return _ready_result(config, min(quick_hits,
                                         key=lambda item: item['cost']),
                             search, started)

    if not limits['enabled']:
        search['elapsed_ms'] = (time.perf_counter()-started)*1000.
        return _failure_result(base, STATUS_SEARCH_NOT_FOUND,
                               REASON_SEARCH_NOT_FOUND, search,
                               '快速候选全部被拒绝，扩展搜索未启用')
    if dz < float(limits['min_remaining_distance_m']):
        # Too little room left for a newly fitted terminal pose: keep the
        # deterministic pre-112 refusal instead of driving an edge S-turn.
        search['elapsed_ms'] = (time.perf_counter()-started)*1000.
        search['expansion_skipped'] = 'remaining_distance'
        return _failure_result(base, STATUS_SEARCH_NOT_FOUND,
                               REASON_SEARCH_NOT_FOUND, search,
                               (f'剩余距离仅 {dz*100:.1f} cm，低于扩展搜索下限 '
                                f'{float(limits["min_remaining_distance_m"])*100:.1f} cm；'
                                '请先对齐或退让后再精停'))

    candidates = []
    if previous:
        candidates.append((float(previous.get('target_yaw_deg',
                                              config['target_yaw_deg'])),
                           float(previous.get('target_lateral',
                                              config['target_lateral'])),
                           False, True))
    coarse = [(ty, tl, False, False) for ty, tl in
              _box_grid(config, int(limits['coarse_yaws']),
                        int(limits['coarse_laterals']))]
    candidates.extend(coarse)
    search['layers'].append({'layer': 'coarse', 'candidates': len(coarse)})
    coarse_hits = _search_candidates(config, observation, predict, candidates,
                                     view, envelope, search, deadline,
                                     mode='margin')
    if coarse_hits:
        ranked = sorted(coarse_hits, key=_margin_key, reverse=True)
        refined = []
        for hit in ranked[:max(1, int(limits['refine_top_candidates']))]:
            refined.extend(
                (ty, tl, False, False) for ty, tl in _box_grid(
                    config, int(limits['refine_yaws']),
                    int(limits['refine_laterals']),
                    yaw_center=hit['target_yaw_deg'],
                    lateral_center=hit['target_lateral'],
                    yaw_span_deg=float(limits['refine_yaw_span_deg']),
                    lateral_span_m=float(limits['refine_lateral_span_m'])))
        extra = _search_candidates(config, observation, predict, refined, view,
                                   envelope, search, deadline, mode='margin')
        search['layers'].append({'layer': 'refine',
                                 'candidates': len(refined)})
        best = max(coarse_hits+extra, key=_margin_key)
        return _ready_result(config, best, search, started)

    fine = [(ty, tl, False, False) for ty, tl in
            _box_grid(config, int(limits['fine_yaws']),
                      int(limits['fine_laterals']))]
    search['layers'].append({'layer': 'fine', 'candidates': len(fine)})
    hits = _search_candidates(config, observation, predict, fine, view,
                              envelope, search, deadline, mode='margin')
    if hits:
        return _ready_result(config, max(hits, key=_margin_key), search,
                             started)
    search['elapsed_ms'] = (time.perf_counter()-started)*1000.
    if search['budget_exhausted']:
        return _failure_result(
            base, STATUS_SEARCH_BUDGET_EXHAUSTED,
            REASON_SEARCH_BUDGET_EXHAUSTED, search,
            (f"搜索预算用完（{search['elapsed_ms']:.1f} ms，"
             f"{search['candidates_checked']} 个候选），不能据此判定物理不可达"))
    return _failure_result(
        base, STATUS_SEARCH_NOT_FOUND, REASON_SEARCH_NOT_FOUND, search,
        (f"在验收盒内 {search['candidates_checked']} 个候选与 "
         f"{search['elapsed_ms']:.1f} ms 预算内未找到满足全部约束的路径"))


def _make_predictor(config, observation):
    """Fast observation predictor with the per-run trigonometry hoisted out.

    It is mathematically identical to :func:`observation_at` for one fixed
    observation, but a candidate screen calls it up to 17 times, so the
    observation transform and the camera-mount sin/cos are precomputed once.
    """

    beta = math.radians(config.get('camera_offset_yaw_deg', 0.))
    cos_beta, sin_beta = math.cos(beta), math.sin(beta)
    lever = -config.get('camera_offset_x', 0.)
    mx, my = rotate(observation['distance'], -observation['lateral'], -beta)
    my += lever
    obs_yaw = observation['yaw_deg']
    scale = 180./math.pi

    def predict(x, y, heading):
        dx, dy = mx-x, my-y
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        bx = cos_h*dx+sin_h*dy
        by = -sin_h*dx+cos_h*dy
        left = by-lever
        z = cos_beta*bx-sin_beta*left
        right = sin_beta*bx+cos_beta*left
        return z, -right, math.remainder(obs_yaw-heading*scale, 360.)

    return predict


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) \
        and math.isfinite(value)


def _finite_positive(value):
    return _finite(value) and value > 0.


def _ready_result(config, best, search, started):
    """Build the accepted-plan result with speed shaping and margins."""
    search['elapsed_ms'] = (time.perf_counter()-started)*1000.
    dz = best['dz']
    v = min(config['max_linear'], config['linear_gain']*dz)
    if dz <= config['final_zone']:
        v = min(v, config['final_max_linear'])
    v = max(v, min(config.get('min_linear', .005), config['max_linear'],
                   config['final_max_linear']))
    # Slow the whole path when its curvature reaches the angular limit;
    # clipping yaw alone would make the checked terminal pose unattainable.
    if best['max_curvature']:
        v = min(v, config['max_angular']/best['max_curvature'])
    if v < min(config.get('min_linear', .005), config['max_linear'],
               config['final_max_linear'])-1e-9:
        return _failure_result(
            dict(policy=POLICY, solution=False, v=0., w=0.,
                 visibility_checked=search['visibility_checked'], search=search),
            STATUS_EXECUTION_INFEASIBLE, REASON_EXECUTION_INFEASIBLE, search,
            '候选路径需要低于已批准的最低有效速度，拒绝下发运动')
    result = dict(policy=POLICY, solution=True, status=STATUS_PLAN_READY,
                  reason=REASON_READY, v=v,
                  w=v*best['curvature'], curvature_m_inv=best['curvature'],
                  target={k: best[k] for k in ('target_yaw_deg',
                                               'target_lateral', 'forward_m',
                                               'left_m', 'heading_rad')},
                  cost=best['cost'], margin=best['margin'], search=search,
                  visibility_checked=search['visibility_checked'])
    if best['margin']['min'] < float(search['budget']['margin_floor']):
        result.update(solution=False, status=STATUS_INSUFFICIENT_MARGIN,
                      reason=REASON_INSUFFICIENT_MARGIN, v=0., w=0.,
                      detail=(f"候选最小归一化余量 {best['margin']['min']:.3f} "
                              f"低于要求 {search['budget']['margin_floor']:.3f}"))
    return result


def _failure_result(base, status, reason, search, detail):
    return dict(base, solution=False, status=status, reason=reason,
                v=0., w=0., detail=detail, search=search)


def _box_grid(config, yaw_points, lateral_points, *, yaw_center=None,
              lateral_center=None, yaw_span_deg=None, lateral_span_m=None):
    """Deterministic strictly-inside acceptance-box sample grid."""
    yaw_tolerance = float(config['yaw_tolerance_deg'])
    lat_tolerance = float(config['lateral_tolerance'])
    yaw_low = config['target_yaw_deg']-yaw_tolerance
    yaw_high = config['target_yaw_deg']+yaw_tolerance
    lat_low = config['target_lateral']-lat_tolerance
    lat_high = config['target_lateral']+lat_tolerance
    if yaw_span_deg is not None:
        center = (config['target_yaw_deg'] if yaw_center is None
                  else float(yaw_center))
        yaw_low = max(yaw_low, center-float(yaw_span_deg))
        yaw_high = min(yaw_high, center+float(yaw_span_deg))
    if lateral_span_m is not None:
        center = (config['target_lateral'] if lateral_center is None
                  else float(lateral_center))
        lat_low = max(lat_low, center-float(lateral_span_m))
        lat_high = min(lat_high, center+float(lateral_span_m))
    yaw_points = max(1, int(yaw_points))
    lateral_points = max(1, int(lateral_points))

    def axis(low, high, count):
        if count == 1:
            return [(low+high)/2.]
        return [low+(high-low)*(_BOX_INSET+(1.-2.*_BOX_INSET)*i/(count-1))
                for i in range(count)]

    return [(ty, tl) for ty in axis(yaw_low, yaw_high, yaw_points)
            for tl in axis(lat_low, lat_high, lateral_points)]


#: Coarse screen sample fractions.  A candidate is first checked on five
#: points; only the best few survivors get the full 17-point (and FOV)
#: confirmation.  Every *accepted* candidate therefore still passes the original
#: 17-point check, while the per-tick cost of a 231-candidate first expansion
#: layer stays bounded (measured on the board, plan 112 G2 static run).
_SCREEN_FRACTIONS = (0., .25, .5, .75, 1.)
_CONFIRM_SAMPLES = 17


def _search_candidates(config, observation, predict, candidates, view,
                       envelope, search, deadline, *, mode):
    """Screen candidates, confirm the survivors, return the feasible ones.

    ``mode='legacy'`` reproduces the original nine-candidate cost/selection so
    the fast path is the pre-112 behaviour; ``'margin'`` adds the normalized
    minimum hard-constraint margin used to rank the expansion (111 section 3.2).
    In margin mode only the best ``confirm_top_candidates`` screened candidates
    pay for the full projection confirmation, which bounds the compute cost.
    """
    hits = []
    screened = []
    limits = search['budget']
    for target_yaw, target_lat, priority_straight, sticky in candidates:
        if deadline is not None and time.perf_counter() >= deadline:
            search['budget_exhausted'] = True
            break
        if search['candidates_checked'] >= int(limits['max_candidates']):
            search['budget_exhausted'] = True
            break
        search['candidates_checked'] += 1
        if mode == 'legacy':
            item = _evaluate_candidate(config, observation, predict,
                                       target_yaw, target_lat, view, envelope,
                                       search['rejection'], mode, limits,
                                       priority_straight=priority_straight,
                                       sticky=sticky)
            if item is not None:
                hits.append(item)
            continue
        item = _screen_candidate(config, observation, predict, target_yaw,
                                 target_lat, view, envelope,
                                 search['rejection'])
        if item is None:
            continue
        item['priority_straight'] = priority_straight
        item['sticky'] = sticky
        screened.append(item)
    if mode != 'legacy' and screened:
        screened.sort(key=lambda item: item['screen_score'], reverse=True)
        for item in screened[:max(1, int(limits['confirm_top_candidates']))]:
            if deadline is not None and time.perf_counter() >= deadline:
                search['budget_exhausted'] = True
                break
            item = _confirm_candidate(config, observation, predict, item, view,
                                      search['rejection'])
            if item is None:
                continue
            _apply_candidate_flags(item, limits, mode)
            hits.append(item)
    return hits


def _evaluate_candidate(config, observation, predict, target_yaw, target_lat,
                        view, envelope, rejection, mode, limits, *,
                        priority_straight=False, sticky=False):
    """Screen + full 17-point confirmation for one explicit endpoint."""
    item = _screen_candidate(config, observation, predict, target_yaw,
                             target_lat, view, envelope, rejection)
    if item is None:
        return None
    item['priority_straight'] = priority_straight
    item['sticky'] = sticky
    item = _confirm_candidate(config, observation, predict, item, view,
                              rejection)
    if item is None:
        return None
    _apply_candidate_flags(item, limits, mode)
    return item


def _apply_candidate_flags(item, limits, mode):
    """Apply the original straight-priority cost and endpoint hysteresis."""
    priority_straight = item.pop('priority_straight', False)
    if priority_straight:
        # In the last 5 cm, an already accepted straight continuation takes
        # priority over refitting a tiny, noise-sensitive S turn.
        item['cost'] = -1.
    elif mode == 'legacy':
        item['cost'] += .002*item['max_curvature']**2
    if item.pop('sticky', False):
        item['margin']['min'] += float(limits['previous_margin_bonus'])
        item['sticky'] = True


def _screen_candidate(config, observation, predict, target_yaw, target_lat,
                      view, envelope, rejection):
    """Cheap necessary checks: box, analytic path bounds, 5-point envelope."""
    config_yaw = config['target_yaw_deg']
    config_lat = config['target_lateral']
    yaw_tolerance = float(config['yaw_tolerance_deg'])
    lat_tolerance = float(config['lateral_tolerance'])
    # Hard requirement: the endpoint is inside the saved acceptance box.
    if (target_yaw < config_yaw-yaw_tolerance-1e-9
            or target_yaw > config_yaw+yaw_tolerance+1e-9
            or target_lat < config_lat-lat_tolerance-1e-9
            or target_lat > config_lat+lat_tolerance+1e-9):
        rejection['box'] += 1
        return None
    gx, gy, gh = relative_goal(config, observation['distance'],
                               observation['lateral'], observation['yaw_deg'],
                               target_lat, target_yaw)
    path = CubicCapture.between(gx, 0., 0., gy, gh)
    if path is None:
        rejection['geometry'] += 1
        return None
    if path.curvature_bound() > MAX_CURVATURE:
        rejection['geometry'] += 1
        return None
    low, high = path.heading_range()
    if max(abs(low), abs(high)) > MAX_PATH_HEADING:
        rejection['geometry'] += 1
        return None
    if path.lateral_bound() > config['entry_max_lateral']:
        rejection['geometry'] += 1
        return None
    if low < envelope[0] or high > envelope[1]:
        rejection['heading'] += 1
        return None
    # Cheap screen ranking: endpoint box margins plus the worst screened
    # envelope/FOV margin.  This only orders the confirmation queue; the final
    # ranking uses the full 17-point margins of the confirmed candidates.
    yaw_margin = min(target_yaw-(config_yaw-yaw_tolerance),
                     (config_yaw+yaw_tolerance)-target_yaw)/yaw_tolerance
    lat_margin = min(target_lat-(config_lat-lat_tolerance),
                     (config_lat+lat_tolerance)-target_lat)/lat_tolerance
    screen_margin = min(yaw_margin, lat_margin)
    for fraction in _SCREEN_FRACTIONS:
        x = path.length*fraction
        _y, heading, _curvature = path.at(x)
        z, right, angle = predict(x, _y, heading)
        if _outside_envelope(config, z, right, angle):
            rejection['envelope'] += 1
            return None
        envelope_angle = 1.-abs(math.remainder(
            angle-config_yaw, 360.))/config['entry_max_yaw_deg']
        screen_margin = min(screen_margin, envelope_angle)
        if view:
            margin = _fov_margin(config, view, z, right, angle)
            if margin is None:
                rejection['fov'] += 1
                return None
            screen_margin = min(screen_margin, margin)
    return dict(path=path, target_yaw_deg=target_yaw, target_lateral=target_lat,
                forward_m=gx, left_m=gy, heading_rad=gh, cost=0.,
                screen_score=max(0., screen_margin))


def _confirm_candidate(config, observation, predict, item, view, rejection):
    """Full 17-point envelope/FOV check; compute margins and the legacy cost."""
    config_yaw = config['target_yaw_deg']
    config_lat = config['target_lateral']
    yaw_tolerance = float(config['yaw_tolerance_deg'])
    lat_tolerance = float(config['lateral_tolerance'])
    path = item['path']
    samples = path.samples(_CONFIRM_SAMPLES)
    observed = []
    for x, y, heading, _curvature in samples:
        z, right, angle = predict(x, y, heading)
        if _outside_envelope(config, z, right, angle):
            rejection['envelope'] += 1
            return None
        observed.append((z, right, angle))
    fov_margin = None
    if view:
        for z, right, angle in observed:
            margin = _fov_margin(config, view, z, right, angle)
            if margin is None:
                rejection['fov'] += 1
                return None
            fov_margin = margin if fov_margin is None else min(fov_margin, margin)
    max_curvature = max(abs(sample[3]) for sample in samples)
    max_heading = max(abs(sample[2]) for sample in samples)
    # Normalized minimum hard-constraint margin.  Every term is a fraction of
    # its own documented limit (unit-free), because metres, degrees, radians and
    # image fractions must not be compared directly (111 section 3.2 item 4).
    envelope_margin = 1.
    distance_tolerance = float(config['distance_tolerance'])
    for z, right, angle in observed:
        envelope_margin = min(
            envelope_margin,
            max(0., 1.-abs(math.remainder(angle-config_yaw, 360.))
                / config['entry_max_yaw_deg']))
        envelope_margin = min(
            envelope_margin,
            max(0., 1.-abs(right-config_lat)
                / config['entry_max_lateral']))
        envelope_margin = min(
            envelope_margin,
            max(0., 1.-math.hypot(z, right)/config['entry_max_range']))
        envelope_margin = min(
            envelope_margin,
            max(0., (z-(config['target_distance']-distance_tolerance))
                / distance_tolerance))
    yaw_margin = min(item['target_yaw_deg']-(config_yaw-yaw_tolerance),
                     (config_yaw+yaw_tolerance)-item['target_yaw_deg'])/yaw_tolerance
    lat_margin = min(item['target_lateral']-(config_lat-lat_tolerance),
                     (config_lat+lat_tolerance)-item['target_lateral'])/lat_tolerance
    margin = {
        'min': min(yaw_margin, lat_margin, envelope_margin,
                   max(0., 1.-max_curvature/MAX_CURVATURE),
                   max(0., 1.-max_heading/MAX_PATH_HEADING),
                   fov_margin if fov_margin is not None else 1.),
        'yaw': yaw_margin,
        'lateral': lat_margin,
        'envelope': envelope_margin,
        'curvature': max(0., 1.-max_curvature/MAX_CURVATURE),
        'heading': max(0., 1.-max_heading/MAX_PATH_HEADING),
        'fov': fov_margin,
    }
    endpoint_cost = ((item['target_yaw_deg']-config_yaw)/yaw_tolerance)**2
    endpoint_cost += ((item['target_lateral']-config_lat)/lat_tolerance)**2
    item.update(curvature=path.at(0.)[2], dz=observation['distance']
                -config['target_distance'], cost=endpoint_cost,
                max_curvature=max_curvature, max_heading=max_heading,
                margin=margin)
    return item


def _outside_envelope(config, z, right, angle):
    """One sample of the existing terminal-path entry envelope checks."""
    if z < config['target_distance']-config['distance_tolerance']:
        return True
    if abs(math.remainder(angle-config['target_yaw_deg'], 360.)) \
            > config['entry_max_yaw_deg']:
        return True
    if abs(right-config['target_lateral']) > config['entry_max_lateral']:
        return True
    return math.hypot(z, right) > config['entry_max_range']


def _fov_margin(config, view, z, right, angle):
    """Marker FOV margin for one prediction; ``None`` when it fails the floor."""
    corners = geometry.project_corners(z, right, angle, config['marker_size'],
                                       view['intrinsics'])
    margin = geometry.fov_margin(corners, view['width'], view['height'])
    if len(corners) != 4 or margin is None or margin < config['fov_margin']:
        return None
    return margin


def _margin_key(item):
    """Ranking: minimum normalized margin, then centre deviation, curvature."""
    return (item['margin']['min'], -item['cost'], -item['max_curvature'])


def plan_endpoint(config, distance, lateral, yaw, endpoint, *, view=None,
                  limits=None):
    """Evaluate one already-selected endpoint on the current observation.

    Used when a bounded :class:`ExpandedSearch` (run while stopped) found a
    candidate: the candidate is re-checked against the *current* observation
    and never reused blindly (111 section 3.2 / 4.4).
    """
    return plan(config, distance, lateral, yaw, view=view, endpoint=endpoint,
                budget=limits)


class ExpandedSearch:
    """Bounded, resumable acceptance-box expansion (plan 112 S2/S3).

    The plan-110 offline reference search covers 101x41 = 4141 endpoints.  The
    plan-112 G2 static measurement on the RDK X5 showed a 231-candidate layer
    costs tens of milliseconds there, while the docking control tick is 50 ms.
    The expansion is therefore executed as short slices *while the vehicle is
    stopped in the stop-and-revalidate window* (111 section 3.5): each control
    tick calls :meth:`advance` with a small time budget, and a candidate is only
    consumed after :func:`plan_endpoint` re-validates it on the current
    observation.

    Layer order (111 section 3.2): the previous endpoint, a deterministic
    coarse grid over the acceptance box, a local refinement around the best
    coarse candidate, then (only if nothing was found) the full box sweep.  The
    candidate count and the total compute time are both capped; exhaustion is
    reported as ``search_not_found`` / ``search_budget_exhausted`` instead of an
    unconditional unreachable claim.
    """

    def __init__(self, config, observation, *, view=None, previous=None,
                 limits=None):
        self.config = config
        self.observation = dict(observation)
        self.view = view
        self.limits = dict(SEARCH_LIMITS, **(limits or {}))
        self.envelope = observed_angle_band(config, observation)
        self.predict = _make_predictor(config, observation)
        self.rejection = {'box': 0, 'geometry': 0, 'heading': 0,
                          'envelope': 0, 'fov': 0}
        self.hits = []
        self.screened = []
        self.confirm_queue = []
        self.pending = []
        self.layer = 'coarse'
        self.checked = 0
        self.started = time.perf_counter()
        self.seconds = 0.0
        self.done = False
        self.budget_exhausted = False
        self.stop_reason = ''
        if self.envelope is None:
            self.done = True
            self.stop_reason = STATUS_OBSERVATION_UNTRUSTED
            return
        candidates = []
        if previous:
            candidates.append((float(previous.get('target_yaw_deg',
                                                  config['target_yaw_deg'])),
                               float(previous.get('target_lateral',
                                                  config['target_lateral'])),
                               False, True))
        candidates.extend((ty, tl, False, False) for ty, tl in _box_grid(
            config, int(self.limits['coarse_yaws']),
            int(self.limits['coarse_laterals'])))
        self.pending = candidates
        self.layer = 'coarse'

    # -- public ---------------------------------------------------------
    def advance(self, budget_s):
        """Run at most ``budget_s`` seconds of work; return the best so far.

        The deadline is re-checked *between* candidates and confirmations, so a
        single expensive 17-point/FOV confirmation only overshoots by its own
        duration (the sliced production loop measures the worst tick). A
        returned candidate is provisional until ``done``: finish screening
        the layer, confirm its best few candidates, then refine before the
        caller selects an endpoint for current-observation revalidation.
        """
        if self.done:
            return self.best()
        slice_started = time.perf_counter()
        deadline = slice_started+max(0., float(budget_s))
        # Only time spent inside advance() consumes the compute allowance.
        # Waiting for another control tick, fresh frame or stopped odometry is
        # bounded by DockingRun's separate wall-clock revalidation window.
        remaining = max(0., float(self.limits['total_seconds'])-self.seconds)
        total_deadline = slice_started+remaining
        cap = int(self.limits['max_candidates'])
        while not self.done:
            now = time.perf_counter()
            if now >= total_deadline:
                self.budget_exhausted = True
                self.done = True
                break
            if now >= deadline:
                break
            if self.confirm_queue:
                item = self.confirm_queue.pop(0)
                confirmed = _confirm_candidate(
                    self.config, self.observation, self.predict, item,
                    self.view, self.rejection)
                if confirmed is not None:
                    confirmed['priority_straight'] = False
                    _apply_candidate_flags(confirmed, self.limits, 'margin')
                    self.hits.append(confirmed)
                continue
            if self.pending:
                if self.checked >= cap:
                    self.budget_exhausted = True
                    self.done = True
                    break
                target_yaw, target_lat, _priority, sticky = self.pending.pop(0)
                self.checked += 1
                item = _screen_candidate(self.config, self.observation,
                                         self.predict, target_yaw, target_lat,
                                         self.view, self.envelope,
                                         self.rejection)
                if item is not None:
                    item['priority_straight'] = False
                    item['sticky'] = sticky
                    self.screened.append(item)
                continue
            if self.screened:
                # Rank the complete layer before paying for full 17-point/FOV
                # checks. Confirming each screen hit immediately would spend
                # the slice on the first edge candidate and bypass this rank.
                ordered = sorted(self.screened,
                                 key=lambda entry: entry['screen_score'],
                                 reverse=True)
                limit = max(1, int(self.limits['slice_confirm_top_candidates']))
                self.confirm_queue = ordered[:limit]
                self.screened = []
                continue
            self._next_layer()
        self.seconds += max(0., time.perf_counter()-slice_started)
        if self.done and not self.stop_reason:
            if self.budget_exhausted:
                # Keep exhaustion visible even if an earlier layer already
                # confirmed a candidate that the caller may safely re-check.
                self.stop_reason = STATUS_SEARCH_BUDGET_EXHAUSTED
            elif not self.hits:
                self.stop_reason = STATUS_SEARCH_NOT_FOUND
        return self.best()

    def best(self):
        return max(self.hits, key=_margin_key) if self.hits else None

    def stats(self):
        best = self.best()
        return {
            'layer': self.layer,
            'candidates_checked': self.checked,
            'candidate_cap': int(self.limits['max_candidates']),
            'elapsed_s': round(self.seconds, 4),
            'wall_elapsed_s': round(max(0., time.perf_counter()-self.started), 4),
            'total_limit_s': float(self.limits['total_seconds']),
            'budget_exhausted': self.budget_exhausted,
            'done': self.done,
            'candidate_ready': self.done and best is not None,
            'stop_reason': self.stop_reason,
            'hits': len(self.hits),
            'best_margin': dict(best['margin']) if best is not None else None,
            'pending_candidates': len(self.pending),
            'pending_confirmations': len(self.confirm_queue),
            'rejection': dict(self.rejection),
        }

    # -- internal -------------------------------------------------------
    def _next_layer(self):
        """Current layer fully screened/confirmed: queue the next one or stop."""
        if self.layer == 'coarse':
            if self.hits:
                best = max(self.hits, key=_margin_key)
                self.pending = [(ty, tl, False, False) for ty, tl in _box_grid(
                    self.config, int(self.limits['refine_yaws']),
                    int(self.limits['refine_laterals']),
                    yaw_center=best['target_yaw_deg'],
                    lateral_center=best['target_lateral'],
                    yaw_span_deg=float(self.limits['refine_yaw_span_deg']),
                    lateral_span_m=float(self.limits['refine_lateral_span_m']))]
                self.layer = 'refine'
                return
            if self.budget_exhausted:
                self.done = True
                return
            self.pending = [(ty, tl, False, False) for ty, tl in _box_grid(
                self.config, int(self.limits['fine_yaws']),
                int(self.limits['fine_laterals']))]
            self.layer = 'fine'
            return
        self.done = True
