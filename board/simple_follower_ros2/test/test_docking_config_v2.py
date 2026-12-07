"""Schema-2 configuration, migration, entry evaluation and calibration store."""

import json

import pytest

from simple_follower_ros2.docking_debug import (
    DEFAULTS, CalibrationStore, DockingSettings, EntryTracker,
    evaluate_docking_entry, migrate_config, validate_config)

LEGACY = {key: value for key, value in DEFAULTS.items() if key in (
    'marker_id', 'marker_size', 'target_distance', 'target_lateral',
    'target_yaw_deg', 'distance_tolerance', 'lateral_tolerance',
    'yaw_tolerance_deg', 'linear_gain', 'angular_gain', 'max_linear',
    'max_angular', 'stable_seconds', 'lost_timeout', 'abort_timeout',
    'max_duration', 'front_stop_distance')}


def test_legacy_schema_is_migrated_with_explicit_defaults():
    legacy = {**LEGACY, 'target_distance': .55, 'marker_id': 7}
    config, migrated = migrate_config(legacy)
    assert migrated is True
    assert config['target_distance'] == .55
    assert config['marker_id'] == 7
    assert config['entry_max_range'] == DEFAULTS['entry_max_range']
    assert config['entry_max_lateral'] == DEFAULTS['entry_max_lateral']
    assert config['final_max_linear'] == DEFAULTS['final_max_linear']
    assert set(config) == set(DEFAULTS)


def test_unknown_or_partial_schema_is_rejected():
    with pytest.raises(ValueError):
        migrate_config({**DEFAULTS, 'extra': 1})
    with pytest.raises(ValueError):
        migrate_config({'marker_id': 582})


def test_legacy_out_of_range_value_is_kept_and_flagged(tmp_path):
    path = tmp_path / 'docking_debug.json'
    path.write_text(json.dumps({**LEGACY, 'max_linear': .06}), 'utf-8')
    settings = DockingSettings(path)
    snapshot = settings.snapshot()
    assert snapshot['config']['max_linear'] == .06  # not clamped
    assert snapshot['error'] and snapshot['review']
    assert snapshot['review'][0]['field'] == 'max_linear'
    assert (tmp_path / 'docking_debug.schema1.bak.json').exists()
    saved = json.loads(path.read_text('utf-8'))
    assert saved['schema_version'] == 2
    assert saved['config']['max_linear'] == .06


def test_v2_file_keeps_revision_and_hash(tmp_path):
    path = tmp_path / 'docking_debug.json'
    path.write_text(json.dumps({
        'schema_version': 2, 'revision': 7, 'config': DEFAULTS,
        'config_hash': 'old'}), 'utf-8')
    settings = DockingSettings(path)
    snapshot = settings.snapshot()
    assert snapshot['revision'] == 7
    assert snapshot['error'] == ''
    assert len(snapshot['config_hash']) == 16
    settings.save(DEFAULTS, 'req')
    assert DockingSettings(path).snapshot()['revision'] == 8


def test_power_settings_migrate_and_keep_the_formal_profile_revision(tmp_path):
    path = tmp_path / 'docking_debug.json'
    legacy = {key: value for key, value in DEFAULTS.items()
              if not key.startswith('v2_')}
    legacy.update(max_linear=.02, final_max_linear=.02)
    path.write_text(json.dumps({'revision': 7, 'config': legacy}), 'utf-8')
    settings = DockingSettings(path)
    original = settings.snapshot()
    assert original['config']['v2_far_speed'] == .02
    assert original['config']['v2_near_speed'] == .02
    assert original['profile_revision'] == 7
    settings.save({**original['config'], 'v2_far_speed': .20}, 'speed')
    updated = DockingSettings(path).snapshot()
    assert updated['revision'] == 8
    assert updated['config_hash'] != original['config_hash']
    assert updated['profile_revision'] == 7
    assert updated['profile_hash'] == original['profile_hash']


def test_relationship_validation():
    with pytest.raises(ValueError):
        validate_config({**DEFAULTS, 'target_distance': .95,
                         'entry_max_range': .90})
    with pytest.raises(ValueError):
        validate_config({**DEFAULTS, 'final_max_linear': .03,
                         'max_linear': .02})
    with pytest.raises(ValueError):
        validate_config({**DEFAULTS, 'target_lateral': .25,
                         'entry_max_lateral': .20})
    with pytest.raises(ValueError):
        validate_config({**DEFAULTS, 'target_gap': .001})
    with pytest.raises(ValueError):
        validate_config({**DEFAULTS, 'target_yaw_deg': 21,
                         'entry_max_yaw_deg': 20})


def test_evaluation_blocks_without_observation_or_health():
    missing = evaluate_docking_entry(DEFAULTS, None, {}, stable=True)
    assert missing['can_start'] is False
    assert missing['code'] == 'TARGET_NOT_SEEN'
    health = {'blockers': [{'code': 'ESTOP', 'message': '急停锁定中',
                            'field': ''}]}
    blocked = evaluate_docking_entry(
        DEFAULTS, {'distance': .8, 'lateral': 0., 'yaw_deg': 0.,
                   'age': .05, 'stamp': 1}, health, stable=True)
    assert blocked['code'] == 'ESTOP'


def test_evaluation_reports_fov_margin_and_near_limit():
    observation = {'distance': .3, 'lateral': .19, 'yaw_deg': 0.,
                   'age': .05, 'stamp': 3,
                   'corners': [[10, 20], [630, 20], [630, 460], [10, 460]],
                   'margin': .015}
    result = evaluate_docking_entry(DEFAULTS, observation, {}, stable=True)
    codes = [item['code'] for item in result['blockers']]
    assert 'ENTRY_FOV_MARGIN' in codes
    near_config = {**DEFAULTS, 'target_distance': .08, 'final_zone': .05,
                   'distance_tolerance': .01}
    near = evaluate_docking_entry(
        near_config,
        {'distance': .8, 'lateral': 0., 'yaw_deg': 0., 'age': .05,
         'stamp': 4}, {}, stable=True)
    assert 'TARGET_NEAR_UNVALIDATED' in [
        item['code'] for item in near['blockers']]
    calibrated = evaluate_docking_entry(
        near_config,
        {'distance': .8, 'lateral': 0., 'yaw_deg': 0., 'age': .05,
         'stamp': 5}, {},
        geometry_info={'calibration_valid': True, 'validated_min_z': .05},
        stable=True)
    assert 'TARGET_NEAR_UNVALIDATED' not in [
        item['code'] for item in calibrated['blockers']]


def test_manual_entry_yaw_warns_but_other_entry_checks_still_apply():
    config = {**DEFAULTS, 'entry_max_yaw_deg': 15., 'target_yaw_deg': -2.5}
    observation = {'age': .05, 'distance': .51, 'lateral': 0.,
                   'yaw_deg': 13.4, 'margin': .4}
    formal = evaluate_docking_entry(config, observation)
    manual = evaluate_docking_entry(config, observation, require_entry_yaw=False)
    assert formal['code'] == 'ENTRY_YAW_EXCEEDED'
    assert manual['can_start']
    warning = next(w for w in manual['warnings'] if w['code'] == 'DEBUG_ENTRY_YAW')
    assert warning['measured'] == pytest.approx(15.9)
    observation['margin'] = .001
    assert evaluate_docking_entry(
        config, observation, require_entry_yaw=False)['code'] == 'ENTRY_FOV_MARGIN'


def test_entry_tracker_needs_distinct_frames_and_duration():
    tracker = EntryTracker()
    for index in range(5):
        tracker.observe(1000 + index, True, 10. + index * .05)
    assert tracker.stable(DEFAULTS, 10.2) is False  # only 0.2 s elapsed
    tracker.observe(1005, True, 10.6)
    assert tracker.stable(DEFAULTS, 10.6) is True
    tracker.observe(1006, False, 10.7)
    assert tracker.stable(DEFAULTS, 10.7) is False
    tracker.reset()
    assert tracker.stable(DEFAULTS, 10.7) is False


def test_calibration_store_requires_three_points_and_detects_change(tmp_path):
    store = CalibrationStore(tmp_path / 'cal.json', clock=lambda: 1.)
    assert store.fit('hash')['valid'] is False
    for gap, z in ((.08, .15), (.04, .11), (.02, .09)):
        store.add_point(gap, z)
    model = store.fit('hash')
    assert model['valid'] is True
    assert model['points'][0]['offset_m'] == pytest.approx(.07, abs=1e-6)
    assert all(abs(point['residual_m']) < .001 for point in model['points'])
    assert CalibrationStore(
        tmp_path / 'cal.json').snapshot()['model']['offset_m'] == \
        pytest.approx(.07, abs=1e-6)
    store.add_point(.081, .151, yaw_deg=0., margin=.2)
    with pytest.raises(ValueError):
        store.add_point(.31, .4)
    store.reset()
    assert store.snapshot()['model'] is None


def test_calibration_rejects_repeated_gap_and_tilted_tag(tmp_path):
    store = CalibrationStore(tmp_path / 'cal.json', clock=lambda: 1.)
    store.add_point(.08, .15)
    with pytest.raises(ValueError) as repeated:
        store.add_point(.08, .12)
    assert '与上一点相同' in str(repeated.value)
    with pytest.raises(ValueError) as tilted:
        store.add_point(.04, .12, yaw_deg=9.4)
    assert '姿态角' in str(tilted.value)
    assert store.snapshot()['points'][0]['gap_m'] == .08
    store.add_point(.04, .11)
    assert store.remove_last() == 1
    assert len(store.snapshot()['points']) == 1
    with pytest.raises(ValueError):
        store.remove_last()
        store.remove_last()


def test_fit_points_carry_residual_and_worst_index():
    from simple_follower_ros2 import docking_geometry
    points = [{'gap_m': .08, 'z_m': .15},
              {'gap_m': .05, 'z_m': .16},
              {'gap_m': .02, 'z_m': .09}]
    model = docking_geometry.fit_calibration(points, 'hash')
    assert len(model['points']) == 3
    assert model['points'][1]['residual_m'] == pytest.approx(.0267, abs=1e-3)
    assert model['worst_point'] == 1
    assert model['valid'] is False
