"""Plan 50 D5/D6: the maintenance tooling must be provable, not aspirational.

Covers the release manifest, the staged-package preflight, the rollback plan and
the acceptance-table export.  Everything runs against a throwaway directory; the
real repository is only read.
"""

import json
from pathlib import Path
import sys

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPTS = REPO / 'scripts'
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(REPO / 'board' / 'simple_follower_ros2'))

import importlib.util  # noqa: E402


def _load(name):
    """Load a hyphenated CLI script as a module (they are not import names)."""

    path = SCRIPTS / f'{name}.py'
    spec = importlib.util.spec_from_file_location(
        name.replace('-', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


deployment_preflight = _load('deployment-preflight')
export_mission_evidence = _load('export-mission-evidence')
source_checkpoint = _load('source_checkpoint')
from simple_follower_ros2 import implementation_id  # noqa: E402


def test_release_manifest_round_trip(tmp_path):
    target = tmp_path / 'manifest.json'
    written = implementation_id.write_manifest(path=target)
    assert written['implementation_id'].startswith('impl-')
    assert written['files']
    live = implementation_id.implementation_id()
    # A manifest generated from the live sources must name exactly them.
    assert written['implementation_id'] == live
    assert implementation_id.matches(written['implementation_id'])
    saved = json.loads(target.read_text(encoding='utf-8'))
    assert saved['implementation_id'] == live
    assert saved['schema'] == 's100.implementation/1'
    # A manifest is a record, not an authority: a stale id must not match.
    assert implementation_id.matches('impl-0000000000000000') is False


def test_stage_and_verify_a_package(tmp_path):
    staging = tmp_path / 'staging'
    staged = deployment_preflight.stage(staging)
    assert staged['implementation_id'] == implementation_id.implementation_id()
    assert (staging / 'release_manifest.json').is_file()
    result = deployment_preflight.verify(
        staging, None, REPO / 'archive' / 'backups' / 'plan50',
        require_declared=False)
    assert result['ok'] is True, result['problems']
    assert result['services_touched'] is False

    # A modified staged file must be caught before it is ever published.
    victim = (staging / 'simple_follower_ros2' / 'simple_follower_ros2'
              / 'path_guidance.py')
    victim.write_text(victim.read_text(encoding='utf-8') + '\n# tamper\n',
                      encoding='utf-8')
    broken = deployment_preflight.verify(
        staging, None, REPO / 'archive' / 'backups' / 'plan50',
        require_declared=False)
    assert broken['ok'] is False
    assert any('摘要不一致' in problem for problem in broken['problems'])


def test_rollback_plan_keeps_the_database(tmp_path):
    repo = tmp_path / 'repo'
    repo.mkdir()
    (repo / 'a.py').write_text('one\n', encoding='utf-8')
    archive = repo / source_checkpoint.ARCHIVE_RELATIVE
    first = source_checkpoint.create(repo, 'before rollback', phase='D5')
    (repo / 'a.py').write_text('two\n', encoding='utf-8')
    plan = deployment_preflight.rollback_plan(
        first['checkpoint_id'], archive, repo)
    assert plan['ok'] is True
    assert plan['database_rollback'] is False
    assert '任务数据库' in plan['database_note']
    assert plan['files_differing_now'] == ['a.py']
    assert plan['services_touched'] is False
    assert plan['steps']
    assert any('不随代码回滚' in step for step in plan['steps'])


def test_rollback_refuses_a_broken_checkpoint(tmp_path):
    repo = tmp_path / 'repo'
    repo.mkdir()
    (repo / 'a.py').write_text('one\n', encoding='utf-8')
    archive = repo / source_checkpoint.ARCHIVE_RELATIVE
    created = source_checkpoint.create(repo, 'corrupt me')
    directory = Path(created['directory'])
    (directory / 'source.zip').write_bytes(b'broken')
    with pytest.raises(deployment_preflight.PreflightError):
        deployment_preflight.rollback_plan(created['checkpoint_id'], archive,
                                          repo)


def test_config_template_never_becomes_site_ready():
    healthy, detail = deployment_preflight._config_health()
    assert healthy is True, detail
    template = json.loads((REPO / 'board' / 'simple_follower_ros2'
                           / 'parameters' / 'line_stop_v2.template.json')
                          .read_text(encoding='utf-8'))
    from simple_follower_ros2.ordinary_arrival import (
        line_stop_config_from_dict)
    config = line_stop_config_from_dict(template)
    assert config.site_ready() is False
    assert config.readiness()['test_only_evidence'] is False


def _evidence(mission_id, state, stops, profile='nav_line_stop_v2'):
    return {
        'schema': 's100.mission-evidence/1',
        'mission': {'id': mission_id, 'state': state, 'kind': 'NAV_ONLY',
                    'reason_code': '' if state == 'SUCCEEDED' else 'ROUTE_FAILED',
                    'trigger_code': '', 'failure_phase': '',
                    'stop_confirmed': state == 'SUCCEEDED'},
        'route': {'guidance_policy': 'line_capture_v1',
                  'contract_version': '50.1',
                  'implementation_id': 'impl-x',
                  'config_hash': 'abc'},
        'identity': {'execution_profile': profile,
                     'guidance_policy': 'line_capture_v1',
                     'contract_version': '50.1',
                     'implementation_id': 'impl-x',
                     'config_hash': 'abc'},
        'summary': {
            'node_count': 3,
            'nodes_confirmed': sum(1 for stop in stops
                                   if stop.get('confirmed')),
            'max_correction_entries': 1,
            'node_stops': stops,
        },
    }


def test_acceptance_table_counts_failures():
    ok = _evidence('m-1', 'SUCCEEDED', [
        {'node_id': 'n2', 'point_index': 1, 'target_yaw_rad': 0.0,
         'e_long_m': 0.02, 'e_lat_m': 0.001, 'e_yaw_deg': 0.2,
         'correction_entries': 0, 'correction_seconds': 0.0,
         'confirmed': True, 'revoked': False},
    ])
    bad = _evidence('m-2', 'FAILED', [])
    bad['summary']['node_count'] = 3
    nodes = (export_mission_evidence.node_rows(ok)
             + export_mission_evidence.node_rows(bad))
    table = export_mission_evidence.aggregate(nodes)
    by_node = {row['node_id']: row for row in table}
    assert by_node['n2']['attempts'] == 1
    assert by_node['n2']['confirmed'] == 1
    # The failed mission appears as a node-less attempt: it is counted, not
    # silently dropped from the success rate.
    assert by_node[None]['attempts'] == 1
    assert by_node[None]['failed'] == 1
    assert by_node[None]['success_rate'] == 0.0
    missions = export_mission_evidence.mission_rows(bad)
    assert missions['state'] == 'FAILED'
    assert missions['execution_profile'] == 'nav_line_stop_v2'
