import asyncio
import json
from pathlib import Path

import pytest
from aiohttp.test_utils import TestClient, TestServer
from simple_follower_ros2.docking_debug import DockingSettings, evaluate_docking_entry
from simple_follower_ros2.dock_mission import DockContext
from simple_follower_ros2.web_backend.app import create_app
from simple_follower_ros2.web_backend.streams import PoseBuffer, ScanBuffer
import test_site_service as fixtures


@pytest.mark.parametrize("strategy", ["line_v2", "legacy_v1"])
def test_frozen_yaw_limit_is_only_used_for_formal_entry(strategy, tmp_path):
    from simple_follower_ros2.docking_debug import FORWARD_STRATEGY
    fixture = fixtures.DockBindingServiceTest()
    fixture.setUp()
    try:
        fixture.settings.config['entry_max_yaw_deg'] = 15.
        fixture.settings.config['target_yaw_deg'] = -2.5
        graph = fixture.bind(forward_strategy="line_v2" if strategy == "line_v2" else FORWARD_STRATEGY)['graph']
        node = next(n for n in graph.nodes if n.id == 'c')
        before = fixture.service._dock_snapshot(node)
        settings = DockingSettings(tmp_path/'dock.json')
        fixture.service.docking_settings = settings
        observation = dict(age=.05, distance=.51, lateral=0., margin=.4, yaw_deg=-25.8)
        for angle in (25., 22.):
            settings.update_fields({'line_entry_lateral_limit_m': .05}, 'test', mission_entry_yaw_deg=angle)
            frozen = fixture.service._dock_snapshot(node)
            ctx = DockContext.from_snapshot(frozen)
            assert ctx.entry_yaw_limit_deg == angle
            assert ctx.profile_params['entry_max_yaw_deg'] == 15.
            assert frozen['snapshot_hash'] != before['snapshot_hash']
            decision = evaluate_docking_entry(ctx.profile_params, observation, entry_yaw_limit_deg=ctx.entry_yaw_limit_deg)
            assert decision['can_start'] is (angle == 25.)
            assert fixture.service.dock_preview(node)['entry_yaw_limit_deg'] == angle
            assert DockingSettings(settings.path).snapshot()['mission_entry_yaw_deg'] == angle
        assert DockContext.from_snapshot(before).entry_yaw_limit_deg is None
        config = ctx.profile_params
        for difference, allowed in ((25., True), (-25., True), (25.1, False), (-28.1, False)):
            observed = {**observation, 'yaw_deg': config['target_yaw_deg'] + difference}
            assert evaluate_docking_entry(config, observed, entry_yaw_limit_deg=25.)['can_start'] is allowed
        assert evaluate_docking_entry(config, {**observation, 'margin': .001}, entry_yaw_limit_deg=25.)['code'] == 'ENTRY_FOV_MARGIN'
    finally:
        fixture.doCleanups()


def test_diagnostic_save_is_persistent_and_compatible(tmp_path):
    async def scenario():
        fixture = fixtures.DockBindingServiceTest()
        fixture.setUp()
        try:
            service = fixture.service
            settings = service.docking_settings = DockingSettings(tmp_path/'dock.json')
            cfg = json.loads((Path(__file__).parents[1]/'parameters'/'line_stop_v2.template.json').read_text('utf-8'))
            cfg.update(enabled=True, config_id='test-corridor')
            cfg['identity'].update(map_id='test-map', map_revision=1, graph_revision=1)
            cfg['permissions'] = {'ordinary_node_ids': ['a'], 'spin_node_ids': ['a']}
            service.ordinary_config_path = str(tmp_path/'coarse.json')
            Path(service.ordinary_config_path).write_text(json.dumps(cfg), encoding='utf-8')
            app = create_app(service.command_bus, fixture.shared_status, ScanBuffer(), PoseBuffer(), site_service=service,
                             arbiter=service.arbiter, docking_settings=settings)
            async with TestClient(TestServer(app)) as client:
                async def limits():
                    reply = await client.get('/api/v1/diagnostics')
                    assert reply.status == 200
                    return (await reply.json())['thresholds']

                async def save(payload):
                    return await client.post('/api/v1/diagnostics/thresholds', json=payload)

                old = await limits()
                payload = dict(docking_entry_lateral_m=.06, coarse_capture_cross_m=.03,
                               docking_revision=old['docking_entry_lateral_m']['revision'],
                               coarse_config_hash=old['coarse_capture_cross_m']['config_hash'])
                profile_hash = settings.snapshot()['profile_hash']
                for invalid in (31, 4.9, None, True, "25"):
                    assert (await save({**payload, 'docking_entry_yaw_deg': invalid})).status == 400
                assert (await save({**payload, 'docking_entry_yaw_deg': 25})).status == 200
                new = await limits()
                assert new['docking_entry_yaw_deg']['value'] == 25.
                assert settings.snapshot()['profile_hash'] == profile_hash
                assert (await save({**payload, 'docking_entry_yaw_deg': 20})).status == 409
                payload.update(docking_revision=new['docking_entry_lateral_m']['revision'],
                               coarse_config_hash=new['coarse_capture_cross_m']['config_hash'])
                assert (await save(payload)).status == 200
                assert DockingSettings(settings.path).snapshot()['mission_entry_yaw_deg'] == 25.
                settings.save(settings.snapshot()['config'], 'debug-page')
                assert DockingSettings(settings.path).snapshot()['mission_entry_yaw_deg'] == 25.
        finally:
            fixture.doCleanups()
    asyncio.run(scenario())
