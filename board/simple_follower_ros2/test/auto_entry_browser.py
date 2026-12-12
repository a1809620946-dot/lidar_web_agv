"""Exercise the real single-target task form on a private simulated station."""
import asyncio
import time

from aiohttp import web
from playwright.async_api import async_playwright

import line_stop_ui_fixture as fixture


async def main():
    app, directory = fixture.build()
    service = app['service']
    harness = app['harness']
    # Physically off graph. Ordinary point-to-point fixture placement is unnecessary.
    app['runner']._place_at_start = lambda _ident: None
    harness.plant.place(-2., .18, 0.)

    async def status_context(_):
        async def publish():
            while True:
                now = time.monotonic()
                service.shared_status.update(dict(state=harness.controller.state, mode='TOPOLOGY',
                    pose_confirmed=True, pose_required=False, tf_fresh=True, scan_fresh=True,
                    base_fresh=True, status_mono=now, mission_id=harness.controller.mission_id,
                    tf=dict(map_pose=[harness.plant.x, harness.plant.y, harness.plant.yaw], pose_query_mono=now)))
                await asyncio.sleep(.05)
        task = asyncio.create_task(publish())
        yield
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)

    app.cleanup_ctx.append(status_context)
    runner = web.AppRunner(app)
    await runner.setup()
    listener = web.TCPSite(runner, '127.0.0.1', 0)
    await listener.start()
    url = 'http://127.0.0.1:' + str(runner.addresses[0][1])
    try:
        async with async_playwright() as pw:
            browser = await pw.chromium.launch(channel='msedge', headless=True)
            page = await browser.new_page()
            dialogs, creates, errors = [], [], []
            async def confirm(dialog):
                dialogs.append(dialog.message)
                if len(dialogs) == 1:
                    await dialog.dismiss()
                else:
                    await dialog.accept()
            page.on('dialog', confirm)
            page.on('pageerror', lambda error: errors.append(str(error)))
            page.on('request', lambda r: creates.append(r.post_data_json)
                    if r.method == 'POST' and r.url == url+'/api/v1/missions' else None)
            await page.goto(url)
            await page.locator('[data-wb-tab="missions"]').click()
            await page.select_option('#wbAutoGoal', 'n3')
            if await page.input_value('#wbExecutionProfile') != 'nav_line_stop_v25':
                await page.select_option('#wbExecutionProfile', 'nav_line_stop_v25')
                # The ordinary profile selector previews its own route on the topology tab.
                await page.wait_for_selector('[data-wb-tab="topology"].is-selected')
                await page.locator('[data-wb-tab="missions"]').click()
            assert await page.eval_on_selector('#wbAutoGoal', """el => el.closest('.workbench-card')
                .previousElementSibling.textContent.includes('运动准备') &&
                el.closest('.workbench-card').nextElementSibling.querySelector('#wbStartNode') !== null""")
            await page.click('#wbAutoNavigate', timeout=12000)
            await page.wait_for_function("!document.querySelector('#wbAutoNavigate').disabled")
            assert len(dialogs) == 1 and not creates, (dialogs,creates,errors)
            async with page.expect_response(lambda r: r.request.method=='POST' and
                    r.url == url+'/api/v1/missions', timeout=15000) as accepted:
                await page.click('#wbAutoNavigate')
            response = await accepted.value
            body = await response.json()
            assert response.ok, body
            row = body['mission']
            assert len(creates)==1 and creates[0]['start_node']=='n1'
            assert row['route']['topology_entry']['mode']=='off_graph'
            assert row['route']['node_ids']==['n1','n2','n3']
            for _ in range(600):
                row = app['store'].get_mission(row['id'])
                if row['state'] in ('SUCCEEDED','FAILED','CANCELED'):
                    break
                await asyncio.sleep(.05)
            assert row['state']=='SUCCEEDED' and row['stop_confirmed'], (row['state'],row['reason_message'])
            assert not errors,errors
            print('UI: card order correct, canceled preview sent zero missions; confirmed preview sent one mission.')
            print('Off-graph -> n1 -> n2 -> n3, V2.5, SUCCEEDED with confirmed stop.')
            await browser.close()
    finally:
        app['runner']._task.cancel()
        await runner.cleanup()
        harness.shutdown()
        app['store'].close()
        directory.cleanup()


if __name__ == '__main__':
    asyncio.run(main())
