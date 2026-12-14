"""Check that the operator never sees a previous good score as a fresh result."""

import asyncio
from functools import partial
import time
from unittest.mock import Mock, patch

from aiohttp import web
from playwright.async_api import async_playwright, expect

import line_stop_ui_fixture as fixture


async def main():
    # Keep the actual station routes, WebSocket and role checks. Replace only
    # the worker that consumes real laser data and the snapshots it produces.
    quality = Mock()
    quality.request.return_value = None
    create = partial(fixture.create_app, localization_quality=quality)
    with patch.object(fixture, 'create_app', create):
        app, directory = fixture.build()
    status = app['service'].shared_status

    def publish(**values):
        snapshot = dict(level='good', score=95, baseline_score=95, delta=0,
                        age_s=0, checked_at=time.time(), metrics={'match_ratio': .95})
        snapshot.update(values)
        status.update({'localization_quality': snapshot})

    runner = web.AppRunner(app, keepalive_timeout=.15)
    await runner.setup()
    listener = web.TCPSite(runner, '127.0.0.1', 0)
    await listener.start()
    try:
        async with async_playwright() as pw:
            browser = await pw.chromium.launch(channel='msedge', headless=True)
            page = await browser.new_page(viewport={'width': 375, 'height': 820})
            publish()
            await page.goto('http://127.0.0.1:' + str(runner.addresses[0][1]))
            await page.locator('[data-wb-tab="missions"]').click()
            card = page.locator('.location-check')
            grade = page.locator('#wbLocationGrade')
            button = page.locator('#wbLocationCheck')
            baseline = page.locator('#wbLocationBaseline')
            await expect(grade).to_contain_text('95 分')
            await expect(baseline).to_have_text('同位基准 95 分，持平')
            await card.locator('summary').click()
            await expect(card).to_contain_text('95.0%')
            publish(level='converging', score=None, metrics={'amcl_updates': 0})
            await expect(grade).to_have_text('待收敛')
            await expect(card).to_contain_text('0 帧')
            await expect(baseline).to_be_hidden()
            publish(level='converging', score=None,
                    metrics={'amcl_updates': 1, 'fit_score': 71, 'ambiguous': True})
            await expect(grade).to_have_text('待收敛 · 贴合参考 71 分')
            await expect(card).to_have_attribute('data-level', 'converging')
            await expect(card).to_contain_text('点云贴合分')
            await expect(card).to_contain_text('AMCL 更新帧数')
            await expect(baseline).to_be_hidden()
            await expect(button).to_be_enabled()
            async with page.expect_response('**/api/v1/localization/check') as response:
                await button.click()
            assert (await response.value).status == 202
            quality.request.assert_called_once_with()
            await expect(grade).to_contain_text('检查中')
            await expect(button).to_be_disabled()
            publish(level='poor', score=51, delta=-44, reason='请重新定位')
            await expect(card).to_contain_text('下降 44 分')
            await expect(card).to_contain_text('请重新定位')
            publish(level='unknown', score=83, delta=-12,
                    reason='附近有多组相似匹配', metrics={'amcl_age_s': 7.8, 'ambiguous': True})
            await expect(grade).to_have_text('位姿多解 · 贴合参考 83 分')
            await expect(card).to_have_attribute('data-level', 'unknown')
            await expect(baseline).to_be_hidden()
            await expect(card).not_to_contain_text('下降')
            await expect(card).to_contain_text('7.8 s')
            publish(level='unknown', score=None, metrics={'ambiguous': True, 'fit_score': 85})
            await expect(grade).to_have_text('位姿多解 · 贴合参考 85 分')
            await expect(baseline).to_be_hidden()
            publish(level='fair', score=72, delta=None, metrics={'fit_score': 80})
            await expect(grade).to_have_text('一般 · 贴合 72 分')
            await expect(baseline).to_be_hidden()
            publish(age_s=18)
            await expect(grade).to_have_text('已过期')
            await expect(baseline).to_be_hidden()
            publish(level='unknown', score=92, metrics={'fit_score': 80}, reason='方向特征不足')
            await expect(grade).to_have_text('证据不足')
            await expect(card).not_to_contain_text('点云贴合分')
            await expect(card).to_contain_text('方向特征不足')
            assert not app['runner'].commands, app['runner'].commands
            await page.close()
            await browser.close()
    finally:
        app['runner']._task.cancel()
        await runner.cleanup()
        app['harness'].shutdown()
        app['store'].close()
        directory.cleanup()


if __name__ == '__main__':
    asyncio.run(main())
