from pathlib import Path

import pytest

playwright = pytest.importorskip('playwright.sync_api')

AUTH_SCRIPT = Path(__file__).parents[1] / 'simple_follower_ros2/web/auth.js'
SITE = 'http://s100.test'


@pytest.fixture(scope='module')
def browser():
    with playwright.sync_playwright() as runner:
        try:
            instance = runner.chromium.launch(channel='msedge')
        except playwright.Error as error:
            pytest.skip(f'Edge browser unavailable: {error}')
        yield instance
        instance.close()


@pytest.fixture
def login_page(browser):
    page = browser.new_page()
    requests = []

    def route_request(route):
        endpoint = route.request.url.removeprefix(SITE)
        if endpoint == '/':
            route.fulfill(body='<meta charset="utf-8"><script defer src="/auth.js"></script>',
                          content_type='text/html; charset=utf-8')
        elif endpoint == '/auth.js':
            route.fulfill(path=AUTH_SCRIPT, content_type='application/javascript')
        elif endpoint == '/api/v1/auth/login':
            data = route.request.post_data_json
            requests.append(data)
            if data['password'] == 'fixture-valid':
                route.fulfill(json={'role': 'admin'})
            elif data['password'] == 'fixture-network-error':
                route.abort()
            else:
                route.fulfill(status=401, json={'message': 'bad credentials'})
        elif endpoint == '/api/v1/auth/session' and requests and requests[-1]['password'] == 'fixture-valid':
            route.fulfill(json={'enabled': True, 'role': 'admin', 'csrf_token': 'fixture-token'})
        else:
            route.fulfill(status=401, json={'message': 'login required'})

    page.route(f'{SITE}/**', route_request)
    page.goto(SITE)
    yield page, requests
    page.close()


def background_requests(page):
    page.evaluate("""Promise.allSettled([
        s100Api('/api/v1/status'),
        s100Api('/api/v1/docking'),
        s100Api('/api/v1/diagnostics'),
    ])""")
    page.wait_for_timeout(100)


@pytest.mark.parametrize('navigation', ['mouse', 'keyboard'])
def test_unauthorized_polling_does_not_steal_password_focus(login_page, navigation):
    page, _ = login_page
    username, password = page.locator('#loginUser'), page.locator('#loginPassword')
    playwright.expect(username).to_be_focused()
    username.fill('operator')
    if navigation == 'keyboard':
        username.press('Tab')
    else:
        password.click()
    page.keyboard.type('start')
    background_requests(page)
    playwright.expect(password).to_be_focused()
    page.keyboard.type('-finish')
    playwright.expect(password).to_have_value('start-finish')
    playwright.expect(username).to_have_value('operator')


@pytest.mark.parametrize('invalid_password', ['fixture-invalid', 'fixture-network-error'])
def test_login_failure_survives_polling_and_can_be_retried(login_page, invalid_password):
    page, requests = login_page
    page.locator('#loginUser').fill('operator')
    password = page.locator('#loginPassword')
    password.fill(invalid_password)
    password.press('Enter')
    error = page.locator('#loginError')
    playwright.expect(error).not_to_be_empty()
    saved_error = error.inner_text()
    background_requests(page)
    playwright.expect(error).to_have_text(saved_error)
    playwright.expect(page.get_by_role('button', name='登录')).to_be_enabled()
    password.fill('fixture-valid')
    with page.expect_navigation():
        password.press('Enter')
    page.wait_for_function('window.S100_AUTH?.loaded')
    playwright.expect(page.locator('#authOverlay')).to_have_count(0)
    assert page.evaluate('window.S100_AUTH.role') == 'admin'
    assert len(requests) == 2


def test_double_submit_sends_only_one_request(login_page):
    page, requests = login_page
    page.locator('#loginUser').fill('operator')
    page.locator('#loginPassword').fill('fixture-invalid')
    page.evaluate("""() => {
        const form = document.querySelector('#loginForm');
        form.requestSubmit();
        form.requestSubmit();
    }""")
    playwright.expect(page.locator('#loginError')).to_have_text('bad credentials')
    assert len(requests) == 1
