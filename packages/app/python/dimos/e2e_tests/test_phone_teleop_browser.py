# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""Drive the phone page with synthetic sensor events and capture the outgoing samples."""

from fastapi.testclient import TestClient
import pytest

from dimos.teleop.phone.phone_extensions import SimplePhoneTeleop
from dimos.teleop.phone.phone_teleop_module import PhoneTeleopModule

pytest.importorskip("playwright")

from playwright.sync_api import Page

pytestmark = pytest.mark.web_browser

# Keep the real page and sensor callbacks. Inspect messages before binary encoding.
_MESSAGES = """
class Message {
    constructor(fields) { Object.assign(this, fields); }
    encode() { return this; }
}
export const std_msgs = { Header: Message, Time: Message, Bool: Message };
export const geometry_msgs = { TwistStamped: Message, Twist: Message, Vector3: Message };
"""


@pytest.mark.parametrize(
    "module_type, expected",
    [
        (SimplePhoneTeleop, [-5, 1, -10, 1, -15, 1, 0]),
        (PhoneTeleopModule, [-15, 1, 0]),
    ],
)
def test_phone_sends_only_fresh_samples_and_always_releases(
    chromium_page: Page, module_type: type[PhoneTeleopModule], expected: list[int]
) -> None:
    module = module_type()
    try:
        with TestClient(module._web_server.app) as client:
            html = client.get("/teleop").text
    finally:
        module.stop()

    page = chromium_page
    page.route(
        "**/msgs@*",
        lambda route: route.fulfill(
            body=_MESSAGES,
            content_type="text/javascript",
            headers={"Access-Control-Allow-Origin": "*"},
        ),
    )
    page.evaluate("""() => {
        window.sent = [];
        window.WebSocket = class {
            static OPEN = 1;
            constructor() { this.readyState = 1; queueMicrotask(() => this.onopen()); }
            send(message) { sent.push(message.twist?.linear.y ?? message.data); }
        };
        window.setInterval = callback => { window.tick = callback; };
    }""")
    page.set_content(html)
    page.click("#start-btn")
    page.click("#ws-btn")
    button = page.locator("#teleop-btn")
    button.dispatch_event("pointerdown")
    page.evaluate("""() => {
        function sample(beta, rotationRate) {
            dispatchEvent(Object.assign(new Event("deviceorientation"), { beta, gamma: 0 }));
            dispatchEvent(Object.assign(new Event("devicemotion"), { rotationRate }));
            tick();
            tick();  // A second timer tick alone must never resend an old sample.
        }
        sample(-5, null);
        sample(-10, { alpha: null, beta: null, gamma: null });
        sample(-15, { alpha: 0, beta: 0, gamma: 0 });
    }""")
    button.dispatch_event("pointerup")
    assert page.evaluate("sent") == expected
