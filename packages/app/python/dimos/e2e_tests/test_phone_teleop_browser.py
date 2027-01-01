# Copyright 2026-2027 Dimensional Inc.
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


@pytest.mark.parametrize("route", ["/teleop", "/static/index.html"])
@pytest.mark.parametrize(
    "module_type, expected",
    [
        (SimplePhoneTeleop, [-5, 0, -10, 0, -15, 0, -20, 0]),
        (PhoneTeleopModule, [-15, 0]),
    ],
)
def test_phone_sends_only_fresh_samples_and_always_releases(
    chromium_page: Page, module_type: type[PhoneTeleopModule], expected: list[int], route: str
) -> None:
    module = module_type(input_timeout_s=0.1)
    try:
        with TestClient(module._web_server.app) as client:
            html = client.get(route).text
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
        window.timestamps = [];
        window.WebSocket = class {
            static OPEN = 1;
            constructor() {
                this.readyState = 1;
                window.dropConnection = () => { this.readyState = 3; this.onclose(); };
                queueMicrotask(() => this.onopen());
            }
            close() { this.readyState = 2; window.finishClose = () => this.onclose(); }
            send(message) {
                sent.push(message.twist?.linear.y ?? message.data);
                if (message.twist) {
                    const { sec, nsec } = message.header.stamp;
                    timestamps.push(sec * 1000 + nsec / 1_000_000);
                }
            }
        };
        window.setInterval = callback => { window.tick = callback; };
    }""")
    page.set_content(html)
    page.click("#start-btn")
    page.click("#ws-btn")
    button = page.locator("#teleop-btn")
    page.evaluate("""() => {
        let now = 0;
        window.expire = () => { now += 200; };
        performance.now = () => now;
        Date.now = () => 1_700_000_000_000 + now;
        window.sensor = (type, values) => {
            const event = Object.assign(new Event(type), values);
            Object.defineProperty(event, "timeStamp", { value: now });
            dispatchEvent(event);
        }
        window.readSensors = (beta, rotationRate) => {
            now += 20;
            sensor("deviceorientation", { beta, gamma: 0 });
            sensor("devicemotion", { rotationRate });
        };
        window.sample = (beta, rotationRate) => {
            readSensors(beta, rotationRate);
            tick();
            tick();  // A second timer tick alone must never resend an old sample.
        }
        // The orientation can expire before its first send, even without a gyro.
        readSensors(0, { alpha: 0 });
        expire();
    }""")
    button.dispatch_event("pointerdown")
    assert button.text_content() == "NO FRESH SAMPLE - PRESS AGAIN"
    page.evaluate("""() => {
        tick();
        sample(-5, null);
        sample(-10, { alpha: null, beta: null, gamma: null });
        sample(-15, { alpha: 0, beta: 0, gamma: 0 });
        // A fresh reading of one type cannot refresh an expired reading of the other.
        sensor("devicemotion", { rotationRate: { alpha: 60 } });
        tick();
        expire();
        sensor("deviceorientation", { beta: -20, gamma: 0 });
        tick();
        expire();
        sensor("devicemotion", { rotationRate: { alpha: 60 } });
        tick();
    }""")
    button.dispatch_event("pointerup")
    assert page.evaluate("sent") == expected

    page.evaluate("readSensors(0, { alpha: 0 })")
    button.dispatch_event("pointerdown")
    page.click("#start-btn")  # Stop Sensors must release even without a fresh sample.
    assert page.evaluate("sent") == [*expected, 0, 1, 0]

    page.click("#start-btn")
    page.evaluate("readSensors(0, { alpha: 0 })")
    button.dispatch_event("pointerdown")
    page.click("#ws-btn")  # Disconnect while held, then reconnect without a new press.
    page.click("#ws-btn")
    page.evaluate("sample(-25, { alpha: 0, beta: 0, gamma: 0 })")
    assert page.evaluate("sent") == [*expected, 0, 1, 0, 0, 1, 0, -25, 0]

    button.dispatch_event("pointerdown")
    # The latest idle sample is already on the server. Engage at that pose.
    assert page.evaluate("sent") == [*expected, 0, 1, 0, 0, 1, 0, -25, 0, 1]
    page.evaluate("finishClose()")
    page.evaluate("sample(-30, { alpha: 0, beta: 0, gamma: 0 })")
    assert page.evaluate("sent") == [*expected, 0, 1, 0, 0, 1, 0, -25, 0, 1, -30, 1]

    # Lose the active connection while held, without pressing Disconnect.
    page.evaluate("dropConnection()")
    assert page.locator("#ws-status").text_content() == "WS: disconnected"
    assert button.text_content() == "HOLD TO TELEOP"
    page.click("#ws-btn")
    page.evaluate("sample(-35, { alpha: 0, beta: 0, gamma: 0 })")
    assert page.evaluate("sent") == [*expected, 0, 1, 0, 0, 1, 0, -25, 0, 1, -30, 1, -35, 0]
    timestamps = page.evaluate("timestamps")
    assert len(timestamps) == len(expected) // 2 + 5
    assert timestamps == sorted(set(timestamps))

    # Press between ticks. Tilting and returning to level must not reverse the robot.
    page.evaluate("readSensors(0, { alpha: 0 })")
    button.dispatch_event("pointerdown")
    page.evaluate("sample(-15, { alpha: 0 }); sample(0, { alpha: 0 })")
    button.dispatch_event("pointerup")
    assert page.evaluate("sent.slice(-7)") == [0, 1, -15, 1, 0, 1, 0]

    # Losing orientation updates must end tracking even while the button stays down.
    button.dispatch_event("pointerdown")
    assert button.text_content() == "TRACKING..."
    page.evaluate("expire(); tick(); sample(-15, { alpha: 0 })")
    assert button.text_content() == "HOLD TO TELEOP"
    assert page.evaluate("sent.slice(-4)") == [1, 0, -15, 0]
