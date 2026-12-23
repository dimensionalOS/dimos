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

"""A phone that holds the button and then goes away must not keep the robot moving."""

from collections.abc import Iterator
import time

from fastapi.testclient import TestClient
import pytest
from pytest_mock import MockerFixture
from starlette.testclient import WebSocketTestSession

from dimos.msgs.geometry_msgs.TwistStamped import TwistStamped
from dimos.msgs.std_msgs.Bool import Bool
from dimos.teleop.phone import phone_teleop_module
from dimos.teleop.phone.phone_teleop_module import PhoneTeleopModule
from dimos.utils.testing.waiting import wait_until

INPUT_TIMEOUT_S = 0.2


@pytest.fixture
def module() -> Iterator[PhoneTeleopModule]:
    module = PhoneTeleopModule(input_timeout_s=INPUT_TIMEOUT_S)
    module._start_control_loop()
    try:
        yield module
    finally:
        module.stop()


def _hold_and_tilt(phone: WebSocketTestSession, published: list[TwistStamped]) -> None:
    """Engage level, then pitch the phone forward until the module drives."""
    phone.send_bytes(TwistStamped(linear=[0.0, 0.0, 0.0]).lcm_encode())
    phone.send_bytes(Bool(True).lcm_encode())
    wait_until(lambda: len(published) > 0, timeout=2.0, interval=0.01)
    phone.send_bytes(TwistStamped(linear=[0.0, -15.0, 0.0]).lcm_encode())
    wait_until(lambda: published[-1].linear.x > 0.0, timeout=2.0, interval=0.01)


@pytest.mark.parametrize(
    "disconnect, limit_s, reason",
    [
        (False, INPUT_TIMEOUT_S, f"no input for {INPUT_TIMEOUT_S} s"),
        (True, 0.0, "the phone disconnected"),
    ],
    ids=["silent", "disconnected"],
)
def test_a_phone_that_goes_away_stops_the_robot(
    module: PhoneTeleopModule,
    mocker: MockerFixture,
    disconnect: bool,
    limit_s: float,
    reason: str,
) -> None:
    warning = mocker.patch.object(phone_teleop_module.logger, "warning")
    published: list[TwistStamped] = []
    mocker.patch.object(module, "_publish_msg", side_effect=published.append)

    with (
        TestClient(module._web_server.app) as client,
        client.websocket_connect("/ws") as phone,
    ):
        _hold_and_tilt(phone, published)
        left_at = time.monotonic()
        if disconnect:
            phone.close()
        wait_until(lambda: published[-1].is_zero(), timeout=2.0, interval=0.01)
        stopped_after = time.monotonic() - left_at
        count = len(published)
        time.sleep(0.1)

    # One control period and the scheduling of the threads come on top of the limit.
    assert stopped_after < limit_s + 0.2
    assert len(published) == count
    warning.assert_called_once_with("Phone teleop stops the robot", reason=reason)
