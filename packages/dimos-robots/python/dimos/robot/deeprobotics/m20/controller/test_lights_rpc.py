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

"""set_lights() sends a light request with its own id and returns True once the controller says it sent that request on."""

from collections.abc import Callable
import json
import threading
from typing import Any

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.String import String
from dimos.robot.deeprobotics.m20.controller.module import M20ControllerApi
from dimos.robot.deeprobotics.m20.controller.service import M20ControllerClientConfig


class FakeController(M20ControllerApi, Module):
    """The ports in memory: a light request is sent on at once, or held until the test delivers it when `hold` is on."""

    config: M20ControllerClientConfig

    @rpc
    def start(self) -> None:
        self.watchers: dict[str, list[Callable[[Any], None]]] = {}
        self.hold = False
        self.held: list[dict[str, Any]] = []
        self.held_changed = threading.Condition()
        super().start()

    def _send(self, port: str, msg: Any) -> None:
        if port != "fill_light_request":
            return
        request = json.loads(msg.data)
        if not self.hold:
            self.deliver(request)
            return
        with self.held_changed:
            self.held.append(request)
            self.held_changed.notify_all()

    def wait_held(self, count: int) -> list[dict[str, Any]]:
        """Until `count` requests are held (each set_lights() call registers before it sends)."""
        with self.held_changed:
            self.held_changed.wait_for(lambda: len(self.held) >= count)
            return list(self.held)

    def deliver(self, request: dict[str, Any]) -> None:
        """The controller sending this request's value on, then its id."""
        self.publish("fill_light", Int32(request["value"]))
        self.publish("fill_light_sent", String(request["id"]))

    def publish(self, port: str, msg: Any) -> None:
        for callback in self.watchers.get(port, []):
            callback(msg)

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        self.watchers.setdefault(port, []).append(callback)
        return lambda: None


def _call_in_thread(call: Callable[[], bool]) -> tuple[threading.Thread, list[bool]]:
    result: list[bool] = []
    thread = threading.Thread(target=lambda: result.append(call()))
    thread.start()
    return thread, result


def test_set_lights_packs_back_low_front_high_and_is_confirmed_by_its_own_request() -> None:
    with FakeController(lights_timeout_s=0) as fake:
        fake.start()
        assert fake.status()["lights"] is None
        assert fake.set_lights(True, False)
        assert fake.status()["lights"] == {"front": True, "back": False}
        fake.hold = True
        assert not fake.set_lights(False, True), "no reply in time"
        assert [request["value"] for request in fake.held] == [0x0000_0001]


def test_a_request_replaced_before_it_was_sent_on_returns_false() -> None:
    """The controller sends only its newest request on: one replaced before then never reaches the lights."""
    with FakeController(lights_timeout_s=None) as fake:
        fake.start()
        fake.hold = True
        thread, replaced = _call_in_thread(lambda: fake.set_lights(True, False))
        fake.wait_held(1)
        fake.hold = False
        assert fake.set_lights(False, True)
        thread.join()
        assert replaced == [False]
        assert fake.status()["lights"] == {"front": False, "back": True}


def test_each_request_is_confirmed_only_by_its_own_id() -> None:
    """Two calls with the same value, or another client's request, never confirm a call."""
    with FakeController(lights_timeout_s=None) as fake:
        fake.start()
        fake.hold = True
        first, first_result = _call_in_thread(lambda: fake.set_lights(True, False))
        fake.wait_held(1)
        second, second_result = _call_in_thread(lambda: fake.set_lights(True, False))
        held = fake.wait_held(2)
        fake.deliver({"id": "another client's", "value": 0x0001_0000})
        fake.deliver(held[0])
        first.join()
        assert first_result == [True]
        assert second.is_alive(), "the first request's echo left the second waiting"
        fake.deliver(held[1])
        second.join()
        assert second_result == [True]


def test_a_client_that_joins_later_has_the_lights_from_the_controller_report() -> None:
    with FakeController(lights_timeout_s=0) as fake:
        fake.start()
        fake.publish(
            "controller_report",
            String(json.dumps({"state": "Idle", "fill_light": {"front": 1, "back": 0}})),
        )
        status = fake.status()
        assert status["lights"] == {"front": True, "back": False}
        assert "fill_light" not in status


def test_status_shows_a_confirmed_request_even_before_its_value_arrives() -> None:
    with FakeController(lights_timeout_s=None) as fake:
        fake.start()
        fake.hold = True
        thread, result = _call_in_thread(lambda: fake.set_lights(True, True))
        (request,) = fake.wait_held(1)
        fake.publish("fill_light_sent", String(request["id"]))
        thread.join()
        assert result == [True]
        assert fake.status()["lights"] == {"front": True, "back": True}


def test_a_late_confirmation_never_reverts_a_newer_app_change() -> None:
    with FakeController(lights_timeout_s=None) as fake:
        fake.start()
        fake.hold = True
        thread, result = _call_in_thread(lambda: fake.set_lights(True, False))
        (request,) = fake.wait_held(1)
        fake.publish("fill_light", Int32(request["value"]))
        # the app's light button after it, on the same in-order queue; the id comes on its own queue, later
        fake.publish("fill_light", Int32(0x0000_0001))
        fake.publish("fill_light_sent", String(request["id"]))
        thread.join()
        assert result == [True]
        assert fake.status()["lights"] == {"front": False, "back": True}


def test_stopping_ends_a_waiting_call() -> None:
    with FakeController(lights_timeout_s=None) as fake:
        fake.start()
        fake.hold = True
        thread, result = _call_in_thread(lambda: fake.set_lights(True, False))
        fake.wait_held(1)
        fake.stop()
        thread.join()
        assert result == [False]
