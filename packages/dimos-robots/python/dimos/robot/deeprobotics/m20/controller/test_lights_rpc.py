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

"""set_lights() sends basic_server's packed /LED/FILL value and returns once the controller sends it on to the MCU."""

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
    """The ports in memory; a fill_light_cmd comes back on fill_light unless `reports` is off."""

    config: M20ControllerClientConfig

    @rpc
    def start(self) -> None:
        self.watchers: dict[str, list[Callable[[Any], None]]] = {}
        self.sent: list[tuple[str, int]] = []
        self.reports = True
        # values the controller sends on right after each echo (another light change landing first)
        self.then: list[int] = []
        self.sent_one = threading.Event()
        super().start()

    def _send(self, port: str, msg: Any) -> None:
        self.sent.append((port, msg.data))
        self.sent_one.set()
        if port == "fill_light_cmd" and self.reports:
            for data in [msg.data, *self.then]:
                self.publish("fill_light", Int32(data))

    def publish(self, port: str, msg: Any) -> None:
        for callback in self.watchers.get(port, []):
            callback(msg)

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        self.watchers.setdefault(port, []).append(callback)
        return lambda: None


def test_set_lights_packs_back_low_front_high_and_waits_for_the_controller() -> None:
    with FakeController(lights_timeout_s=0) as fake:
        fake.start()
        assert fake.status()["lights"] is None
        assert fake.set_lights(True, False)
        assert fake.set_lights(False, True)
        assert fake.status()["lights"] == {"front": False, "back": True}
        fake.reports = False
        assert not fake.set_lights(False, True), "an earlier echo of the same value doesn't count"
        assert fake.sent == [
            ("fill_light_cmd", 0x0001_0000),
            ("fill_light_cmd", 0x0000_0001),
            ("fill_light_cmd", 0x0000_0001),
        ]


def test_set_lights_is_confirmed_even_when_another_change_lands_before_it_wakes() -> None:
    with FakeController(lights_timeout_s=0) as fake:
        fake.start()
        fake.then = [0x0001_0001]
        assert fake.set_lights(True, False)
        assert fake.status()["lights"] == {"front": True, "back": True}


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


def test_a_call_whose_value_the_controller_coalesced_away_is_confirmed_by_the_next_calls() -> None:
    """The controller sends only its newest value on: a later call's value coming back means the earlier was handled."""
    with FakeController(lights_timeout_s=60) as fake:
        fake.start()
        fake.reports = False
        results: list[bool] = []
        first = threading.Thread(target=lambda: results.append(fake.set_lights(True, False)))
        first.start()
        fake.sent_one.wait()
        fake.reports = True
        assert fake.set_lights(False, True)
        first.join()
        assert results == [True]
