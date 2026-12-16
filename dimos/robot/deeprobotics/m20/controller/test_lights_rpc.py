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

"""set_lights() sends basic_server's packed /LED/FILL value and returns once controller_report shows it."""

from collections.abc import Callable
import json
from typing import Any

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.msgs.std_msgs.String import String
from dimos.robot.deeprobotics.m20.controller.module import M20ControllerApi
from dimos.robot.deeprobotics.m20.controller.service import M20ControllerClientConfig


class FakeController(M20ControllerApi, Module):
    """The ports in memory; a fill_light_cmd is reported back unless `reports` is off."""

    config: M20ControllerClientConfig

    @rpc
    def start(self) -> None:
        self.watchers: dict[str, list[Callable[[Any], None]]] = {}
        self.sent: list[tuple[str, int]] = []
        self.reports = True
        super().start()

    def _send(self, port: str, msg: Any) -> None:
        self.sent.append((port, msg.data))
        if port == "fill_light_cmd" and self.reports:
            lights = {"front": msg.data >> 16, "back": msg.data & 0xFFFF}
            for callback in self.watchers.get("controller_report", []):
                callback(String(json.dumps({"state": "RlControl", "fill_light": lights})))

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        self.watchers.setdefault(port, []).append(callback)
        return lambda: None


def test_set_lights_packs_back_low_front_high_and_waits_for_the_report() -> None:
    with FakeController(lights_timeout_s=0.1) as fake:
        fake.start()
        assert fake.set_lights(True, False)
        assert fake.set_lights(False, True)
        assert fake.status()["fill_light"] == {"front": 0, "back": 1}
        fake.reports = False
        assert not fake.set_lights(True, True)
        assert fake.sent == [
            ("fill_light_cmd", 0x0001_0000),
            ("fill_light_cmd", 0x0000_0001),
            ("fill_light_cmd", 0x0001_0001),
        ]
