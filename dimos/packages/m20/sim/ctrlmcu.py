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
"""A simulated M20 body MCU: the real M20CtrlMcu's inputs, each answered on status as the MCU replies, with the state a sim has none of (fans, loads) held as set."""

from collections.abc import Callable, Coroutine
import json
from typing import Any

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.raw.std_msgs.UInt8MultiArray import UInt8MultiArray
from dimos.msgs.raw.std_msgs.UInt32MultiArray import UInt32MultiArray
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.String import String
from dimos.msgs.std_msgs.UInt32 import UInt32
from dimos.packages.m20.modules.ctrlmcu.module import VENDOR_POWER_ON_STATE

# The inputs that set a switch or level the MCU holds.
_HELD = tuple(VENDOR_POWER_ON_STATE)


class M20CtrlMcuSim(Module):
    """Answers every request as a working MCU would (event "reply", result 0), so what drives the real one runs unchanged in a sim."""

    config: ModuleConfig

    led_status: In[UInt8MultiArray]
    fill_light: In[Int32]
    fan_speed: In[Int32]
    fan_speed_query: In[Int32]
    ext_load_current_query: In[Int32]
    ext_load_power: In[Int32]
    host_led: In[Int32]
    ext_led: In[Int32]
    fp_power: In[Int32]
    lidar_power: In[Int32]
    gps_power: In[Int32]
    video_power: In[Int32]
    lidar_command: In[String]

    status: Out[String]
    fan_speeds: Out[UInt32MultiArray]
    ext_load_current: Out[UInt32]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._state = dict(VENDOR_POWER_ON_STATE)

    def _reply(self, func: str, command: Any) -> None:
        self.status.publish(
            String(json.dumps({"func": func, "command": command, "event": "reply", "result": 0}))
        )

    def set_held(self, name: str, value: int) -> None:
        self._state[name] = value
        self._reply(name, value)

    async def handle_led_status(self, message: UInt8MultiArray) -> None:
        self._reply("led_status", list(message.data))

    async def handle_fan_speed_query(self, message: Int32) -> None:
        speed = self._state["fan_speed"]
        self.fan_speeds.publish(UInt32MultiArray(data=[speed, speed], data_length=2))
        self._reply("fan_speed_query", message.data)

    async def handle_ext_load_current_query(self, message: Int32) -> None:
        # A sim draws no current on its external load.
        self.ext_load_current.publish(UInt32(0))
        self._reply("ext_load_current_query", message.data)

    async def handle_lidar_command(self, message: String) -> None:
        self._reply("lidar_command", message.data)

    @rpc
    def power_state(self) -> dict[str, int]:
        """Each held switch or level as last set."""
        return dict(self._state)


def _held_handler(name: str) -> Callable[[M20CtrlMcuSim, Int32], Coroutine[Any, Any, None]]:
    async def handle(self: M20CtrlMcuSim, message: Int32) -> None:
        self.set_held(name, message.data)

    return handle


for _name in _HELD:
    setattr(M20CtrlMcuSim, f"handle_{_name}", _held_handler(_name))
