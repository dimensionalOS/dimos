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

"""One host acquisition clock shared by the mounted devices of a live Sim2 run.

The physics header counts simulation steps. Device stamps also need a common
epoch in seconds, even if the host corrects its calendar during a scan. All
workers on the simulator host share the same monotonic clock. Freezing only
its Unix offset at startup preserves real stalls and transport delays.
"""

from dataclasses import dataclass
import time
from typing import Any, Protocol

from dimos.spec.utils import Spec


class SimulationConfigSpec(Spec, Protocol):
    def simulation_config(self) -> dict[str, Any]: ...


@dataclass(frozen=True)
class SensorClock:
    offset_ns: int

    @classmethod
    def start(cls) -> "SensorClock":
        return cls(time.time_ns() - time.monotonic_ns())

    @classmethod
    def from_world(cls, world: SimulationConfigSpec) -> "SensorClock":
        return cls(world.simulation_config()["sensor_clock_offset_ns"])

    def now_ns(self) -> int:
        return time.monotonic_ns() + self.offset_ns

    def now(self) -> float:
        return self.now_ns() / 1e9
