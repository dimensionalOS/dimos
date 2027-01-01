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

"""Acquisition cadence in the source clock; duplicates never resample noise."""

from collections.abc import Sequence
import math
from typing import Any

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.state import measured_ns


class Acquisition:
    def __init__(self, hz: float) -> None:
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError("sensor rate must be finite and positive")
        self.period_ns = round(NS_PER_SECOND / hz)
        self.last_ns = -1
        self.next_ns = 0

    def due(self, state: WorldState) -> bool:
        time_ns = measured_ns(state)
        if time_ns < 0:
            raise ValueError("negative acquisition time")
        if time_ns == self.last_ns:
            return False
        # Time going back is a restarted simulator, which starts its own timeline.
        if time_ns < self.last_ns:
            self.next_ns = 0
        self.last_ns = time_ns
        if time_ns < self.next_ns:
            return False
        self.next_ns = (time_ns // self.period_ns + 1) * self.period_ns
        return True


def simulator_step(configured_ns: int | None, worlds: Sequence[Any]) -> int:
    """The simulator's step (ns), which a sample's sequence counts: ``configured_ns``, else the one simulator in ``worlds``'s."""
    if configured_ns is not None:
        return configured_ns
    if len(worlds) != 1:
        raise ValueError(
            f"a sensor reads its timing from one simulator, found {len(worlds)}: set sim_step_ns"
        )
    return int(worlds[0].get_config()["dt_ns"])
