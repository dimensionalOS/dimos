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

"""Acquisition cadence in the source clock; duplicates never resample noise."""

import math

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.state import wall_time_ns


class Acquisition:
    def __init__(self, hz: float) -> None:
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError("sensor rate must be finite and positive")
        self.period_ns = round(1e9 / hz)
        self.sequence = -1
        self.last_ns = -1
        self.next_ns = 0

    def is_rewind(self, state: WorldState) -> bool:
        ns = wall_time_ns(state)
        return bool(ns < self.last_ns and state.sequence > self.sequence)

    def due(self, state: WorldState) -> bool:
        ns = wall_time_ns(state)
        if ns < 0:
            raise ValueError("negative acquisition time")
        if self.is_rewind(state):
            self.last_ns, self.next_ns = -1, 0
        elif state.sequence < self.sequence or ns <= self.last_ns:
            return False
        self.sequence = state.sequence
        self.last_ns = ns
        if ns < self.next_ns:
            return False
        self.next_ns = (ns // self.period_ns + 1) * self.period_ns
        return True


def same_acquisition(a: WorldState, b: WorldState | None) -> bool:
    return b is not None and (a.sequence, wall_time_ns(a)) == (b.sequence, wall_time_ns(b))
