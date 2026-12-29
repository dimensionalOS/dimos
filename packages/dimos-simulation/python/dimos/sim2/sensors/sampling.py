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

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader


class Acquisition:
    def __init__(self, hz: float) -> None:
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError("sensor rate must be finite and positive")
        self.period_ns = round(1e9 / hz)
        self.clock_id: int | None = None
        self.epoch = -1
        self.last_ns = -1
        self.next_ns = 0

    def due(self, header: SampleHeader) -> bool:
        if header.time_ns < 0:
            raise ValueError("negative acquisition time")
        # A new clock (a restarted simulator) starts its own timeline, as a new epoch does.
        if header.clock_id != self.clock_id or header.epoch > self.epoch:
            self.clock_id, self.epoch, self.last_ns, self.next_ns = (
                header.clock_id,
                header.epoch,
                -1,
                0,
            )
        if header.epoch < self.epoch or header.time_ns <= self.last_ns:
            return False
        self.last_ns = header.time_ns
        if header.time_ns < self.next_ns:
            return False
        self.next_ns = (header.time_ns // self.period_ns + 1) * self.period_ns
        return True


def same_acquisition(sample: SampleHeader, previous: SampleHeader | None) -> bool:
    """Whether ``sample`` is the acquisition ``previous`` already was (same clock, epoch and time)."""
    return previous is not None and (sample.clock_id, sample.epoch, sample.time_ns) == (
        previous.clock_id,
        previous.epoch,
        previous.time_ns,
    )
