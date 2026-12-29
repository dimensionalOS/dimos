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

"""What a simulated sensor sends: each acquisition once, stamped with the wall time it was read."""

from copy import copy
from typing import TypeVar

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.types.timestamped import Timestamped

T = TypeVar("T", bound=Timestamped)


def same_acquisition(sample: SampleHeader, previous: SampleHeader | None) -> bool:
    """Whether ``sample`` is the acquisition ``previous`` already was (same clock, epoch and time)."""
    return previous is not None and (sample.clock_id, sample.epoch, sample.time_ns) == (
        previous.clock_id,
        previous.epoch,
        previous.time_ns,
    )


def public_measurement(sample: WorldState, measurement: T) -> T:
    """Relabel a reading without changing the cached control sample or redrawing noise."""
    public = copy(measurement)
    public.ts = sample.acquired_at_wall_ns / 1e9
    return public
