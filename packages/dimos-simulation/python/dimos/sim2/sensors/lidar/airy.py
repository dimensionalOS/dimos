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


"""RoboSense Airy rotating scan pattern and range response."""

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.lidar.returns import LidarReturns
from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sensors.airy.lidar import RETURNS
from dimos.simulation.sensors.lidar import ReturnModel


@dataclass(frozen=True)
class AiryScan:
    """The Airy's beams over a span of a sweep: every beam at every ``keep_every``-th azimuth step, the kept steps shifted by one each sweep, so any keep_every covers every azimuth within keep_every sweeps."""

    keep_every: int
    # A whole turn's beams: what a GPU lidar holds of the pattern (its rows: step * beams + beam).
    beams: int = airy.BEAMS

    def steps(self, start_ns: int, duration_ns: int) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
        """The kept azimuth steps (global indices) over a span, and each one's offset from its start (ns)."""
        if self.keep_every < 1 or start_ns < 0 or duration_ns <= 0:
            raise ValueError("positive keep_every and duration and a nonnegative start required")
        # Both ends of the half-open span take the first firing at or after them, in integers even far into a simulation.
        rate = round(airy.AZIMUTH_STEPS * airy.FRAME_RATE)
        first = -(-start_ns * rate // NS_PER_SECOND)
        stop = -(-(start_ns + duration_ns) * rate // NS_PER_SECOND)
        steps = np.arange(first, stop, dtype=np.int64)
        sweep, step = np.divmod(steps, airy.AZIMUTH_STEPS)
        steps = steps[(step + sweep) % self.keep_every == 0]
        # Multiply only the local step difference to avoid overflowing int64.
        phase = first * NS_PER_SECOND - start_ns * rate
        return steps, ((steps - first) * NS_PER_SECOND + phase) // rate

    def turn(self) -> NDArray[np.float64]:
        """Every direction of one turn, step-major: the rows ``steps`` index (step mod a turn's steps)."""
        return _directions(np.arange(airy.AZIMUTH_STEPS * airy.BEAMS))

    def rays(
        self, start_ns: int, duration_ns: int
    ) -> tuple[NDArray[np.float64], NDArray[np.int64], NDArray[np.uint8]]:
        steps, step_offsets = self.steps(start_ns, duration_ns)
        indices = (steps[:, None] * airy.BEAMS + np.arange(airy.BEAMS)).ravel()
        directions = _directions(indices)
        offsets = np.repeat(step_offsets, airy.BEAMS)
        return directions, offsets, (indices % airy.BEAMS).astype(np.uint8)


def _directions(indices: NDArray[np.int64]) -> NDArray[np.float64]:
    """The unit directions of global point ``indices`` (AiryPattern.directions, for any indices)."""
    beam = indices % airy.BEAMS
    azimuth = (
        2.0 * np.pi * (indices // airy.BEAMS) / airy.AZIMUTH_STEPS + airy._AZIMUTH_OFFSET[beam]
    )
    elevation = airy._ELEVATION[beam]
    return np.column_stack(
        [
            np.cos(elevation) * np.cos(azimuth),
            -np.cos(elevation) * np.sin(azimuth),
            np.sin(elevation),
        ]
    )


@dataclass(frozen=True)
class AiryReturns(LidarReturns):
    """The Airy's returns: ``dimos.simulation.sensors.airy``'s ReturnModel."""

    model: ReturnModel = field(default_factory=lambda: RETURNS)
