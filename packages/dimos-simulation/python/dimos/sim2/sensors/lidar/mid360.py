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

"""Livox Mid-360 sweeps from ``dimos.simulation.sensors.mid360``'s fitted pattern, and its returns."""

from dataclasses import dataclass, field
from pathlib import Path
from typing import ClassVar

import numpy as np
from numpy.typing import NDArray

from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.lidar.config import NativeBackend
from dimos.sim2.sensors.lidar.returns import LidarReturns
from dimos.simulation.sensors.lidar import ReturnModel
from dimos.simulation.sensors.mid360.lidar import RETURNS
from dimos.simulation.sensors.mid360.pattern import CHANNELS, POINT_RATE, Mid360Pattern

# Nanoseconds between two firings (one point of one channel).
FIRING_PERIOD_NS = round(NS_PER_SECOND / POINT_RATE)


class Mid360Scan:
    """The four-channel sweep of a fitted pattern (``calibration``, a Mid360Pattern .npz): every firing over a span of time, keeping every ``downsample``-th group of four; range noise and dropout are Mid360Returns'."""

    # Its non-repeating pattern has no whole-sweep GPU form, and cast ray batch by ray batch on the GPU it was measured slower than on Embree.
    auto_backend: ClassVar[NativeBackend] = "embree"

    def __init__(self, calibration: Path, downsample: int = 10) -> None:
        if downsample < 1:
            raise ValueError("a positive downsample is required")
        self.downsample = downsample
        self._pattern = Mid360Pattern.load(calibration)

    def rays(
        self, start_ns: int, duration_ns: int
    ) -> tuple[NDArray[np.float64], NDArray[np.int64], NDArray[np.uint8]]:
        if start_ns < 0 or duration_ns <= 0:
            raise ValueError("a positive duration and a nonnegative start are required")
        # Both ends of the half-open span take the first firing at or after them, so consecutive sweeps tile every firing once, whatever their length.
        first = -(-start_ns // FIRING_PERIOD_NS)
        stop = -(-(start_ns + duration_ns) // FIRING_PERIOD_NS)
        firings = np.arange(first, stop, dtype=np.int64)
        kept = firings[(firings // CHANNELS) % self.downsample == 0]
        directions = self._pattern.directions(first, len(firings))[kept - first]
        return directions, kept * FIRING_PERIOD_NS - start_ns, (kept % CHANNELS).astype(np.uint8)


@dataclass(frozen=True)
class Mid360Returns(LidarReturns):
    """The Mid-360's returns: ``dimos.simulation.sensors.mid360``'s ReturnModel (Andrew's #4441 range and incidence approximation, not a measured firing calibration or a material model)."""

    model: ReturnModel = field(default_factory=lambda: RETURNS)
