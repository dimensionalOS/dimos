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

"""Livox Mid-360 sweeps from ``dimos.simulation.sensors.mid360``'s fitted pattern, and its returns."""

from dataclasses import dataclass, field
from pathlib import Path

from dimos.sim2.sensors.lidar.returns import LidarReturns
from dimos.simulation.sensors.lidar import ReturnModel
from dimos.simulation.sensors.mid360.lidar import RETURNS
from dimos.simulation.sensors.mid360.pattern import Mid360Pattern


class Mid360Scan:
    """The four-channel sweep of a fitted pattern (``calibration``, a Mid360Pattern .npz): every firing, keeping every ``downsample``-th group of four; range noise and dropout are Mid360Returns'."""

    def __init__(self, calibration: Path, downsample: int = 10) -> None:
        if downsample < 1:
            raise ValueError("a positive downsample is required")
        self.downsample = downsample
        self.pattern = Mid360Pattern.load(calibration)


@dataclass(frozen=True)
class Mid360Returns(LidarReturns):
    """The Mid-360's returns: ``dimos.simulation.sensors.mid360``'s ReturnModel (Andrew's #4441 range and incidence approximation, not a measured firing calibration or a material model)."""

    model: ReturnModel = field(default_factory=lambda: RETURNS)
