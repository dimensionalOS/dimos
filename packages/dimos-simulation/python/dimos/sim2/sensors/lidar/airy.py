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

from dimos.sim2.sensors.lidar.returns import LidarReturns
from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sensors.airy.lidar import RETURNS
from dimos.simulation.sensors.lidar import ReturnModel


@dataclass(frozen=True)
class AiryScan:
    """The Airy's beams (``dimos.simulation.sensors.airy``'s 96-beam table): every beam at every ``keep_every``-th azimuth step, the kept steps shifted by one each sweep, so any keep_every covers every azimuth within keep_every sweeps."""

    keep_every: int
    beams: int = airy.BEAMS


@dataclass(frozen=True)
class AiryReturns(LidarReturns):
    """The Airy's returns: ``dimos.simulation.sensors.airy``'s ReturnModel."""

    model: ReturnModel = field(default_factory=lambda: RETURNS)
