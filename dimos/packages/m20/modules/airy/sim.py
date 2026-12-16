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
"""A simulated RoboSense Airy: the real Airy module's lidar and imu streams, read from the simulated world by sim2's native lidar with the Airy's pattern and returns."""

from typing import ClassVar

from pydantic import Field

from dimos.packages.m20.modules.airy.frames import AIRY_FRAMES, AIRY_USD_PATH
from dimos.packages.sim2.modules.livox.module import LivoxSim, LivoxSimConfig
from dimos.robot.assets.model import UsdModel
from dimos.simulation.sensors.airy.lidar import sim_airy
from dimos.simulation.sensors.airy.pattern import POINT_RATE
from dimos.simulation.sensors.lidar import SimLidar


class M20AirySimConfig(LivoxSimConfig):
    # The Airy's frames and housing; its lidar_link is the frame the real Airy's sweeps are stamped with.
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(AIRY_USD_PATH))
    tf_frames_local: dict[str, str] = Field(default_factory=lambda: dict(AIRY_FRAMES))
    point_rate: ClassVar[float] = POINT_RATE

    def sim_lidar(self) -> SimLidar:
        return sim_airy(None, self.seed)  # type: ignore[arg-type]

    def imu_role(self) -> str:
        # The real Airy stamps its IMU in its lidar's frame.
        return self.usd.root_link


class M20AirySim(LivoxSim):
    """An Airy on its mount, sending what the real Airy module sends: a cloud each sweep and its IMU, both in its lidar_link."""

    config: M20AirySimConfig
