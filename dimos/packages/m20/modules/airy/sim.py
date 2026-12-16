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
"""A simulated RoboSense Airy: the real Airy module's lidar and imu streams, cast and read from the simulated world."""

from typing import ClassVar

from dimos.packages.m20.modules.airy.frames import AIRY_FRAMES, AIRY_USD_PATH
from dimos.packages.sim2.modules.livox.module import LivoxSim, LivoxSimConfig
from dimos.robot.assets.model import UsdModel
from dimos.simulation.sensors.airy.lidar import sim_airy
from dimos.simulation.sensors.airy.pattern import POINT_RATE
from dimos.simulation.sensors.lidar import Raycaster, SimLidar


class M20AirySimConfig(LivoxSimConfig):
    # The Airy's frames and housing; its lidar_link is the frame the real Airy's sweeps are stamped with.
    usd: UsdModel = UsdModel.from_file(AIRY_USD_PATH)
    tf_frames_local: dict[str, str] = AIRY_FRAMES


class M20AirySim(LivoxSim):
    """An Airy on its mount, sending what the real Airy module sends: a cloud each sweep and its IMU, both in its lidar_link."""

    config: M20AirySimConfig
    point_rate: ClassVar[float] = POINT_RATE

    def make_lidar(self, raycaster: Raycaster) -> SimLidar:
        return sim_airy(raycaster, self.config.seed)

    @property
    def imu_frame_id(self) -> str:
        # The real Airy stamps its IMU in its lidar's frame.
        return self.frame_id
