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
"""A simulated Yesense IMU: the real YesenseImu module's imu and imu_rpy streams, read from the simulated world."""

from pathlib import Path

from scipy.spatial.transform import Rotation

from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.robot.assets.model import UsdModel
from dimos.sim2.imu import SimImu, SimImuConfig

# The real Yesense's USD, so the twin has its frame.
YESENSE_USD = (
    Path(__file__).parents[1]
    / "hardware"
    / "sensors"
    / "imu"
    / "yesense"
    / "assets"
    / "yesense.usda"
)


class YesenseImuSimConfig(SimImuConfig):
    usd: UsdModel = UsdModel.from_file(YESENSE_USD)


class YesenseImuSim(SimImu):
    """A Yesense on its mount: each reading as Imu, and its orientation as the roll, pitch, yaw (deg) the real one writes."""

    config: YesenseImuSimConfig
    imu_rpy: Out[Vector3]

    def publish_reading(self, imu: Imu) -> None:
        super().publish_reading(imu)
        q = imu.orientation
        roll, pitch, yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz", degrees=True)
        self.imu_rpy.publish(Vector3(roll, pitch, yaw))
