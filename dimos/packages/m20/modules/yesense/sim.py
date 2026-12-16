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
"""A simulated Yesense IMU: the real YesenseImu module's imu and imu_rpy streams, read from the simulated world by SimImu's native twin."""

from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.packages.m20.modules.yesense.frames import YESENSE_FRAMES, YESENSE_USD_PATH
from dimos.packages.sim2.modules.imu.module import SimImu, SimImuConfig
from dimos.robot.assets.model import UsdModel


class M20YesenseImuSimConfig(SimImuConfig):
    # The twin that also writes its orientation as roll, pitch, yaw.
    executable: str = "result/bin/sim2_imu_angles"
    # The Yesense's housing; its imu_link is the frame the real YesenseImu is given (imu/imu_link on the M20).
    usd: UsdModel = UsdModel.from_file(YESENSE_USD_PATH)
    tf_frames_local: dict[str, str] = YESENSE_FRAMES


class M20YesenseImuSim(SimImu):
    """A Yesense on its mount: each reading as Imu, and its orientation as the roll, pitch, yaw (deg, extrinsic x, y, z) the real one writes."""

    config: M20YesenseImuSimConfig
    imu_rpy: Out[Vector3]
