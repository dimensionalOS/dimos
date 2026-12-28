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

"""The Yesense body IMU's sim twin: sim2's IMU on the M20's ``imu`` mount, publishing what ``YesenseImu`` does. Like the real one with ``body_axes`` (as the M20 runs it), its samples are in the body's axes, with the attitude the Yesense estimates (an ideal one here), and it also publishes that attitude as roll, pitch, yaw in degrees on ``imu_rpy``, as yesense_node writes rt/IMU_DATA."""

from __future__ import annotations

from typing import Any

from scipy.spatial.transform import Rotation

from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.deeprobotics.m20 import constants
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, ImuModuleConfig, SimImuModule

# The Yesense's output rate on the M20 (yesense_node, 200 Hz frames).
YESENSE_HZ = 200.0


def yesense_imu() -> ImuConfig:
    return ImuConfig(constants.IMU_FRAME, hz=YESENSE_HZ, orientation="ideal")


class M20YesenseImuSim(SimImuModule):
    """The Yesense twin: ``imu`` and ``imu_rpy`` as the real module publishes them; give it ``sensor=yesense_imu()``."""

    config: ImuModuleConfig
    # The attitude's roll, pitch, yaw (deg), as rt/IMU_DATA carries it.
    imu_rpy: Out[Vector3]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._last_rpy_ts = -1.0

    async def handle_observations(self, truth: WorldState) -> None:
        await super().handle_observations(truth)
        sample = self._last
        if sample is None or sample.ts == self._last_rpy_ts:
            return
        self._last_rpy_ts = sample.ts
        q = sample.orientation
        roll, pitch, yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz", degrees=True)
        self.imu_rpy.publish(Vector3(float(roll), float(pitch), float(yaw)))
