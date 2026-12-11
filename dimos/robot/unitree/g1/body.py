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

"""The G1's existing DDS connection exposed as mounted hardware, like its sim2 body."""

import asyncio
from collections.abc import AsyncIterator
import time

from pydantic import Field

from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.body_sim import G1_BODY
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySim, g1_dex1_usd
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import (
    G1LowStateSnapshot,
    G1WholeBodyConnection,
    G1WholeBodyConnectionConfig,
)


class G1BodyConfig(HardwareModuleConfig, G1WholeBodyConnectionConfig):
    usd: UsdModel = Field(default_factory=g1_dex1_usd)
    tf_frames_local: dict[str, str] = {"base_link": G1_BODY}
    tf_rate_hz: float = Field(default=50.0, gt=0.0)


class G1Body(HardwareModule, G1WholeBodyConnection):
    """DDS owns motor safety; HardwareModule owns model files, mounts and joint TF."""

    config: G1BodyConfig
    mounts = G1Dex1BodySim.mounts

    def _publish_motor_state_and_imu(
        self, now: float, frame_id: str, sample: G1LowStateSnapshot
    ) -> None:
        super()._publish_motor_state_and_imu(now, self.frame.base_link, sample)

    async def main(self) -> AsyncIterator[None]:
        # Model/visualization work must never delay the DDS feedback pump.
        posing = asyncio.create_task(self._publish_joint_tf())
        try:
            yield
        finally:
            posing.cancel()
            await asyncio.gather(posing, return_exceptions=True)

    async def _publish_joint_tf(self) -> None:
        while True:
            sample = self._snapshot_motor_imu()
            if sample is not None:
                positions = {
                    f"{name.partition('/')[2]}_joint": position
                    for name, position in zip(G1_JOINT_NAMES, sample.positions, strict=True)
                }
                edges = self.tf_usd.moving_transforms(positions)
                self.tf.publish(
                    TFMessage(*self._usd_edges_as_namespaced_transforms(edges, time.time()))
                )
            await asyncio.sleep(1 / self.config.tf_rate_hz)
