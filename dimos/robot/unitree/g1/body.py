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
from collections.abc import AsyncIterator, Mapping
from functools import cached_property
import os
import time

from pydantic import Field

from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, hardware_usd
from dimos.msgs.geometry_msgs.Transform import Transform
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
from dimos.utils.generic import high_rate_worker_gc, pin_worker, set_worker_nice


class G1BodyConfig(HardwareModuleConfig, G1WholeBodyConnectionConfig):
    # An external odometry source publishes the pelvis pose instead of the USD wrapper.
    measured_odometry: bool = False
    feedback_cpu: int | None = None
    writer_cpu: int | None = None
    usd: UsdModel = Field(default_factory=g1_dex1_usd)
    tf_frames_local: dict[str, str] = {"base_link": G1_BODY}
    tf_rate_hz: float = Field(default=50.0, gt=0.0)


class G1Body(HardwareModule, G1WholeBodyConnection):
    """DDS owns motor safety; HardwareModule owns model files, mounts and joint TF."""

    config: G1BodyConfig
    mounts = G1Dex1BodySim.mounts

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        """Measured odometry owns the pelvis. USD wrapper prims are not physical links."""
        edges = super().hardware_edge_ids(config, frames, namespace)
        if not isinstance(config, G1BodyConfig) or not (
            config.measured_odometry or config.commissioning
        ):
            return edges
        usd = hardware_usd(config.usd, config.tf_frames_local, cls.mounts)
        below = f"{config.usd.root_link}/"
        return edges - {
            (frames[edge.parent], frames[edge.child])
            for edge in usd.static_transforms()
            if not edge.child.startswith(below)
        }

    @cached_property
    def _static_edges(self) -> list[Transform]:
        return [
            edge
            for edge in super()._static_edges
            if (edge.frame_id, edge.child_frame_id) in self.tf_edge_ids
        ]

    def connect(self) -> None:
        if self.config.feedback_cpu is not None:
            pin_worker(self.config.feedback_cpu)
            set_worker_nice(-10)
        super().connect()
        if self.config.writer_cpu is not None and self._command_thread is not None:
            tid = self._command_thread.native_id
            assert tid is not None
            os.sched_setaffinity(tid, {self.config.writer_cpu})  # type: ignore[attr-defined]  # Linux

    def _publish_motor_state_and_imu(
        self, now: float, frame_id: str, sample: G1LowStateSnapshot
    ) -> None:
        super()._publish_motor_state_and_imu(now, self.frame.base_link, sample)

    def publish_dynamic_tf(self) -> None:
        """The rate-limited loop in main owns TF for the slash-named G1 feedback.

        HardwareModule's default subscription would synchronously pose the
        same USD on every DDS reading, before the IMU can be published.
        """

    async def main(self) -> AsyncIterator[None]:
        # Model/visualization work must never delay the DDS feedback pump.
        posing = asyncio.create_task(self._publish_joint_tf())
        try:
            with high_rate_worker_gc():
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
