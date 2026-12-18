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


"""A simulated G1 body: its 29 joints driven by joint commands, its joint states and pelvis IMU read off the world, and mounts for a lidar and a camera."""

import time
from types import ModuleType
from typing import Literal, Self

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator

from dimos.core.stream import Out
from dimos.hardware.hardware_module import Mounts
from dimos.hardware.sensors.lidar.pointlio.module import PointLioConfig
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1MotorWrite
from dimos.robot.unitree.g1.plant import model15_usd
from dimos.robot.unitree.g1.support import G1SupportState
from dimos.robot.unitree.sim_assets import g1_usd
from dimos.sim2.body import SimBody, SimBodyConfig
from dimos.sim2.contacts import CONTACT_STATE, ContactSnapshot
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Its root link, the pelvis; named here so building a blueprint needs no USD read.
G1_BODY = "g1_29dof_rev_1_0/Geometry/pelvis"
G1_TORSO = f"{G1_BODY}/waist_yaw_link/waist_roll_link/torso_link"
# Its head camera's mount (x forward), where the real G1 has its D435.
G1_CAMERA = f"{G1_TORSO}/camera"
# The pelvis IMU, a site on its root link.
G1_IMU = f"{G1_BODY}/imu_in_pelvis"

# The frame a real G1 reports its odometry in: Point-LIO's, which it namespaces itself.
G1_ODOM_FRAME: str = PointLioConfig.model_fields["frame_id"].default

# The frames of the odometry tf a real G1 publishes (its pelvis is its base_link), for the OdomTf beside a simulated one.
G1_ODOM_TF: dict[str, dict[str, str]] = {
    "tf_frames_local": {"odom": G1_ODOM_FRAME, "body": "base_link"}
}


def _groot_task() -> ModuleType:
    from dimos.control.tasks.g1_groot_wbc_task import g1_groot_wbc_task

    return g1_groot_wbc_task


class G1BodySimConfig(SimBodyConfig):
    record_motor_writes: bool = False
    plant: Literal["standard", "model15"] = "standard"
    # The G1: its Mid-360 (upside down) and D435 mounts (each x forward) and its pelvis IMU are Isaac Sim site prims of its USD.
    usd: UsdModel = Field(default_factory=g1_usd)
    joint_names: tuple[str, ...] = tuple(G1_JOINT_NAMES)
    # GR00T's gains, as the real G1 runs them, read on use so the body loads without onnxruntime.
    kp: tuple[float, ...] | None = Field(default_factory=lambda: tuple(_groot_task().G1_GROOT_KP))
    kd: tuple[float, ...] | None = Field(default_factory=lambda: tuple(_groot_task().G1_GROOT_KD))
    imu_site: str | None = G1_IMU
    tf_frames_local: dict[str, str] = {"base_link": G1_BODY}
    odom_frame: str = G1_ODOM_FRAME

    @model_validator(mode="after")
    def apply_plant(self) -> Self:
        if self.plant == "model15":
            self.usd = model15_usd(self.usd)
        return self


class G1BodySim(SimBody):
    """A G1 body in a simulated world, held at its USD's pose until a joint command comes; no policy keeps it up."""

    config: G1BodySimConfig
    support_state: Out[G1SupportState]
    motor_write: Out[G1MotorWrite]
    _support_stamp: float | None = None
    _support_error: str | None = None

    async def handle_motor_command(self, command: MotorCommandArray) -> None:
        if not self.config.record_motor_writes:
            await super().handle_motor_command(command)
            return
        received = time.time()
        if self._world.entity(self.namespace) is None:
            return
        # Measure the host submission. The solver consumes the action separately.
        started = time.time()
        await super().handle_motor_command(command)
        self.motor_write.publish(
            G1MotorWrite.from_command(command, received, started, time.time(), boundary="sim2")
        )

    def _publish_reading(self, imu_in_body: NDArray[np.float64] | None) -> None:
        super()._publish_reading(imu_in_body)
        with self._world.lock:
            entity = self._world.entity(self.namespace)
            payload = None if entity is None else entity.cbor.get(CONTACT_STATE)
            if payload is None:
                return
            if isinstance(payload, dict) and payload.get("ts") == self._support_stamp:
                return
            try:
                snapshot = ContactSnapshot.model_validate(payload)
                if snapshot.entity != self.namespace:
                    raise ValueError("Support snapshot belongs to another simulated robot")
                support = G1SupportState.from_contacts(snapshot)
            except ValueError as error:
                # Preserve joint/IMU delivery; an absent or stale support stream
                # rejects handover. Never substitute zero contacts on error.
                if str(error) != self._support_error:
                    logger.warning("Discarding invalid G1 contact snapshot: %s", error)
                    self._support_error = str(error)
                return
            self._support_stamp = snapshot.ts
            self._support_error = None
        self.support_state.publish(support)

    mounts = Mounts(f"{G1_TORSO}/lidar", G1_CAMERA)
