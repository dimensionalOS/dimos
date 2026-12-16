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

"""A simulated M20 controller: its 16 motors in a simulated world, walked by its policy on cmd_vel as the real controller walks the robot, and the mounts its Airys, cameras and Yesense IMU ride on."""

import asyncio
from collections.abc import AsyncIterator
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.packages.m20.utils.constants import constants
from dimos.packages.m20.utils.policy import LEG_JOINTS, M20_POLICY_JOINTS, M20Policy
from dimos.packages.m20.utils.usd import M20_BODY, M20_MOUNTS, m20_usd
from dimos.packages.sim2.modules.body.module import SimBody, SimBodyConfig
from dimos.packages.sim2.protocols.sim import wall_ticks
from dimos.robot.assets.model import UsdModel
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose

logger = setup_logger()


def _policy_path() -> Path:
    from dimos.packages.m20.utils.model import M20_POLICY

    return Path(M20_POLICY)


class M20ControllerSimConfig(SimBodyConfig):
    usd: UsdModel = Field(default_factory=m20_usd)
    joint_names: tuple[str, ...] = tuple(f"m20/{joint}" for joint in M20_POLICY_JOINTS)
    # The policy's gains, as its motors run them: the legs held to a position, the wheels to a velocity.
    kp: tuple[float, ...] | None = tuple(M20Policy.kp)
    kd: tuple[float, ...] | None = tuple(M20Policy.kd)
    tf_frames_local: dict[str, str] = {"base_link": M20_BODY}
    # The walking policy (ONNX); None is the vendor's, fetched on start.
    policy_path: Path | None = None
    # The policy was trained stepping at 50 Hz.
    rate_hz: float = 50.0
    # Seconds a cmd_vel is followed for, as on the real M20.
    command_timeout_s: float = constants.cmd_vel_timeout_s
    # The prim its imu samples come from, turned into its root link's axes for the policy.
    imu_frame: str = M20_MOUNTS.roles()["imu"]


class M20ControllerSim(SimBody):
    """An M20 in a simulated world, held at its USD's pose until its policy steps: cmd_vel and the body IMU's imu in, joint_state and joint_command out, as the real controller."""

    config: M20ControllerSimConfig
    mounts = M20_MOUNTS

    # The body IMU's samples, as the real controller reads the Yesense's: the policy's gyro and gravity.
    imu: In[Imu]  # type: ignore[assignment]
    cmd_vel: In[Twist]
    # What its policy commands the joints each step (leg positions, wheel velocities).
    joint_command: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._policy: M20Policy | None = None
        self._joints: JointState | None = None
        self._imu: Imu | None = None
        self._command = np.zeros(3)
        self._command_until = -math.inf
        self._body_from_imu = Rotation.identity()

    async def main(self) -> AsyncIterator[None]:
        policy = self.config.policy_path
        path = policy if policy is not None else await asyncio.to_thread(_policy_path)
        self._body_from_imu = await asyncio.to_thread(self._imu_rotation)
        self._policy = await asyncio.to_thread(M20Policy, path)
        unsubscribe = self.joint_state.subscribe(self._on_joint_state)
        async for _ in super().main():
            walking = asyncio.create_task(self._walk())
            yield
            walking.cancel()
        unsubscribe()

    def _imu_rotation(self) -> Rotation:
        usd = self.config.usd
        world_from_body = usd_frame_pose(usd.usd, M20_BODY, usd.asset_root)
        world_from_imu = usd_frame_pose(usd.usd, self.config.imu_frame, usd.asset_root)
        return Rotation.from_matrix((np.linalg.inv(world_from_body) @ world_from_imu)[:3, :3])

    def _on_joint_state(self, joints: JointState) -> None:
        self._joints = joints

    async def handle_imu(self, imu: Imu) -> None:
        self._imu = imu

    async def handle_cmd_vel(self, twist: Twist) -> None:
        self._command = np.array([twist.linear.x, twist.linear.y, twist.angular.z])
        self._command_until = time.time() + self.config.command_timeout_s

    async def _walk(self) -> None:
        async for _ in wall_ticks(self.config.rate_hz):
            command = self.act()
            if command is not None:
                await self.handle_position_command(command)
                self.joint_command.publish(command)

    def act(self) -> JointState | None:
        """One policy step on the latest joint states and IMU sample, as the joints' command; None until both have come."""
        policy, joints, imu = self._policy, self._joints, self._imu
        if policy is None or joints is None or imu is None:
            return None
        by_name = dict(
            zip(joints.name, zip(joints.position, joints.velocity, strict=True), strict=True)
        )
        names = self.config.joint_names
        missing = [name for name in names if name not in by_name]
        if missing:
            logger.warning(f"m20 controller sim: its joint_state lacks {missing}")
            return None
        readings = np.array([by_name[name] for name in names])
        orientation = imu.orientation
        world_from_body = (
            Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w])
            * self._body_from_imu.inv()
        )
        gyro_in_imu = [imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z]
        gyro = self._body_from_imu.apply(gyro_in_imu)
        gravity = world_from_body.inv().apply([0.0, 0.0, -1.0])
        now = time.time()
        command = self._command if now < self._command_until else np.zeros(3)
        targets = policy.act(command, gyro, gravity, readings[:, 0], readings[:, 1])
        # The legs go to their targets; the wheels' targets are velocities, with their positions left free.
        position = np.where(np.arange(len(targets)) < LEG_JOINTS, targets, readings[:, 0])
        # With no command the wheels hold still, or the policy's wheel targets creep it about a centimeter a second.
        wheels = targets if command.any() else np.zeros_like(targets)
        velocity = np.where(np.arange(len(targets)) < LEG_JOINTS, 0.0, wheels)
        return JointState(
            ts=now, name=list(names), position=position.tolist(), velocity=velocity.tolist()
        )
