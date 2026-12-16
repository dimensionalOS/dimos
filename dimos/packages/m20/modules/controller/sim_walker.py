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
"""The M20's policy walking a simulated M20: one step every period of wall time, on its latest joint states and IMU, as its controller steps it on the robot."""

import asyncio
from collections.abc import AsyncIterator
import math
from pathlib import Path
import time
from typing import Any, ClassVar

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.packages.m20.modules.controller.sim_body import M20BodySimConfig
from dimos.packages.m20.utils.constants import constants
from dimos.packages.m20.utils.policy import LEG_JOINTS, M20Policy
from dimos.packages.m20.utils.usd import M20_BODY, M20_MOUNTS, m20_usd
from dimos.packages.sim2.protocols.sim import wall_ticks
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose

logger = setup_logger()


def _policy_path() -> Path:
    from dimos.packages.m20.utils.model import M20_POLICY

    return Path(M20_POLICY)


class M20WalkerConfig(ModuleConfig):
    # None is the vendor's policy, fetched on start.
    policy: Path | None = None
    # The policy was trained stepping at 50 Hz.
    rate_hz: float = 50.0
    # Seconds a cmd_vel is followed for, as on the real M20.
    cmd_vel_timeout: float = constants.cmd_vel_timeout_s
    # Its body's joints, in the policy's order.
    joint_names: tuple[str, ...] = M20BodySimConfig.model_fields["joint_names"].default
    # The prim its IMU readings come from, turned into its root link's axes for the policy.
    imu_frame: str = M20_MOUNTS.roles()["imu"]


class M20Walker(Module):
    """Walks an M20 under its policy: joint_state, imu and cmd_vel in, position_command (leg positions, wheel velocities) out."""

    config: M20WalkerConfig
    # Its policy step shares no GIL with another module, which would make it late.
    dedicated_worker: ClassVar[bool] = True

    joint_state: In[JointState]
    imu: In[Imu]
    cmd_vel: In[Twist]
    position_command: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._policy: M20Policy | None = None
        self._joints: JointState | None = None
        self._imu: Imu | None = None
        self._command = np.zeros(3)
        self._command_until = -math.inf
        self._body_from_imu = Rotation.identity()

    async def main(self) -> AsyncIterator[None]:
        policy = self.config.policy
        path = policy if policy is not None else await asyncio.to_thread(_policy_path)
        self._body_from_imu = await asyncio.to_thread(self._imu_rotation)
        self._policy = await asyncio.to_thread(M20Policy, path)
        walking = asyncio.create_task(self._walk())
        yield
        walking.cancel()

    def _imu_rotation(self) -> Rotation:
        usd = m20_usd()
        world_from_body = usd_frame_pose(usd.usd, M20_BODY, usd.asset_root)
        world_from_imu = usd_frame_pose(usd.usd, self.config.imu_frame, usd.asset_root)
        return Rotation.from_matrix((np.linalg.inv(world_from_body) @ world_from_imu)[:3, :3])

    async def handle_joint_state(self, joints: JointState) -> None:
        self._joints = joints

    async def handle_imu(self, imu: Imu) -> None:
        self._imu = imu

    async def handle_cmd_vel(self, twist: Twist) -> None:
        self._command = np.array([twist.linear.x, twist.linear.y, twist.angular.z])
        self._command_until = time.time() + self.config.cmd_vel_timeout

    async def _walk(self) -> None:
        async for _ in wall_ticks(self.config.rate_hz):
            self.act()

    def act(self) -> None:
        """One policy step on the latest readings, sent as a position_command; nothing until both have come."""
        policy, joints, imu = self._policy, self._joints, self._imu
        if policy is None or joints is None or imu is None:
            return
        by_name = dict(
            zip(joints.name, zip(joints.position, joints.velocity, strict=True), strict=True)
        )
        names = self.config.joint_names
        missing = [name for name in names if name not in by_name]
        if missing:
            logger.warning(f"m20 walker: its joint_state lacks {missing}")
            return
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
        self.position_command.publish(
            JointState(
                ts=now, name=list(names), position=position.tolist(), velocity=velocity.tolist()
            )
        )
