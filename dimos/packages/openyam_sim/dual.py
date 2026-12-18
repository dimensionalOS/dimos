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

"""One arm of a simulated dual OpenYAM: it takes its own share of the pair's position_command and reports its joints on joint_state as the real dual arm's connection names them (arm/left_joint1..6, arm/left_gripper), its jaw as the real one's opening (0 closed, 1 open)."""

from pydantic import Field, model_validator

from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.packages.openyam_sim.module import OpenYamSim, OpenYamSimConfig
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_arm_joints
from dimos.robot.manipulators.openyam.config import OPENYAM, OPENYAM_FINGER_JOINTS
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS

# The pair's connection name, in front of every joint, as the real dual connection's ConnectionConfig.source.
DUAL_OPENYAM_SOURCE = "arm"
# The finger's travel (m): where the jaw is shut and where it is open.
_SHUT, _OPEN = OPENYAM.gripper_travel()[OPENYAM_FINGER_JOINTS[0]]


def dual_openyam_sim_joints(side: str) -> tuple[str, ...]:
    """One side's joints as the real dual arm's joint_state names them."""
    return (
        *(f"{DUAL_OPENYAM_SOURCE}/{joint}" for joint in dual_openyam_arm_joints(side)),
        f"{DUAL_OPENYAM_SOURCE}/{side}_gripper",
    )


class DualOpenYamArmSimConfig(OpenYamSimConfig):
    side: str
    joint_names: tuple[str, ...] = Field(default_factory=tuple)

    @model_validator(mode="after")
    def _joints_of_its_side(self) -> "DualOpenYamArmSimConfig":
        if not self.joint_names:
            self.joint_names = dual_openyam_sim_joints(self.side)
        return self


class DualOpenYamArmSim(OpenYamSim):
    """One arm of a simulated dual OpenYAM, on its own spawn point; two of them answer the pair's one position_command and together report all its joints."""

    config: DualOpenYamArmSimConfig

    def usd_joint(self, name: str) -> str:  # type: ignore[override]
        """The single arm's USD name for one of this side's joints: arm/left_joint3 -> yam_joint3, arm/left_gripper -> joint7."""
        index = self.config.joint_names.index(name)
        return [*OPENYAM_ARM_JOINTS, OPENYAM_FINGER_JOINTS[0]][index]

    async def handle_position_command(self, command: JointState) -> None:
        # The pair's command names both sides; this arm takes its own joints and leaves the other side's.
        mine = [
            (name, position)
            for name, position in zip(command.name, command.position, strict=True)
            if name in self.config.joint_names
        ]
        if not mine:
            return
        jaw = self.config.joint_names[-1]
        await super().handle_position_command(
            JointState(
                ts=command.ts,
                name=[name for name, _ in mine],
                position=[
                    _SHUT + position * (_OPEN - _SHUT) if name == jaw else position
                    for name, position in mine
                ],
            )
        )

    def reported(self, state: JointState) -> JointState:
        """Its jaw as an opening, 0 shut to 1 open, as the real dual arm reports it."""
        span = _OPEN - _SHUT
        jaw = len(state.name) - 1
        position, velocity = list(state.position), list(state.velocity)
        position[jaw] = (position[jaw] - _SHUT) / span
        velocity[jaw] = velocity[jaw] / span
        return JointState(
            ts=state.ts,
            frame_id=state.frame_id,
            name=list(state.name),
            position=position,
            velocity=velocity,
            effort=list(state.effort),
        )
