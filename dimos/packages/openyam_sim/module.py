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

"""A simulated OpenYAM arm: position_command in and joint_state out, named as the real arm's connection names them, its base welded to the mount it stands on."""

from pydantic import Field

from dimos.core.core import rpc
from dimos.packages.sim2.modules.body.module import SimBody, SimBodyConfig
from dimos.packages.sim2.protocols.sim import SimulatedRobot
from dimos.robot.assets.model import UsdModel
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS, OPENYAM_GRIPPER_JOINT
from dimos.utils.data import LfsPath

# Its meshes and the USD naming them, one archive in the data bucket fetched when first read.
OPENYAM_USD = LfsPath("1fe39e617b948e783187a3fd90647812/openyam_usd/openyam.usda")
# The robot name the real arm's connection puts in front of every joint (its ConnectionConfig.source).
OPENYAM_SOURCE = OPENYAM_GRIPPER_JOINT.partition("/")[0]
# Its base, the root link; named here so building a blueprint needs no USD read.
OPENYAM_BASE = "OpenYAM/base"
# Its joints as the real arm's joint_state names them: arm/yam_joint1..6 and the jaw, arm/joint7.
OPENYAM_SIM_JOINTS = (
    *(f"{OPENYAM_SOURCE}/{joint}" for joint in OPENYAM_ARM_JOINTS),
    OPENYAM_GRIPPER_JOINT,
)


class OpenYamSimConfig(SimBodyConfig):
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_file(OPENYAM_USD))
    joint_names: tuple[str, ...] = OPENYAM_SIM_JOINTS
    tf_frames_local: dict[str, str] = {"base_link": OPENYAM_BASE}


class OpenYamSim(SimBody):
    """An OpenYAM arm in a simulated world, held at its home posture until a joint command comes; its gains are the real arm's, with no gravity compensation."""

    config: OpenYamSimConfig

    @staticmethod
    def usd_joint(name: str) -> str:
        """The USD names each joint as the real arm does: arm/yam_joint1 -> yam_joint1."""
        return name.partition("/")[2]

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        # Bolted to its mount, not a body the world lets fall.
        return SimulatedRobot(
            self.namespace,
            self.config.usd,
            held_until_commanded=True,
            odom_frame=self.attach_frame,
            free=False,
        )
