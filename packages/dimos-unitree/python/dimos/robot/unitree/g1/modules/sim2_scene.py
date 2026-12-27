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

"""The G1 desk asset and the sensor mounts it exposes."""

from pydantic import Field

from dimos.core.core import rpc
from dimos.hardware.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.scene import skeleton_scene
from dimos.utils.data import LfsPath

PELVIS = "world/g1_29dof_rev_1_0/Geometry/pelvis"
TORSO = PELVIS + "/waist_yaw_link/waist_roll_link/torso_link"


def desk_model() -> UsdModel:
    """Materialize mesh sidecars only for a deployment that selected this scene."""
    return skeleton_scene(
        UsdModel.from_file(LfsPath("c21c92f4d76f2327ead5d01a98b1bca1/sim2_g1_usd/world.usda"))
    )


class G1DeskConfig(SimHardwareConfig):
    usd: UsdModel = Field(default_factory=desk_model)


class G1Desk(SimHardwareModule):
    config: G1DeskConfig
    mounts = Mounts(PELVIS + "/imu_mount", TORSO + "/camera_mount", TORSO + "/lidar_mount")


# The same G1 without the desk, mounted on a scene's spawn point; its paths start at the robot, not at /world.
G1_PELVIS = "g1_29dof_rev_1_0/Geometry/pelvis"
G1_TORSO = G1_PELVIS + "/waist_yaw_link/waist_roll_link/torso_link"


def g1_model() -> UsdModel:
    return skeleton_scene(
        UsdModel.from_file(LfsPath("c21c92f4d76f2327ead5d01a98b1bca1/sim2_g1_usd/g1/g1.usda"))
    )


class G1Config(SimHardwareConfig):
    usd: UsdModel = Field(default_factory=g1_model)


class G1(SimHardwareModule):
    """A G1 alone, to attach to a scene's spawn point; several can share one world."""

    config: G1Config
    mounts = Mounts(G1_PELVIS + "/imu_mount", G1_TORSO + "/camera_mount", G1_TORSO + "/lidar_mount")

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        # A free body the world moves, not a part welded to its spawn point; held still until the policy first commands it.
        return SimulatedRobot(self.namespace, self.config.usd, held_until_commanded=True)
