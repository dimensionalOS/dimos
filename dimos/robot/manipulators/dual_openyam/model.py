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

"""Dual OpenYAM models: the calibrated workcell for planning and control, and the gravity model."""

from pathlib import Path

from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.damiao.robot import MujocoScene
from dimos.utils.data import LfsPath

# LFS extraction caches by directory name. Version revised artifacts so they cannot
# silently reuse an obsolete extracted model.
DUAL_OPENYAM_ARTIFACT = "dual_openyam_workcell_v7"
DUAL_OPENYAM_PACKAGE = LfsPath(DUAL_OPENYAM_ARTIFACT)
DUAL_OPENYAM_MODEL_PATH = DUAL_OPENYAM_PACKAGE / "dual_openyam.urdf"
DUAL_OPENYAM_PACKAGE_PATHS: dict[str, Path] = {
    "dual_openyam_workcell": DUAL_OPENYAM_PACKAGE,
}
DUAL_OPENYAM_FINGER_JOINTS = tuple(
    f"{side}_finger_{jaw}_joint" for side in ("left", "right") for jaw in ("left", "right")
)
# The workcell package also holds the rig's measured joint-1 range and joint-3 zero
# offsets. The arms do not use them yet: joint 1 keeps -150 to 180 deg and joint 3
# keeps the i2rt zero. Fingers stay at zero, closed: the jaws are driven as one
# opening per gripper.
DUAL_OPENYAM_MODEL = (
    RobotModel.from_file(DUAL_OPENYAM_MODEL_PATH, package_paths=DUAL_OPENYAM_PACKAGE_PATHS)
    .with_fixed_joints(*DUAL_OPENYAM_FINGER_JOINTS)
    .with_joint_position_limits("left_joint1", lower=-2.61799, upper=3.14159)
    .with_joint_position_limits("right_joint1", lower=-2.61799, upper=3.14159)
    .with_joint_origin("left_joint3", xyz=(4.08431e-07, -0.0688, 0.264), rpy=(0.0, 0.0, -3.14159))
    .with_joint_origin("right_joint3", xyz=(4.08431e-07, -0.0688, 0.264), rpy=(0.0, 0.0, -3.14159))
)
DUAL_OPENYAM_SOURCE_PATH = DUAL_OPENYAM_PACKAGE / "SOURCE.md"
DUAL_OPENYAM_ABC_LICENSE_PATH = DUAL_OPENYAM_PACKAGE / "ABC_LICENSE"
DUAL_OPENYAM_I2RT_LICENSE_PATH = DUAL_OPENYAM_PACKAGE / "I2RT_YAM_LICENSE"

# The rig's touch calibration: arm base poses, table height, overhead camera, tool frames.
DUAL_OPENYAM_CALIBRATION_PATH = (
    Path(__file__).parent / "calibration" / "dual_openyam_calibration_2026-10-15.json"
)

# What the motors' gravity torques are computed from: both arms level, 0.62 m apart,
# with the i2rt link masses. Arm calibration files are keyed to this model.
DUAL_OPENYAM_GRAVITY_PACKAGE = LfsPath("dual_openyam_abc_box_v2")
DUAL_OPENYAM_GRAVITY_MODEL = RobotModel.from_file(
    DUAL_OPENYAM_GRAVITY_PACKAGE / "dual_openyam.urdf",
    package_paths={"dual_openyam_abc_box": DUAL_OPENYAM_GRAVITY_PACKAGE},
)

_SIM_ASSETS = Path(__file__).resolve().parent / "assets"
# The rig for ``--simulation mujoco``: both arms where the calibration puts them,
# the table with its objects, and the overhead and wrist cameras.
DUAL_OPENYAM_MUJOCO = MujocoScene(
    robot=_SIM_ASSETS / "dual_openyam.xml",
    meshdir=DUAL_OPENYAM_PACKAGE / "assets",
    world=_SIM_ASSETS / "table.xml",
    cameras=("overhead", "left_wrist", "right_wrist"),
)
