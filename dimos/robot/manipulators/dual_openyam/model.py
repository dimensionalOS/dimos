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

"""Dual OpenYAM models: the calibrated workcell for planning and control, and the MuJoCo rig."""

import hashlib
import json
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.damiao.robot import MujocoScene
from dimos.utils.data import LfsPath

DUAL_OPENYAM_ARTIFACT = "f8458ef9012ebf6edb7e2cbef65252c2/dual_openyam_workcell_v7"
DUAL_OPENYAM_PACKAGE = LfsPath(DUAL_OPENYAM_ARTIFACT)
DUAL_OPENYAM_MODEL_PATH = DUAL_OPENYAM_PACKAGE / "dual_openyam.urdf"
DUAL_OPENYAM_PACKAGE_PATHS: dict[str, Path] = {
    "dual_openyam_workcell": DUAL_OPENYAM_PACKAGE,
}
DUAL_OPENYAM_FINGER_JOINTS = tuple(
    f"{side}_finger_{jaw}_joint" for side in ("left", "right") for jaw in ("left", "right")
)
# The rig's touch calibration: arm base poses, table height, overhead camera, tool frames.
DUAL_OPENYAM_CALIBRATION_PATH = (
    Path(__file__).parent / "calibration" / "dual_openyam_calibration_2026-10-15.json"
)


def _workcell_urdf_with_measured_bases() -> Path:
    arms = json.loads(DUAL_OPENYAM_CALIBRATION_PATH.read_text())["arms"]
    tree = ET.parse(DUAL_OPENYAM_MODEL_PATH)
    for joint in tree.getroot().iter("joint"):
        name = joint.attrib["name"]
        if name in ("left_arm_fixed_joint", "right_arm_fixed_joint"):
            origin = joint.find("origin")
            assert origin is not None
            x, y, z = arms[name.removesuffix("_arm_fixed_joint")]["base_in_rig"]["xyz_m"]
            origin.set("xyz", f"{x} {y} {z}")
    xml = ET.tostring(tree.getroot(), encoding="unicode")
    digest = hashlib.sha256(xml.encode()).hexdigest()[:16]
    path = Path(tempfile.gettempdir()) / "dimos" / "dual_openyam" / digest / "dual_openyam.urdf"
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        partial = path.with_suffix(f".{os.getpid()}.tmp")
        partial.write_text(xml)
        partial.replace(path)
    return path


# Joint 3 uses the rig's calibrated zero, built into the workcell model; the arm bases sit
# where the calibration measured them, not where the packaged URDF put them. Fingers stay
# at zero, closed: the jaws are driven as one opening per gripper.
DUAL_OPENYAM_MODEL = RobotModel.from_file(
    _workcell_urdf_with_measured_bases(), package_paths=DUAL_OPENYAM_PACKAGE_PATHS
).with_fixed_joints(*DUAL_OPENYAM_FINGER_JOINTS)
DUAL_OPENYAM_SOURCE_PATH = DUAL_OPENYAM_PACKAGE / "SOURCE.md"
DUAL_OPENYAM_ABC_LICENSE_PATH = DUAL_OPENYAM_PACKAGE / "ABC_LICENSE"
DUAL_OPENYAM_I2RT_LICENSE_PATH = DUAL_OPENYAM_PACKAGE / "I2RT_YAM_LICENSE"

_SIM_ASSETS = Path(__file__).resolve().parent / "assets"
# The rig for ``--simulation mujoco``: both arms where the calibration puts them,
# the table with its objects, and the overhead and wrist cameras; the overhead one also gives depth.
DUAL_OPENYAM_MUJOCO = MujocoScene(
    robot=_SIM_ASSETS / "dual_openyam.xml",
    meshdir=DUAL_OPENYAM_PACKAGE / "assets",
    world=_SIM_ASSETS / "table.xml",
    cameras=("overhead", "left_wrist", "right_wrist"),
    depth_camera="overhead",
)
