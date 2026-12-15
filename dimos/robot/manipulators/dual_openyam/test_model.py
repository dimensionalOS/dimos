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

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio
import pytest
from scipy.spatial.transform import Rotation

from dimos.robot.manipulators.dual_openyam.model import (
    DUAL_OPENYAM_ARTIFACT,
    DUAL_OPENYAM_CALIBRATION_PATH,
    DUAL_OPENYAM_FINGER_JOINTS,
    DUAL_OPENYAM_MODEL,
    DUAL_OPENYAM_MODEL_PATH,
    DUAL_OPENYAM_PACKAGE,
    DUAL_OPENYAM_PACKAGE_PATHS,
)

pytestmark = pytest.mark.self_hosted


def _tree() -> ET.Element:
    return ET.fromstring(DUAL_OPENYAM_MODEL.load().xml)


def _joint(root: ET.Element, name: str) -> ET.Element:
    result = root.find(f"./joint[@name='{name}']")
    assert result is not None
    return result


def test_model_package_is_versioned_and_self_contained() -> None:
    assert (
        Path(DUAL_OPENYAM_PACKAGE).name
        == Path(DUAL_OPENYAM_ARTIFACT).name
        == "dual_openyam_workcell_v7"
    )
    assert DUAL_OPENYAM_MODEL_PATH.is_file()
    assert DUAL_OPENYAM_PACKAGE_PATHS == {
        "dual_openyam_workcell": DUAL_OPENYAM_PACKAGE,
    }
    for mesh in ET.parse(DUAL_OPENYAM_MODEL_PATH).getroot().findall("./link/*/geometry/mesh"):
        uri = mesh.attrib["filename"]
        prefix = "package://dual_openyam_workcell/"
        assert uri.startswith(prefix)
        assert (Path(DUAL_OPENYAM_PACKAGE) / uri.removeprefix(prefix)).is_file()


def test_arm_bases_sit_where_the_rig_calibration_put_them() -> None:
    calibration = json.loads(DUAL_OPENYAM_CALIBRATION_PATH.read_text())
    model = pinocchio.buildModelFromXML(DUAL_OPENYAM_MODEL.load().xml)
    data = model.createData()
    pinocchio.framesForwardKinematics(model, data, pinocchio.neutral(model))
    rig = data.oMf[model.getFrameId("dual_openyam_base")]
    for side in ("left", "right"):
        expected = calibration["arms"][side]["base_in_rig"]
        base = rig.actInv(data.oMf[model.getFrameId(f"{side}_base")])
        np.testing.assert_allclose(base.translation, expected["xyz_m"], atol=1e-6)
        error = Rotation.from_matrix(base.rotation).inv() * Rotation.from_quat(
            expected["quat_xyzw"]
        )
        assert error.magnitude() < 1e-4


def test_arm_chains_match_except_the_calibrated_joint3_zero_and_use_two_rad_s_limits() -> None:
    calibration = json.loads(DUAL_OPENYAM_CALIBRATION_PATH.read_text())
    root = _tree()
    for index in range(1, 7):
        left = _joint(root, f"left_joint{index}")
        right = _joint(root, f"right_joint{index}")
        assert left.attrib["type"] == right.attrib["type"] == "revolute"
        for element_name in ("origin", "axis", "limit"):
            left_element = left.find(element_name)
            right_element = right.find(element_name)
            assert left_element is not None and right_element is not None
            if index != 3 or element_name != "origin":
                assert left_element.attrib == right_element.attrib
        limit = left.find("limit")
        assert limit is not None
        assert float(limit.attrib["velocity"]) == 2.0
    for side in ("left", "right"):
        origin = _joint(root, f"{side}_joint3").find("origin")
        assert origin is not None
        assert origin.attrib["xyz"] == "4.08431e-07 -0.0688 0.264"
        # The calibrated zero is a pitch about joint 3's own axis (y).
        roll, pitch, yaw = (float(value) for value in origin.attrib["rpy"].split())
        assert (roll, yaw) == (0.0, -3.14159)
        assert pitch == calibration["arms"][side]["joint_zero_offsets_rad"]["joint3"]


def test_model_exposes_twelve_arm_joints_and_fixed_finger_geometry() -> None:
    model = pinocchio.buildModelFromXML(DUAL_OPENYAM_MODEL.load().xml)
    expected = tuple(f"{side}_joint{index}" for side in ("left", "right") for index in range(1, 7))
    assert model.nq == 12
    assert model.nv == 12
    assert tuple(str(name) for name in model.names[1:]) == expected

    root = _tree()
    for name in DUAL_OPENYAM_FINGER_JOINTS:
        joint = _joint(root, name)
        assert joint.attrib["type"] == "fixed"
        assert joint.find("axis") is None
        assert joint.find("limit") is None
    for side in ("left", "right"):
        assert _joint(root, f"{side}_grasp_frame_joint").attrib["type"] == "fixed"


def test_model_environment_is_only_the_camera_post_and_overhead_camera() -> None:
    root = _tree()
    assert len(root.findall("link")) == 22
    assert len(root.findall("joint")) == 21
    workcell = root.find("./link[@name='workcell']")
    assert workcell is not None
    assert [c.attrib["name"] for c in workcell.findall("collision")] == [
        "camera_post",
        "overhead_camera",
    ]
    assert workcell.find("visual") is None and workcell.find("inertial") is None
    xml = ET.tostring(root, encoding="unicode").lower()
    for excluded in ("table", "cabinet", "enclosure", "gate", "wall", "bottle", "bin"):
        assert excluded not in xml
