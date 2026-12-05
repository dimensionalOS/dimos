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

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

pytest.importorskip("pxr")
make_usd = pytest.importorskip("dimos.robot.unitree.g1.assets.make_usd")

_USD = Path(__file__).parent / "g1.usda"

# The joints of Unitree's g1_29dof.xml, in its order.
_JOINTS = [
    f"{side}_{joint}_joint"
    for side in ("left", "right")
    for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
] + [
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    *(
        f"{side}_{joint}_joint"
        for side in ("left", "right")
        for joint in (
            "shoulder_pitch",
            "shoulder_roll",
            "shoulder_yaw",
            "elbow",
            "wrist_roll",
            "wrist_pitch",
            "wrist_yaw",
        )
    ),
]

# MuJoCo's world (position, wxyz quaternion) from mj_forward on the upstream MJCF (the commit make_usd.py pins), every joint at zero and the base at the origin.
_MUJOCO_POSES = {
    "left_ankle_roll_link": (
        [-2.330904888225498e-06, 0.118506455, -0.7568637524221747],
        [1.0, 0.0, 0.0, 0.0],
    ),
    "right_wrist_yaw_link": (
        [0.19977428480554452, -0.14865141941311577, 0.09523278209847776],
        [0.9999999946057402, -2.9274470605590038e-05, 2.747164503167542e-05, 9.579579294906676e-05],
    ),
    "torso_link": ([-0.0039635, 0.0, 0.054], [1.0, 0.0, 0.0, 0.0]),
}


@pytest.fixture(scope="module")
def g1() -> UsdModel:
    return UsdModel.from_file(_USD)


def test_the_g1_usd_is_a_skeleton(g1: UsdModel) -> None:
    assert usd_skeleton_problems(g1) == []


def test_the_g1_tf_has_a_frame_per_body_and_a_moving_edge_per_mjcf_joint(g1: UsdModel) -> None:
    assert g1.root_link == "G1/pelvis"
    links = {frame.rsplit("/", 1)[-1] for frame in g1.tf_frames}
    assert {"pelvis", "torso_link", "left_ankle_roll_link", "right_wrist_yaw_link"} <= links
    assert len(g1.tf_frames) == len(_JOINTS) + 2, "G1, the pelvis and a body per joint"

    revolute = [joint for joint in g1.joints if joint.type == "revolute"]
    assert [joint.name for joint in revolute] == _JOINTS
    moving = {(edge.parent, edge.child) for edge in g1.moving_transforms()}
    assert moving == {(joint.parent_link, joint.child_link) for joint in revolute}
    (floating,) = [joint for joint in g1.joints if joint.type == "floating"]
    assert (floating.name, floating.child_link) == ("floating_base_joint", "G1/pelvis")


def test_the_g1_zero_pose_matches_mujoco(g1: UsdModel) -> None:
    # Each body's world pose composed from the tf edges (the joints at zero), from G1 down.
    edges = {edge.child: edge for edge in (*g1.static_transforms(), *g1.moving_transforms())}

    def world(frame: str) -> np.ndarray:
        if frame not in edges:
            return np.eye(4)
        edge = edges[frame]
        local = np.eye(4)
        local[:3, :3] = Rotation.from_quat(edge.rotation).as_matrix()
        local[:3, 3] = edge.translation
        return world(edge.parent) @ local

    frames = {frame.rsplit("/", 1)[-1]: frame for frame in g1.tf_frames}
    for body, (position, wxyz) in _MUJOCO_POSES.items():
        pose = world(frames[body])
        np.testing.assert_allclose(
            pose[:3, 3], position, atol=make_usd.POSE_TOLERANCE, err_msg=body
        )
        expected = Rotation.from_quat([*wxyz[1:], wxyz[0]]).as_matrix()
        np.testing.assert_allclose(
            pose[:3, :3], expected, atol=make_usd.POSE_TOLERANCE, err_msg=body
        )
