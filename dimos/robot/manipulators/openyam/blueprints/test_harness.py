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

"""The OpenYAM harness without hardware: the arm's joint correction, and the head camera the
height policy runs."""

import json
from typing import Any

import numpy as np
import pytest

from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.core.global_config import global_config
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.models.depth.depth_pro_2 import DepthPro2
from dimos.robot.manipulators.openyam.blueprints import harness
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from dimos.robot.manipulators.openyam.robot_use import OpenYamRobotUseModule


def _connection_kwargs(blueprint: Any) -> tuple[type, dict[str, Any]]:
    atom = next(
        atom
        for atom in blueprint.blueprints
        if issubclass(atom.module, (OpenYamConnection, MockJointConnection))
    )
    return atom.module, atom.kwargs


@pytest.fixture
def no_cameras(mocker, tmp_path):
    mocker.patch.object(harness, "find_v4l2_camera", return_value=None)
    mocker.patch.object(harness, "SAM3_CHECKPOINT", tmp_path / "no-sam3")
    mocker.patch.object(global_config, "simulation", "")


def test_harness_applies_the_joint_correction_file_when_there_is_one(
    no_cameras, mocker, tmp_path
) -> None:
    path = tmp_path / "joint_correction.json"
    path.write_text("{}")
    mocker.patch.object(harness, "JOINT_CORRECTION_FILE", path)
    module, kwargs = _connection_kwargs(harness.openyam_harness_stack(live_view=False).solidify())
    assert module is OpenYamConnection
    assert kwargs["joint_correction"] == str(path)


def test_harness_runs_on_raw_angles_without_the_file(no_cameras, mocker, tmp_path) -> None:
    mocker.patch.object(harness, "JOINT_CORRECTION_FILE", tmp_path / "missing.json")
    module, kwargs = _connection_kwargs(harness.openyam_harness_stack(live_view=False).solidify())
    assert module is OpenYamConnection
    assert kwargs.get("joint_correction", "off") == "off"


def test_simulated_harness_has_no_correction(no_cameras, mocker, tmp_path) -> None:
    path = tmp_path / "joint_correction.json"
    path.write_text("{}")
    mocker.patch.object(harness, "JOINT_CORRECTION_FILE", path)
    mocker.patch.object(global_config, "simulation", "mujoco")
    module, kwargs = _connection_kwargs(harness.openyam_harness_stack(live_view=False).solidify())
    assert module is MockJointConnection
    assert "joint_correction" not in kwargs


HEAD_OPTICAL = {"xyz": [-0.25, 0.0, 1.0], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}
LINK_TO_OPTICAL = {"xyz": [0.0, 0.059, 0.0], "quat_xyzw": [-0.5, 0.5, -0.5, 0.5]}


@pytest.fixture
def head_realsense(mocker, tmp_path):
    """A RealSense D455 plugged in as the head, no wrist camera, and its calibration file."""
    found = {"RealSense": ("/dev/video4", "Intel(R) RealSense(TM) Depth Camera 455")}
    mocker.patch.object(harness, "find_v4l2_camera", lambda name, **_: found.get(name))
    mocker.patch.object(harness, "SAM3_CHECKPOINT", tmp_path / "no-sam3")
    mocker.patch.object(harness, "JOINT_CORRECTION_FILE", tmp_path / "missing.json")
    mocker.patch.object(harness, "HEAD_CAMERA_FILE", tmp_path / "head_camera.json")
    mocker.patch.object(harness, "native_ready", return_value=True)
    mocker.patch.object(global_config, "simulation", "")
    return tmp_path / "head_camera.json"


def _atoms(policy: str, depth_type: str = "camera") -> dict[type, dict[str, Any]]:
    stack = harness.openyam_harness_stack(live_view=False, height_policy=policy)
    solid = stack.solidify(choices={"depth_type": depth_type})
    return {atom.module: atom.kwargs for atom in solid.blueprints}


def _planner_mounts(atoms: dict[type, dict[str, Any]]) -> dict[str, Any]:
    (kwargs,) = [k for k in atoms.values() if "static_transforms" in k]
    return {t.child_frame_id: t for t in kwargs["static_transforms"]}


def test_the_depth_policy_runs_the_head_as_dimos_realsense_camera(head_realsense) -> None:
    head_realsense.write_text(json.dumps({**HEAD_OPTICAL, "link_to_optical": LINK_TO_OPTICAL}))
    atoms = _atoms("depth")
    assert RealSenseCamera in atoms and WebcamModule not in atoms
    robot_use = atoms[OpenYamRobotUseModule]
    assert robot_use["height_policy"] == "depth" and robot_use["depth_cameras"] == ["cam_head"]
    # camera_link is placed so the device's colour optical frame lands where the board put it.
    link = _planner_mounts(atoms)[harness.HEAD_LINK].to_matrix()
    optical = link @ harness._matrix(LINK_TO_OPTICAL)
    np.testing.assert_allclose(optical, harness._matrix(HEAD_OPTICAL), atol=1e-9)


@pytest.mark.parametrize("policy", ["agent", "none", "depth"])
def test_without_depth_the_head_is_a_colour_camera(head_realsense, policy) -> None:
    # No link_to_optical yet: even the depth policy runs the head as a colour camera.
    head_realsense.write_text(json.dumps(HEAD_OPTICAL))
    atoms = _atoms(policy)
    assert WebcamModule in atoms and RealSenseCamera not in atoms
    robot_use = atoms[OpenYamRobotUseModule]
    assert robot_use["height_policy"] == policy
    assert harness.HEAD_FRAME in _planner_mounts(atoms)


@pytest.fixture
def head_and_wrist(head_realsense, mocker):
    """The head RealSense and the wrist camera both plugged in."""
    found = {
        "RealSense": ("/dev/video4", "Intel(R) RealSense(TM) Depth Camera 455"),
        "USB  CAMERA  4K": ("/dev/video10", "USB  CAMERA  4K"),
    }
    mocker.patch.object(harness, "find_v4l2_camera", lambda name, **_: found.get(name))
    return head_realsense


@pytest.mark.parametrize("depth_type", ["camera", "model"])
def test_the_depth_policy_runs_one_shared_depth_pro_2(head_and_wrist, depth_type) -> None:
    # The robot API asks it for the depth of pictures from cameras without their own.
    head_and_wrist.write_text(json.dumps({**HEAD_OPTICAL, "link_to_optical": LINK_TO_OPTICAL}))
    atoms = _atoms("depth", depth_type)
    assert DepthPro2 in atoms
    assert atoms[OpenYamRobotUseModule]["depth_cameras"] == ["cam_head"]
    # The RealSense streams the head's depth only under depth_type=camera.
    assert (RealSenseCamera in atoms) == (depth_type == "camera")


@pytest.mark.parametrize("policy", ["agent", "none"])
def test_only_the_depth_policy_runs_the_depth_model(head_and_wrist, policy) -> None:
    head_and_wrist.write_text(json.dumps(HEAD_OPTICAL))
    atoms = _atoms(policy, "model")
    assert DepthPro2 not in atoms
