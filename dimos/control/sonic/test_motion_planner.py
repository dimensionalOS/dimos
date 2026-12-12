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

"""Dense planner contracts independent of the SONIC actuator policy."""

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.sonic import motion_planner
from dimos.control.sonic.motion_planner import SonicMotionPlanner, planner_inputs, resample_qpos
from dimos.robot.unitree.g1.control_safety import G1ControlError


@pytest.fixture(autouse=True)
def asset_verification(mocker):
    return mocker.patch.object(motion_planner, "verify")


@pytest.fixture
def context():
    poses = np.zeros((4, 36), dtype=np.float32)
    poses[:, :3] = [2, -3, 0.8]
    poses[:, 3:7] = Rotation.from_euler("z", 0.7).as_quat(scalar_first=True)
    poses[:, 7:] = np.arange(29) * 0.01
    return poses


def test_resampling_preserves_world_frame_joint_order_and_short_quaternion_arc(context):
    poses = context[:2].copy()
    poses[1, 0] += 1
    poses[1, 7:] += 0.1
    poses[1, 3:7] *= -1

    result = resample_qpos(poses, 2)

    np.testing.assert_allclose(result[:, 0], [2, 2.6, 3], atol=1e-6)
    np.testing.assert_allclose(
        result[:, 7:], poses[0, 7:] + np.array([[0], [0.06], [0.1]]), atol=1e-6
    )
    np.testing.assert_allclose(
        Rotation.from_quat(result[:, 3:7], scalar_first=True).as_matrix(),
        np.tile(Rotation.from_quat(poses[0, 3:7], scalar_first=True).as_matrix(), (3, 1, 1)),
        atol=1e-7,
    )


def test_inputs_snapshot_context_and_keep_seed_without_world_realignment(context):
    movement = np.array([0, 1, 0], np.float32)
    inputs = planner_inputs(context, 1, movement, movement, 0.2, -1, seed=7)
    context[:] = 0
    movement[:] = 0

    np.testing.assert_array_equal(
        inputs["context_mujoco_qpos"][0, 0, :3], np.array([2, -3, 0.8], np.float32)
    )
    np.testing.assert_array_equal(inputs["movement_direction"], [[0, 1, 0]])
    np.testing.assert_array_equal(inputs["random_seed"], [7])


def test_reference_source_loads_only_planner_and_returns_its_dense_poses(
    mocker, context, asset_verification
):
    create = mocker.patch.object(motion_planner, "create_sonic_session")
    create.return_value.run.return_value = [context[None], np.array([4])]
    planner = SonicMotionPlanner(Path("planner.onnx"), cpu_simulation=True)

    result = planner.generate(
        context, mode=1, movement=np.array([1, 0, 0]), facing=np.array([1, 0, 0]), speed=0.2
    )

    create.assert_called_once_with(
        "planner", Path("planner.onnx"), allow_cpu_shape_ops=True, cpu_simulation=True
    )
    asset_verification.assert_called_once_with(
        Path("planner.onnx"), motion_planner.MODEL_FILES["planner_sonic.onnx"]
    )
    np.testing.assert_allclose(result, np.repeat(context[:1], 6, axis=0), atol=1e-7)


def test_wrong_planner_checkpoint_is_rejected_before_session_creation(mocker, asset_verification):
    create = mocker.patch.object(motion_planner, "create_sonic_session")
    asset_verification.side_effect = ValueError("SONIC SHA-256 mismatch")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        SonicMotionPlanner(Path("planner.onnx"), cpu_simulation=True)
    create.assert_not_called()


@pytest.mark.parametrize("corruption", ["nonfinite", "quaternion", "count", "shape"])
def test_corrupt_prediction_never_becomes_a_reference(mocker, context, corruption):
    create = mocker.patch.object(motion_planner, "create_sonic_session")
    result = [context.copy(), np.array([4])]
    if corruption == "nonfinite":
        result[0][1, 7] = np.nan
    elif corruption == "quaternion":
        result[0][1, 3:7] *= 2
    elif corruption == "count":
        result[1] = np.array([5])
    else:
        result[0] = result[0][:, :35]
    create.return_value.run.return_value = result
    planner = SonicMotionPlanner(Path("planner.onnx"), cpu_simulation=True)

    with pytest.raises(G1ControlError):
        planner.generate(context, mode=0, movement=np.zeros(3), facing=np.array([1, 0, 0]), speed=0)


def test_invalid_context_fails_before_inference(mocker, context):
    create = mocker.patch.object(motion_planner, "create_sonic_session")
    planner = SonicMotionPlanner(Path("planner.onnx"), cpu_simulation=True)
    context[2, 3:7] = 0

    with pytest.raises(ValueError, match="unit WXYZ"):
        planner.generate(context, mode=0, movement=np.zeros(3), facing=np.array([1, 0, 0]), speed=0)
    create.return_value.run.assert_not_called()
