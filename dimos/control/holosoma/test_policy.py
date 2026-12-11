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

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
onnx = pytest.importorskip("onnx")

from holosoma_inference.tracking.reference import ReferenceMotion

from dimos.control.holosoma.policy import (
    JOINT_NAMES,
    KeypointPoses,
    RootState,
    SparseReference,
    Tracker,
)


@pytest.fixture(params=["local", "global_mocap", "global_superodom"])
def tracker(request, tmp_path):
    metadata = json.loads(
        (Path(__file__).with_name("testdata") / f"{request.param}.json").read_text()
    )
    groups = json.loads(metadata["holosoma_tracker_observation_layout"])
    width = sum(g["history_length"] * sum(t["dim"] for t in g["terms"]) for g in groups)
    # Gather non-adjacent observations as actions to expose mapping and scaling errors.
    indices = np.linspace(0, width - 1, 29).astype(np.int64)
    indices[2] = 54 + 8 * 29  # newest joint-position sample, including zero-padded histories
    if request.param != "local":
        indices[-4] = 1199 + 4 * 9 + 2  # first lookahead's left-wrist height residual
    graph = onnx.helper.make_graph(
        [onnx.helper.make_node("Gather", ["obs", "indices"], ["actions"], axis=1)],
        "contract_probe",
        [onnx.helper.make_tensor_value_info("obs", onnx.TensorProto.FLOAT, [1, width])],
        [onnx.helper.make_tensor_value_info("actions", onnx.TensorProto.FLOAT, [1, 29])],
        initializer=[onnx.numpy_helper.from_array(indices, "indices")],
    )
    model = onnx.helper.make_model(graph, opset_imports=[onnx.helper.make_opsetid("", 13)])
    model.ir_version = 8
    onnx.helper.set_model_props(model, metadata)
    path = tmp_path / "probe.onnx"
    onnx.save(model, path)
    result = Tracker(path, request.param)
    result.probe_indices = indices
    return result


@pytest.fixture
def reference():
    frames = np.arange(30, dtype=np.float32)
    return ReferenceMotion(
        joint_pos=frames[:, None] * 0.01 + np.arange(29, dtype=np.float32)[None] * 0.02,
        joint_vel=np.full((30, 29), 0.5, dtype=np.float32),
        anchor_quat_w=Rotation.from_euler("z", (-0.4 + frames * 0.002)[:, None]).as_quat(
            scalar_first=True
        ),
        anchor_pos_w=np.column_stack([1 + frames * 0.01, 2 - frames * 0.005, 0.8 + frames * 0.001]),
        fps=50.0,
    )


def inputs(tracker):
    order = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
    default = np.array(tracker.contract.default_joint_pos)[order]
    rotation = Rotation.from_euler("xyz", [0.1, -0.15, 0.6])
    return dict(
        q=default + np.arange(29) * 0.013,
        dq=np.arange(29) * 0.11,
        quat_wxyz=rotation.as_quat(scalar_first=True),
        gyro_body=np.array([0.3, -0.7, 0.9]),
        root=RootState(np.array([-3.0, 0.5, 0.78]), np.array([0.4, -0.2, 0.05])),
    )


def first_observation(tracker, reference, state):
    """Independent numerical oracle for the first frame of the released dense contract."""
    order = [JOINT_NAMES.index(name) for name in tracker.contract.dof_names]
    robot = Rotation.from_quat(state["quat_wxyz"], scalar_first=True)
    robot_heading = Rotation.from_euler("z", 0.6)
    reference_heading = Rotation.from_euler("z", -0.4)
    alignment = robot_heading * reference_heading.inv()
    offsets = [0, 2, 4, 6, 8]
    poses = np.concatenate([reference.joint_pos(i)[order] for i in offsets])
    velocities = np.concatenate([reference.joint_vel(i)[order] for i in offsets])
    orientation = np.concatenate(
        [
            (
                robot.inv()
                * alignment
                * Rotation.from_quat(reference.anchor_quat_w(i), scalar_first=True)
            )
            .as_matrix()[:, :2]
            .ravel()
            for i in offsets
        ]
    )
    root_delta = np.concatenate(
        [
            robot.inv().apply(
                alignment.apply(reference.anchor_pos_w(i) - reference.anchor_pos_w(0))
            )
            for i in offsets
        ]
    )
    values = {
        "projected_gravity": robot.inv().apply([0, 0, -1]),
        "base_ang_vel": state["gyro_body"],
        "joint_pos": state["q"][order] - np.array(tracker.contract.default_joint_pos),
        "joint_vel": state["dq"][order],
        "last_action": np.zeros(29),
        "base_lin_vel": robot.inv().apply(state["root"].velocity),
        "ref_joint_pos": poses,
        "ref_joint_vel": velocities,
        "ref_joint_pos_vel": np.concatenate([poses, velocities]),
        "ref_anchor_ori_6d": orientation,
        "ref_anchor_pos_delta": root_delta,
        "pose_validity": [1],
    }
    result = []
    for group in tracker.contract.groups:
        for term in group.terms:
            if term.kind in ("zeros", "keypoint_poses", "keypoint_masks"):
                value = np.zeros(term.dim)
            elif term.kind == "constant":
                value = np.array(term.value)
            elif term.kind == "encoder_select":
                value = np.array([1.0, 0.0])
            else:
                value = np.asarray(values[term.kind])
            value = value * term.scale
            old = value if tracker.variant == "local" else np.zeros_like(value)
            result.extend([old] * (group.history_length - 1) + [value])
    return np.concatenate(result)


def test_observation_joint_mapping_rotations_history_and_action_scaling(tracker, reference):
    state = inputs(tracker)
    tracker.set_reference(reference, 0)
    command = tracker.step(**state, elapsed_seconds=0.0)
    expected = first_observation(tracker, reference, state)
    np.testing.assert_allclose(tracker.native.last_observation, expected, rtol=0, atol=2e-6)
    order = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
    raw = expected[tracker.probe_indices]
    expected_q = (
        np.array(tracker.contract.default_joint_pos)
        + np.clip(raw, -20, 20) * tracker.contract.action_scale
    )
    np.testing.assert_allclose(command.q, expected_q[order], atol=2e-6)
    np.testing.assert_allclose(command.kp, np.array(tracker.contract.kp)[order], atol=1e-6)
    np.testing.assert_allclose(command.kd, np.array(tracker.contract.kd)[order], atol=1e-6)
    np.testing.assert_array_equal(command.dq, np.zeros(29))
    np.testing.assert_array_equal(command.tau, np.zeros(29))


def test_streaming_preserves_history_and_reset_recaptures_alignment(tracker, reference):
    state = inputs(tracker)
    tracker.set_reference(reference, 0)
    first = tracker.step(**state, elapsed_seconds=0.0)
    first_obs = np.array(tracker.native.last_observation)
    state["gyro_body"] = np.array([1.3, -0.7, 0.9])
    tracker.set_reference(reference, 2)
    tracker.step(**state, elapsed_seconds=0.04)
    obs = np.array(tracker.native.last_observation)
    # Gyro history is term-major and oldest first, after 9 gravity samples.
    np.testing.assert_allclose(obs[27:51], first_obs[30:54], atol=1e-6)
    np.testing.assert_allclose(obs[51:54], state["gyro_body"], atol=1e-6)
    # A previous returned command is independent of subsequent native steps.
    saved = first.q.copy()
    tracker.reset()
    tracker.set_reference(reference, 0)
    state = inputs(tracker)
    restarted = tracker.step(**state, elapsed_seconds=0.0)
    np.testing.assert_array_equal(first.q, saved)
    np.testing.assert_allclose(restarted.q, first.q, atol=1e-6)
    np.testing.assert_allclose(tracker.native.last_observation, first_obs, atol=1e-6)


def test_rejects_bad_orientation_and_nonadvancing_clock(tracker, reference):
    state = inputs(tracker)
    tracker.set_reference(reference, 0)
    with pytest.raises(ValueError, match="unit quaternion"):
        tracker.step(**{**state, "quat_wxyz": np.zeros(4)}, elapsed_seconds=0.0)
    tracker.step(**state, elapsed_seconds=0.0)
    with pytest.raises(ValueError, match="must advance"):
        tracker.step(**state, elapsed_seconds=0.0)


def test_native_observation_and_action_limits_are_preserved(tracker, reference):
    state = inputs(tracker)
    state["q"] += 200.0
    tracker.set_reference(reference, 0)
    command = tracker.step(**state, elapsed_seconds=0.0)
    obs = np.array(tracker.native.last_observation)
    assert obs.max() == tracker.contract.observation_clip
    actions = obs[tracker.probe_indices]
    assert actions.max() > tracker.contract.action_clip
    expected = (
        np.array(tracker.contract.default_joint_pos)
        + np.clip(actions, -tracker.contract.action_clip, tracker.contract.action_clip)
        * tracker.contract.action_scale
    )
    order = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
    np.testing.assert_allclose(command.q, expected[order], atol=2e-6)


def test_global_pose_loss_contract(tracker, reference):
    state = inputs(tracker)
    tracker.set_reference(reference, 0)
    tracker.step(**state, elapsed_seconds=0.0)
    state["root"] = None
    if tracker.variant == "global_mocap":
        with pytest.raises(ValueError, match="requires a valid world pelvis"):
            tracker.step(**state, elapsed_seconds=0.02)
        return
    tracker.step(**state, elapsed_seconds=0.02)
    observation = np.array(tracker.native.last_observation)
    if tracker.variant == "global_superodom":
        assert observation[-1] == 0
        np.testing.assert_array_equal(observation[861:864], np.zeros(3))
        np.testing.assert_array_equal(observation[1154:1169], np.zeros(15))
    else:
        np.testing.assert_array_equal(observation[-3:], [1.0, 0.0, 0.0])


@pytest.mark.parametrize("tracker", ["global_superodom"], indirect=True)
def test_sparse_pose_loss_keeps_wrist_residuals_while_masking_root_channels(tracker, reference):
    state = inputs(tracker)
    keypoints = KeypointPoses(
        np.tile(state["root"].position, (6, 1)), np.tile([1.0, 0, 0, 0], (6, 1))
    )
    targets = np.tile(keypoints.positions, (5, 1, 1))
    targets[:, 4, 0] += 0.1
    sparse = SparseReference("three_point", targets, np.tile(keypoints.orientations, (5, 1, 1)))
    tracker.set_reference(reference, 0, sparse=sparse)
    tracker.step(**state, keypoints=keypoints, elapsed_seconds=0.0)
    before = np.asarray(tracker.native.last_observation).copy()
    tracker.step(**{**state, "root": None}, keypoints=keypoints, elapsed_seconds=0.02)
    lost = np.asarray(tracker.native.last_observation).copy()
    assert lost[-1] == 0
    np.testing.assert_array_equal(lost[861:864], np.zeros(3))
    np.testing.assert_array_equal(lost[1154:1169], np.zeros(15))
    np.testing.assert_array_equal(lost[1199:1501], before[1199:1501])
    # Native residuals use float32 world positions before subtraction.
    np.testing.assert_allclose(lost[1199:1469].reshape(5, 6, 9)[:, 4, 0], 0.1, atol=2e-7)
    tracker.step(**state, keypoints=keypoints, elapsed_seconds=0.04)
    restored = np.asarray(tracker.native.last_observation)
    assert restored[-1] == 1
    np.testing.assert_array_equal(restored[1154:1501], before[1154:1501])


def test_sparse_targets_reach_native_in_world_frame_and_dense_mode_can_resume(tracker, reference):
    state = inputs(tracker)
    body_rotation = Rotation.from_euler("z", np.pi / 2)
    keypoints = KeypointPoses(
        positions=np.tile(state["root"].position, (6, 1)),
        orientations=np.tile(body_rotation.as_quat(scalar_first=True), (6, 1)),
    )
    targets = np.tile(keypoints.positions, (5, 1, 1))
    targets[:, 4, 0] += 0.1
    sparse = SparseReference("three_point", targets, np.tile(keypoints.orientations, (5, 1, 1)))
    if tracker.variant == "local":
        with pytest.raises(ValueError, match="does not support sparse"):
            tracker.set_reference(reference, 0, sparse=sparse)
        return
    tracker.set_reference(reference, 0, sparse=sparse)
    with pytest.raises(ValueError, match="actual world robot keypoint"):
        tracker.step(**state, elapsed_seconds=0.0)
    command = tracker.step(**state, keypoints=keypoints, elapsed_seconds=0.0)
    observation = np.asarray(tracker.native.last_observation)
    residuals = observation[1199:1469].reshape(5, 6, 9)
    np.testing.assert_allclose(residuals[:, 4, :3], np.tile([0, -0.1, 0], (5, 1)), atol=1e-6)
    np.testing.assert_array_equal(residuals[:, [0, 2, 3]], 0)
    np.testing.assert_array_equal(
        observation[1469:1499].reshape(5, 6), np.tile([0, 1, 0, 0, 1, 1], (5, 1))
    )
    assert np.isfinite(command.q).all()
    tracker.set_reference(reference, 1)
    tracker.step(**state, elapsed_seconds=0.02)
    np.testing.assert_array_equal(tracker.native.last_observation[1199:1499], np.zeros(300))
    np.testing.assert_array_equal(tracker.native.last_observation[1499:1501], [1, 0])


def test_sparse_rejects_bad_target_and_robot_quaternions(tracker, reference):
    if tracker.variant == "local":
        return  # Local rejection is exercised above; it has no sparse input contract.
    positions = np.zeros((5, 6, 3))
    orientations = np.tile([1.0, 0, 0, 0], (5, 6, 1))
    with pytest.raises(ValueError, match="unit WXYZ"):
        tracker.set_reference(
            reference, 0, sparse=SparseReference("three_point", positions, orientations * 2)
        )
    with pytest.raises(ValueError, match="shape"):
        tracker.set_reference(
            reference, 0, sparse=SparseReference("three_point", positions[:-1], orientations)
        )
    tracker.set_reference(
        reference, 0, sparse=SparseReference("three_point", positions, orientations)
    )
    with pytest.raises(ValueError, match="unit WXYZ"):
        tracker.step(
            **inputs(tracker),
            elapsed_seconds=0.0,
            keypoints=KeypointPoses(positions[0], orientations[0] * 0),
        )
