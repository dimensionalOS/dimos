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

"""Reference-space wrist edits preserve the learned gait and expose residuals."""

import numpy as np
import pinocchio as pin
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS
from dimos.robot.unitree.g1.motion_reference import MotionWristRetargeter


@pytest.fixture
def reference():
    solver = MotionWristRetargeter()
    joints = DEFAULT_QPOS[7:].astype(float)
    q = pin.neutral(solver.model)
    q[solver.q_indices] = joints
    pin.framesForwardKinematics(solver.model, solver.data, q)
    frames = [solver.data.oMf[index].copy() for index in solver.frames[:2]]
    positions = np.array([frame.translation for frame in frames])
    quaternions = Rotation.from_matrix([frame.rotation for frame in frames]).as_quat(
        scalar_first=True
    )
    solver.reset(joints)
    return solver, joints, positions, quaternions


def test_wrist_targets_follow_while_waist_and_legs_remain_animated(reference):
    solver, initial, positions, quaternions = reference
    previous = initial.copy()
    for frame in range(50):
        planned = initial.copy()
        planned[0] += 0.1 * np.sin(frame * 0.1)
        planned[6] -= 0.1 * np.sin(frame * 0.1)
        planned[12] += 0.15 * frame / 49
        target = positions.copy()
        target[:, 0] += 0.04 * frame / 49
        result = solver.solve(planned, target, quaternions)
        np.testing.assert_array_equal(result[:12], planned[:12])
        assert np.max(np.abs(result[12:] - previous[12:])) <= 0.040000001
        previous = result
    assert np.max(solver.position_error_m) < 0.01
    assert np.max(solver.orientation_error_rad) < 0.05
    assert result[12] > 0.08
    assert np.linalg.norm(result[15:] - initial[15:]) > 0.1


def test_nearly_aligned_wrist_does_not_corrupt_the_other_arm(reference):
    solver, joints, positions, quaternions = reference
    # Finite FK target that produced a non-finite Jlog6 on Pinocchio 4.1 (arm64).
    # A tiny rotation on the left must not suppress a real reach on the right.
    orientation = Rotation.from_quat(quaternions, scalar_first=True)
    target = orientation * Rotation.from_rotvec([1.51e-8, 0.0, 1.51e-8])
    positions[1, 0] += 0.025
    result = solver.solve(joints, positions, target.as_quat(scalar_first=True))

    assert np.isfinite(result).all()
    assert solver.rejected_solves == 0
    assert solver.position_error_m[1] < 0.025
    np.testing.assert_array_equal(result[:12], joints[:12])
    assert np.max(np.abs(result[12:] - joints[12:])) <= 0.040000001
    np.testing.assert_array_equal(solver.previous, result)


def test_preview_tracks_full_solve_without_advancing_the_current_pose(reference):
    solver, initial, positions, quaternions = reference
    preview = MotionWristRetargeter(preview=True)
    held = solver.previous.copy()
    full = MotionWristRetargeter()
    full.reset(held)
    preview.reset(held)
    previous = held
    positions[0, 2] += 0.065
    positions[1, 1] -= 0.045
    for frame in range(1, 10):
        planned = initial.copy()
        planned[0] += 0.01 * frame
        planned[12] += 0.005 * frame
        target = full.solve(planned, positions, quaternions)
        actual = preview.solve(planned, positions, quaternions)
        np.testing.assert_array_equal(actual[:12], planned[:12])
        np.testing.assert_allclose(actual[12:], target[12:], atol=1e-4, rtol=0)
        assert np.max(np.abs(actual[12:] - previous[12:])) <= 0.040000001
        previous = actual
    np.testing.assert_array_equal(solver.previous, held)


def test_unreachable_pose_reports_delivered_error_without_a_joint_jump(reference):
    solver, joints, positions, quaternions = reference
    positions[:, 0] += 2
    result = solver.solve(joints, positions, quaternions)
    assert np.max(np.abs(result[12:] - joints[12:])) <= 0.040000001
    assert np.min(solver.position_error_m) > 1.5
    np.testing.assert_array_equal(result[:12], joints[:12])


def test_invalid_pose_does_not_consume_reference_continuity(reference):
    solver, joints, positions, quaternions = reference
    quaternions[0] *= 2
    with pytest.raises(ValueError, match="unit WXYZ"):
        solver.solve(joints, positions, quaternions)
    np.testing.assert_array_equal(solver.previous, joints)


def test_out_of_bounds_reference_is_rejected_before_solving(reference):
    solver, joints, positions, quaternions = reference
    joints[0] = 100
    with pytest.raises(ValueError, match="joint position limits for g1/left_hip_pitch"):
        solver.solve(joints, positions, quaternions)
