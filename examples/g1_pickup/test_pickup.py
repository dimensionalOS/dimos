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

"""Sensor and physical outcome regressions free of robot assets."""

from grade import grade
import numpy as np
from observation import SIDE, Head
from scipy.spatial.transform import Rotation
from servo import Reach

from dimos.evals.environments.lib.packing_score import _Force
from dimos.robot.unitree.g1.motion_reference import KeypointPoses
from dimos.robot.unitree.g1.packing import WristCorrection, WristFeedback


def test_one_depth_return_is_relative_to_the_measured_hand() -> None:
    head = Head(np.zeros(3), Rotation.identity(), np.array([100.0, 100.0, 1.0, 1.0]))
    z = np.zeros((3, 3), np.float32)
    z[1, 1] = 0.9
    # One return at 0.9 m is 100 mm above the plane in these synthetic axes.
    view = head.crop(z, np.zeros(3), Rotation.identity(), np.array([0.003, 0.0, 0.9]), 0.8)
    np.testing.assert_array_equal(np.argwhere(view), [[SIDE // 2 - 2, SIDE // 2]])
    np.testing.assert_allclose(view.max(), 0.1 / 0.18, atol=1.0e-6)


def test_one_sided_or_interrupted_contact_cannot_claim_a_pickup() -> None:
    phase = np.array(["lift"] * 25 + ["move"])
    n = 10 * len(phase)
    bottle = np.tile([0.0, 0.0, 0.92, 1.0, 0.0, 0.0, 0.0], (n, 1))
    outside = np.ones(n, dtype=bool)
    forces = np.zeros((n, _Force.COUNT))
    forces[:, _Force.BOTTLE] = 3.0
    forces[:, _Force.BOTTLE + 2] = 2.0
    assert not grade(phase, bottle, forces, 0.725, outside)["pickup"]
    forces[:, _Force.BOTTLE + 2] = 0.0
    forces[:, _Force.BOTTLE + 1] = 2.0
    assert grade(phase, bottle, forces, 0.725, outside)["pickup"]
    forces[127, _Force.BOTTLE + 1] = 0.0
    assert not grade(phase, bottle, forces, 0.725, outside)["pickup"]


def test_bottle_supported_by_table_or_tote_fails_even_with_two_contacts() -> None:
    phase = np.array(["lift"] * 25 + ["move"])
    n = 10 * len(phase)
    bottle = np.tile([0.0, 0.0, 0.92, 1.0, 0.0, 0.0, 0.0], (n, 1))
    forces = np.zeros((n, _Force.COUNT))
    forces[:, _Force.BOTTLE : _Force.BOTTLE + 2] = 5.0
    assert not grade(phase, bottle, forces, 0.725, np.zeros(n, dtype=bool))["pickup"]
    forces[:, _Force.BOTTLE_SOURCE] = 2.0
    assert not grade(phase, bottle, forces, 0.725, np.ones(n, dtype=bool))["pickup"]


def test_requested_displacement_is_filtered_and_rotated_only_for_the_active_hand() -> None:
    measured = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    reach = Reach(0)
    reach.pelvis = Rotation.from_euler("z", 90, degrees=True)
    reach.request[:] = [0.010, 0.0, 0.0]
    config = WristFeedback(gain=0.0, smoothing_s=0.0)
    reference = np.zeros((2, 3))
    orientations = measured.orientations[4:6]
    first, angles = reach.apply(config, measured, reference, orientations)
    second, _ = reach.apply(config, measured, reference, orientations)
    np.testing.assert_allclose(first, [[0, -0.002, 0], [0, 0, 0]], atol=1e-12)
    np.testing.assert_allclose(second, [[0, -0.0036, 0], [0, 0, 0]], atol=1e-12)
    np.testing.assert_array_equal(reference, np.zeros((2, 3)))
    np.testing.assert_array_equal(angles, orientations)


def test_lift_height_and_attitude_must_hold_until_end_of_lift() -> None:
    phase = np.array(["lift"] * 26 + ["move"])
    n = 10 * len(phase)
    bottle = np.tile([0.0, 0.0, 0.92, 1.0, 0.0, 0.0, 0.0], (n, 1))
    outside = np.ones(n, dtype=bool)
    forces = np.zeros((n, _Force.COUNT))
    forces[:, _Force.BOTTLE : _Force.BOTTLE + 2] = 3.0
    bottle[9, 2] = 0.8
    assert grade(phase, bottle, forces, 0.725, outside)["pickup"]
    bottle[10, 2] = 0.8
    assert not grade(phase, bottle, forces, 0.725, outside)["pickup"]
    bottle[10, 2] = 0.92
    bottle[259, 3:] = Rotation.from_euler("x", 21, degrees=True).as_quat(scalar_first=True)
    assert not grade(phase, bottle, forces, 0.725, outside)["pickup"]


def test_zero_residual_retains_both_wrist_errors_after_an_alignment_step() -> None:
    config = WristFeedback(gain=1.0, smoothing_s=0.15)
    measured = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    reference = np.array([[0.08, 0.02, 0.04], [0.07, -0.02, 0.05]])
    quats = Rotation.from_euler("y", [[0.3], [-0.1]]).as_quat(scalar_first=True)
    servo = WristCorrection()
    servo.apply(config, measured, reference, quats)
    reach = Reach(0)
    reach.continue_from(servo)
    expected_xyz, expected_quat = servo.apply(config, measured, reference, quats)
    xyz, angles = reach.apply(config, measured, reference, quats)
    np.testing.assert_array_equal(xyz, expected_xyz)
    np.testing.assert_array_equal(angles, expected_quat)
