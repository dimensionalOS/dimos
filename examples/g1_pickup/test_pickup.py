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

from pathlib import Path
from unittest.mock import Mock
from zipfile import ZipFile

from bundle import package, resolve
from grade import grade
import numpy as np
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation
from servo import Reach

from dimos.evals.environments.lib.packing_score import _Force
from dimos.robot.unitree.g1.motion_reference import KeypointPoses, SparseReference
from dimos.robot.unitree.g1.packing import WristCorrection, WristFeedback
from dimos.robot.unitree.g1.packing_control import PickupGuidance
from dimos.robot.unitree.g1.pickup_observation import SIDE, Head
from dimos.robot.unitree.g1.pickup_policy import PickupCommand, PickupPolicy, PickupRequest


def test_wrist_candidate_binds_both_graphs_to_the_frozen_program(tmp_path: Path) -> None:
    assets = tmp_path / "input"
    assets.mkdir()
    payload = {"base.zip": b"program", "adaptive.onnx": b"depth", "wrist.onnx": b"rgb"}
    for name, data in payload.items():
        (assets / name).write_bytes(data)
    candidate = tmp_path / "wrist.zip"
    package(tmp_path, assets, "wrist", candidate, "test-revision")

    with resolve(candidate) as (method, root):
        assert method == "wrist"
        assert {k: (root / k).read_bytes() for k in payload} == payload

    changed = tmp_path / "changed.zip"
    with ZipFile(candidate) as source, ZipFile(changed, "w") as archive:
        for name in source.namelist():
            archive.writestr(name, b"other" if name == "wrist.onnx" else source.read(name))
    with pytest.raises(ValueError, match="checksum mismatch: wrist.onnx"), resolve(changed):
        pytest.fail("A changed wrist model must not reach inference")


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
    np.testing.assert_allclose(first, [[0.0, -0.002, 0.0], [0.0, 0.0, 0.0]], atol=1e-12)
    np.testing.assert_allclose(second, [[0.0, -0.0036, 0.0], [0.0, 0.0, 0.0]], atol=1e-12)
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


def test_reverse_descent_only_rewinds_elapsed_path() -> None:
    assert PickupCommand().delay(1.0, 0.02) == 0.0
    assert PickupCommand(rate=0.5).delay(1.0, 0.02) == 0.01
    reverse = PickupCommand(rate=-0.5)
    assert reverse.delay(1.0, 0.02) == 0.03
    assert reverse.delay(0.02, 0.02) == 0.02


def test_grasp_consumes_each_camera_sample_once_and_resets_history(mocker: MockerFixture) -> None:
    session = mocker.patch("dimos.robot.unitree.g1.pickup_policy.ort.InferenceSession").return_value
    session.run.return_value = [np.array([[1.0, -0.5, -0.4, 0.75]])]
    policy = PickupPolicy(
        Path("test.onnx"), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (100.0, 100.0, 1.0, 1.0)
    )

    def submit(request: PickupRequest) -> None:
        if result := policy.infer(request):
            guidance.receive(result)

    guidance = PickupGuidance(submit)
    guidance.reset("pick", 0.9)
    program = Mock(phase="lower", hand=0, wrist_led=False, _pickup_opening=0.9)
    program.policy.visual_motion = None
    program.feedback.site.source.height = 0.8
    program.feedback._fresh_hands.return_value = [Mock(position=[4.5], effort=[0.1])]
    actual = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    reference = mocker.Mock(
        spec=SparseReference,
        positions=actual.positions[None],
        orientations=actual.orientations[None],
    )
    policy.depth(np.zeros((3, 3), dtype="f"), 1.0)
    guidance.step(program, 1.0, actual, reference, 0.2)
    guidance.step(program, 1.02, actual, reference, 0.22)
    assert session.run.call_count == 1
    np.testing.assert_allclose(session.run.call_args.args[1]["grasp"], [[0.2, 0.9, 4.5, 0.1, 0.0]])
    np.testing.assert_allclose(policy.command.xy, [0.01, -0.005])
    assert policy.command.rate == -0.4 and policy.command.opening == 0.75
    program.phase = "close"
    policy.depth(np.zeros((3, 3), dtype="f"), 1.2)
    guidance.step(program, 1.2, actual, reference, 0.0)
    assert session.run.call_args.args[1]["grasp"][0, -1] == 1.0
    hand = program.feedback._fresh_hands.return_value[0]
    for stamp, shaft in [(1.4, 1.8), (1.6, 2.4), (1.8, 4.0)]:
        hand.position[0] = shaft
        policy.depth(np.zeros((3, 3), dtype="f"), stamp)
        guidance.step(program, stamp, actual, reference, 0.7)
        np.testing.assert_allclose(session.run.call_args.args[1]["grasp"][0, 2], 1.8)
    policy.reset(0.88)
    assert np.isinf(policy.narrowest)
    assert policy.last is None and policy.decisions == 0
    assert policy.command.opening == 0.88
    np.testing.assert_array_equal(policy.command.offset, np.zeros(3))
