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

"""Regressions for loaded walking, rigid corrections and the release gate."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import KeypointPoses
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteFeedback,
    ToteObservation,
    ToteProgram,
    ToteStage,
    tote_stages,
)
from dimos.robot.unitree.g1.tote_walk import ToteWalk


@pytest.fixture
def pickup() -> KeypointPoses:
    return KeypointPoses(
        np.array(
            [
                [-0.02, 0.1, 0.77],
                [-0.01, 0.08, 0.81],
                [0.004, 0.23, 0.035],
                [-0.03, -0.03, 0.035],
                [-0.39, -0.03, 1.07],
                [-0.37, 0.14, 1.08],
            ]
        ),
        Rotation.from_euler(
            "zy", [[180, 0], [179, 0], [173, 0], [189, 0], [180, -46], [180, -44]], degrees=True
        ).as_quat(scalar_first=True),
    )


def test_stance_is_stationary_during_every_swing_and_wrists_are_rigid(
    pickup: KeypointPoses,
) -> None:
    walk = ToteWalk()
    path = walk.reference(pickup, np.array([-0.91, 2.095]))
    np.testing.assert_allclose(path.positions[0], pickup.positions, atol=1e-12)
    ankles = path.positions[:, 2:4]
    moving = np.linalg.norm(np.diff(ankles, axis=0), axis=-1) > 1e-7
    assert np.max(moving.sum(axis=1)) == 1
    assert np.all(ankles[:, :, 2].max(axis=0) > 0.13)
    # The two feet have slightly different touchdown headings on the final turn.
    np.testing.assert_allclose(ankles[-1, :, :2].mean(axis=0), [-0.91, 2.095], atol=0.001)
    left = Rotation.from_quat(path.orientations[:, 4].copy(), scalar_first=True)
    right = Rotation.from_quat(path.orientations[:, 5].copy(), scalar_first=True)
    separation = left.inv().apply(path.positions[:, 5] - path.positions[:, 4])
    np.testing.assert_allclose(np.diff(separation, axis=0), 0.0, atol=1e-12)
    relative = (left.inv() * right).as_matrix()
    np.testing.assert_allclose(np.diff(relative, axis=0), 0.0, atol=1e-12)
    assert path.duration == walk.duration
    lookahead = path.window(path.duration - 0.04, [0, 2, 4, 6, 8])
    assert lookahead.mode == "five_point"
    np.testing.assert_allclose(lookahead.positions, path.positions[[-3, -1, -1, -1, -1]])


def test_wrong_entry_never_generates_a_path(pickup: KeypointPoses) -> None:
    pickup.positions[2, 2] += 0.06
    with pytest.raises(ValueError, match="pickup stance"):
        ToteWalk().reference(pickup, np.array([-0.91, 2.095]))
    with pytest.raises(ValueError, match="contact feedback"):
        ToteCandidate(walk=ToteWalk())


def test_walking_phase_requires_lift_and_stops_on_lost_grip(pickup: KeypointPoses) -> None:
    walk = ToteWalk()
    candidate = ToteCandidate(walk=walk, feedback=ToteFeedback())
    source = np.array([[-0.47, 0.08, 0.721]])
    stages = tote_stages(
        candidate,
        pickup,
        KeypointPoses(source, np.array([[1.0, 0, 0, 0]])),
        np.array([-0.91, 2.56, 0.9125]) - source[0],
        destination_orientation=Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True),
    )
    program = ToteProgram(candidate, stages[5:], object_position=tuple(source[0]))
    wrists = KeypointPoses(pickup.positions[4:], pickup.orientations[4:])
    obs = ToteObservation(0, tuple(source[0]), (5, 6), 4, 0)
    program.step(0, wrists, settled=True, observation=obs)
    assert program.step(3.6, wrists, settled=True, observation=replace(obs, time=3.6)) is None
    assert program.phase == "lift"
    obs = replace(obs, time=3.7, support_force=0, clearance=0.1)
    result = program.step(3.7, wrists, settled=True, observation=obs)
    assert result is not None and result.walk == walk
    assert program.phase == "walk" and program.opening == 0
    lost = replace(obs, time=4, finger_forces=(8, 0))
    program.step(4, wrists, settled=True, observation=lost)
    with pytest.raises(ValueError, match="Lost bilateral grasp"):
        program.step(4.2, wrists, settled=True, observation=replace(lost, time=4.2))
    assert program.phase == "walk" and program.opening == 0


def test_rigid_correction_uses_object_even_when_wrist_error_is_zero(pickup: KeypointPoses) -> None:
    candidate = ToteCandidate(feedback=ToteFeedback(), feedback_gain=0.7, max_corrections=2)
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    object_goal = KeypointPoses(np.array([[-0.47, 0.08, 0.80]]), np.array([[1.0, 0, 0, 0]]))
    stage = ToteStage("carry", target, 1.0, 0, object_goal)
    program = ToteProgram(candidate, (stage,), object_position=(-0.47, 0.08, 0.72))
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    obs = ToteObservation(
        0,
        (-0.49, 0.08, 0.8),
        (10, 10),
        0,
        0.08,
        tuple(Rotation.from_euler("z", 0.10).as_quat(scalar_first=True)),
    )
    program.step(0, wrists, settled=True, observation=obs)
    update = program.step(1.4, wrists, settled=True, observation=replace(obs, time=1.4))
    assert update is not None and update.correction
    rel = target.positions[:2] - object_goal.positions
    expected = (
        object_goal.positions + np.array([0.014, 0, 0]) + Rotation.from_euler("z", -0.07).apply(rel)
    )
    np.testing.assert_allclose(update.target.positions[:2], expected)
    np.testing.assert_array_equal(update.target.positions[2], target.positions[2])


def test_support_in_wrong_place_does_not_open_grippers(pickup: KeypointPoses) -> None:
    candidate = ToteCandidate(feedback=ToteFeedback())
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    obj = KeypointPoses(np.zeros((1, 3)), np.array([[1.0, 0, 0, 0]]))
    stages = (ToteStage("place", target, 1.0, 0, obj), ToteStage("release", target, 1.0, 1))
    program = ToteProgram(candidate, stages, object_position=(0, 0, 0))
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    obs = ToteObservation(0, (0.04, 0, 0), (9, 9), 9, 0.2, (1, 0, 0, 0))
    program.step(0, wrists, settled=True, observation=obs)
    assert program.step(1.6, wrists, settled=True, observation=replace(obs, time=1.6)) is None
    assert program.opening == 0
    program.step(
        1.7, wrists, settled=True, observation=replace(obs, time=1.7, object_position=(0, 0, 0))
    )
    assert program.opening == 1
