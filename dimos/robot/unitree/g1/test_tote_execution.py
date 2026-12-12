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

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import KeypointPoses
from dimos.robot.unitree.g1.tote_execution import (
    TASK_COUNTER,
    TASK_OBJECT,
    TASK_ROOT,
    ToteExecution,
    prepare_transfer,
)
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteProgram,
    ToteStage,
    ToteTransport,
    tote_stages,
)


@pytest.fixture
def initial():
    return KeypointPoses(
        np.array(
            [[0, 0, 0.8], [0, 0, 1], [0, -0.1, 0], [0, 0.1, 0], [0, -0.2, 0.8], [0, 0.2, 0.8]]
        ),
        np.tile([0.0, 0, 0, 1], (6, 1)),
    )


def test_observation_frame_rotation_preserves_the_evaluated_task(initial):
    candidate = ToteCandidate()
    rotate = Rotation.from_euler("z", 0.8)
    shift = np.array([4.0, -3, 0])
    transformed = KeypointPoses(
        rotate.apply(initial.positions) + shift,
        (rotate * Rotation.from_quat(initial.orientations, scalar_first=True)).as_quat(
            scalar_first=True
        ),
    )
    program = prepare_transfer(
        candidate,
        transformed,
        rotate.apply(TASK_ROOT) + shift,
        (rotate * Rotation.from_euler("z", np.pi)).as_quat(scalar_first=True),
        [*(rotate.apply(TASK_OBJECT) + shift), *rotate.as_quat(scalar_first=True)],
        rotate.apply([0, 0.16, 0]).tolist(),
    )
    original = tote_stages(
        candidate,
        initial,
        KeypointPoses(TASK_OBJECT[None], np.array([[1.0, 0, 0, 0]])),
        np.array([0.0, 0.16, 0]),
    )
    for before, after in zip(original, program.stages, strict=True):
        np.testing.assert_allclose(
            after.target.positions, rotate.apply(before.target.positions) + shift, atol=1e-12
        )
        delta = (
            Rotation.from_quat(after.target.orientations, scalar_first=True).inv()
            * rotate
            * Rotation.from_quat(before.target.orientations, scalar_first=True)
        )
        np.testing.assert_allclose(delta.magnitude(), 0, atol=1e-12)
        assert after.opening == before.opening


@pytest.mark.parametrize(
    "change,match",
    [
        ({"root_position": np.array([1.0, 0, 0.8])}, "approach"),
        ({"root_orientation": np.array([1.0, 0, 0, 0])}, "approach"),
        ({"object_pose": [-0.47, 0.08, 0.9, 1, 0, 0, 0]}, "support height"),
        ({"destination_offset": [0, 1, 0]}, "16 cm"),
    ],
)
def test_unqualified_task_changes_are_rejected(initial, change, match):
    args = {
        "candidate": ToteCandidate(),
        "initial": initial,
        "root_position": TASK_ROOT,
        "root_orientation": np.array([0.0, 0, 0, 1]),
        "object_pose": [*TASK_OBJECT, 1, 0, 0, 0],
        "destination_offset": [0, 0.16, 0],
    }
    with pytest.raises(ValueError, match=match):
        prepare_transfer(**(args | change))


@pytest.fixture
def execution(initial):
    target = KeypointPoses(initial.positions[[4, 5, 1]], initial.orientations[[4, 5, 1]])
    program = ToteProgram(
        ToteCandidate(), (ToteStage("close", target, 2, 0), ToteStage("lift", target, 3, 0))
    )
    return ToteExecution(program, "odom", 10.0, "candidate-digest")


def test_cancel_is_terminal_between_program_segments(execution, initial):
    assert execution.advance(10.0, initial) is not None
    execution.cancel("Operator takeover", 10.1)
    assert execution.advance(13.0, initial) is None
    assert execution.program.phase == "close"
    assert execution.status(20.0)["elapsed_s"] == pytest.approx(0.1)
    assert execution.status(20.0)["physical_success"] is None


@pytest.mark.parametrize("time,reason", [(9.9, "clock"), (10.2, "clock"), (76.0, "wall-time")])
def test_scheduling_gaps_cannot_skip_a_stage(execution, initial, time, reason):
    execution.advance(10.0, initial)
    assert execution.advance(time, initial) is None
    assert execution.state == "cancelled"
    assert reason in execution.reason
    assert execution.program.phase == "close"


def test_counter_route_requires_an_explicit_task_frame(initial):
    candidate = ToteCandidate(
        transport=ToteTransport(placement_wrist_offsets=((-0.14, -0.1, 0.3), (0.14, -0.1, 0.3)))
    )
    with pytest.raises(ValueError, match="task frame"):
        prepare_transfer(
            candidate,
            initial,
            TASK_ROOT,
            np.array([0.0, 0, 0, 1]),
            [*TASK_OBJECT, 1, 0, 0, 0],
            (TASK_COUNTER - TASK_OBJECT).tolist(),
        )


def test_counter_placement_and_grasp_transform_survive_observation_frame_rotation(initial):
    candidate = ToteCandidate(
        transport=ToteTransport(placement_wrist_offsets=((-0.14, -0.1, 0.3), (0.14, -0.1, 0.3)))
    )
    rotate = Rotation.from_euler("z", 0.8)
    shift = np.array([4.0, -3, 0.2])
    transformed = KeypointPoses(
        rotate.apply(initial.positions) + shift,
        (rotate * Rotation.from_quat(initial.orientations, scalar_first=True)).as_quat(
            scalar_first=True
        ),
    )
    object_position = TASK_OBJECT + np.array([0.005, -0.008, 0])
    program = prepare_transfer(
        candidate,
        transformed,
        rotate.apply(TASK_ROOT) + shift,
        (rotate * Rotation.from_euler("z", np.pi)).as_quat(scalar_first=True),
        [*(rotate.apply(object_position) + shift), *rotate.as_quat(scalar_first=True)],
        rotate.apply(TASK_COUNTER - object_position).tolist(),
        [*shift, *rotate.as_quat(scalar_first=True)],
    )
    index = next(i for i, stage in enumerate(program.stages) if stage.name == "place")
    placed = program.stages[index]
    np.testing.assert_allclose(
        placed.target.positions[:2],
        rotate.apply(TASK_COUNTER + np.asarray(candidate.transport.placement_wrist_offsets))
        + shift,
        atol=1e-12,
    )
    np.testing.assert_allclose(
        placed.target.orientations, program.stages[index - 1].target.orientations
    )
    assert all(stage.opening == 0 for stage in program.stages[4 : index + 1])
    assert program.stages[index + 1].name == "release"
    assert program.stages[index + 1].opening == 1


def test_counter_duration_is_longer_but_still_bounded(execution, initial):
    counter = ToteExecution(
        execution.program, "odom", 0.0, "candidate-digest", maximum_duration=150.0
    )
    assert counter.advance(61.0, initial) is not None
    assert counter.advance(151.0, initial) is None
    assert counter.state == "cancelled"
    assert "wall-time" in counter.reason
    with pytest.raises(ValueError, match="declared task duration"):
        ToteExecution(
            execution.program, "odom", 0.0, "candidate-digest", maximum_duration=float("inf")
        )


def test_unreachable_wrist_reference_cancels_without_raising_or_releasing(initial):
    target = KeypointPoses(
        initial.positions[[4, 5, 1]].copy(), initial.orientations[[4, 5, 1]].copy()
    )
    target.positions[:2, 0] += 0.3
    program = ToteProgram(
        ToteCandidate(
            feedback_stages=("place",), feedback_gain=1.0, max_offset=0.1, max_corrections=1
        ),
        (ToteStage("place", target, 1.0, 0), ToteStage("release", target, 1.0, 1)),
    )
    execution = ToteExecution(program, "odom", 0.0, "unreachable-reference")

    for tick in range(80):
        execution.advance(tick / 50, initial)

    assert execution.state == "cancelled"
    assert execution.reason == "Cumulative world-reference correction bound exceeded"
    assert execution.program.phase == "place"
    assert execution.program.opening == 0
    assert execution.advance(2.0, initial) is None
