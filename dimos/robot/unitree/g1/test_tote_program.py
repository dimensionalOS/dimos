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
from pydantic import ValidationError
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import KeypointPoses
from dimos.robot.unitree.g1.tote_program import ToteCandidate, ToteProgram, ToteStage, tote_stages


@pytest.mark.parametrize("field", ["mass", "friction", "seed", "spawn_xy", "lift_clearance_m"])
def test_candidate_cannot_change_physics_initial_conditions_or_grading(field):
    with pytest.raises(ValidationError):
        ToteCandidate.model_validate({field: 0.1})


@pytest.mark.parametrize(
    "settings", [{"grasp_x": float("nan")}, {"max_offset": 0.2}, {"torso_shift": [0.4, 0, 0]}]
)
def test_invalid_or_unbounded_candidate_is_rejected(settings):
    with pytest.raises(ValidationError):
        ToteCandidate.model_validate(settings)


def test_late_feedback_correction_finishes_before_the_next_stage():
    target = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    observed = KeypointPoses(np.full((2, 3), 0.015), target.orientations[:2].copy())
    candidate = ToteCandidate(feedback_gain=0.7, max_corrections=1, feedback_stages=("lower",))
    program = ToteProgram(
        candidate,
        (
            ToteStage("lower", target, 2.0, 1.0),
            ToteStage("close", target, 2.0, 0.0),
        ),
    )
    assert program.step(0.0, observed, settled=False).duration == 2.0
    assert program.step(2.4, observed, settled=False) is None
    correction = program.step(2.49, observed, settled=True)
    assert correction is not None and correction.correction
    assert program.step(3.51, observed, settled=True) is None
    assert program.phase == "lower"
    assert program.opening == 1
    assert program.step(4.0, observed, settled=True) is not None
    assert program.phase == "close"
    assert program.opening == 0


def test_tilt_preserves_grasp_transform_and_place_restores_orientation():
    initial = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    object_pose = KeypointPoses(np.array([[-0.47, 0.08, 0.72]]), np.array([[1.0, 0, 0, 0]]))
    candidate = ToteCandidate(pitch=45, object_pitch_lift=25, object_lift_z=0.17)
    stages = {
        s.name: s for s in tote_stages(candidate, initial, object_pose, np.array([0.0, 0.16, 0]))
    }
    centre = object_pose.positions[0] + [0, 0, 0.1]
    turn = Rotation.from_euler("y", 25, degrees=True)
    np.testing.assert_allclose(
        turn.inv().apply(stages["lift"].target.positions[:2] - centre - [0, 0, 0.17]),
        stages["close"].target.positions[:2] - centre,
    )
    lifted_rotation = Rotation.from_quat(stages["lift"].target.orientations[:2], scalar_first=True)
    original_rotation = Rotation.from_quat(
        stages["close"].target.orientations[:2], scalar_first=True
    )
    np.testing.assert_allclose(
        (turn.inv() * lifted_rotation * original_rotation.inv()).magnitude(), 0, atol=1e-12
    )
    np.testing.assert_allclose(
        stages["place"].target.positions[:2],
        stages["close"].target.positions[:2] + np.array([0, 0.16, 0]),
    )
    np.testing.assert_allclose(
        stages["place"].target.orientations, stages["close"].target.orientations
    )
    np.testing.assert_array_equal(initial.positions, np.zeros((6, 3)))
