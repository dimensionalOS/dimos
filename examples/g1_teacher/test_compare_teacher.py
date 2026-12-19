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

"""Independent branch selection and manipulation outcomes."""

from branch_search import search
from compare_teacher import grade
from grasp import FINISH, MOVE, START, feedback, proportional
import numpy as np


def test_search_restarts_each_rollout_and_rewinds_the_winner() -> None:
    position = 8

    def reset() -> None:
        nonlocal position
        position = 3

    def advance(offset: int) -> int:
        nonlocal position
        position += offset
        return position

    index, result, scores = search([1, 4, -10], reset, advance, lambda x: -abs(7 - x))
    assert scores == [-3, 0, -14]
    assert index == 1
    assert result == 7
    assert position == 3


def test_error_correction_reverses_direction_at_the_nominal_grasp() -> None:
    state = np.array([0.4, -0.8, 0.0, 0.0])
    np.testing.assert_allclose(proportional(state), [-0.1, 0.2])
    np.testing.assert_allclose(proportional(-state), [0.1, -0.2])
    np.testing.assert_array_equal(feedback(0, 0)(state), proportional(state))


def test_contact_loss_and_placement_are_distinct() -> None:
    measured = np.zeros((FINISH - START + 1, 9))
    measured[:, 2] = 1.0
    measured[:, 4:6] = 2.0
    measured[-1, 2] = 0.737
    tape = {
        "measured": measured,
        "tote": np.array([0, 0, 0.725, 1.0, 0, 0, 0]),
        "free": np.asarray(True),
    }
    dims = np.array([0.29, 0.19, 0.12])
    assert grade(tape, 0.725, dims)["grasp"]
    measured[MOVE - START - 1, 4] = 0
    score = grade(tape, 0.725, dims)
    assert not score["grasp"]
    assert score["final_grasp"]
    assert score["placed"]
    tape["free"] = np.asarray(False)
    assert not grade(tape, 0.725, dims)["placed"]
    tape["free"] = np.asarray(True)
    measured[-1, 0] = 0.4
    assert not grade(tape, 0.725, dims)["placed"]
