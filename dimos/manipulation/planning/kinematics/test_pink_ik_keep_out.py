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

from __future__ import annotations

from collections.abc import Mapping

import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.manipulation.planning.kinematics.pink_ik import PinkIK
from dimos.manipulation.planning.spec.enums import IKStatus
from dimos.manipulation.planning.spec.models import IKResult
from dimos.msgs.sensor_msgs.JointState import JointState

_BAND = (-0.1, 0.1)


def _solution(shoulder: float, names: tuple[str, str, str] = ("j1", "j2", "j3")) -> IKResult:
    return IKResult(
        status=IKStatus.SUCCESS,
        joint_state=JointState({"name": list(names), "position": [0.5, shoulder, -1.0]}),
        position_error=0.0,
        orientation_error=0.0,
        iterations=1,
        message="found",
    )


class HeldSolver:
    """Solves again with a joint held, for the edges it is told have a solution."""

    def __init__(self, solvable: tuple[float, ...]) -> None:
        self.solvable = solvable
        self.asked: list[tuple[list[float], dict[int, float]]] = []

    def __call__(self, start: NDArray[np.float64], held: Mapping[int, float]) -> IKResult:
        self.asked.append((start.tolist(), dict(held)))
        edge = next(iter(held.values()))
        if edge not in self.solvable:
            return IKResult(status=IKStatus.NO_SOLUTION, joint_state=None, message="none")
        return _solution(edge)


def _ik(joint: str = "j2") -> PinkIK:
    return PinkIK(PinkKinematicsConfig(joint_keep_out={joint: _BAND}))


def _shoulder(result: IKResult) -> float:
    assert result.joint_state is not None
    return float(result.joint_state.position[1])


def test_a_solution_clear_of_the_band_is_not_solved_again() -> None:
    solver = HeldSolver(solvable=_BAND)

    result = _ik()._out_of_keep_out(_solution(0.4), None, solver, lambda state: True)

    assert _shoulder(result) == 0.4
    assert solver.asked == []


def test_a_joint_inside_the_band_goes_to_the_nearer_edge() -> None:
    solver = HeldSolver(solvable=_BAND)

    result = _ik()._out_of_keep_out(_solution(0.02), None, solver, lambda state: True)

    assert _shoulder(result) == 0.1
    # The other joints start from where the first solution left them.
    assert solver.asked == [([0.5, 0.1, -1.0], {1: 0.1})]


def test_the_farther_edge_is_tried_when_the_nearer_has_no_solution() -> None:
    solver = HeldSolver(solvable=(-0.1,))

    result = _ik()._out_of_keep_out(_solution(0.02), None, solver, lambda state: True)

    assert _shoulder(result) == -0.1
    assert [held for _, held in solver.asked] == [{1: 0.1}, {1: -0.1}]


@pytest.mark.parametrize("usable", [True, False])
def test_the_solution_inside_the_band_stays_when_no_edge_gives_one(usable: bool) -> None:
    # No edge solves, or each edge's solution cannot be used (it collides).
    solver = HeldSolver(solvable=() if usable else _BAND)

    result = _ik()._out_of_keep_out(_solution(0.02), None, solver, lambda state: usable)

    assert _shoulder(result) == 0.02


def test_a_joint_the_solve_may_not_move_is_left_inside_the_band() -> None:
    solver = HeldSolver(solvable=_BAND)

    result = _ik()._out_of_keep_out(_solution(0.02), {0, 2}, solver, lambda state: True)

    assert _shoulder(result) == 0.02
    assert solver.asked == []


def test_a_band_names_a_joint_without_the_robots_prefix() -> None:
    solver = HeldSolver(solvable=_BAND)
    first = _solution(0.02, names=("arm/j1", "arm/j2", "arm/j3"))

    result = _ik()._out_of_keep_out(first, None, solver, lambda state: True)

    assert _shoulder(result) == 0.1
