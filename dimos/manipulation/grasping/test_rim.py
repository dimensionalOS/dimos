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

"""Geometry shared by rim grasps on different supports."""

from math import pi

import pytest

from dimos.manipulation.grasping.rim import rim_approach
from dimos.manipulation.surfaces import WorkSurface


@pytest.mark.parametrize("turn", [0.0, pi])
def test_either_end_of_a_symmetric_bin_can_face_the_same_edge(turn: float) -> None:
    bench = WorkSurface("Bench", (5.0, 6.0), (-1.0, 0.0), 0.89, ("-y",))
    grasp = rim_approach(
        bench,
        (5.31, -0.75, 0.891),
        (0.36, 0.12, 0.18),
        -pi / 2 + turn,
        reach=0.35,
        angle_limit=0.12,
        support_tolerance=0.01,
    )
    assert grasp.reverse == (turn == pi)
    assert grasp.offset(0.55) == pytest.approx((0, -0.55))


@pytest.mark.parametrize(
    ("point", "yaw", "reason"),
    [
        ((5.30, -0.72, 0.9), 0.0, "rotated"),
        ((5.30, -0.72, 1.1), -pi / 2, "resting"),
        ((5.30, -0.88, 0.9), -pi / 2, "footprint"),
        ((5.30, -0.70, 0.9), -pi / 2, "reach"),
        ((5.30, -0.20, 0.9), -pi / 2, "reach"),
    ],
)
def test_pose_must_fit_the_support_and_be_reachable_from_an_open_side(
    point: tuple[float, float, float], yaw: float, reason: str
) -> None:
    bench = WorkSurface("Bench", (5.0, 6.0), (-1.0, 0.0), 0.9, ("-y",), edge_inset=0.06)
    with pytest.raises(ValueError, match=reason):
        rim_approach(
            bench,
            point,
            (0.36, 0.12, 0.18),
            yaw,
            reach=0.35,
            angle_limit=0.1,
            support_tolerance=0.01,
        )
