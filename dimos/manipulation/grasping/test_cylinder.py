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

"""What the common cylinder proposal guarantees before any arm moves."""

from math import pi

import numpy as np
import pytest

from dimos.manipulation.grasping.cylinder import cylinder_grasp


@pytest.mark.parametrize("heading", [0.0, 0.53, pi, -pi / 2])
@pytest.mark.parametrize("axis", [(0, 0, 1), (0, 0, -1), (0, 1, 0), (0, -1, 0), (0.6, 0.8, 0)])
def test_pinch_is_orthogonal_to_axis_and_points_down(
    heading: float, axis: tuple[float, float, float]
) -> None:
    center = (0.52, -0.17, 0.88 if axis[2] else 0.84)
    pose = cylinder_grasp(
        center,
        axis,
        diameter=0.08,
        height=0.16,
        support_z=0.8,
        heading=heading,
        aperture=0.1,
        margin=0.009,
    ).pose
    np.testing.assert_allclose(pose.position.to_numpy(), center)
    axes = pose.orientation.to_rotation_matrix()
    np.testing.assert_allclose(axes[:, 2], [0, 0, -1], atol=1e-10)
    assert abs(float(axes[:, 1] @ axis)) < 1e-10
    assert axes[:, 0] @ [np.cos(heading), np.sin(heading), 0] >= -1e-10


@pytest.mark.parametrize(
    ("axis", "support", "aperture", "reason"),
    [
        ((0, 0, 1), 0.7, 0.1, "support"),
        ((0, 0, 1), 0.8, 0.09, "wider"),
        ((0, 0, 1), 0.8, float("nan"), "finite"),
        ((0, 0, 0), 0.8, 0.1, "Invalid"),
        ((0, 0.8, 0.6), 0.8, 0.1, "settle"),
    ],
)
def test_uncertain_or_infeasible_contact_is_not_a_proposal(
    axis: tuple[float, float, float], support: float, aperture: float, reason: str
) -> None:
    with pytest.raises(ValueError, match=reason):
        cylinder_grasp(
            (0, 0, 0.88),
            axis,
            diameter=0.08,
            height=0.16,
            support_z=support,
            heading=0,
            aperture=aperture,
            margin=0.009,
        )
