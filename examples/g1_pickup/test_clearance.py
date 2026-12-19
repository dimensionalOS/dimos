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

"""Both hands and the signed gradients of a known pinch."""

from clearance import FingerClearance
from clearance_teacher import avoid, preview
import mujoco as mj
import numpy as np
import pytest

from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.evals.environments.lib.packing_score import PackingBodies


@pytest.fixture
def pinch() -> tuple[FingerClearance, mj.MjData]:
    bodies = PackingBodies(
        tote="bin",
        bottom="bottom",
        loose="target",
        packed=("a", "b", "c", "d", "e"),
        source="source",
        destination="destination",
        floor="floor",
    )
    # Compile the right hand first, as in the surveyed G1. Only the left is
    # closing on the target. An oversized decorative sphere touches both jaws.
    fingers = "".join(
        f'<body name="{name}" pos="{x} {y} 0">'
        f'<joint name="{name}_joint" type="slide" axis="0 {np.sign(y)} 0"/>'
        '<geom type="sphere" size=".01"/></body>'
        for i in (2, 3, 0, 1)
        for name, x, y in [(DEX1_PADS[i], i // 2, (0.03, -0.035)[i % 2])]
    )
    neighbors = "".join(
        f'<body name="{name}" pos="{i} 0 0"><geom size=".01"/></body>'
        for i, name in enumerate(bodies.packed, 2)
    )
    model = mj.MjModel.from_xml_string(
        f"<mujoco><worldbody>{fingers}{neighbors}"
        '<body name="target"><geom type="sphere" size=".022"/></body>'
        '<body name="bin"><geom name="bottom" size=".099"/>'
        '<geom size=".1" contype="0" conaffinity="0"/>'
        '<geom pos="0 .055 0" size=".01"/><geom pos="0 -.05 0" size=".01"/>'
        "</body></worldbody></mujoco>"
    )
    data = mj.MjData(model)
    mj.mj_kinematics(model, data)
    return FingerClearance(model, bodies), data


def test_signed_gaps_follow_hand_and_body_names(pinch: tuple[FingerClearance, mj.MjData]) -> None:
    measure, data = pinch
    left = measure(data, 0)
    right = measure(data, 1)

    np.testing.assert_allclose(left[:, :2], [[0.005, -0.002], [-0.005, 0.003]])
    np.testing.assert_allclose(right[:, 1], np.hypot(1, [0.03, 0.035]) - 0.032)


def test_opening_reduces_rim_gap_and_increases_pinch_gap(
    pinch: tuple[FingerClearance, mj.MjData],
) -> None:
    measure, data = pinch
    gaps, grad = measure.gradient(data, 0)
    opening = np.einsum("ijk,ik->ij", grad, data.xaxis[measure.joints[0]])

    data.qpos[measure.address[0]] += 0.001
    mj.mj_kinematics(measure.model, data)

    np.testing.assert_allclose(opening[:, :2], [[-1, 1], [-1, 1]])
    np.testing.assert_allclose(measure(data, 0)[:, :2], (gaps + 0.001 * opening)[:, :2])


def test_teacher_moves_away_from_a_wall_and_preserves_a_free_direction() -> None:
    gradient = np.array([[-1.0, 0.0, 0.0, 0.0]])
    scale = np.array([0.01, 0.01, 0.01, 0.1])
    nominal = np.array([0.0, 0.004, 0.0, 0.0])
    update = avoid(np.array([-0.002]), gradient, nominal, scale, 0.01)
    assert update[0] == pytest.approx(-0.006)
    np.testing.assert_array_equal(update[1:], nominal[1:])
    np.testing.assert_allclose(avoid(np.array([0.012]), gradient, nominal, scale, 0.01), nominal)


def test_too_high_grasp_is_corrected_down_before_contact() -> None:
    miss = np.array([0.001, -0.003, -0.030])
    correction = preview("lower", 1.0, miss, np.zeros(3), np.zeros(2))
    np.testing.assert_allclose(correction[:3], miss)
    np.testing.assert_array_equal(
        preview("close", 1.0, miss, np.zeros(3), np.zeros(2)), np.zeros(7)
    )
