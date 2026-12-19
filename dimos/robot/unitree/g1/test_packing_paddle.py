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


"""A protruding pump paddle and its bottle body need different jaw centers."""

from dataclasses import replace

import numpy as np
import pytest

from dimos.perception.localize.pump_bottles import inventory
from dimos.perception.localize.rim import RimTracker
from dimos.perception.localize.test_pump_bottles import BENCH, LENS, SIZE, observation
from dimos.robot.unitree.g1.motion_reference import KeypointPoses
from dimos.robot.unitree.g1.packing import PackingApproach, PackingFeedback, PackingProgram
from dimos.robot.unitree.g1.test_packing import POLICY, SITE, observed, standing


def test_depth_keeps_the_pump_center_separate_from_the_body() -> None:
    _, depth, camera = observation(1, loose_width=0.07)
    top = depth.data == np.float32(0.51)
    # Restore the hidden shoulder only for rays that intersect the square.
    _, u = np.where(top)
    x = (u - LENS.cx) * 0.58 / LENS.fx + 0.04
    depth.data[top] = np.where(abs(x - 0.21) < 0.035, 0.58, 0.68)
    depth.data[np.roll(top, 8, axis=0)] = 0.51

    view = inventory(RimTracker(LENS, SIZE, [BENCH]), BENCH, depth, camera)

    np.testing.assert_allclose(view.loose, [[0.21, 0]], atol=0.002)
    (pump,) = view.loose_pumps
    assert pump is not None
    np.testing.assert_allclose(pump, [0.21, -0.010], atol=0.002)


@pytest.mark.parametrize("side", [-1, 1])
def test_near_descent_centers_paddle_then_returns_to_body(side: int) -> None:
    feedback = PackingFeedback(SITE)
    bottle = (-0.40, side * 0.25)
    other = (-0.55, -side * 0.25)
    for t, order in ((1.0, 1), (1.12, -1)):
        sample = observed(t)
        feedback.count(
            t,
            replace(
                sample,
                packed=sample.packed[:4],
                loose=(bottle, other)[::order],
                loose_pumps=((-0.408, side * 0.259), None)[::order],
            ),
        )
    stock = feedback.stock(1.13, "ready")
    program = PackingProgram(
        POLICY, feedback, PackingApproach(True, stock.tote, stock, ()), standing()
    )
    over = next(i for i, stage in enumerate(program.stages) if stage.name == "over")
    program.index = over
    program._target = goal = program.stages[over].target
    measured = KeypointPoses(goal.positions[:2], goal.orientations[:2])
    # The tracked jaws have already drifted 4 mm towards the overhang.
    active = 4 + stock.hand
    program.last_pose.positions[active] = measured.positions[stock.hand]
    program.last_pose.orientations[active] = measured.orientations[stock.hand]
    program.last_pose.positions[active, 1] -= side * 0.004
    program.step(2.0, measured, settled=True)
    program.step(program.reference_end + 0.44, measured, settled=True)

    assert program.phase == "lower"
    np.testing.assert_allclose(program.approach_arc(0.425), [0, -side * 0.005, 0], atol=1e-10)
    np.testing.assert_allclose(program.approach_arc(1), np.zeros(3), atol=1e-10)
