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

import mujoco
import numpy as np
import pytest

from dimos.simulation.g1_sim.body import LeggedG1, g1_spec
from dimos.simulation.g1_sim.policy import CONTROL_DT, G1Policy

pytestmark = pytest.mark.self_hosted


def test_walks_forward_on_a_forward_command() -> None:
    spec = g1_spec()
    ground = spec.worldbody.add_geom()
    ground.type = mujoco.mjtGeom.mjGEOM_BOX
    ground.pos = (5.0, 0.0, -0.1)
    ground.size = (20.0, 20.0, 0.1)
    model = spec.compile()
    robot = LeggedG1(model, mujoco.MjData(model), G1Policy.load())
    robot.reset(0.0, 0.0, 0.0, 0.0)
    for _ in range(round(6.0 / CONTROL_DT)):
        robot.tick(np.array([0.5, 0.0, 0.0]))
    position, _ = robot.base_pose()
    assert robot.upright() > 0.9
    assert 2.5 < position[0] < 4.0
    assert abs(position[1]) < 0.5
