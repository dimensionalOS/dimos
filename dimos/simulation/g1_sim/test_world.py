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

from functools import partial

import numpy as np
import pytest

from dimos.simulation.g1_sim.body import LeggedG1
from dimos.simulation.g1_sim.policy import G1Policy
from dimos.simulation.g1_sim.world import LIO_BLIND_RANGE, g1_rig
from dimos.simulation.scenes.procedural import office
from dimos.simulation.sim_world.world import Sim

pytestmark = pytest.mark.self_hosted

FORWARD = np.array([0.5, 0.0, 0.0])


def test_the_head_lidar_sees_a_flat_floor_past_its_own_body_while_walking() -> None:
    scene = office(1)
    rig = g1_rig()
    sim = Sim(scene, 1, rig, partial(LeggedG1, policy=G1Policy.load()))
    sim.reset(*scene.start, 0.0)
    frames = [frame for _ in range(100) if (frame := sim.tick(FORWARD)) is not None]
    points = frames[-1].points.astype(np.float64)
    position, rotation = sim.odom_pose()
    assert position[2] - sim.base_pose()[0][2] == pytest.approx(
        rig.sensors[0].mount_xyz[2], abs=0.06
    )
    assert np.linalg.norm(points, axis=1).min() >= LIO_BLIND_RANGE
    floor = scene.params["z0"]
    z = (position + points @ rotation.T)[:, 2]
    assert z.min() > floor - 0.05
    assert abs(np.quantile(z, 0.1) - floor) < 0.03
