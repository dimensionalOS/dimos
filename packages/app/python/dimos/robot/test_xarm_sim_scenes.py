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

from pathlib import Path

import mujoco
import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_connection
from dimos.robot.manipulators.xarm.config import XArmType
from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule
from dimos.simulation.utils.xml_parser import build_joint_mappings

pytestmark = pytest.mark.self_hosted


@pytest.mark.parametrize("arm", ["xarm6", "xarm7"])
def test_default_sim_start_pose_clears_the_table(arm: XArmType) -> None:
    _, sim_bp = xarm_connection(arm, simulated=True)
    sim = next(
        atom for atom in autoconnect(sim_bp).solidify().blueprints if atom.module is MujocoSimModule
    )
    model = mujoco.MjModel.from_xml_path(sim.kwargs["address"])
    data = mujoco.MjData(model)
    reset = sim.kwargs["reset_joint_positions"]
    mappings = build_joint_mappings(Path(sim.kwargs["address"]), model)
    for mapping, angle in zip(mappings[: len(reset)], reset, strict=True):
        assert mapping.qpos_adr is not None
        data.qpos[mapping.qpos_adr] = angle
    mujoco.mj_forward(model, data)

    table = model.geom("table_top").id
    arm_root = model.body_rootid[model.body("link_base").id]
    touching_bodies = {
        model.body(model.geom_bodyid[geom]).name
        for contact in data.contact
        if table in contact.geom
        for geom in contact.geom
        if model.body_rootid[model.geom_bodyid[geom]] == arm_root
    }
    assert not touching_bodies
