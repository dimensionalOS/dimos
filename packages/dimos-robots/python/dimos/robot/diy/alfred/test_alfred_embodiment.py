# Copyright 2026-2027 Dimensional Inc.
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

import itertools

import mujoco
import numpy as np
import pytest

from dimos.navigation.embodiment.alfred import ALFRED
from dimos.robot.diy.alfred.config import alfred_model


@pytest.mark.self_hosted
def test_alfred_box_and_height_cover_the_model_with_the_arms_hanging() -> None:
    model = mujoco.MjSpec.from_string(alfred_model().load().xml).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    reach = np.zeros(3)
    for geom in range(model.ngeom):
        mesh = model.geom_dataid[geom]
        if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH:
            start = model.mesh_vertadr[mesh]
            local = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
        else:
            local = np.array(
                list(
                    itertools.product(
                        *((-half_size, half_size) for half_size in model.geom_size[geom])
                    )
                )
            )
        world = data.geom_xpos[geom] + local @ data.geom_xmat[geom].reshape(3, 3).T
        reach = np.maximum(reach, np.abs(world).max(axis=0))
    assert ALFRED.length / 2.0 == pytest.approx(reach[0], abs=0.005)
    assert ALFRED.width / 2.0 == pytest.approx(reach[1], abs=0.005)
    assert ALFRED.height == pytest.approx(reach[2], abs=0.005)
