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


import mujoco
import numpy as np
import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.scene import LOGISTICS


def test_the_optical_scene_omits_spawn_guides(mujoco_usd: None) -> None:
    model = build_optical_scene(UsdModel.from_file(LOGISTICS)).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # The logistics spawn volume surrounds this point. The first return is the north wall.
    distance = mujoco.mj_ray(
        model,
        data,
        np.array([0.0, 0.0, 0.5]),
        np.array([0.0, 1.0, 0.0]),
        None,
        1,
        -1,
        np.empty(1, dtype=np.int32),
    )
    assert distance == pytest.approx(4.9)
