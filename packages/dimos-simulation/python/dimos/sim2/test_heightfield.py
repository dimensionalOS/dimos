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

import mujoco
import numpy as np
import pytest

from dimos.sim2.heightfield import add_heightfields, author_heightfield
from dimos.utils.usd_utils.pxr import load_pxr


def _ground(heights: np.ndarray, spacing: float) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """A MuJoCo world holding only a heightfield authored with ``heights`` from the origin."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    pxr.UsdGeom.Xform.Define(stage, "/world")
    author_heightfield(stage, "/world/ground", (0.0, 0.0), spacing, heights, depth=spacing)
    spec = mujoco.MjSpec()
    assert add_heightfields(spec, stage) == 1
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def _height_at(model: mujoco.MjModel, data: mujoco.MjData, x: float, y: float) -> float:
    above = float(np.max(model.hfield_size[:, 2]) + model.geom_pos[:, 2].max() + 1.0)
    hit = np.zeros(1, dtype=np.int32)
    distance = mujoco.mj_ray(
        model, data, np.array([x, y, above]), np.array([0.0, 0.0, -1.0]), None, 1, -1, hit
    )
    assert hit[0] >= 0
    return above - distance


def test_an_authored_heightfield_is_ground_at_its_heights() -> None:
    pytest.importorskip("pxr")
    heights = np.zeros((3, 3))
    heights[1, 1] = 1.0
    model, data = _ground(heights, spacing=1.0)
    assert _height_at(model, data, 1.0, 1.0) == pytest.approx(1.0, abs=1e-6)
    assert _height_at(model, data, 1.5, 1.0) == pytest.approx(0.5, abs=1e-6)


def test_a_level_heightfield_still_loads_at_its_height() -> None:
    pytest.importorskip("pxr")
    model, data = _ground(np.full((3, 3), 0.25), spacing=1.0)
    assert _height_at(model, data, 1.0, 1.0) == pytest.approx(0.25, abs=1e-6)
