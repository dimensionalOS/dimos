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

import json
from pathlib import Path
import struct

import mujoco
import numpy as np
import pytest

from dimos.packages.sim2.modules.view_sensor.world_shapes import write_world_shapes

_SCENE = """
<mujoco>
  <asset><material name="clear" rgba="1 1 1 0"/></asset>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="crate" pos="1 0 0.5"><freejoint/><geom type="box" size="0.2 0.2 0.2" rgba="1 0 0 0.5"/></body>
    <body name="ghost" pos="2 0 0.5"><geom type="sphere" size="0.1" material="clear"/></body>
  </worldbody>
</mujoco>
"""


def _read(path: Path) -> tuple[dict, bytes]:
    data = path.read_bytes()
    (length,) = struct.unpack("<Q", data[:8])
    return json.loads(data[8 : 8 + length]), data[8 + length :]


def _array(header: dict, blob: bytes, name: str) -> np.ndarray:
    spec = header["arrays"][name]
    dtype = {"f64": "<f8", "f32": "<f4", "i32": "<i4"}[spec["dtype"]]
    count = int(np.prod(spec["shape"]))
    return np.frombuffer(blob, dtype, count, spec["offset"]).reshape(spec["shape"])


@pytest.mark.parametrize("with_material", [False, True])
def test_shapes_hold_each_geoms_alpha_from_its_material_or_its_own(
    tmp_path: Path, with_material: bool
) -> None:
    scene = (
        _SCENE
        if with_material
        else _SCENE.replace(' material="clear"', "").replace(
            '<asset><material name="clear" rgba="1 1 1 0"/></asset>', ""
        )
    )
    model = mujoco.MjModel.from_xml_string(scene)
    write_world_shapes(model, tmp_path / "world.shapes")
    header, blob = _read(tmp_path / "world.shapes")
    assert header["names"]["body"] == ["world", "crate", "ghost"]
    alpha = _array(header, blob, "geom_alpha")
    assert alpha.tolist() == [1.0, 0.5, 0.0 if with_material else 1.0]
    assert np.array_equal(_array(header, blob, "geom_size"), model.geom_size)
