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

from dimos.packages.sim2.modules.view_sensor.world_shapes import (
    read_world_shapes,
    take_visuals,
    write_world_shapes,
)

_SCENE = """
<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="crate" pos="1 0 0.5"><freejoint/><geom name="crate/box" type="box" size="0.2 0.2 0.2"/></body>
    <body name="ghost" pos="2 0 0.5"><geom name="ghost" type="sphere" size="0.1"/></body>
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


def test_shapes_hold_each_geoms_alpha_from_the_opacity_given_by_prim(tmp_path: Path) -> None:
    model = mujoco.MjModel.from_xml_string(_SCENE)
    write_world_shapes(model, tmp_path / "world.shapes", {"ghost": 0.0, "crate": 0.5})
    header, blob = _read(tmp_path / "world.shapes")
    assert header["names"]["body"] == ["world", "crate", "ghost"]
    # MuJoCo's own rgba is never read: a geom's alpha is its prim's (or its nearest ancestor's) opacity.
    assert _array(header, blob, "geom_alpha").tolist() == [1.0, 0.5, 0.0]
    assert np.array_equal(_array(header, blob, "geom_size"), model.geom_size)


# A car of many small visual parts (each touching nothing), its glass (a material of opacity 0), a hull that collides and is seen by nothing (displayOpacity 0), and a wall of a material made half transparent.
_PARTS = 10
_CAR = """#usda 1.0
(
    defaultPrim = "scene"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "scene"
{{
    def Material "Glass"
    {{
        token outputs:surface.connect = </scene/Glass/Surface.outputs:surface>
        def Shader "Surface"
        {{
            uniform token info:id = "UsdPreviewSurface"
            float inputs:opacity = 0
            token outputs:surface
        }}
    }}
    def Material "Haze"
    {{
        token outputs:surface.connect = </scene/Haze/Surface.outputs:surface>
        def Shader "Surface"
        {{
            uniform token info:id = "UsdPreviewSurface"
            float inputs:opacity = 0.5
            token outputs:surface
        }}
    }}
    def Xform "car" (apiSchemas = ["PhysicsRigidBodyAPI"])
    {{
        double3 xformOp:translate = (3, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
{parts}
        def Cube "glass" (apiSchemas = ["MaterialBindingAPI"])
        {{
            rel material:binding = </scene/Glass>
            int mjc:contype = 0
            int mjc:conaffinity = 0
            double size = 0.1
            double3 xformOp:translate = (-1, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
        def Cube "hull" (apiSchemas = ["PhysicsCollisionAPI"])
        {{
            float[] primvars:displayOpacity = [0]
            double size = 1
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
    }}
    def Cube "wall" (apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"])
    {{
        rel material:binding = </scene/Haze>
        double size = 1
        double3 xformOp:translate = (0, 3, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
}}
"""
_PART = """        def Cube "part{index}"
        {{
            int mjc:contype = 0
            int mjc:conaffinity = 0
            double size = 0.1
            double3 xformOp:translate = (-0.6, {y:.3f}, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
"""


def test_visuals_merge_per_body_and_opacity_and_rays_read_the_usds_opacity(
    tmp_path: Path,
) -> None:
    """Physics keeps only what collides; what rays see has the car's parts as one mesh they hit, its glass apart and passed through, and each geom's alpha its USD opacity."""
    pytest.importorskip("pxr")
    pytest.importorskip("mujoco._usd")
    from dimos.packages.sim2.modules.view_sensor import world_model as world_models
    from dimos.packages.sim2.modules.view_sensor.ray_scene import RayScene

    parts = "".join(_PART.format(index=index, y=-0.45 + 0.1 * index) for index in range(_PARTS))
    scene = tmp_path / "car.usda"
    scene.write_text(_CAR.format(parts=parts))
    built = world_models._build(scene, [], fuse_static=True)
    physics = built.model

    names = [physics.geom(geom).name for geom in range(physics.ngeom)]
    assert physics.nmat == physics.ntex == 0
    assert sorted(names) == ["/scene/car/hull", "/scene/wall"]
    built.write_shapes(tmp_path / "car.shapes")
    _, arrays = read_world_shapes(tmp_path / "car.shapes")
    meshes = arrays["geom_type"] == int(mujoco.mjtGeom.mjGEOM_MESH)
    # The hull and the wall, then the parts as one mesh and the glass as another, on the car's body.
    assert sorted(arrays["geom_alpha"][~meshes].tolist()) == [0.0, 0.5]
    assert sorted(arrays["geom_alpha"][meshes].tolist()) == [0.0, 1.0]
    car = physics.body("car").id
    assert set(arrays["geom_body"][meshes].tolist()) == {car}

    data = mujoco.MjData(physics)
    mujoco.mj_kinematics(physics, data)
    rays = RayScene.from_shapes(tmp_path / "car.shapes", data, (0, 3))
    toward = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    distance, _ = rays.cast(np.array([0.0, 0.0, 0.5]), toward, 20.0)
    # Through the glass at x 1.95-2.05 and the hull, onto the parts' near faces at x 2.35; and onto the half-transparent wall's near face at y 2.5.
    assert distance == pytest.approx([2.35, 2.5], abs=1e-4)


def test_a_textured_visual_mesh_s_stand_in_compiles() -> None:
    """A visual mesh with normals and texture coordinates, swapped for its stand-in, still compiles when the compile processes it (a fused static body's): the stand-in keeps none of the mesh's normals or texcoords."""
    spec = mujoco.MjSpec()
    grid = np.array([[x, y, 0.0] for x in range(3) for y in range(3)], float)
    faces = [[0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4], [3, 4, 7], [3, 7, 6], [4, 5, 8], [4, 8, 7]]
    mesh = spec.add_mesh(name="road")
    mesh.uservert = grid.ravel().tolist()
    mesh.userface = np.ravel(faces).tolist()
    mesh.usertexcoord = (grid[:, :2] / 2).ravel().tolist()
    mesh.usernormal = np.tile([0.0, 0.0, 1.0], len(grid)).tolist()
    body = spec.worldbody.add_body(name="terrain")
    body.add_geom(
        name="road", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="road", contype=0, conaffinity=0
    )
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
    visuals, _ = take_visuals(spec, {})
    assert len(visuals) == 1
    spec.compiler.fusestatic = True
    spec.compile()
