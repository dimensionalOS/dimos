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

"""Each USD collider as the body and shape DimSim's Rapier world reads, from an in-memory stage."""

import base64
from typing import Any

import numpy as np
import pytest

from dimos.sim2.constants import USD_PHYSICS_DEFAULT_DENSITY
from dimos.utils.usd_utils.pxr import load_pxr

pytest.importorskip("pxr")

from dimos.sim2.physics.dimsim.scene import stage_bodies


@pytest.fixture
def pxr() -> Any:
    return load_pxr()


@pytest.fixture
def stage(pxr: Any) -> Any:
    stage = pxr.Usd.Stage.CreateInMemory()
    pxr.UsdGeom.SetStageUpAxis(stage, pxr.UsdGeom.Tokens.z)
    pxr.UsdGeom.SetStageMetersPerUnit(stage, 1)
    return stage


def collider(pxr: Any, shape: Any) -> Any:
    pxr.UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
    return shape


def bodies_by_name(
    pxr: Any, stage: Any, frames: dict[str, str] | None = None
) -> tuple[dict[str, Any], dict[str, Any]]:
    bodies, meshes = stage_bodies(pxr, stage, frames or {})
    return {body["name"]: body for body in bodies}, meshes


def test_each_collider_shape_becomes_its_dimsim_shape(pxr: Any, stage: Any) -> None:
    ball = collider(pxr, pxr.UsdGeom.Sphere.Define(stage, "/room/ball"))
    ball.GetRadiusAttr().Set(0.5)
    pill = collider(pxr, pxr.UsdGeom.Capsule.Define(stage, "/room/pill"))
    pill.GetRadiusAttr().Set(0.1)
    pill.GetHeightAttr().Set(0.4)
    floor = collider(pxr, pxr.UsdGeom.Plane.Define(stage, "/room/floor"))
    floor.GetWidthAttr().Set(4.0)
    floor.GetLengthAttr().Set(6.0)
    ramp = collider(pxr, pxr.UsdGeom.Mesh.Define(stage, "/room/ramp"))
    ramp.GetPointsAttr().Set([(0, 0, 0), (1, 0, 0), (1, 1, 0.5), (0, 1, 0.5)])
    ramp.GetFaceVertexCountsAttr().Set([4])
    ramp.GetFaceVertexIndicesAttr().Set([0, 1, 2, 3])
    # Visual-only geometry never blocks anything.
    pxr.UsdGeom.Cube.Define(stage, "/room/poster")

    bodies, meshes = bodies_by_name(pxr, stage, {"room/ball": "ball_link"})

    assert set(bodies) == {"ball_link", "room/pill", "room/floor", "room/ramp"}
    assert all("mass" not in body for body in bodies.values())
    (sphere,) = bodies["ball_link"]["geoms"]
    assert (sphere["type"], sphere["size"]) == ("sphere", [0.5])
    (capsule,) = bodies["room/pill"]["geoms"]
    assert capsule["type"] == "capsule" and capsule["size"] == pytest.approx([0.1, 0.2])
    (plane,) = bodies["room/floor"]["geoms"]
    assert (plane["type"], plane["size"]) == ("plane", [2.0, 3.0, 0.0])
    (mesh,) = bodies["room/ramp"]["geoms"]
    assert (mesh["type"], mesh["mesh"]) == ("mesh", "/room/ramp")
    # The quad as a fan of two triangles from its first corner.
    faces = np.frombuffer(base64.b64decode(meshes["/room/ramp"]["faces"]), "<u4").reshape(-1, 3)
    assert faces.tolist() == [[0, 1, 2], [0, 2, 3]]
    vertices = np.frombuffer(base64.b64decode(meshes["/room/ramp"]["vertices"]), "<f4")
    assert vertices.reshape(-1, 3)[2].tolist() == [1, 1, 0.5]


def test_a_shape_rapier_cannot_take_as_is_becomes_its_bounding_box(pxr: Any, stage: Any) -> None:
    can = collider(pxr, pxr.UsdGeom.Cylinder.Define(stage, "/room/can"))
    can.GetAxisAttr().Set("X")
    can.GetRadiusAttr().Set(0.2)
    can.GetHeightAttr().Set(1.0)
    can.GetExtentAttr().Set([(-0.5, -0.2, -0.2), (0.5, 0.2, 0.2)])
    # A mesh with no faces has nothing to collide with.
    collider(pxr, pxr.UsdGeom.Mesh.Define(stage, "/room/empty"))

    bodies, meshes = bodies_by_name(pxr, stage)

    assert set(bodies) == {"room/can"} and meshes == {}
    (box,) = bodies["room/can"]["geoms"]
    assert box["type"] == "box" and box["size"] == pytest.approx([0.5, 0.2, 0.2])


def test_a_rigid_body_weighs_its_parts_or_else_its_volume(pxr: Any, stage: Any) -> None:
    for name in ("crate", "box"):
        pxr.UsdPhysics.RigidBodyAPI.Apply(pxr.UsdGeom.Xform.Define(stage, f"/{name}").GetPrim())
        cube = collider(pxr, pxr.UsdGeom.Cube.Define(stage, f"/{name}/shell"))
        cube.GetSizeAttr().Set(2.0)
        cube.GetExtentAttr().Set([(-1, -1, -1), (1, 1, 1)])
    pxr.UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath("/crate/shell")).CreateMassAttr(3.0)

    bodies, _ = bodies_by_name(pxr, stage)

    assert bodies["crate"]["mass"] == pytest.approx(3.0)
    assert bodies["box"]["mass"] == pytest.approx(USD_PHYSICS_DEFAULT_DENSITY * 8)


def test_a_joint_between_two_scene_bodies_is_refused(pxr: Any, stage: Any) -> None:
    for name in ("door", "frame"):
        pxr.UsdPhysics.RigidBodyAPI.Apply(pxr.UsdGeom.Xform.Define(stage, f"/{name}").GetPrim())
        collider(pxr, pxr.UsdGeom.Cube.Define(stage, f"/{name}/shape"))
    hinge = pxr.UsdPhysics.RevoluteJoint.Define(stage, "/hinge")
    hinge.CreateBody0Rel().SetTargets(["/door"])
    hinge.CreateBody1Rel().SetTargets(["/frame"])

    with pytest.raises(ValueError, match="no joint between bodies"):
        stage_bodies(pxr, stage, {})
