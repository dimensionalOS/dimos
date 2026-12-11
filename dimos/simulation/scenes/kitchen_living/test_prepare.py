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

import pytest

from dimos.robot.assets.model import UsdModel
from dimos.simulation.scenes.kitchen_living.prepare import package, split_geometry
from dimos.utils.usd_utils.pxr import load_pxr
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

pytest.importorskip("pxr")


def test_packaged_geometry_keeps_rigid_body_mass_mesh_and_collision(tmp_path):
    pxr = load_pxr()
    path = tmp_path / "scene.usda"
    stage = pxr.Usd.Stage.CreateNew(str(path))
    root = pxr.UsdGeom.Xform.Define(stage, "/room").GetPrim()
    stage.SetDefaultPrim(root)
    body = pxr.UsdGeom.Xform.Define(stage, "/room/tote").GetPrim()
    pxr.UsdPhysics.RigidBodyAPI.Apply(body)
    pxr.UsdPhysics.MassAPI.Apply(body).CreateMassAttr(0.85)
    mesh = pxr.UsdGeom.Mesh.Define(stage, "/room/tote/hull")
    points = [(0, 0, 0), (0.4, 0, 0), (0, 0.3, 0), (0, 0, 0.2)]
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([3, 3, 3, 3])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2])
    pxr.UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
    stage.GetRootLayer().Save()
    assert usd_skeleton_problems(UsdModel.from_file(path))

    split_geometry(path)

    assert usd_skeleton_problems(UsdModel.from_file(path)) == []
    loaded = pxr.Usd.Stage.Open(str(path))
    loaded_body = loaded.GetPrimAtPath("/room/tote")
    loaded_mesh = pxr.UsdGeom.Mesh.Get(loaded, "/room/tote/hull")
    assert loaded_body.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
    assert pxr.UsdPhysics.MassAPI(loaded_body).GetMassAttr().Get() == pytest.approx(0.85)
    assert pxr.UsdPhysics.CollisionAPI(loaded_mesh).GetCollisionEnabledAttr().Get() is True
    assert list(loaded_mesh.GetPointsAttr().Get()) == [pxr.Gf.Vec3f(*point) for point in points]
    assert loaded.GetRootLayer().GetAttributeAtPath("/room/tote/hull.points") is None
    assert (tmp_path / "scene_geometry.usdc").is_file()


def test_rejects_unpinned_source_without_creating_an_archive(tmp_path):
    wheel = tmp_path / "unreviewed.whl"
    wheel.write_bytes(b"not the pinned package")
    output = tmp_path / "scene.tar.gz"
    with pytest.raises(ValueError, match="Unexpected source wheel sha256"):
        package(wheel, output)
    assert not output.exists()
