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

"""A scene cut to a square, its colors flattened, loads in MuJoCo with its colliders and spawn point."""

from __future__ import annotations

from pathlib import Path

import pytest

from dimos.m20_sim2.scenes.simplify import SCENE, Simplification, Spawn, simplify_scene

pxr = pytest.importorskip("pxr")
mujoco = pytest.importorskip("mujoco")

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

PNG = bytes.fromhex(
    "89504e470d0a1a0a0000000d4948445200000001000000010802000000907753de"
    "0000000c4944415408d763f8cfc0f01f0005fe02fe0de2d0a50000000049454e44ae426082"
)


def _source(folder: Path) -> Path:
    """A street: a textured near wall, a flat facade crossing the square's edge, a far box, a guide collider."""
    (folder / "red.png").write_bytes(PNG)
    stage = Usd.Stage.CreateNew(str(folder / "src.usda"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/town").GetPrim()
    stage.SetDefaultPrim(root)
    material = UsdShade.Material.Define(stage, "/town/Looks/brick")
    surface = UsdShade.Shader.Define(stage, "/town/Looks/brick/surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    texture = UsdShade.Shader.Define(stage, "/town/Looks/brick/color")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set("red.png")
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        texture.ConnectableAPI(), "rgb"
    )
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    wall = UsdGeom.Cube.Define(stage, "/town/wall")
    wall.AddTranslateOp().Set(Gf.Vec3d(2, 0, 1))
    UsdShade.MaterialBindingAPI.Apply(wall.GetPrim()).Bind(material)
    facade = UsdGeom.Mesh.Define(stage, "/town/facade")
    # three panels along x: -20..-5, -5..5 (inside the square) and 5..20
    xs = (-20, -5, 5, 20)
    facade.CreatePointsAttr([(x, 3, z) for z in (0, 5) for x in xs])
    facade.CreateFaceVertexCountsAttr([4, 4, 4])
    facade.CreateFaceVertexIndicesAttr([i for k in range(3) for i in (k, k + 1, k + 5, k + 4)])
    far = UsdGeom.Cube.Define(stage, "/town/far")
    far.AddTranslateOp().Set(Gf.Vec3d(100, 0, 1))
    collider = UsdGeom.Cube.Define(stage, "/town/wall_box/collider")
    collider.CreatePurposeAttr(UsdGeom.Tokens.guide)
    collider.AddTranslateOp().Set(Gf.Vec3d(2, 0, 1))
    ground = UsdGeom.Cube.Define(stage, "/town/ground")
    ground.AddScaleOp().Set(Gf.Vec3f(10, 10, 0.1))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    UsdGeom.Xform.Define(stage, "/town/spawns/old")
    stage.GetRootLayer().Save()
    return folder / "src.usda"


def test_a_scene_is_cut_flattened_and_loads(tmp_path):
    how = Simplification(
        center=(0.0, 0.0),
        half_size_m=10.0,
        spawns=(
            Spawn(
                "/town/spawns/robot", (0.0, 0.0, 0.0), low=(-0.5, -0.5, 0.0), high=(0.5, 0.5, 1.0)
            ),
        ),
        spawns_root="/town/spawns",
        # the facade is small: clip it anyway
        clip_min_points=1,
    )
    merged = Simplification(**{**vars(how), "merge_cell_m": 100.0})
    simplify_scene(_source(tmp_path), tmp_path / "merged", merged)
    together = Usd.Stage.Open(str(tmp_path / "merged" / SCENE))
    meshes = [p for p in together.Traverse() if p.IsA(UsdGeom.Mesh)]
    # the facade, alone in its material and square, is one merged mesh
    assert [str(p.GetParent().GetName()) for p in meshes] == ["SimMerged"]
    simplify_scene(_source(tmp_path), tmp_path / "out", how)
    stage = Usd.Stage.Open(str(tmp_path / "out" / SCENE))
    assert not stage.GetPrimAtPath("/town/far")
    assert not stage.GetPrimAtPath("/town/spawns/old")
    assert stage.GetPrimAtPath("/town/spawns/robot").HasAPI("DimosSpawnAPI") or "DimosSpawnAPI" in (
        stage.GetPrimAtPath("/town/spawns/robot").GetMetadata("apiSchemas").prependedItems
    )
    # the facade keeps only its panel inside the square
    points = UsdGeom.Mesh(stage.GetPrimAtPath("/town/facade")).GetPointsAttr().Get()
    assert sorted({p[0] for p in points}) == [-5, 5]
    # the wall shows its texture's mean color, red
    material, _ = UsdShade.MaterialBindingAPI(
        stage.GetPrimAtPath("/town/wall")
    ).ComputeBoundMaterial()
    color = material.ComputeSurfaceSource()[0].GetInput("diffuseColor").Get()
    assert color[0] > 0.9 and color[1] < 0.1
    # the guide collider collides, hidden
    assert stage.GetPrimAtPath("/town/wall_box/collider").HasAPI(UsdPhysics.CollisionAPI)

    from importlib import import_module

    try:
        import_module("mujoco._usd")
    except ImportError:
        pytest.skip("MuJoCo's USD reader is not installed")
    spec = mujoco.MjSpec.from_file(str(tmp_path / "out" / SCENE))
    model = spec.compile()
    geoms = {model.geom(i).name: i for i in range(model.ngeom)}
    assert model.geom_contype[geoms["/town/wall"]] == 0
    assert (
        model.geom_group[geoms["/town/ground"]] == 3
        and model.geom_contype[geoms["/town/ground"]] == 1
    )
