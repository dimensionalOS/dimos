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

"""A scene's colliders become ground boxes that follow its surface, merged wall boxes and convex hulls."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pytest

pxr = pytest.importorskip("pxr")

from pxr import Gf, Usd, UsdGeom, UsdPhysics

from dimos.robot.deeprobotics.m20.sim2.scenes.colliders import (
    ColliderPolicy,
    is_collider,
    simplify_colliders,
)
from dimos.utils.usd_utils.pxr import load_pxr


def _collider(prim: Usd.Prim) -> None:
    UsdPhysics.CollisionAPI.Apply(prim)


def _scene() -> Usd.Stage:
    """A street: a sidewalk 10 cm above the road as two grids of tiles, a wall of two stacked panels (one doubled), a concave L, a speck."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/town").GetPrim())
    tile_count = 0
    for x0 in range(-4, 4):
        for y0 in range(-4, 4):
            top = 0.1 if x0 >= 0 else 0.0
            tile = UsdGeom.Mesh.Define(stage, f"/town/street/collision/c{tile_count:03d}")
            tile_count += 1
            tile.CreatePointsAttr(
                [(x0, y0, top), (x0 + 1, y0, top), (x0 + 1, y0 + 1, top), (x0, y0 + 1, top)]
            )
            tile.CreateFaceVertexCountsAttr([4])
            tile.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
            _collider(tile.GetPrim())
    for panel_index, z in enumerate((1.0, 3.0, 3.0)):
        panel = UsdGeom.Cube.Define(stage, f"/town/walls/p{panel_index}")
        panel.AddTranslateOp().Set(Gf.Vec3d(0, 6, z))
        panel.AddScaleOp().Set(Gf.Vec3f(2, 0.1, 1))
        _collider(panel.GetPrim())
    ell = UsdGeom.Mesh.Define(stage, "/town/things/ell")
    corners = [(0, 0), (2, 0), (2, 0.5), (0.5, 0.5), (0.5, 2), (0, 2)]
    ell.CreatePointsAttr([(x + 5, y, z) for z in (0, 1) for x, y in corners])
    ell.CreateFaceVertexCountsAttr([6, 6])
    ell.CreateFaceVertexIndicesAttr([*range(6), *range(11, 5, -1)])
    _collider(ell.GetPrim())
    speck = UsdGeom.Cube.Define(stage, "/town/things/speck")
    speck.AddScaleOp().Set(Gf.Vec3f(0.005, 0.005, 0.005))
    _collider(speck.GetPrim())
    return stage


def _compiled(stage: Usd.Stage, path: Path) -> Any:
    """``stage`` as sim2 compiles a scene's physics: MuJoCo's USD reader, then the heightfields it leaves out."""
    import mujoco

    from dimos.sim2.heightfield import add_heightfields

    stage.GetRootLayer().Export(str(path))
    spec = mujoco.MjSpec.from_file(str(path))
    add_heightfields(spec, Usd.Stage.Open(str(path)))
    return spec.compile()


def _tops(model: Any, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """The colliders' top over each (x, y), by a ray straight down (off the sample grid's points)."""
    import mujoco

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    geom = np.zeros(1, np.int32)
    tops = np.full((len(xs), len(ys)), np.nan)
    for x_index, x in enumerate(xs):
        for y_index, y in enumerate(ys):
            down = mujoco.mj_ray(
                model, data, np.array([x, y, 10.0]), np.array([0, 0, -1.0]), None, 1, -1, geom
            )
            if down >= 0:
                tops[x_index, y_index] = 10.0 - down
    return tops


def _ground(stage: Usd.Stage, meshes: dict[str, list[tuple[float, float, float]]]) -> None:
    for name, corners in meshes.items():
        mesh = UsdGeom.Mesh.Define(stage, f"/town/street/collision/{name}")
        mesh.CreatePointsAttr(corners)
        mesh.CreateFaceVertexCountsAttr([len(corners)])
        mesh.CreateFaceVertexIndicesAttr(list(range(len(corners))))
        _collider(mesh.GetPrim())


def _street() -> Usd.Stage:
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/town").GetPrim())
    return stage


def test_colliders_become_a_ground_heightfield_merged_boxes_and_hulls() -> None:
    stage = _scene()
    policy = ColliderPolicy(rules=(("/town/street/collision/*", "support"),))
    counts = simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        policy,
        np.array([-4.0, -4.0]),
        np.array([4.0, 4.0]),
    )
    made = [p for p in stage.Traverse() if is_collider(p)]
    assert all(str(p.GetPath()).startswith("/town/SimColliders/") for p in made)
    # the wall's three panels (one a repeat) are one box 4 m tall
    assert counts["boxes"] == 1 and counts["skipped"] == 1
    (wall,) = [p for p in made if p.GetName().startswith("box")]
    bound = (
        UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"])
        .ComputeWorldBound(wall)
        .ComputeAlignedRange()
    )
    assert np.allclose(bound.GetMin(), (-2, 5.9, 0), atol=1e-6) and np.allclose(
        bound.GetMax(), (2, 6.1, 4), atol=1e-6
    )
    # the L is its convex hull, a mesh MuJoCo collides as itself
    (hull,) = [p for p in made if p.GetName().startswith("hull")]
    assert (
        UsdPhysics.MeshCollisionAPI(hull).GetApproximationAttr().Get()
        == UsdPhysics.Tokens.convexHull
    )
    # the 64 one-metre ground tiles become heightfield tiles, the road's and the sidewalk's heights where they were
    assert counts["ground_tiles"] >= 1
    (tile,) = [p for p in stage.Traverse() if p.GetName() == "ground00000"]
    nx, ny = tile.GetAttribute("dimos:heightfield:counts").Get()
    x0, y0 = tile.GetAttribute("dimos:heightfield:origin").Get()
    spacing = tile.GetAttribute("dimos:heightfield:spacing").Get()
    heights = np.asarray(tile.GetAttribute("dimos:heightfield:heights").Get()).reshape(ny, nx)
    xs = x0 + spacing * np.arange(nx)
    # off the sidewalk's edge at x = 0 by a sample
    assert np.allclose(heights[:, xs < -spacing], 0.0) and np.allclose(
        heights[:, xs > spacing], 0.1
    )


def test_the_simple_colliders_load_in_mujoco(tmp_path) -> None:
    mujoco = pytest.importorskip("mujoco")
    # MuJoCo USD loads through load_pxr, so on Linux Drake loads before it.
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    stage = _scene()
    simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        ColliderPolicy(rules=(("/town/street/collision/*", "support"),)),
        np.array([-4.0, -4.0]),
        np.array([4.0, 4.0]),
    )
    model = _compiled(stage, tmp_path / "scene.usda")
    kinds = {int(model.geom_type[i]) for i in range(model.ngeom)}
    assert kinds == {
        int(mujoco.mjtGeom.mjGEOM_BOX),
        int(mujoco.mjtGeom.mjGEOM_MESH),
        int(mujoco.mjtGeom.mjGEOM_HFIELD),
    }
    assert all(model.geom_group[i] == 3 and model.geom_contype[i] == 1 for i in range(model.ngeom))


def test_the_ground_follows_a_diagonal_curb_a_corner_beside_a_wall_and_a_ramp(tmp_path) -> None:
    """A 15 cm curb running diagonally, two curbs meeting at a corner beside a 3 m wall, a 10% ramp and an awning over the road: the ground's top is the surface's to within a sample's rise everywhere off an edge by a sample, never over it near an edge, and has no hole."""
    pytest.importorskip("mujoco")
    # MuJoCo USD loads through load_pxr, so on Linux Drake loads before it.
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    curb = 0.15

    def surface(x: float, y: float) -> float:
        if y > 0.6 * x + 0.3 and x < 0:  # the diagonal curb's sidewalk
            return curb
        if x > 0.1 and y > 0.13 and x < 1.2:  # the corner's raised block
            return curb
        if x >= 1.2:  # the ramp up from the wall's foot
            return 0.1 * (x - 1.2)
        return 0.0

    stage = _street()
    edge = lambda x: 0.6 * x + 0.3  # noqa: E731
    _ground(
        stage,
        {
            "road": [(-2, -2, 0), (1.2, -2, 0), (1.2, 2, 0), (-2, 2, 0)],
            "walk": [(-2, edge(-2), curb), (0, edge(0), curb), (0, 2, curb), (-2, 2, curb)],
            "block": [(0.1, 0.13, curb), (1.2, 0.13, curb), (1.2, 2, curb), (0.1, 2, curb)],
            "ramp": [(1.2, -2, 0), (2, -2, 0.08), (2, 2, 0.08), (1.2, 2, 0)],
            # an awning's top 2 m over the road: an overhang, not floor
            "awning": [(-1.5, -1.8, 2), (-0.5, -1.8, 2), (-0.5, -1.0, 2), (-1.5, -1.0, 2)],
        },
    )
    wall = UsdGeom.Cube.Define(stage, "/town/walls/w")
    wall.AddTranslateOp().Set(Gf.Vec3d(1.2, 0, 1.5))
    wall.AddScaleOp().Set(Gf.Vec3f(0.05, 0.2, 1.5))
    _collider(wall.GetPrim())
    policy = ColliderPolicy(rules=(("/town/street/collision/*", "support"),))
    simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        policy,
        np.array([-2.0, -2.0]),
        np.array([2.0, 2.0]),
    )
    model = _compiled(stage, tmp_path / "street.usda")
    xs = np.linspace(-1.9, 1.9, 77) + 0.0037
    ys = np.linspace(-1.9, 1.9, 77) + 0.0041
    tops = _tops(model, xs, ys)
    # the wall's own box stands over its foot; the ground is checked off it (the awning is no collider of its own here, so under it the ray finds the floor)
    wall_foot = (np.abs(xs[:, None] - 1.2) < 0.06) & (np.abs(ys[None, :]) < 0.21)
    step = policy.support_sample_m
    around = [(dx, dy) for dx in (-step, 0, step) for dy in (-step, 0, step)]
    # the surface's lowest and highest within a sample of each point: a heightfield blends an edge over one sample, never past either side
    lowest = np.array([[min(surface(x + dx, y + dy) for dx, dy in around) for y in ys] for x in xs])
    highest = np.array(
        [[max(surface(x + dx, y + dy) for dx, dy in around) for y in ys] for x in xs]
    )
    assert np.isfinite(tops).all()
    ground = ~wall_foot
    # MuJoCo stores a heightfield in float32: a few micrometres at these heights
    exact = 1e-4
    assert ((tops >= lowest - exact) & (tops <= highest + exact))[ground].all()
    level = ground & (highest - lowest < exact)
    assert np.abs(tops - lowest)[level].max() < exact


def test_a_tree_collider_becomes_a_thin_trunk_and_a_full_width_canopy() -> None:
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/town").GetPrim())
    # a tree's one collider mesh, a column as wide as its canopy for its full height (4 m tall, 2x2 m footprint)
    tree = UsdGeom.Mesh.Define(stage, "/town/things/tree_obj0001/collision/h0")
    corners = [(x, y) for x in (-1, 1) for y in (-1, 1)]
    tree.CreatePointsAttr([(x, y, z) for z in (0, 4) for x, y in corners])
    tree.CreateFaceVertexCountsAttr([4] * 6)
    tree.CreateFaceVertexIndicesAttr(
        [0, 1, 3, 2, 4, 6, 7, 5, 0, 2, 6, 4, 1, 5, 7, 3, 0, 4, 5, 1, 2, 3, 7, 6]
    )
    _collider(tree.GetPrim())
    policy = ColliderPolicy(
        rules=(("/town/things/tree_obj0001/collision/*", "tree"),),
        tree_trunk_height_fraction=0.5,
        tree_trunk_width_fraction=0.25,
    )
    counts = simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        policy,
        np.array([-4.0, -4.0]),
        np.array([4.0, 4.0]),
    )
    assert counts["trees"] == 1 and counts["boxes"] == 2 and counts["hulls"] == 0
    boxes = [p for p in stage.Traverse() if is_collider(p) and p.GetName().startswith("box")]
    bounds = sorted(
        (
            UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"])
            .ComputeWorldBound(box)
            .ComputeAlignedRange()
            for box in boxes
        ),
        key=lambda b: b.GetMin()[2],
    )
    trunk, canopy = bounds
    # the trunk: the bottom half, a quarter the footprint's width
    assert np.allclose(trunk.GetMin(), (-0.25, -0.25, 0), atol=1e-6)
    assert np.allclose(trunk.GetMax(), (0.25, 0.25, 2), atol=1e-6)
    # the canopy: the top half, the full footprint
    assert np.allclose(canopy.GetMin(), (-1, -1, 2), atol=1e-6)
    assert np.allclose(canopy.GetMax(), (1, 1, 4), atol=1e-6)


@pytest.mark.parametrize("mirrored", [False, True])
def test_a_left_handed_or_mirrored_floor_still_becomes_ground(mirrored: bool) -> None:
    """A floor wound clockwise seen from above faces up when its mesh is ``leftHanded``, or when its transform mirrors it."""
    stage = _street()
    floor = UsdGeom.Mesh.Define(stage, "/town/street/collision/floor")
    corners = [(-2, -2, 0.2), (-2, 2, 0.2), (2, 2, 0.2), (2, -2, 0.2)]
    if mirrored:
        floor.AddScaleOp().Set(Gf.Vec3f(-1, 1, 1))
    else:
        floor.CreateOrientationAttr(UsdGeom.Tokens.leftHanded)
    floor.CreatePointsAttr(corners)
    floor.CreateFaceVertexCountsAttr([4])
    floor.CreateFaceVertexIndicesAttr([0, 1, 2, 3] if not mirrored else [3, 2, 1, 0])
    _collider(floor.GetPrim())
    counts = simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        ColliderPolicy(rules=(("/town/street/collision/*", "support"),)),
        np.array([-2.0, -2.0]),
        np.array([2.0, 2.0]),
    )
    assert counts["ground_tiles"] == 1
    (tile,) = [p for p in stage.Traverse() if p.GetName() == "ground00000"]
    assert np.allclose(tile.GetAttribute("dimos:heightfield:heights").Get(), 0.2)
