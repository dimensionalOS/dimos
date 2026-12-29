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

"""A scene's colliders become ground boxes that follow its surface, merged wall boxes and convex hulls."""

from __future__ import annotations

import numpy as np
import pytest

pxr = pytest.importorskip("pxr")

from pxr import Gf, Usd, UsdGeom, UsdPhysics

from dimos.m20_sim2.scenes.colliders import ColliderPolicy, is_collider, simplify_colliders


def _collider(prim: Usd.Prim) -> None:
    UsdPhysics.CollisionAPI.Apply(prim)


def _scene() -> Usd.Stage:
    """A street: a sidewalk 10 cm above the road as two grids of tiles, a wall of two stacked panels (one doubled), a concave L, a speck."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/town").GetPrim())
    n = 0
    for x0 in range(-4, 4):
        for y0 in range(-4, 4):
            top = 0.1 if x0 >= 0 else 0.0
            tile = UsdGeom.Mesh.Define(stage, f"/town/street/collision/c{n:03d}")
            n += 1
            tile.CreatePointsAttr(
                [(x0, y0, top), (x0 + 1, y0, top), (x0 + 1, y0 + 1, top), (x0, y0 + 1, top)]
            )
            tile.CreateFaceVertexCountsAttr([4])
            tile.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
            _collider(tile.GetPrim())
    for k, z in enumerate((1.0, 3.0, 3.0)):
        panel = UsdGeom.Cube.Define(stage, f"/town/walls/p{k}")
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


def test_colliders_become_ground_boxes_merged_boxes_and_hulls() -> None:
    stage = _scene()
    policy = ColliderPolicy(
        rules=(("/town/street/collision/*", "support"),), support_cell_max_m=4.0
    )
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
    # 64 one-metre tiles become a few ground boxes, the road's and the sidewalk's tops where they were
    ground = [p for p in made if p.GetName().startswith("ground")]
    assert 2 <= len(ground) < 64
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"])
    for box in ground:
        box_range = cache.ComputeWorldBound(box).ComputeAlignedRange()
        middle_x = (box_range.GetMin()[0] + box_range.GetMax()[0]) / 2
        assert box_range.GetMax()[2] == pytest.approx(
            0.1 if middle_x > 0 else 0.0, abs=policy.support_tolerance_m
        )


def test_the_simple_colliders_load_in_mujoco(tmp_path) -> None:
    mujoco = pytest.importorskip("mujoco")
    from importlib import import_module

    try:
        import_module("mujoco._usd")
    except ImportError:
        pytest.skip("MuJoCo's USD reader is not installed")
    stage = _scene()
    simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        ColliderPolicy(rules=(("/town/street/collision/*", "support"),)),
        np.array([-4.0, -4.0]),
        np.array([4.0, 4.0]),
    )
    stage.GetRootLayer().Export(str(tmp_path / "scene.usda"))
    model = mujoco.MjSpec.from_file(str(tmp_path / "scene.usda")).compile()
    kinds = {int(model.geom_type[i]) for i in range(model.ngeom)}
    assert kinds == {int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_MESH)}
    assert all(model.geom_group[i] == 3 and model.geom_contype[i] == 1 for i in range(model.ngeom))


def test_a_curb_across_the_ground_grid_keeps_its_edge(tmp_path) -> None:
    """A 15 cm curb running diagonally across the ground grid: its colliders' top is the curb's within the tolerance everywhere off the edge, and the edge sits where the curb's is, not a staircase."""
    mujoco = pytest.importorskip("mujoco")
    from importlib import import_module

    try:
        import_module("mujoco._usd")
    except ImportError:
        pytest.skip("MuJoCo's USD reader is not installed")
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/town").GetPrim())
    # the street (z 0) and the raised sidewalk (z 0.15) meet along y = 0.6 x + 0.3, the curb's face vertical
    curb = 0.15
    edge = lambda x: 0.6 * x + 0.3  # noqa: E731
    road = [(-2, -2, 0), (2, -2, 0), (2, edge(2), 0), (-2, edge(-2), 0)]
    walk = [(-2, edge(-2), curb), (2, edge(2), curb), (2, 2, curb), (-2, 2, curb)]
    face = [(-2, edge(-2), 0), (2, edge(2), 0), (2, edge(2), curb), (-2, edge(-2), curb)]
    for name, corners in (("road", road), ("walk", walk), ("face", face)):
        mesh = UsdGeom.Mesh.Define(stage, f"/town/street/collision/{name}")
        mesh.CreatePointsAttr(corners)
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        _collider(mesh.GetPrim())
    policy = ColliderPolicy(rules=(("/town/street/collision/*", "support"),))
    counts = simplify_colliders(
        stage,
        stage.GetDefaultPrim().GetPath().AppendChild("SimColliders"),
        policy,
        np.array([-2.0, -2.0]),
        np.array([2.0, 2.0]),
    )
    assert counts["step_cells"] > 0 and counts["step_pieces"] >= counts["step_cells"]
    stage.GetRootLayer().Export(str(tmp_path / "curb.usda"))
    model = mujoco.MjSpec.from_file(str(tmp_path / "curb.usda")).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    geom = np.zeros(1, np.int32)
    worst = 0.0
    # rays off the ground grid's lines (a ray exactly on two boxes' shared face can slip between them)
    for x in np.linspace(-1.8, 1.8, 61) + 0.0037:
        for y in np.linspace(-1.8, 1.8, 61) + 0.0041:
            # off the edge by more than one in-cell sample, the top is the surface's
            if abs(y - edge(x)) / np.hypot(1, 0.6) < 2 * policy.support_step_sample_m:
                continue
            top = 5.0 - mujoco.mj_ray(
                model, data, np.array([x, y, 5.0]), np.array([0, 0, -1.0]), None, 1, -1, geom
            )
            worst = max(worst, abs(top - (curb if y > edge(x) else 0.0)))
    assert worst <= policy.support_tolerance_m
