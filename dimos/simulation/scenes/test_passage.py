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

from pathlib import Path

import pytest

pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from dimos.simulation.scenes.passage import Passage, probe
from dimos.simulation.scenes.usd_scene import scene_usd


def _asset(
    path: Path, *, lid: bool = False, floor: bool = True, weld: bool = False, mass: float = 0.1
) -> None:
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/world").GetPrim())

    def box(
        name: str, center: tuple[float, float, float], size: tuple[float, float, float]
    ) -> None:
        prim = UsdGeom.Cube.Define(stage, f"/world/{name}")
        prim.CreateSizeAttr(1.0)
        prim.AddTranslateOp().Set(Gf.Vec3d(*center))
        prim.AddScaleOp().Set(Gf.Vec3f(*size))
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())

    UsdGeom.Xform.Define(stage, "/world/bin")
    box("bin/wall", (0.07, 0, 0.05), (0.01, 0.14, 0.1))
    if floor:
        box("bin/base", (0, 0, -0.005), (0.15, 0.15, 0.01))
    if lid:
        box("bin/lid", (0, 0, 0.10), (0.13, 0.14, 0.01))
    body = UsdGeom.Xform.Define(stage, "/world/item")
    body.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.2))
    if not weld:
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        prop = UsdPhysics.MassAPI.Apply(body.GetPrim())
        prop.CreateMassAttr(mass)
        prop.CreateCenterOfMassAttr(Gf.Vec3f(0))
        prop.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
        prop.CreateDiagonalInertiaAttr(Gf.Vec3f(mass * 0.0005))
    box("item/solid", (0, 0, 0), (0.05, 0.05, 0.05))
    stage.GetRootLayer().Export(str(path))


def test_imported_contacts_and_body_identity(tmp_path: Path) -> None:
    plan = Passage(
        subject="/world/item", support="/world/bin", waypoints=((0, 0, 0.2), (0, 0, 0.035))
    )
    stage = tmp_path / "room.usda"
    _asset(stage)
    clear = probe(scene_usd(stage), plan)
    assert clear.status == "passed"
    assert clear.support_contacts == ("/world/bin/base",)
    assert clear.minimum_m == pytest.approx(0.01, abs=1e-6)
    assert (
        probe(scene_usd(stage), plan.model_copy(update={"uncertainty_m": 0.01})).status == "unknown"
    )
    _asset(stage, lid=True)
    blocked = probe(scene_usd(stage), plan)
    assert blocked.pair == ("/world/item/solid", "/world/bin/lid")
    assert blocked.reason == "blocked path"
    _asset(stage, floor=False)
    assert probe(scene_usd(stage), plan).reason == "release lost intended support"
    _asset(stage, weld=True)
    assert "independent" in probe(scene_usd(stage), plan).reason
    _asset(stage, mass=1.0)
    heavy = probe(scene_usd(stage), plan)
    assert heavy.mass_evidence == clear.mass_evidence == "unverified"
    assert heavy.mass_kg == pytest.approx(1.0)
    assert clear.mass_kg == pytest.approx(0.1)
    assert heavy.scene_revision != clear.scene_revision
    with pytest.raises(ValueError, match="revision differs"):
        probe(scene_usd(stage), plan.model_copy(update={"scene_revision": clear.scene_revision}))
