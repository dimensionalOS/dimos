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

from itertools import product
from pathlib import Path

import numpy as np
from pydantic import ValidationError
import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.robot.assets.model import UsdModel
from dimos.sim2 import scene as scene_module
from dimos.sim2.contacts import CONTACT_STATE, ContactSnapshot
from dimos.sim2.projection import DeviceState, Entity
from dimos.simulation.scenes.kitchen_living import room
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.simulation.scenes.kitchen_living.room import (
    KitchenLiving,
    KitchenLivingConfig,
    body_bounds,
    measured_table,
    neighbors,
    scaled_totes,
)
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL, TableFixture
from dimos.simulation.scenes.procedural import Box
from dimos.utils.usd_utils.pxr import load_pxr, open_stage
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems


@pytest.fixture
def scene(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> UsdModel:
    monkeypatch.setattr(scene_module, "_CACHE", tmp_path)
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    root = pxr.UsdGeom.Xform.Define(stage, "/apartment").GetPrim()
    stage.SetDefaultPrim(root)
    pxr.UsdGeom.SetStageUpAxis(stage, pxr.UsdGeom.Tokens.z)
    pxr.UsdGeom.SetStageMetersPerUnit(stage, 1)
    spawn = pxr.UsdGeom.Xform.Define(stage, "/apartment/spawns/main")
    spawn.GetPrim().AddAppliedSchema("DimosSpawnAPI")
    volume = pxr.UsdGeom.Cube.Define(stage, "/apartment/spawns/main/volume")
    volume.CreatePurposeAttr(pxr.UsdGeom.Tokens.guide)
    volume.CreateSizeAttr(2.0)
    for name in ("tote_sand", "tote_sage", "tote_stack_lower", "tote_stack_upper"):
        body = pxr.UsdGeom.Xform.Define(stage, f"/apartment/{name}")
        body.AddTranslateOp().Set(
            pxr.Gf.Vec3d(0, 0, 0.194 if name == "tote_stack_upper" else 0.003)
        )
        pxr.UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = pxr.UsdPhysics.MassAPI.Apply(body.GetPrim())
        mass.CreateMassAttr(0.85)
        mass.CreateCenterOfMassAttr(pxr.Gf.Vec3f(0, 0, 0.1))
        mass.CreateDiagonalInertiaAttr(pxr.Gf.Vec3f(0.009208333333, 0.014166666667, 0.017708333333))
        shape = pxr.UsdGeom.Cube.Define(stage, f"/apartment/{name}/shape")
        shape.CreateSizeAttr(1)
        shape.AddTranslateOp().Set(pxr.Gf.Vec3d(0, 0, 0.1))
        shape.AddScaleOp().Set(pxr.Gf.Vec3f(0.4, 0.3, 0.2))
        rim = pxr.UsdGeom.Mesh.Define(stage, f"/apartment/{name}/rim/collision_04")
        rim.CreatePointsAttr(
            [pxr.Gf.Vec3f(*xyz) for xyz in product((-0.2, 0.2), (0.135, 0.15), (0.188, 0.2))]
        )
        foot = pxr.UsdGeom.Mesh.Define(stage, f"/apartment/{name}/foot/collision_04")
        foot.CreatePointsAttr(
            [pxr.Gf.Vec3f(*xyz) for xyz in product((-0.182, 0.182), (0.126, 0.132), (0, 0.012))]
        )
    fixture = pxr.UsdGeom.Cube.Define(stage, "/apartment/table")
    fixture.CreateSizeAttr(1)
    return UsdModel.from_layer(stage.GetRootLayer().ExportToString())


def test_bounds_use_collision_dimensions_and_reject_offset_cylinders() -> None:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    root = pxr.UsdGeom.Xform.Define(stage, "/apartment").GetPrim()
    stage.SetDefaultPrim(root)
    body = pxr.UsdGeom.Xform.Define(stage, "/apartment/tin_1")
    body.AddTranslateOp().Set(pxr.Gf.Vec3d(-1.39, 0.17, 0.778))
    pxr.UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    collision = pxr.UsdGeom.Cylinder.Define(stage, "/apartment/tin_1/collision")
    pxr.UsdPhysics.CollisionAPI.Apply(collision.GetPrim())
    collision.CreateRadiusAttr(0.035)
    collision.CreateHeightAttr(0.11)
    _, sizes = body_bounds(UsdModel.from_layer(stage.GetRootLayer().ExportToString()))
    assert sizes["tin_1"] == pytest.approx((0.07, 0.07, 0.11))
    collision.AddTranslateOp().Set(pxr.Gf.Vec3d(0, 0, 0.01))
    with pytest.raises(ValueError, match="centered"):
        body_bounds(UsdModel.from_layer(stage.GetRootLayer().ExportToString()))


def test_bounds_include_authored_offsets_and_require_a_complete_mirror(scene: UsdModel) -> None:
    radii, cylinders = body_bounds(scaled_totes(scene, (0.75, 2 / 3, 0.75)))
    assert cylinders == {}
    # Origin is on the bottom, not in the middle of the tote.
    assert radii["tote_sand"] == pytest.approx(np.linalg.norm([0.15, 0.1, 0.15]))
    world = DeviceState()
    assert neighbors(world, radii, "tote_sand") is None
    for i, name in enumerate(radii):
        if name != "tote_sand":
            world.ids[name] = i
            world.entities[i] = Entity(name, pose=np.array([i, 0, 0, 0, 0, 0, 1]))
    other = neighbors(world, radii, "tote_sand")
    assert other is not None
    assert {body.name for body in other} == radii.keys() - {"tote_sand"}
    assert other[0].position == (world.ids[other[0].name], 0, 0)
    assert neighbors(world, {"tote_sand": 0.2}, "tote_sand") == ()


def test_scaled_totes_keep_mass_properties_and_stack_spacing_consistent(scene: UsdModel) -> None:
    pxr = load_pxr()
    original = scene.usd
    result = scaled_totes(scene, (0.75, 2 / 3, 0.75))
    stage = open_stage(result.usd)
    cache = pxr.UsdGeom.BBoxCache(pxr.Usd.TimeCode.Default(), [pxr.UsdGeom.Tokens.default_])
    body = stage.GetPrimAtPath("/apartment/tote_sand")
    np.testing.assert_allclose(
        cache.ComputeWorldBound(body).ComputeAlignedRange().GetSize(), [0.3, 0.2, 0.15], atol=1e-7
    )
    mass = pxr.UsdPhysics.MassAPI(body)
    assert mass.GetMassAttr().Get() == pytest.approx(0.85)
    np.testing.assert_allclose(mass.GetCenterOfMassAttr().Get(), [0, 0, 0.075], atol=1e-8)
    np.testing.assert_allclose(
        mass.GetDiagonalInertiaAttr().Get(), [0.004427083333, 0.00796875, 0.009208333333], atol=1e-9
    )
    upper = stage.GetPrimAtPath("/apartment/tote_stack_upper")
    assert upper.GetAttribute("xformOp:translate").Get()[2] == pytest.approx(0.147)
    table = stage.GetPrimAtPath("/apartment/table")
    np.testing.assert_allclose(
        cache.ComputeWorldBound(table).ComputeAlignedRange().GetSize(), [1, 1, 1]
    )
    for part, expected in (("rim", [0.3, 0.015, 0.009]), ("foot", [0.264, 0.006, 0.009])):
        profile = stage.GetPrimAtPath(f"/apartment/tote_sand/{part}/collision_04")
        np.testing.assert_allclose(
            cache.ComputeWorldBound(profile).ComputeAlignedRange().GetSize(), expected, atol=1e-7
        )
    assert scene.usd == original
    assert scaled_totes(scene, (1, 1, 1)).usd == original
    assert scaled_totes(result, (0.75, 2 / 3, 0.75)).usd == result.usd
    with pytest.raises(ValueError, match="original unscaled scene"):
        scaled_totes(result, (0.6, 0.6, 0.6))


@pytest.mark.parametrize("scale", [(0, 1, 1), (1, 1, 2), (float("nan"), 1, 1)])
def test_invalid_scale_is_rejected_before_scene_edit(
    scene: UsdModel, scale: tuple[float, float, float]
) -> None:
    with pytest.raises(ValidationError):
        KitchenLivingConfig(usd=scene, tote_scale=scale)


def test_far_edge_spawn_faces_the_opposite_direction_without_editing_the_source(
    scene: UsdModel,
) -> None:
    pxr = load_pxr()
    original = scene.usd
    for name, x, direction in (("tote_approach", 0.12, -1), ("sage_approach", -2.53, 1)):
        result = KitchenLivingConfig.model_validate(
            {"usd": scene, "main_spawn": name, "tote_scale": (0.75, 2 / 3, 0.75)}
        )
        stage = open_stage(result.usd.usd)
        spawn = pxr.UsdGeom.Xformable(stage.GetPrimAtPath("/apartment/spawns/main"))
        pose = spawn.GetLocalTransformation()
        np.testing.assert_allclose(pose.ExtractTranslation(), [x, 0.08, 0], atol=1e-10)
        np.testing.assert_allclose(
            pose.TransformDir(pxr.Gf.Vec3d(1, 0, 0)), [direction, 0, 0], atol=1e-10
        )
    assert scene.usd == original


def test_tin_spawn_faces_the_middle_of_the_long_edge(scene: UsdModel) -> None:
    pxr = load_pxr()
    result = KitchenLivingConfig(usd=scene, main_spawn="tin_approach")
    stage = open_stage(result.usd.usd)
    pose = pxr.UsdGeom.Xformable(
        stage.GetPrimAtPath("/apartment/spawns/main")
    ).GetLocalTransformation()
    np.testing.assert_allclose(pose.ExtractTranslation(), [-1.30, 0.72, 0], atol=1e-10)
    np.testing.assert_allclose(pose.TransformDir(pxr.Gf.Vec3d(1, 0, 0)), [0, -1, 0], atol=1e-10)


def test_emit_one_complete_frame_even_with_latest_delivery(scene: UsdModel) -> None:
    kitchen = KitchenLiving(usd=scene, main_spawn="tote_approach")
    received: list[KitchenFrame] = []
    try:
        kitchen.set_transport("object_contacts", LocalTransport())
        kitchen.object_contacts.subscribe(received.append)
        world = DeviceState()
        kitchen._radii, _ = body_bounds(scene)
        for i, name in enumerate(kitchen._radii):
            world.ids[name] = i
            world.entities[i] = Entity(name, pose=np.array([i, 0, 0, 0, 0, 0, 1]))
        kitchen._sizes = {name: (0.4, 0.3, 0.2) for name in ("tote_sand", "tote_sage")}
        for name in kitchen._sizes:
            snap = ContactSnapshot(
                ts=4.2,
                entity=name,
                backend="mujoco",
                pose=(0, 0, 0.72, 0, 0, 0, 1),
                velocity=(0, 0, 0, 0, 0, 0),
                contacts=(),
            )
            world.received.append((world.ids[name], CONTACT_STATE, snap.model_dump()))
            kitchen._publish_objects(world)
        assert len(received) == 1
        assert {obj.snapshot.entity for obj in received[0].objects} == set(kitchen._sizes)
        assert received[0].ts == 4.2
    finally:
        kitchen.stop()


def test_surveyed_box_reuses_static_collision_with_matching_visual(scene: UsdModel) -> None:
    pxr = load_pxr()
    stage = open_stage(scene.usd)
    pxr.UsdGeom.Scope.Define(stage, "/apartment/Materials")
    table = "Furniture/SortingTable/"
    for name in ("Architecture/floor", table + "top", *(table + f"leg_{i}" for i in range(4))):
        path = "/apartment/" + name
        pxr.UsdGeom.Xform.Define(stage, path).AddTranslateOp()
        shape = pxr.UsdGeom.Cube.Define(stage, path + "/collision")
        shape.CreateSizeAttr(1)
        shape.AddScaleOp()
        pxr.UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
    layout = TableFixture.model_validate(
        {
            "video_sha256": "0" * 64,
            "survey_sha256": "a" * 64,
            "table_m": [2, 0.94, 0.72],
            "rim_envelope_m": [0.30, 0.20, 0.15],
            "pickup_m": [0.71, 0.13],
            "yaw_rad": 0,
            "clear_interval_m": [-0.15, 0.04],
            "review": "Mug and handle marked in three views",
            "scale_sensitivity": 0.01,
            "landmark_sensitivity_m": 0.002,
            "fit_error_m": 0.003,
            "obstacles": [
                {
                    "landmark": "coffee-mug",
                    "offset_m": [-0.317, -0.363],
                    "size_m": [0.19, 0.12, 0.12],
                }
            ],
        }
    )
    base = UsdModel.from_layer(stage.GetRootLayer().ExportToString())
    result = measured_table(base, layout)
    assert measured_table(result, layout) is result
    assert "obstacle_0" not in measured_table(base, layout.model_copy(update={"obstacles": ()})).usd
    with pytest.raises(ValueError, match="original room"):
        measured_table(result, layout.model_copy(update={"obstacles": ()}))
    inspect = open_stage(result.usd)
    prim = inspect.GetPrimAtPath("/apartment/Furniture/SortingTable/obstacle_0_coffee_mug")
    assert prim.GetChild("collision").HasAPI(pxr.UsdPhysics.CollisionAPI)
    assert not prim.GetChild("visual").HasAPI(pxr.UsdPhysics.CollisionAPI)
    np.testing.assert_allclose(prim.GetAttribute("xformOp:translate").Get(), [-0.787, -0.283, 0.78])
    for key in ("collision", "visual"):
        np.testing.assert_allclose(
            prim.GetChild(key).GetAttribute("xformOp:scale").Get(), [0.19, 0.12, 0.12]
        )


def test_portable_station_fits_the_measured_load_and_keeps_the_rim(tmp_path: Path) -> None:
    size = (0.31, 0.21, 0.16)
    stock = TableFixture.model_validate_json(REHEARSAL.read_bytes())
    layout = TableFixture.model_validate(
        {**stock.model_dump(), "rim_envelope_m": size, "tote_m": size}
    )
    path = tmp_path / "layout.json"
    path.write_text(layout.model_dump_json())
    config = KitchenLivingConfig(main_spawn="tote_approach", table_fixture=path, load_markers="kit")
    np.testing.assert_allclose(np.array(config.tote_scale) * [0.4, 0.3, 0.2], size)
    assert isinstance(config.load_markers, tuple)
    assert [tag.offset_m[2] for tag in config.load_markers] == pytest.approx([0.165, 0.165])
    pxr = load_pxr()
    stage = open_stage(config.usd.usd, root=config.usd.asset_root)
    tote = stage.GetPrimAtPath("/apartment/tote_sand")
    cache = pxr.UsdGeom.XformCache()
    # Check actual contact points in the load frame independently of metadata.
    points = []
    widths = []
    for prim in pxr.Usd.PrimRange(tote.GetChild("rim")):
        if not prim.HasAPI(pxr.UsdPhysics.CollisionAPI):
            continue
        local = np.asarray(cache.ComputeRelativeTransform(prim, tote)[0])
        mesh = np.asarray(prim.GetAttribute("points").Get())
        xyz = (np.column_stack((mesh, np.ones(len(mesh)))) @ local)[:, :3]
        points.extend(xyz)
        if np.ptp(xyz[:, 0]) > 0.2:
            widths.append(np.ptp(xyz[:, 1]))
    np.testing.assert_allclose(np.ptp(points, axis=0)[:2], size[:2], atol=1e-6)
    assert np.max(np.array(points)[:, 2]) == pytest.approx(size[2])
    assert widths == pytest.approx([0.015, 0.015], abs=1e-6)
    with pytest.raises(ValueError, match="conflicts"):
        KitchenLivingConfig(
            main_spawn="tote_approach", table_fixture=path, tote_scale=(0.75, 2 / 3, 0.75)
        )


def test_portable_survey_needs_no_apartment_archive_and_preserves_sim2_materials(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(room, "SCENE", tmp_path / "not-installed.usda")
    model = UsdModel.from_file(room.STATION)
    assert not usd_skeleton_problems(model)
    assert "@" not in model.usd.replace("@station_geometry.usdc@", "")
    cfg = KitchenLivingConfig(
        main_spawn="tote_approach", table_fixture=REHEARSAL, tote_scale=(0.75, 2 / 3, 0.75)
    )
    assert cfg.layout and cfg.layout.delivery
    stage = open_stage(cfg.usd.usd, root=cfg.usd.asset_root)
    pxr = load_pxr()
    body = stage.GetPrimAtPath("/apartment/tote_sand")
    assert set(body_bounds(cfg.usd)[0]) == {"tote_sand"}
    assert body.GetAttribute("physics:mass").Get() == pytest.approx(0.85)
    contacts = [p for p in pxr.Usd.PrimRange(body) if p.HasAPI(pxr.UsdPhysics.CollisionAPI)]
    assert len(contacts) == 87
    for contact in contacts:
        # MuJoCo reads these from the skeleton before resolving the geometry layer.
        spec = stage.GetRootLayer().GetPrimAtPath(contact.GetPath())
        assert spec
        (material,) = spec.relationships["material:binding:physics"].targetPathList.explicitItems
        coefficient = stage.GetPrimAtPath(material).GetAttribute("physics:dynamicFriction").Get()
        assert coefficient == pytest.approx(0.38)
    for name, surface in (
        ("SortingTable", cfg.layout.surface),
        ("Delivery", cfg.layout.delivery.surface),
    ):
        top = stage.GetPrimAtPath(f"/apartment/Furniture/{name}/top")
        center = top.GetAttribute("xformOp:translate").Get()
        scale = top.GetChild("collision").GetAttribute("xformOp:scale").Get()
        assert center[2] + scale[2] / 2 == pytest.approx(surface.height)
        assert tuple(scale)[:2] == pytest.approx(
            (surface.x[1] - surface.x[0], surface.y[1] - surface.y[0])
        )


def test_survey_walls_share_pose_with_collision_and_reject_mixed_sites() -> None:
    wall = Box(center=(1.5, 2.0, 1.0), half=(1.0, 0.05, 1.0), kind="wall", yaw=0.4)
    config = KitchenLivingConfig(
        main_spawn="tote_approach", table_fixture=REHEARSAL, static_boxes=(wall,)
    )
    stage = open_stage(config.usd.usd, root=config.usd.asset_root)
    prim = stage.GetPrimAtPath("/apartment/Architecture/wall_0")
    assert prim.GetAttribute("xformOp:rotateZ").Get() == pytest.approx(np.rad2deg(0.4))
    for child in ("collision", "visual"):
        np.testing.assert_allclose(
            prim.GetChild(child).GetAttribute("xformOp:scale").Get(), [2.0, 0.1, 2.0]
        )
    assert prim.GetChild("collision").HasAPI(load_pxr().UsdPhysics.CollisionAPI)
    with pytest.raises(ValueError, match="Cannot mix"):
        KitchenLivingConfig(
            main_spawn="tote_approach",
            table_fixture=REHEARSAL,
            retain_room=True,
            static_boxes=(wall,),
        )
