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

from math import pi
from pathlib import Path

import cv2
import mujoco
import numpy as np
import pytest

pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from pxr import Gf, UsdPhysics

from dimos.real2sim.scenes import author
from dimos.real2sim.scenes.package import pack_scene
from dimos.real2sim.scenes.passage import Passage, probe
from dimos.real2sim.scenes.photometry import photo_camera
from dimos.real2sim.scenes.usd_scene import build_scene, compile_scene, scene_usd
from dimos.real2sim.survey.landmarks import CameraView
from dimos.utils.usd_utils.frames import usd_frame_names
from dimos.utils.usd_utils.pxr import Stage


def test_packaged_container_accepts_a_centered_part_and_blocks_an_offset_one(
    tmp_path: Path,
) -> None:
    stage = author.new_stage()
    color = (0.3, 0.4, 0.5)
    author.support(stage, "/world/deck", (0, 0, 0.7), (1, 0.5), 0.03, color)
    bin_prim = author.open_container(
        stage, "/world/bin", (0, 0, 0.7), (0.2, 0.15, 0.1), (0.18, 0.13), 0.01, color, yaw=pi / 2
    )
    author.bind_friction(bin_prim, "/world/polymer", 0.35)
    part = author.round_profile(
        stage, "/world/item", (0, 0, 0.9), [(0, 0.018), (0.03, 0.018), (0.05, 0.025)], color
    )
    author.body(part, 0.1, 0.023, (0.00004, 0.00004, 0.00003))
    author.bind_solid_finishes(stage, {"paint": (color, 0.5, 0.1)})
    path = tmp_path / "cell.usda"
    stage.GetRootLayer().Export(str(path))
    package = tmp_path / "cell.usdz"

    receipt = pack_scene(path, package)
    scene = scene_usd(package)
    passage = Passage(
        subject="/world/item",
        support="/world/bin/base_contact",
        waypoints=((0, 0, 0.9), (0, 0, 0.72)),
    )
    release = probe(scene, passage)
    # At -45 mm the cylindrical foot clears the side but the flared rim hits it.
    blocked = probe(
        scene, passage.model_copy(update={"waypoints": ((-0.045, 0, 0.9), (-0.045, 0, 0.72))})
    )

    assert release.status == "passed"
    assert release.support_contacts == ("/world/bin/base_contact",)
    assert release.mass_kg == pytest.approx(0.1)
    assert receipt["sliding_friction"]["/world/bin/base_contact"] == pytest.approx(0.35)
    assert blocked.reason == "blocked path"
    assert blocked.pair == ("/world/item/contact_1", "/world/bin/y_plus_contact")


def test_sensor_import_omits_mount_volumes_and_independent_contacts(tmp_path: Path) -> None:
    stage = author.new_stage()
    author.spawn(stage, "/world/stand", (0, 0, 0), (1, 1, 2), offset=(0, 0, 1))
    author.support(stage, "/world/shelf", (0, 0, 1), (2, 1), 0.05, (1, 1, 1))
    author.round_profile(
        stage,
        "/world/shaft",
        (0, 0, 1),
        [(0, 0.05), (0.5, 0.04), (1, 0.05)],
        (0, 0, 1),
        contacts=[(0, 0.05), (0.3, 0.05), (0.3, 0.04), (1, 0.04)],
    )
    path = tmp_path / "cell.usda"
    stage.GetRootLayer().Export(str(path))
    scene = scene_usd(path)

    sensor = build_scene(scene, kinematic=True).compile()
    physics = compile_scene(scene)

    assert "world/stand" in usd_frame_names(scene.usd)
    assert {sensor.geom(i).name for i in range(sensor.ngeom)} == {
        "/world/shelf/top",
        "/world/shaft/surface",
    }
    assert physics.geom("/world/shelf/top_contact").pos[2] == pytest.approx(0.975)
    assert physics.geom("/world/shaft/contact_0").size[0] == pytest.approx(0.05)
    assert physics.geom("/world/shaft/contact_2").size[0] == pytest.approx(0.04)


def test_instanced_door_keeps_its_hinge_in_physics_and_moves_independently_on_camera(
    tmp_path: Path,
) -> None:
    asset = author.new_stage()
    base = author.transform(asset, "/world/base", (2, 0, 0), yaw=pi / 2)
    door = author.transform(asset, "/world/base/door", (1, 0, 0))
    for link in (base, door):
        author.body(link, 1, 0, (0.1, 0.1, 0.1))
        author.solid_box(asset, f"{link.GetPath()}/panel", (0, 0, 0), (0.1, 0.1, 1), (0, 1, 0))
    UsdPhysics.ArticulationRootAPI.Apply(base)
    hinge = UsdPhysics.RevoluteJoint.Define(asset, "/world/base/door/hinge")
    hinge.CreateBody0Rel().SetTargets([base.GetPath()])
    hinge.CreateBody1Rel().SetTargets([door.GetPath()])
    hinge.CreateLocalPos0Attr(Gf.Vec3f(1, 0, 0))
    hinge.CreateAxisAttr("Z")
    asset.GetRootLayer().Export(str(tmp_path / "door.usda"))
    source = tmp_path / "room.usda"
    source.write_text("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Xform "cabinet" (instanceable = true; prepend references = @door.usda@) {}
}
""")
    archive = tmp_path / "room.usdz"
    pack_scene(source, archive)
    scene = scene_usd(archive)
    physics = compile_scene(scene)
    sensor = build_scene(scene, kinematic=True).compile()

    parent = "world/cabinet/base"
    child = parent + "/door"
    assert physics.body(child).parentid[0] == physics.body(parent).id
    assert sensor.njnt == 0
    assert sensor.nmocap == 2
    assert {sensor.geom(i).name for i in range(sensor.ngeom)} == {
        f"/{parent}/panel",
        f"/{child}/panel",
    }
    data = mujoco.MjData(sensor)
    mujoco.mj_forward(sensor, data)
    np.testing.assert_allclose(data.body(child).xpos, [2, 1, 0])
    data.mocap_pos[sensor.body(child).mocapid[0]] = (3, 1, 0)
    mujoco.mj_forward(sensor, data)
    np.testing.assert_allclose(data.body(child).xpos, [3, 1, 0])
    np.testing.assert_allclose(data.body(parent).xpos, [2, 0, 0])


def test_palette_allows_material_edits_and_preserves_unrelated_colors(tmp_path: Path) -> None:
    stage = author.new_stage()
    author.box(stage, "/world/panel", (0, 0, 0), (1, 1, 1), (0, 1, 0))
    author.box(stage, "/world/label", (0, 0, 1), (1, 1, 0.1), (1, 0, 0))
    panel = stage.GetPrimAtPath("/world/panel")
    panel.GetAttribute("size").Set(2.0)

    author.bind_solid_finishes(stage, {"green": ((0, 1, 0), 0.3, 0)})
    surface = stage.GetPrimAtPath("/world/Looks/green/surface")
    surface.GetAttribute("inputs:diffuseColor").Set((0.125, 0.25, 0.5))
    layer = tmp_path / "edited.usda"
    stage.GetRootLayer().Export(str(layer))
    spec = build_scene(scene_usd(layer), kinematic=True)

    assert max(p[2] for p in panel.GetAttribute("points").Get()) == 1
    geom = spec.geom("/world/panel")
    assert geom.material == "/world/Looks/green"
    # A non-default geom color overrides the material in MuJoCo.
    np.testing.assert_array_equal(geom.rgba, spec.default.geom.rgba)
    np.testing.assert_array_equal(spec.material(geom.material).rgba, [0.125, 0.25, 0.5, 1])
    np.testing.assert_array_equal(spec.geom("/world/label").rgba, [1, 0, 0, 1])


@pytest.fixture
def panel(tmp_path: Path) -> tuple[Stage, Path]:
    assets = tmp_path / "source"
    assets.mkdir()
    assert cv2.imwrite(str(assets / "oak.png"), np.full((8, 8, 3), 140, np.uint8))
    assert cv2.imwrite(str(assets / "grain.png"), np.full((8, 8, 3), (230, 128, 205), np.uint8))
    assert cv2.imwrite(str(assets / "matte.png"), np.full((8, 8), 185, np.uint8))
    stage = author.new_stage()
    author.painted_face(
        stage,
        "/world/panel",
        (-1, 1, 0),
        (2, 0, 0),
        (0, -2, 0),
        "oak.png",
        roughness_map="matte.png",
    )
    return stage, assets


def test_packaged_surface_maps_keep_linear_channels_and_decode_signed_normals(
    panel: tuple[Stage, Path], tmp_path: Path
) -> None:
    stage, assets = panel
    material = "/world/panel/OakFinish"
    author.surface_maps(stage, material, normal_map="grain.png")
    layer = assets / "panel.usda"
    stage.GetRootLayer().Export(str(layer))
    archive = tmp_path / "panel.usdz"
    pack_scene(layer, archive)
    assets.rename(tmp_path / "moved")

    scene = scene_usd(archive)
    model = compile_scene(scene)
    roles = model.mat_texid[model.geom("/world/panel").matid[0]]
    normal = roles[mujoco.mjtTextureRole.mjTEXROLE_NORMAL]
    rough = roles[mujoco.mjtTextureRole.mjTEXROLE_ROUGHNESS]
    color = roles[mujoco.mjtTextureRole.mjTEXROLE_RGB]
    assert {normal, rough, color} == {0, 1, 2}
    assert model.tex_colorspace[color] == mujoco.mjtColorSpace.mjCOLORSPACE_SRGB
    assert (
        model.tex_colorspace[normal]
        == model.tex_colorspace[rough]
        == mujoco.mjtColorSpace.mjCOLORSPACE_LINEAR
    )
    assert model.tex_data[model.tex_adr[rough]] == 185
    start = model.tex_adr[normal]
    np.testing.assert_array_equal(model.tex_data[start : start + 3], [205, 128, 230])
    texture = stage.GetPrimAtPath(material + "/normal")
    assert tuple(texture.GetAttribute("inputs:scale").Get()) == (2, 2, 2, 1)
    assert tuple(texture.GetAttribute("inputs:bias").Get()) == (-1, -1, -1, 0)


@pytest.mark.self_hosted
def test_normal_map_changes_filament_shading_without_displacing_surface(
    panel: tuple[Stage, Path],
) -> None:
    stage, assets = panel
    author.sphere_light(stage, "/world/lamp", (1.5, 0, 1.5), 0.05, 1, (1, 1, 1), shadows=False)
    view = CameraView(
        width=64,
        height=64,
        intrinsics=(64, 32, 32, 0),
        center=(0, 0, 2),
        camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
    )
    plain = assets / "plain.usda"
    stage.GetRootLayer().Export(str(plain))
    with photo_camera(scene_usd(plain), view) as render:
        original, depth = render(view)
    author.surface_maps(stage, "/world/panel/OakFinish", normal_map="grain.png")
    mapped = assets / "mapped.usda"
    stage.GetRootLayer().Export(str(mapped))
    with photo_camera(scene_usd(mapped), view) as render:
        shaded, mapped_depth = render(view)
    np.testing.assert_array_equal(mapped_depth, depth)
    assert depth[32, 32] == pytest.approx(2, abs=1e-4)
    assert np.abs(shaded.astype(float) - original).mean() > 2


@pytest.fixture
def acrylic_panel(tmp_path: Path) -> tuple[Path, Path]:
    stage = author.new_stage()
    author.box(stage, "/world/insert", (0, 0, 0.5), (1, 1, 0.02), (1, 0, 0))
    author.box(stage, "/world/deck", (0, 0, 0), (2, 2, 0.1), (0, 0, 1))
    author.bind_solid_finishes(stage, {"acrylic": ((1, 0, 0), 0.4, 0)})
    plain = tmp_path / "opaque.usda"
    stage.GetRootLayer().Export(str(plain))
    surface = stage.GetPrimAtPath("/world/Looks/acrylic/surface")
    surface.GetAttribute("inputs:opacity").Set(0.25)
    layer = tmp_path / "insert.usda"
    stage.GetRootLayer().Export(str(layer))
    archive = tmp_path / "insert.usdz"
    pack_scene(layer, archive)
    return plain, archive


def test_packaged_opacity_reaches_both_models(acrylic_panel: tuple[Path, Path]) -> None:
    plain, archive = acrylic_panel
    material = "/world/Looks/acrylic"
    assert build_scene(scene_usd(plain)).material(material).rgba[3] == 1
    for kinematic in (False, True):
        spec = build_scene(scene_usd(archive), kinematic=kinematic)
        assert spec.material(material).rgba[3] == 0.25


@pytest.mark.self_hosted
def test_opacity_blends_rgb_and_keeps_surface_depth(acrylic_panel: tuple[Path, Path]) -> None:
    plain, archive = acrylic_panel
    view = CameraView(
        width=64,
        height=64,
        intrinsics=(64, 32, 32, 0),
        center=(0, 0, 2),
        camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
    )
    with photo_camera(scene_usd(plain), view) as render:
        opaque, depth = render(view)
    with photo_camera(scene_usd(archive), view) as render:
        blended, insert_depth = render(view)
    assert blended[32, 32, 2] > opaque[32, 32, 2]
    assert blended[32, 32, 0] < opaque[32, 32, 0]
    np.testing.assert_array_equal(insert_depth, depth)
    assert insert_depth[32, 32] == pytest.approx(1.49, abs=1e-4)
