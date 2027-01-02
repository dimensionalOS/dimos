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


from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from multiprocessing.connection import Connection
from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray
import pytest

pytest.importorskip("av")
pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from dimos.real2sim.scenes import photometry
from dimos.real2sim.scenes.filament_camera import _load_lights
from dimos.real2sim.scenes.photometry import (
    DiffusePair,
    LightPlan,
    _expose,
    _power_step,
    difference,
    fit_lighting,
    photo_camera,
    rectify,
    solve_powers,
)
from dimos.real2sim.scenes.response import fit_response
from dimos.real2sim.scenes.usd_scene import build_scene, reviewed_usd, scene_revision, scene_usd
from dimos.real2sim.survey.appearance import display_rgb, linear_rgb
from dimos.real2sim.survey.calibration import PhotoSet
from dimos.real2sim.survey.landmarks import CameraView
from dimos.real2sim.survey.video import Clip, VideoFrame, sha256
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import open_stage


def test_camera_check_rejects_reuse_of_fit_image() -> None:
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(8, 4, 4, 0),
        width=8,
        height=8,
    )
    with pytest.raises(ValueError, match="exactly once"):
        PhotoSet(clip_sha256="a" * 64, views={"a": lens}, fit=("a",), check=("a",))


def test_unmodeled_background_is_scored_and_lens_border_is_excluded() -> None:
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(8, 4, 4, 0.2),
        width=8,
        height=8,
    )
    bgr = np.zeros((8, 8, 3), np.uint8)
    bgr[:, :, 2] = 120
    photo, valid = rectify(bgr, lens)
    assert not valid[0, 0] and valid[4, 4]
    assert photo[4, 4].tolist() == [120, 0, 0]
    render = np.zeros_like(photo)
    render[~valid] = 255
    errors = difference(photo, render, np.zeros((8, 8), np.float32), valid)
    assert errors["no_return_fraction"] == 1
    assert errors["rgb_mae"] == 40
    assert errors["signed_bias"] == -40


def test_reviewed_scene_moves_geometry_and_rejects_replaced_texture(tmp_path: Path) -> None:
    tex = tmp_path / "wall.png"
    tex.write_bytes(b"first")
    path = tmp_path / "scene.usda"
    path.write_text("""#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "world"
{
    def Mesh "wall"
    {
        int[] faceVertexCounts = [3]
        int[] faceVertexIndices = [0,1,2]
        point3f[] points = [(0,0,0),(1,0,0),(0,1,0)]
        texCoord2f[] primvars:st = [(0,0),(1,0),(0,1)]
    }
    def Shader "surface"
    {
        asset inputs:file = @wall.png@
    }
}
""")
    revision = scene_revision(scene_usd(path).with_hashes())
    runtime = reviewed_usd(path, revision)
    assert "faceVertexCounts" not in runtime.usd
    assert "sha256:" in runtime.usd
    tex.write_bytes(b"second")
    with pytest.raises(ValueError, match="asset changed"):
        reviewed_usd(path, revision)


def test_exposure_preserves_unedited_lights_and_default_shadows_in_a_sublayer(
    tmp_path: Path,
) -> None:
    lights = tmp_path / "lights.usda"
    lights.write_text("""#usda 1.0
def Xform "world" {
    def SphereLight "bulb" {}
    def DistantLight "sun" (prepend apiSchemas = ["ShadowAPI"]) {
        bool inputs:shadow:enable = false
    }
}
""")
    source = UsdModel.from_layer(
        """#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z"; subLayers = [@lights.usda@])
""",
        tmp_path / "source.usda",
    )
    plan = LightPlan(images=("a", "b"), groups={"fill": ("/world/sun",)}, max_change_stops=2)
    selected = _expose(source, plan, [1.0])
    spec = build_scene(selected, kinematic=True)
    exposures, shadows = _load_lights(spec, selected)
    assert exposures == {"/world/bulb": 0.0, "/world/sun": 1.0}
    assert shadows
    assert spec.light("/world/bulb").castshadow
    assert not spec.light("/world/sun").castshadow


def test_separate_light_groups_cannot_edit_the_same_prim() -> None:
    with pytest.raises(ValueError, match="disjoint"):
        LightPlan(
            images=("a", "b"),
            groups={"glass": ("/world/L",), "overhead": ("/world/L",)},
            probe_stops=1,
            max_change_stops=2,
        )


def test_joint_light_solve_can_dim_one_group_and_brighten_a_second_with_a_glare_outlier() -> None:
    rng = np.random.default_rng(92)
    bases = rng.uniform(0.02, 0.25, size=(2, 1200, 3))
    fixed = np.full((1200, 3), 0.1)
    source = fixed + 0.5 * bases[0] + 2 * bases[1]
    source[86] = 1
    stops, report = solve_powers(fixed, bases, source, 2)
    assert stops == pytest.approx([-1, 1], abs=0.003)
    assert report["rank"] == 2
    _, ambiguous = solve_powers(fixed, np.stack([bases[0], bases[0]]), source, 2)
    assert ambiguous["rank"] == 1


@dataclass
class _WallCamera:
    """Two uniform patches per view. Direct sunlight reaches only the last two views."""

    power: float
    paths = ("/world/wall",)

    def __call__(self, view: CameraView) -> tuple[NDArray[np.uint8], NDArray[np.float32]]:
        i = int(view.center[0])
        lit, shade, direct = (
            (0.1, 0.02, 0),
            (0.32, 0.08, 0),
            (0.06, 0.04, 0.12),
            (0.08, 0.07, 0.17),
        )[i]
        levels = display_rgb(np.array([lit + self.power * direct, shade]))
        return _patches(*np.rint(255 * levels)), np.ones((8, 16), dtype=np.float32)

    def geom_ids(self, view: CameraView) -> NDArray[np.int32]:
        return np.zeros((view.height, view.width), dtype=np.int32)


def _patches(lit: float, shade: float) -> NDArray[np.uint8]:
    row = np.repeat(np.array([lit, shade], dtype=np.uint8), 8)
    return np.broadcast_to(row[:, None], (8, 16, 3)).copy()


@contextmanager
def _wall_camera(scene: UsdModel, _lens: CameraView) -> Iterator[_WallCamera]:
    stage = open_stage(scene.usd)
    sun = stage.GetPrimAtPath("/world/sun")
    intensity = sun.GetAttribute("inputs:intensity").Get()
    yield _WallCamera(intensity * 2 ** sun.GetAttribute("inputs:exposure").Get())


def _wall_capture(folder: Path, recorded: NDArray[np.uint8]) -> PhotoSet:
    images = folder / "images"
    images.mkdir(exist_ok=True)
    frames = []
    views = {}
    for i, lit_shade in enumerate(recorded):
        image = images / f"frame_{i}.jpg"
        assert cv2.imwrite(str(image), _patches(*lit_shade), [cv2.IMWRITE_JPEG_QUALITY, 100])
        frames.append(
            VideoFrame(
                image=image.name, sha256=sha256(image), frame_index=i, timestamp_s=i, sharpness=1
            )
        )
        views[image.name] = CameraView(
            width=16,
            height=8,
            center=(i, 0, 0),
            camera_from_world=np.eye(3).tolist(),
            intrinsics=(8, 8, 4, 0),
        )
    clip = Clip(
        sha256="a" * 64, frames=tuple(frames), width=16, height=8, rotation_deg=0, requested_hz=1
    )
    (folder / "clip.json").write_text(clip.model_dump_json())
    photos = PhotoSet(
        clip_sha256=sha256(folder / "clip.json"), views=views, fit=tuple(views), check=()
    )
    (folder / "photos.json").write_text(photos.model_dump_json())
    return photos


def test_diffuse_fit_freezes_camera_and_withholds_fourth_view(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(photometry, "photo_camera", _wall_camera)
    scene = tmp_path / "source.usda"
    scene.write_text("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "wall" {}
    def DistantLight "sun" {
        float inputs:intensity = 1
    }
}
""")
    # One stop brighter in the first view. The sun is twice the authored power.
    recorded = np.array([[124, 56], [153, 80], [149, 56], [173, 75]], dtype=np.uint8)
    photos = _wall_capture(tmp_path, recorded)
    pairs = tuple(
        DiffusePair(image=name, prim="/world/wall", lit=(0, 0, 8, 8), shaded=(8, 0, 16, 8))
        for name in photos.fit
    )
    offsets = (1.0, 0.0, 0.0, 0.0)
    plan = LightPlan(
        images=photos.fit,
        groups={"sun": ("/world/sun",)},
        max_change_stops=2,
        diffuse_pairs=pairs,
        exposure_offsets=dict(zip(photos.fit, offsets, strict=True)),
    )
    path = tmp_path / "plan.json"
    path.write_text(plan.model_dump_json())
    calibration = tmp_path / "photos.json"
    result = tmp_path / "result.usda"
    report = fit_lighting(tmp_path, calibration, scene, path, result)

    # The camera is calibrated on the unedited USD, before the sun gets brighter.
    original = np.array([[89, 39], [153, 80], [118, 56]])
    expected = fit_response(
        linear_rgb(np.repeat(original[..., None], 3, axis=2) / 255),
        np.repeat(recorded[:3, :, None], 3, axis=2) / 255,
        np.array(offsets[:3])[:, None, None],
    )
    assert report["camera_response"] == expected.model_dump(mode="json")
    assert report["check_images"] == [photos.fit[3]]
    baseline, best = report["trials"][0], report["selected"]
    stage = open_stage(result.read_text())
    # At one stop, 0.05 stops spans two 8-bit levels in the lit patch of view three.
    assert stage.GetPrimAtPath("/world/sun").GetAttribute("inputs:exposure").Get() == pytest.approx(
        1, abs=0.05
    )
    assert best["fit_pair_mae"] < baseline["fit_pair_mae"]
    assert best["check_pair_mae"] < baseline["check_pair_mae"]
    assert baseline["reflectance_gains"][2][0][0] > 1.6
    np.testing.assert_allclose(best["reflectance_gains"][2], 1, atol=0.03)
    assert best["per_image_mae"][photos.fit[0]] == 26

    # A revision under the fitted lights must keep the original camera.
    frozen = plan.model_copy(update={"camera_response": expected})
    path.write_text(frozen.model_dump_json())
    replay = fit_lighting(tmp_path, calibration, result, path, tmp_path / "replay.usda")
    assert replay["camera_response"] == report["camera_response"]
    assert replay["trials"][0]["fit_pair_mae"] == best["fit_pair_mae"]

    # Reverse just the check view's preference. Only its measurements may change.
    path.write_text(plan.model_dump_json())
    recorded[3, 0] = 80
    _wall_capture(tmp_path, recorded)
    changed = fit_lighting(tmp_path, calibration, scene, path, tmp_path / "changed.usda")
    assert changed["camera_response"] == report["camera_response"]
    assert changed["solver"] == report["solver"]
    assert changed["scene_revision"] == report["scene_revision"]
    assert changed["selected"]["check_pair_mae"] > best["check_pair_mae"]
    assert changed["selected"]["rgb_mae"] > changed["trials"][0]["rgb_mae"]


def test_diffuse_pair_requires_separate_visible_patches() -> None:
    pair = DiffusePair(image="a", prim="/wall", lit=(0, 0, 2, 1), shaded=(2, 0, 4, 1))
    with pytest.raises(ValueError, match="visible"):
        pair.validate_regions(np.array([[True, False, True, True]]))
    with pytest.raises(ValueError, match="overlap"):
        pair.model_copy(update={"shaded": (1, 0, 3, 1)}).validate_regions(
            np.ones((1, 4), dtype=bool)
        )
    with pytest.raises(ValueError, match="planned images"):
        LightPlan(
            images=("a", "b"), groups={"sun": ("/sun",)}, max_change_stops=2, diffuse_pairs=(pair,)
        )


@pytest.mark.self_hosted
def test_offline_photos_and_surface_ids_wait_for_slow_renderer(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    view = CameraView(
        width=64,
        height=64,
        intrinsics=(50, 32, 32, 0),
        center=(0, 0, 2),
        camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
    )
    scene = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "block" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = 1
    }
}""")
    # Emulate a software renderer whose first frame takes longer than a live frame.
    poll = Connection.poll

    def slow_reply(pipe: Connection, timeout: float | None = 0.0) -> bool:
        return timeout is None and poll(pipe, timeout)

    with photo_camera(scene, view) as render:
        monkeypatch.setattr(Connection, "poll", slow_reply)
        rgb, depth = render(view)
        paths = np.asarray(render.paths)[render.geom_ids(view)]

    assert rgb.shape == (64, 64, 3)
    assert depth[32, 32] == pytest.approx(1.5, abs=1e-4)
    assert paths[32, 32] == "/world/block"


@pytest.mark.self_hosted
def test_real_camera_attributes_visible_surfaces_and_casts_requested_contact_shadow() -> None:
    view = CameraView(
        width=256,
        height=192,
        intrinsics=(227.5, 128, 96, 0),
        center=(0, 0, 2),
        camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
    )
    text = """#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "floor" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = 1
        double3 xformOp:scale = (4, 4, .03)
        uniform token[] xformOpOrder = ["xformOp:scale"]
        color3f[] primvars:displayColor = [(.5, .5, .5)]
    }
    def Cube "block" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = .44
        double3 xformOp:translate = (.06, .1, .235)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def DistantLight "sun" (prepend apiSchemas = ["ShadowAPI"]) {
        float inputs:intensity = .95
        bool inputs:shadow:enable = SHADOW
        float3 xformOp:rotateXYZ = (30,35,0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }
}"""
    with photo_camera(UsdModel.from_layer(text.replace("SHADOW", "0")), view) as render:
        plain, plain_depth = render(view)
    with photo_camera(UsdModel.from_layer(text.replace("SHADOW", "1")), view) as render:
        shadow, depth = render(view)
        roots = np.asarray(render.paths)[render.geom_ids(view)]
    assert roots[0, 0] == "/world/floor"
    assert roots[96, 128] == "/world/block"
    np.testing.assert_array_equal(depth, plain_depth)
    np.testing.assert_allclose(depth[roots == "/world/block"], 1.545, atol=1e-4)
    dimming = (plain.astype(float) - shadow).mean(axis=2)
    assert np.count_nonzero((roots == "/world/floor") & (dimming > 20)) > 100


def test_render_correction_can_dim_a_light_at_the_upper_bound() -> None:
    start = np.array([4.0, 3.3, 0.6])
    derivative = np.eye(3).reshape((3, 1, 3)) / 10
    current = np.full((1, 3), 0.8)
    target = np.array([[0.7, 0.74, 0.83]])
    adjusted = _power_step(current, target, derivative, start, 4)
    np.testing.assert_allclose(adjusted, [3, 2.7, 0.9], atol=1e-5)
