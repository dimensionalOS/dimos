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


from multiprocessing.connection import Connection
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("av")
pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from dimos.real2sim.scenes.filament_camera import _load_lights
from dimos.real2sim.scenes.photometry import (
    LightPlan,
    _expose,
    _power_step,
    difference,
    photo_camera,
    rectify,
    solve_powers,
)
from dimos.real2sim.scenes.usd_scene import build_scene, reviewed_usd, scene_revision, scene_usd
from dimos.real2sim.survey.calibration import PhotoSet
from dimos.real2sim.survey.landmarks import CameraView
from dimos.robot.assets.model import UsdModel


def test_camera_check_rejects_reuse_of_fit_image():
    lens = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        intrinsics=(8, 4, 4, 0),
        width=8,
        height=8,
    )
    with pytest.raises(ValueError, match="exactly once"):
        PhotoSet(clip_sha256="a" * 64, views={"a": lens}, fit=("a",), check=("a",))


def test_unmodeled_background_is_scored_and_lens_border_is_excluded():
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


def test_reviewed_scene_moves_geometry_and_rejects_replaced_texture(tmp_path):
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


def test_separate_light_groups_cannot_edit_the_same_prim():
    with pytest.raises(ValueError, match="disjoint"):
        LightPlan(
            images=("a", "b"),
            groups={"glass": ("/world/L",), "overhead": ("/world/L",)},
            probe_stops=1,
            max_change_stops=2,
        )


def test_joint_light_solve_can_dim_one_group_and_brighten_a_second_with_a_glare_outlier():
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
def test_real_camera_attributes_visible_surfaces_and_casts_requested_contact_shadow():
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
