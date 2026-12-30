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

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import os

import mujoco
import numpy as np
import pytest

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import POSITION
from dimos.sim2.description import scene_revision
from dimos.sim2.modules.sim import SimConfig
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.mujoco import (
    MujocoRenderer,
    MujocoRenderSettings,
    normalize_legacy_lights,
)
from dimos.sim2.state import named_world_state
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

# Requires an offscreen OpenGL context on the graphics-capable runner.
pytestmark = pytest.mark.self_hosted
# The physics step the scenes here run at: the simulator's default.
STEP_NS = SimConfig.model_fields["dt_ns"].default
# The default camera, whose image sizes and intrinsics the checks below expect.
DEFAULT_VIEW = CameraConfig("view")
COLOR_SHAPE = (DEFAULT_VIEW.height, DEFAULT_VIEW.width, 3)
DEPTH_SHAPE = (DEFAULT_VIEW.height, DEFAULT_VIEW.width)


def view(frame: str, **fields) -> CameraConfig:
    """A camera stamped ``frame`` (a pusher's optical body), drawn from its USD Camera prim ``view``."""
    return CameraConfig(frame, usd_frame_id=f"{frame}/view", **fields)


@pytest.fixture
def make_renderer(world, mujoco_usd):
    with ExitStack() as cleanup:

        def load(cameras, scene=world):
            renderer = MujocoRenderer()
            cleanup.callback(renderer.close)
            renderer.load(scene, cameras)
            return renderer

        yield load


@pytest.fixture
def renderer(make_renderer):
    return make_renderer(
        (
            view("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"),
            view("world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"),
        )
    )


def test_camera_renders_recorded_body_poses_without_physics_state(
    backend, poses, renderer, motor_commands
):
    sample = poses()
    rgb, depth = renderer.render(
        sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    assert rgb.std() > 5
    assert depth.shape == DEPTH_SHAPE and np.isfinite(depth).all()
    backend.apply_action(motor_commands(), [])
    for _ in range(300):
        backend.step()
    moved = poses()
    after, _ = renderer.render(
        moved, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    # Require visible motion without coupling the check to scene brightness.
    changed_pixels = np.count_nonzero(np.max(np.abs(after.astype(float) - rgb), axis=-1) > 10)
    assert changed_pixels > 0.01 * rgb.shape[0] * rgb.shape[1]
    replay, _ = renderer.render(
        sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    # Filament color grading dithers by a few 8-bit levels between captures, and a few silhouette pixels (2 of 230k on an RTX 5070) flip between surfaces.
    differs = np.max(np.abs(replay.astype(float) - rgb.astype(float)), axis=-1) > 5
    assert np.count_nonzero(differs) <= 1e-4 * differs.size
    replay_depth = renderer.render(
        sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"][1]
    np.testing.assert_array_equal(replay_depth, depth)


def test_a_camera_renders_only_the_images_it_has(poses, make_renderer):
    renderer = make_renderer(
        (
            view(
                "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",
                depth=False,
            ),
            view(
                "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera",
                color=False,
            ),
        )
    )
    images = renderer.render(
        poses(),
        (
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",
            "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera",
        ),
    )
    rgb, no_depth = images["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    assert rgb.shape == COLOR_SHAPE and rgb.std() > 5
    assert no_depth.size == 0
    no_color, depth = images[
        "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"
    ]
    assert no_color.size == 0
    assert depth.shape == DEPTH_SHAPE and np.isfinite(depth).all()
    with pytest.raises(ValueError, match="color, depth or both"):
        CameraConfig("neither", color=False, depth=False)


def test_usd_authored_lights_illuminate_camera_image(poses, world, make_renderer):
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, world.usd, "lights", None))
    light = stage.GetPrimAtPath("/world/light")
    light.GetAttribute("inputs:intensity").Set(0.0)
    dark_scene = UsdModel.from_layer(stage.GetRootLayer().ExportToString())
    cameras = (
        view("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera", depth=False),
    )
    lit, _ = make_renderer(cameras).render(
        poses(), ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    sample = poses()
    sample.model_revision = scene_revision(dark_scene)
    dark, _ = make_renderer(cameras, dark_scene).render(
        sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    assert lit.mean() > dark.mean() + 5


def test_two_views_retain_their_pixels(poses, renderer):
    sample = poses(time_ns=200_000_000)
    images = renderer.render(
        sample,
        (
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",
            "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera",
        ),
    )
    left, right = (
        images["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"][0],
        images["world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"][0],
    )
    # Over 1% of the pixels differ.
    assert np.mean(np.any(left != right, axis=-1)) > 0.01
    saved = left.copy()
    pid = renderer.pid
    right_name = "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"
    subset, depth = renderer.render(sample, (right_name,))[right_name]
    assert pid is not None and renderer.pid == pid
    np.testing.assert_array_equal(left, saved)
    np.testing.assert_array_equal(depth, images[right_name][1])
    # Postprocessing can dither isolated edge pixels even on identical full batches.
    error = np.abs(subset.astype(float) - right)
    assert error.mean() < 1 and np.mean(error.max(axis=2) > 5) < 0.005


def test_different_resolutions_keep_intrinsics_and_share_the_model(poses, make_renderer):
    renderer = make_renderer(
        (
            view(
                "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",
                width=DEFAULT_VIEW.width // 2,
                height=DEFAULT_VIEW.height // 2,
                fx=DEFAULT_VIEW.fx / 2,
                fy=DEFAULT_VIEW.fy / 2,
                cx=DEFAULT_VIEW.cx / 2,
                cy=DEFAULT_VIEW.cy / 2,
            ),
            view("world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"),
        )
    )
    images = renderer.render(
        poses(),
        (
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",
            "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera",
        ),
    )
    assert images["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"][
        0
    ].shape == (DEFAULT_VIEW.height // 2, DEFAULT_VIEW.width // 2, 3)
    assert images["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"][
        1
    ].shape == (DEFAULT_VIEW.height // 2, DEFAULT_VIEW.width // 2)
    assert (
        images["world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"][0].shape
        == COLOR_SHAPE
    )
    assert (
        images["world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"][1].shape
        == DEPTH_SHAPE
    )


def test_any_pinhole_calibration_renders_where_its_camera_info_says(poses, make_renderer):
    # Every surface point an ordinary camera sees is where a skewed, off-center calibration of the same view puts it.
    centered = view("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera")
    skewed = view(
        "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",
        width=300,
        height=200,
        fx=150,
        fy=230,
        cx=170,
        cy=80,
    )
    sample = poses()
    _, reference = make_renderer((centered,)).render(
        sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    _, depth = make_renderer((skewed,)).render(
        sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
    )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
    assert depth.shape == (200, 300)
    v, u = np.mgrid[5:195:7, 5:295:7]
    z = depth[v, u]
    x = (u + 0.5 - skewed.cx) / skewed.fx * z
    y = (v + 0.5 - skewed.cy) / skewed.fy * z
    ur = np.floor(centered.fx * x / z + centered.cx).astype(int)
    vr = np.floor(centered.fy * y / z + centered.cy).astype(int)
    seen = (z > 0) & (ur >= 0) & (ur < centered.width) & (vr >= 0) & (vr < centered.height)
    assert seen.sum() > 200
    error = np.abs(reference[vr[seen], ur[seen]] - z[seen])
    # Object edges land on the neighbouring surface; everything else agrees to a centimetre.
    assert np.mean(error < 0.01) > 0.95
    assert np.unique(np.round(z[seen], 2)).size > 20  # A real scene, not one flat depth.


def test_sensor_thread_can_capture_rgbd_and_close_without_a_main_thread_event_loop(world, poses):
    sample = poses()

    def capture():
        renderer = MujocoRenderer()
        try:
            renderer.load(
                world,
                (view("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"),),
            )
            pid = renderer.pid
            rgb, depth = renderer.render(
                sample, ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
            )["world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"]
        finally:
            renderer.close()
        # close() waited for the render process to exit.
        with pytest.raises(ProcessLookupError):
            os.kill(pid, 0)
        assert rgb.std() > 5
        assert np.count_nonzero(depth > 0) > 100

    with ThreadPoolExecutor(max_workers=1) as executor:
        executor.submit(capture).result()


@pytest.mark.parametrize("distance", [0.25, 2.0, 10.0])
def test_depth_is_optical_axis_metres_and_matches_color_silhouette(mujoco_usd, distance):
    scene = UsdModel.from_layer(f"""#usda 1.0
    (defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
    def Xform "world" {{
        def Xform "camera" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
            bool physics:kinematicEnabled = true
            float physics:mass = 1
            float3 physics:diagonalInertia = (1, 1, 1)
            def Camera "view" {{
                float3 xformOp:rotateXYZ = (180, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
            }}
        }}
        def Cube "target" {{
            double size = 2
            double3 xformOp:translate = (0, 0, {distance + 0.05})
            double3 xformOp:scale = ({distance * 0.25}, {distance * 0.2}, 0.05)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
            color3f[] primvars:displayColor = [(1, 0, 0)]
        }}
    }}
    """)
    backend = MujocoBackend()
    renderer = MujocoRenderer()
    try:
        backend.load(scene, STEP_NS)
        bodies = backend.read_bodies()
        sample = named_world_state(
            WorldState(header=SampleHeader(), model_revision=scene_revision(scene)),
            list(backend.body_ids),
            bodies,
        )
        camera = CameraConfig(
            "world/camera",
            usd_frame_id="world/camera/view",
            width=201,
            height=151,
            fx=150,
            fy=180,
            cx=110,
            cy=65,
        )
        renderer.load(scene, (camera,))
        rgb, depth = renderer.render(sample, ("world/camera",))["world/camera"]
        valid = depth > 0
        assert valid.sum() > 1000
        # A flat surface has constant Z everywhere; Euclidean ray distance would grow toward its edges.
        np.testing.assert_allclose(depth[valid], distance, atol=2e-4)
        assert depth[0, 0] == 0
        r, g, b = np.moveaxis(rgb.astype(float), -1, 0)
        red = (r > g * 2) & (r > b * 2) & (r > 20)
        assert np.count_nonzero(red & valid) / np.count_nonzero(red | valid) > 0.95
        rows, cols = np.where(valid)
        np.testing.assert_allclose(
            [cols.mean() + 0.5, rows.mean() + 0.5], [camera.cx, camera.cy], atol=1
        )
    finally:
        renderer.close()
        backend.close()


def test_a_camera_on_a_usd_camera_prim_looks_down_its_minus_z(mujoco_usd):
    # An unrotated Camera prim, a red cube on its -Z and a blue one on its +Z: USD cameras look down -Z with +Y up.
    scene = UsdModel.from_layer("""#usda 1.0
    (defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
    def Xform "world" {
        def Xform "body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
            bool physics:kinematicEnabled = true
            float physics:mass = 1
            float3 physics:diagonalInertia = (1, 1, 1)
            def Camera "lens" {}
        }
        def Cube "ahead" {
            double size = 1
            double3 xformOp:translate = (0, 0.25, -3)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            color3f[] primvars:displayColor = [(1, 0, 0)]
        }
        def Cube "behind" {
            double size = 1
            double3 xformOp:translate = (0, 0, 3)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            color3f[] primvars:displayColor = [(0, 0, 1)]
        }
    }
    """)
    backend, renderer = MujocoBackend(), MujocoRenderer()
    try:
        backend.load(scene, STEP_NS)
        rows = backend.read_bodies()
        sample = named_world_state(
            WorldState(header=SampleHeader(), model_revision=scene_revision(scene)),
            list(backend.body_ids),
            rows,
        )
        camera = CameraConfig(
            "optical",
            usd_frame_id="world/body/lens",
            width=80,
            height=60,
            cx=40,
            cy=30,
            fx=60,
            fy=60,
        )
        renderer.load(scene, (camera,))
        rgb, depth = renderer.render(sample, ("optical",))["optical"]
        r, g, b = np.moveaxis(rgb.astype(float), -1, 0)
        red = (r > g * 2) & (r > b * 2) & (r > 20)
        blue = (b > r * 2) & (b > g * 2) & (b > 20)
        assert red.sum() > 100 and blue.sum() == 0
        # Depth is along the view: the near face is 2.5 m ahead.
        assert depth[red].min() == pytest.approx(2.5, abs=1e-3)
        # The cube sits on the prim's +Y, so up in the image: above the principal point.
        rows_seen, _ = np.where(red)
        assert rows_seen.mean() < camera.cy
    finally:
        renderer.close()
        backend.close()


def test_cancel_stops_native_render_process_and_allows_reloading(world, poses):
    renderer = MujocoRenderer()
    try:
        renderer.load(
            world,
            (view("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"),),
        )
        renderer.cancel()
        with pytest.raises(RuntimeError, match="closed"):
            renderer.render(
                poses(), ("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera",)
            )
        renderer.close()
        renderer.load(
            world,
            (
                view(
                    "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera",
                    color=False,
                ),
            ),
        )
        _, depth = renderer.render(
            poses(), ("world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera",)
        )["world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"]
        assert np.count_nonzero(depth > 0) > 100
    finally:
        renderer.close()


def test_optical_frame_offset_under_an_articulated_housing_is_preserved(mujoco_usd):
    text = """#usda 1.0
    (defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
    def Xform "world" {
        def Xform "camera" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
            bool physics:kinematicEnabled = true
            float physics:mass = 1
            float3 physics:diagonalInertia = (1, 1, 1)
            def Camera "optics" {
                double3 xformOp:translate = (0, 0, 0.4)
                float3 xformOp:rotateXYZ = (180, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
            }
        }
        def Cube "target" {
            double size = 1
            double3 xformOp:translate = (0, 0, 2.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
    """
    scene = UsdModel.from_layer(text)
    backend, renderer = MujocoBackend(), MujocoRenderer()
    try:
        backend.load(scene, STEP_NS)
        rows = backend.read_bodies()
        sample = named_world_state(
            WorldState(header=SampleHeader(), model_revision=scene_revision(scene)),
            list(backend.body_ids),
            rows,
        )
        config = CameraConfig(
            "optical",
            usd_frame_id="world/camera/optics",
            width=80,
            height=60,
            cx=40,
            cy=30,
            fx=60,
            fy=60,
        )
        renderer.load(scene, (config,))
        original = renderer.render(sample, ("optical",))["optical"][1]
        assert original[30, 40] == pytest.approx(1.6, abs=1e-4)
        # The camera body 0.2 m higher, so 0.2 m nearer the cube above it.
        rows[0, POSITION] += (0.0, 0.0, 0.2)
        sample = named_world_state(
            WorldState(header=SampleHeader(), model_revision=scene_revision(scene)),
            list(backend.body_ids),
            rows,
        )
        moved = renderer.render(sample, ("optical",))["optical"][1]
        assert moved[30, 40] == pytest.approx(1.4, abs=1e-4)
        assert original[30, 40] == pytest.approx(1.6, abs=1e-4)
    finally:
        renderer.close()
        backend.close()


def test_hdr_legacy_light_conversion_preserves_ratios_and_leaves_photometric_lights_unchanged():
    model = mujoco.MjModel.from_xml_string("""<mujoco><worldbody>
<light diffuse="64 32 16"/><light diffuse="8 4 2"/>
</worldbody></mujoco>""")
    assert normalize_legacy_lights(model) == 1 / 64
    np.testing.assert_array_equal(model.light_diffuse, [[1, 0.5, 0.25], [0.125, 0.0625, 0.03125]])
    model.light_intensity[0] = 100
    model.light_diffuse[0] = [64, 32, 16]
    assert normalize_legacy_lights(model) == 1
    np.testing.assert_array_equal(model.light_diffuse[0], [64, 32, 16])


def test_office_ceiling_panels_and_recessed_lights_share_one_renderer(poses, world, make_renderer):
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, world.usd, "office", None))
    for name in ("RectLight", "DiskLight"):
        prim = stage.DefinePrim(f"/world/{name}", name)
        prim.GetAttribute("inputs:intensity").Set(200.0)
    scene = UsdModel.from_layer(stage.GetRootLayer().ExportToString())
    frame = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"
    renderer = make_renderer((view(frame, depth=False),), scene)
    sample = poses()
    sample.model_revision = scene_revision(scene)
    rgb, _ = renderer.render(sample, (frame,))[frame]
    assert rgb.std() > 1.0


_FALLOFF = MujocoRenderSettings().light_falloff


def test_a_dome_image_light_gives_every_other_light_a_photometric_intensity(mujoco_usd):
    from dimos.sim2.sensors.camera.renderers.mujoco_native import _load_lights

    pxr = load_pxr()
    # Loaded after load_pxr(), which registers MuJoCo's USD schemas before any pxr module loads.
    from pxr import UsdLux

    stage = pxr.Usd.Stage.CreateInMemory()
    UsdLux.DomeLight.Define(stage, "/world/sky")
    bulb = UsdLux.SphereLight.Define(stage, "/world/bulb")
    bulb.GetIntensityAttr().Set(4.0)
    bulb.GetRadiusAttr().Set(0.5)
    sun = UsdLux.DistantLight.Define(stage, "/world/sun")
    sun.GetIntensityAttr().Set(10_000.0)
    sun.GetAngleAttr().Set(1.0)
    scene = UsdModel.from_layer(stage.GetRootLayer().ExportToString())
    lit = mujoco.MjSpec()
    _load_lights(lit, scene, falloff=_FALLOFF, dome_lux=30_000.0)
    lights = {light.name: light for light in lit.lights}
    # Lit at the dome's rate (lux / pi per unit radiance): the bulb by its projected area, the sun by its solid angle.
    per_radiance = 30_000.0 / np.pi
    assert lights["/world/bulb"].intensity == pytest.approx(per_radiance * 4.0 * np.pi * 0.25)
    sun_solid_angle = 2 * np.pi * (1 - np.cos(np.radians(0.5)))
    assert lights["/world/sun"].intensity == pytest.approx(
        per_radiance * 10_000.0 * sun_solid_angle
    )
    np.testing.assert_allclose(lights["/world/bulb"].diffuse, [1, 1, 1])
    # with no image light the scene stays classic: every intensity is zero, so Filament's fallback lights it
    classic = mujoco.MjSpec()
    _load_lights(classic, scene, falloff=_FALLOFF, dome_lux=0.0)
    assert all(light.intensity == 0 for light in classic.lights)


def test_a_normalized_or_zero_angle_sun_is_lit_by_its_strength_and_a_dark_dome_adds_no_image_light(
    mujoco_usd,
):
    from dimos.sim2.sensors.camera.renderers.mujoco_native import _load_lights

    pxr = load_pxr()
    # Loaded after load_pxr(), which registers MuJoCo's USD schemas before any pxr module loads.
    from pxr import UsdLux

    stage = pxr.Usd.Stage.CreateInMemory()
    sky = UsdLux.DomeLight.Define(stage, "/world/sky")
    normalized = UsdLux.DistantLight.Define(stage, "/world/normalized")
    normalized.GetIntensityAttr().Set(3.0)
    normalized.GetAngleAttr().Set(1.0)
    normalized.GetNormalizeAttr().Set(True)
    point_sun = UsdLux.DistantLight.Define(stage, "/world/point_sun")
    point_sun.GetIntensityAttr().Set(5.0)
    point_sun.GetAngleAttr().Set(0.0)
    lit = mujoco.MjSpec()
    _load_lights(
        lit,
        UsdModel.from_layer(stage.GetRootLayer().ExportToString()),
        falloff=_FALLOFF,
        dome_lux=30_000.0,
    )
    lights = {light.name: light for light in lit.lights}
    per_radiance = 30_000.0 / np.pi
    assert lights["/world/normalized"].intensity == pytest.approx(per_radiance * 3.0)
    assert lights["/world/point_sun"].intensity == pytest.approx(per_radiance * 5.0)
    sky.GetIntensityAttr().Set(0.0)
    dark = mujoco.MjSpec()
    _load_lights(
        dark,
        UsdModel.from_layer(stage.GetRootLayer().ExportToString()),
        falloff=_FALLOFF,
        dome_lux=30_000.0,
    )
    assert not any(light.type == mujoco.mjtLightType.mjLIGHT_IMAGE for light in dark.lights)
    assert all(light.intensity == 0 for light in dark.lights)


def test_a_cancelled_renderer_launches_no_worker_until_closed(world, mujoco_usd):
    renderer = MujocoRenderer()
    cameras = (view("world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"),)
    try:
        renderer.cancel()
        with pytest.raises(RuntimeError, match="cancelled"):
            renderer.load(world, cameras)
        assert renderer.pid is None
        renderer.close()
        renderer.load(world, cameras)
        assert renderer.pid is not None
    finally:
        renderer.close()


def lit_scene(light: str) -> UsdModel:
    """A camera body and a floor under one authored light."""
    return UsdModel.from_layer(f"""#usda 1.0
    (defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
    def Xform "world" {{
        def Xform "camera" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {{
            bool physics:kinematicEnabled = true
            float physics:mass = 1
            float3 physics:diagonalInertia = (1, 1, 1)
            def Camera "view" {{
            }}
        }}
        def Cube "floor" {{
            double size = 1
        }}
        {light}
    }}
    """)


def test_an_orthographic_usd_camera_is_refused_at_load(make_renderer):
    scene = lit_scene("")
    stage_text = scene.usd.replace(
        'def Camera "view" {', 'def Camera "view" {\n token projection = "orthographic"'
    )
    camera = CameraConfig("optical", usd_frame_id="world/camera/view")
    with pytest.raises(RuntimeError, match="orthographic"):
        make_renderer((camera,), UsdModel.from_layer(stage_text))


def test_lights_a_render_cannot_use_never_stop_it(make_renderer):
    # MuJoCo has no cylinder light: a hidden one and a depth-only camera's scene both still load.
    hidden = lit_scene('def CylinderLight "tube" {\n token visibility = "invisible"\n }')
    make_renderer((CameraConfig("optical", usd_frame_id="world/camera/view"),), hidden)
    shown = lit_scene('def CylinderLight "tube" {}')
    depth_only = CameraConfig("optical", usd_frame_id="world/camera/view", color=False)
    make_renderer((depth_only,), shown)
    with pytest.raises(RuntimeError, match="CylinderLight"):
        make_renderer((CameraConfig("optical", usd_frame_id="world/camera/view"),), shown)


def test_a_scene_with_its_own_dark_light_gets_no_camera_headlight(mujoco_usd):
    def floor_from_above(light):
        """The floor, seen from 3 m above, under ``light``."""
        scene = lit_scene(light)
        scene = UsdModel.from_layer(
            scene.usd.replace(
                "bool physics:kinematicEnabled = true",
                "bool physics:kinematicEnabled = true\n double3 xformOp:translate = (0, 0, 3)\n"
                ' uniform token[] xformOpOrder = ["xformOp:translate"]',
            )
        )
        backend = MujocoBackend()
        renderer = MujocoRenderer()
        try:
            backend.load(scene, STEP_NS)
            sample = named_world_state(
                WorldState(header=SampleHeader(), model_revision=scene_revision(scene)),
                list(backend.body_ids),
                backend.read_bodies(),
            )
            camera = CameraConfig("optical", usd_frame_id="world/camera/view", depth=False)
            renderer.load(scene, (camera,))
            rgb, _ = renderer.render(sample, ("optical",))["optical"]
            return float(rgb.mean())
        finally:
            renderer.close()
            backend.close()

    # Lit by the headlight alone, against lit by an authored light that is off.
    unlit = floor_from_above("")
    dark = floor_from_above('def SphereLight "lamp" {\n float inputs:intensity = 0\n }')
    assert dark < unlit / 2
