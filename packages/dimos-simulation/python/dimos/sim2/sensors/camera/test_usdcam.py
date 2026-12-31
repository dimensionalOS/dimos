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

from contextlib import ExitStack
from dataclasses import replace
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
import json
from pathlib import Path
import shutil
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from dimos.core.global_config import GlobalConfig
from dimos.core.native_module import prebuilt_native_dir
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.sensors.camera.config import LOOK_NAMESPACE, CameraConfig
from dimos.sim2.sensors.camera.renderers import usdcam as usdcam_mod
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer, _matrix
from dimos.sim2.state import BODY_WIDTH, body_names, body_rows, hashed_id, named_world_state
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

LEFT = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"
RIGHT = "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"
# Stamped by the pusher's optical body, drawn from its USD Camera prim.
COLOR = CameraConfig(LEFT, depth=False, usd_frame_id=f"{LEFT}/view")


# A stand-in for the sim2_usdcam worker: it answers every request and writes each to the log, one JSON line apiece. A draw writes each camera's first pixel byte as its request's number (from 1), and answers with the cameras it wrote: pipelined, the draw before's.
_STUB = """import json, mmap, os, sys
answers = os.fdopen(int(sys.argv[2]), "w")
pixels = mmap.mmap(int(sys.argv[1]), 0)
pending = []
with open(sys.argv[0] + ".log", "a") as log:
    for number, line in enumerate(sys.stdin):
        log.write(line)
        log.flush()
        request = json.loads(line)
        if number == 0:
            load = request
            print(json.dumps({"ok": True, "loaded": {}}), file=answers, flush=True)
            continue
        drawn = [(camera, number) for camera in request["cameras"]]
        if load.get("pipelined"):
            drawn, pending = pending, drawn
        for camera, drawn_by in drawn:
            pixels[load["cameras"][camera]["offset"]] = drawn_by
        print(json.dumps({"ok": True, "drawn": [camera for camera, _ in drawn]}), file=answers, flush=True)
"""


@pytest.fixture
def stub_worker(tmp_path: Path):
    """A renderer factory on the stub worker, and the requests it was sent."""
    script = tmp_path / "stub_usdcam"
    script.write_text(f"#!{sys.executable}\n{_STUB}")
    script.chmod(0o755)
    renderers = []

    def make(**kwargs) -> UsdcamRenderer:
        renderer = UsdcamRenderer(executable=str(script), **kwargs)
        renderers.append(renderer)
        return renderer

    def requests() -> list[dict]:
        log = Path(f"{script}.log")
        return [json.loads(line) for line in log.read_text().splitlines()] if log.exists() else []

    yield make, requests
    for renderer in renderers:
        renderer.close()


def _drawn_optical(request: dict) -> np.ndarray:
    """The world-from-optical frame of a draw request's first view."""
    view = request["views"][0]
    optical = np.eye(4)
    optical[:3, :3] = np.array(view["axes"]).T
    optical[:3, 3] = view["eye"]
    return optical


def _usd_world(world: UsdModel, frame: str) -> np.ndarray:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, world.usd, "fixture", world.asset_root))
    return _matrix(
        pxr.UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath("/" + frame))
    )


def test_a_camera_rides_its_body_from_where_the_usd_puts_it(
    mujoco_usd, world, poses, backend, motor_commands, stub_worker
):
    make, requests = stub_worker
    renderer = make()
    renderer.load(world, (COLOR,))
    # Its bodies are named as the world's samples name them: a sample of the world is drawn.
    assert len(requests()[0]["bodies"]) == poses().bodies_length

    def optical(sample):
        renderer.render(sample, (LEFT,))
        return _drawn_optical(requests()[-1])

    np.testing.assert_allclose(optical(poses()), _usd_world(world, LEFT), atol=1e-6)
    before = optical(poses())
    backend.apply_action(motor_commands(), [])
    for _ in range(300):
        backend.step()
    after = optical(poses())
    carriage = body_rows(poses())[body_names(poses()).index(LEFT)]
    np.testing.assert_allclose(after[:3, 3], carriage[:3], atol=1e-6)
    assert np.linalg.norm(after[:3, 3] - before[:3, 3]) > 0.05


def test_a_sample_of_another_scene_is_refused(mujoco_usd, world, poses, stub_worker):
    make, _ = stub_worker
    renderer = make()
    renderer.load(world, (COLOR,))
    sample = poses()
    sample.model_revision = hashed_id("another scene")
    with pytest.raises(ValueError, match="does not match"):
        renderer.render(sample, (LEFT,))


def test_depth_cameras_fail_at_load(world):
    with pytest.raises(ValueError, match="color cameras only"):
        UsdcamRenderer().load(world, (CameraConfig(LEFT, usd_frame_id=f"{LEFT}/view"),))


def test_the_environment_replaces_what_the_scene_root_references(world, tmp_path, stub_worker):
    pxr = load_pxr()
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    textured = tmp_path / "textured.usda"
    textured.write_text(world.usd)
    scene = UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{}}\n'
    )
    make, requests = stub_worker
    make(environment=str(textured)).load(scene, (COLOR,))
    usd = requests()[-1]["usd"]
    stage = pxr.Usd.Stage.Open(usd)
    references = stage.GetPrimAtPath("/world").GetPrimStack()
    assets = {
        str(reference.assetPath)
        for spec in references
        for reference in spec.referenceList.GetAddedOrExplicitItems()
    }
    assert assets == {str(textured)}
    # The same scene is the same file, so usdcam's cache of it stays valid.
    make(environment=str(textured)).load(scene, (COLOR,))
    assert requests()[-1]["usd"] == usd


def test_bake_turns_on_the_scene_render_settings_bake(world, tmp_path, stub_worker):
    pxr = load_pxr()
    make, requests = stub_worker
    with pytest.raises(ValueError, match="RenderSettings"):
        make(bake=True).load(world, (COLOR,))
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    looked = UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{\n'
        '    def RenderSettings "look" {\n        custom float dimos:look:ao = 0.5\n    }\n}\n'
    )
    make(bake=True).load(looked, (COLOR,))
    stage = pxr.Usd.Stage.Open(requests()[-1]["usd"])
    look = stage.GetPrimAtPath("/world/look")
    assert look.GetAttribute("dimos:look:bake").Get() is True
    assert look.GetAttribute("dimos:look:ao").Get() == pytest.approx(0.5)


# A lit floor, a red box on a moving body and a camera on a fixed post looking at it.
_STAGE = """#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "world" {
    def Mesh "floor" {
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0, 1, 2, 3]
        point3f[] points = [(-5, -5, 0), (5, -5, 0), (5, 5, 0), (-5, 5, 0)]
        color3f[] primvars:displayColor = [(0.6, 0.6, 0.6)]
    }
    def DistantLight "sun" {
        float inputs:intensity = 2
    }
    def DomeLight "sky" {
        float inputs:intensity = 1
    }
    def Xform "box" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Cube "shape" {
            double size = 0.5
            color3f[] primvars:displayColor = [(0.9, 0.1, 0.1)]
        }
    }
    def Xform "post" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "camera" {
            matrix4d xformOp:transform = ((0, -1, 0, 0), (0, 0, -1, 0), (1, 0, 0, 0), (-3, 0, 0.25, 1))
            uniform token[] xformOpOrder = ["xformOp:transform"]
            def Camera "view" {
                float3 xformOp:rotateXYZ = (180, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
            }
        }
    }
}
"""


def _sample(scene: UsdModel, box_y: float):
    rows = np.zeros((2, BODY_WIDTH))
    rows[:, 6] = 1
    rows[0, :3] = (0, box_y, 0.25)
    return named_world_state(
        WorldState(
            model_revision=scene_revision(scene),
        ),
        ["world/box", "world/post"],
        rows,
    )


@pytest.mark.self_hosted
def test_usdcam_draws_the_scene_where_its_bodies_are():
    """Needs a GPU and cargo (the worker is built from this checkout)."""
    if prebuilt_native_dir() is None and shutil.which("cargo") is None:
        pytest.skip("the usdcam worker is neither prebuilt nor buildable here (no cargo)")
    scene = UsdModel.from_layer(_STAGE)
    camera = CameraConfig("world/post/camera", depth=False, usd_frame_id="world/post/camera/view")
    small = CameraConfig(
        "world/post/camera",
        usd_frame_id="world/post/camera/view",
        depth=False,
        width=160,
        height=120,
        fx=94.18,
        fy=94.18,
        cx=80,
        cy=60,
    )
    with ExitStack() as cleanup:
        renderer = UsdcamRenderer(pipelined=False)
        cleanup.callback(renderer.close)
        renderer.load(scene, (camera,))
        centered = renderer.render(_sample(scene, 0.0), (camera.frame_id,))[camera.frame_id][0]
        assert centered.shape == (240, 320, 3)
        red = (centered[..., 0].astype(int) - centered[..., 1]) > 60
        # The box faces the camera at the image's centre.
        assert red[120, 160] and red.mean() > 0.01
        moved = renderer.render(_sample(scene, 1.0), (camera.frame_id,))[camera.frame_id][0]
        moved_red = (moved[..., 0].astype(int) - moved[..., 1]) > 60
        # +y in the world is left in the image (optical x is world -y): the box went left.
        columns = np.nonzero(moved_red.any(axis=0))[0]
        assert not moved_red[120, 160] and columns.mean() < 160
        # A returned image is the caller's: a later draw leaves it as it was.
        np.testing.assert_array_equal(red, (centered[..., 0].astype(int) - centered[..., 1]) > 60)
        replay = renderer.render(_sample(scene, 0.0), (camera.frame_id,))[camera.frame_id][0]
        assert np.mean(np.abs(replay.astype(int) - centered) > 5) < 1e-3
    with ExitStack() as cleanup:
        renderer = UsdcamRenderer(pipelined=False)
        cleanup.callback(renderer.close)
        renderer.load(scene, (small,))
        assert renderer.render(_sample(scene, 0.0), (small.frame_id,))[small.frame_id][0].shape == (
            120,
            160,
            3,
        )


@pytest.mark.self_hosted
def test_usdcam_draws_a_fisheye_through_its_lens():
    """Needs a GPU and cargo (the worker is built from this checkout)."""
    if prebuilt_native_dir() is None and shutil.which("cargo") is None:
        pytest.skip("the usdcam worker is neither prebuilt nor buildable here (no cargo)")
    scene = UsdModel.from_layer(_STAGE)
    pinhole = CameraConfig("world/post/camera", depth=False, usd_frame_id="world/post/camera/view")
    fisheye = replace(pinhole, distortion_model="equidistant", distortion=(0.0, 0.0, 0.0, 0.0))
    red = {}
    for camera in (pinhole, fisheye):
        with ExitStack() as cleanup:
            renderer = UsdcamRenderer(pipelined=False)
            cleanup.callback(renderer.close)
            renderer.load(scene, (camera,))
            image = renderer.render(_sample(scene, 0.0), (camera.frame_id,))[camera.frame_id][0]
        assert image.shape == (240, 320, 3)
        red[camera.distortion_model] = (image[..., 0].astype(int) - image[..., 1]) > 60
    # An equidistant lens puts a ray f * angle from the centre, nearer than a pinhole's f * tan(angle): the centred box looks smaller.
    assert red["equidistant"][120, 160]
    assert 0 < red["equidistant"].mean() < red["plumb_bob"].mean()


def test_a_world_mounted_camera_draws_from_one_place_every_frame(stub_worker):
    # The post carries no rigid body here, so its camera is mounted in the world.
    scene = UsdModel.from_layer(
        _STAGE.replace(
            'def Xform "post" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])', 'def Xform "post"'
        )
    )
    camera = CameraConfig("world/post/camera", depth=False, usd_frame_id="world/post/camera/view")
    make, requests = stub_worker
    renderer = make()
    renderer.load(scene, (camera,))
    rows = np.zeros((1, BODY_WIDTH))
    rows[0, 6] = 1
    sample = named_world_state(
        WorldState(
            model_revision=scene_revision(scene),
        ),
        ["world/box"],
        rows,
    )
    renderer.render(sample, (camera.frame_id,))
    first = _drawn_optical(requests()[-1])
    renderer.render(sample, (camera.frame_id,))
    np.testing.assert_allclose(_drawn_optical(requests()[-1]), first)


@pytest.mark.parametrize("pipelined", [True, False])
def test_each_image_handed_back_is_the_one_its_request_drew(stub_worker, pipelined):
    scene = UsdModel.from_layer(_STAGE)
    left, right = (
        CameraConfig(f"world/post/{name}", depth=False, usd_frame_id="world/post/camera/view")
        for name in ("left", "right")
    )
    make, _ = stub_worker
    renderer = make(pipelined=pipelined)
    renderer.load(scene, (left, right))
    requested = [(left, right), (left,), (right,), (left, right)]
    handed = [
        {
            name: int(rgb[0, 0, 0])
            for name, (rgb, _) in renderer.render(
                _sample(scene, 0.0), tuple(camera.frame_id for camera in cameras)
            ).items()
        }
        for cameras in requested
    ]
    # Each image is keyed by its camera and was drawn by the request named by its first byte: pipelined, the request before.
    drawn = [
        {camera.frame_id: number for camera in cameras}
        for number, cameras in enumerate(requested, 1)
    ]
    assert handed == ([{}, *drawn[:-1]] if pipelined else drawn)


def test_an_orthographic_camera_fails_at_load(stub_worker):
    scene = UsdModel.from_layer(
        _STAGE.replace(
            'def Camera "view" {', 'def Camera "view" {\n token projection = "orthographic"'
        )
    )
    camera = CameraConfig("world/post/camera", depth=False, usd_frame_id="world/post/camera/view")
    make, _ = stub_worker
    with pytest.raises(ValueError, match="orthographic"):
        make().load(scene, (camera,))


def test_a_renderer_stopped_while_loading_starts_no_worker(world, stub_worker):
    make, requests = stub_worker
    renderer = make()
    renderer.cancel()
    with pytest.raises(RuntimeError, match="cancelled"):
        renderer.load(world, (COLOR,))
    assert requests() == []


def test_a_worker_that_exits_at_once_fails_the_load_with_its_exit(world, tmp_path):
    script = tmp_path / "gone_usdcam"
    script.write_text(f"#!{sys.executable}\n")
    script.chmod(0o755)
    renderer = UsdcamRenderer(executable=str(script))
    with pytest.raises(RuntimeError, match="exited"):
        renderer.load(world, (COLOR,))


def test_bake_is_set_on_the_environment_s_render_settings(world, tmp_path, stub_worker):
    pxr = load_pxr()
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    textured = tmp_path / "textured.usda"
    textured.write_text(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{\n'
        '    def RenderSettings "look" {}\n}\n'
    )
    scene = UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{}}\n'
    )
    make, requests = stub_worker
    make(environment=str(textured), bake=True).load(scene, (COLOR,))
    stage = pxr.Usd.Stage.Open(requests()[-1]["usd"])
    assert stage.GetPrimAtPath("/world/look").GetAttribute("dimos:look:bake").Get() is True


def test_a_scene_whose_assets_sit_beside_it_on_a_relative_path_still_finds_them(
    world, tmp_path, monkeypatch, stub_worker
):
    (tmp_path / "maps").mkdir()
    (tmp_path / "maps" / "original.usda").write_text(world.usd)
    monkeypatch.chdir(tmp_path)
    scene = UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        'def Xform "world" (prepend references = @original.usda@</world>) {}\n',
        source_path="maps/scene.usda",
    )
    make, requests = stub_worker
    # Its camera is in the referenced file, so it is found only if the reference still resolves.
    make().load(scene, (COLOR,))
    assert requests()[-1]["usd"]


def test_built_worker_skips_an_existing_binary(tmp_path, mocker):
    binary = tmp_path / "target" / "release" / usdcam_mod._WORKER
    binary.parent.mkdir(parents=True)
    binary.touch()
    sentinel = tmp_path / "build_ran"
    mocker.patch.object(usdcam_mod, "get_project_root", return_value=tmp_path)
    mocker.patch.object(usdcam_mod, "global_config", GlobalConfig(build_native=False))
    run = mocker.patch.object(usdcam_mod.subprocess, "run")
    usdcam_mod._built_worker.cache_clear()
    assert usdcam_mod._built_worker(f"touch {sentinel}") == str(binary)
    run.assert_not_called()
    assert not sentinel.exists()


def test_built_worker_native_forces_a_rebuild(tmp_path, mocker):
    binary = tmp_path / "target" / "release" / usdcam_mod._WORKER
    binary.parent.mkdir(parents=True)
    binary.touch()
    rebuilt = tmp_path / "rebuilt_worker"
    stdout = json.dumps(
        {
            "reason": "compiler-artifact",
            "target": {"name": usdcam_mod._WORKER},
            "executable": str(rebuilt),
        }
    )
    mocker.patch.object(usdcam_mod, "get_project_root", return_value=tmp_path)
    mocker.patch.object(usdcam_mod, "global_config", GlobalConfig(build_native=True))
    run = mocker.patch.object(
        usdcam_mod.subprocess, "run", return_value=SimpleNamespace(stdout=stdout)
    )
    usdcam_mod._built_worker.cache_clear()
    assert usdcam_mod._built_worker(f"touch {binary}") == str(rebuilt)
    run.assert_called_once()


def test_an_install_without_a_prebuilt_worker_reports_usdcam_unavailable(tmp_path, monkeypatch):
    from dimos.sim2.sensors.camera.renderers.usdcam import worker_available

    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    assert not worker_available()
    prebuilt = tmp_path / "sim2_usdcam" / "bin" / "sim2_usdcam"
    prebuilt.parent.mkdir(parents=True)
    prebuilt.touch()
    assert worker_available()


def test_the_usdcam_worker_ships_with_the_modules():
    """A worker a class starts (not a module) is built and staged like one when it declares native_build."""
    from dimos.constants import DIMOS_PROJECT_ROOT
    from dimos.sim2.sensors.camera.renderers.usdcam import _WORKER

    script = DIMOS_PROJECT_ROOT / "bin" / "native-modules"
    if not script.is_file():
        pytest.skip("dimos is not running from a source checkout")
    loader = SourceFileLoader("native_modules", str(script))
    spec = spec_from_loader(loader.name, loader)
    assert spec is not None
    native_modules = module_from_spec(spec)
    loader.exec_module(native_modules)
    worker = next(
        w for w in native_modules.discover_workers() if w.qualname.endswith(".UsdcamRenderer")
    )
    manifest = (DIMOS_PROJECT_ROOT / worker.build_dir / "Cargo.toml").read_text()
    # native.sh stages result/bin/<name> as <name>/bin/<name>, where the renderer looks for its prebuilt.
    assert f'name = "{_WORKER}"' in manifest


def test_a_camera_s_declared_look_is_drawn_and_the_overrides_win(stub_worker):
    pxr = load_pxr()
    make, requests = stub_worker
    post = CameraConfig("world/post/camera", depth=False, usd_frame_id="world/post/camera/view")

    def contact_shadow(**overrides):
        """The composed stage's contactShadow, the scene's camera prim declaring ``look``."""
        look = overrides.pop("look", ())
        stage = pxr.Usd.Stage.Open(pxr.Sdf.Layer.CreateAnonymous())
        stage.GetRootLayer().ImportFromString(_STAGE)
        camera = stage.GetPrimAtPath("/world/post/camera/view")
        for name, value in look:
            camera.CreateAttribute(
                f"{LOOK_NAMESPACE}{name}", pxr.Sdf.ValueTypeNames.Float, custom=True
            ).Set(value)
        scene = UsdModel.from_layer(str(stage.GetRootLayer().ExportToString()))
        make(**overrides).load(scene, (post,))
        drawn = pxr.Usd.Stage.Open(requests()[-1]["usd"])
        values = [
            prim.GetAttribute(f"{LOOK_NAMESPACE}contactShadow").Get()
            for prim in drawn.Traverse()
            if prim.GetTypeName() == "RenderSettings"
        ]
        return values[0] if values else None

    assert contact_shadow() is None
    assert contact_shadow(look=(("contactShadow", 0.0),)) == 0
    assert contact_shadow(look=(("contactShadow", 0.0),), contact_shadows=True) is None
    assert contact_shadow(contact_shadows=False) == 0
    assert requests()[-1]["look"] == {}
    make(reflections=False).load(UsdModel.from_layer(_STAGE), (post,))
    # usdcam turns its reflections off with none given.
    assert requests()[-1]["look"] == {"reflections": None}
