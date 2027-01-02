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

"""stage_usdcam_scene: the scene file the native camera draws, its bodies and each camera's mount."""

from pathlib import Path

import numpy as np
import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.config import LOOK_NAMESPACE, CameraConfig
from dimos.sim2.sensors.camera.staging import stage_usdcam_scene
from dimos.utils.usd_utils.pxr import load_pxr

LEFT = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"
# Stamped by the pusher's optical body, drawn from its USD Camera prim.
COLOR = CameraConfig(LEFT, usd_frame_id=f"{LEFT}/view")

# A floor, a box on a moving body and a camera on a moving post looking at it.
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
    }
    def Xform "box" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Cube "shape" {
            double size = 0.5
        }
    }
    def Xform "post" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "camera" {
            matrix4d xformOp:transform = ((0, -1, 0, 0), (0, 0, -1, 0), (1, 0, 0, 0), (-3, 0, 0.25, 1))
            uniform token[] xformOpOrder = ["xformOp:transform"]
            def Camera "view" {
            }
        }
    }
}
"""
POST = CameraConfig("world/post/camera", usd_frame_id="world/post/camera/view")


def _referencing(original: Path, body: str = "") -> UsdModel:
    return UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{\n{body}}}\n'
    )


def test_a_camera_rides_the_nearest_moving_body_above_it():
    usd, bodies, prims, mounts = stage_usdcam_scene(UsdModel.from_layer(_STAGE), (POST,))
    assert usd.exists()
    assert bodies == ("world/box", "world/post")
    assert prims == ("world/box", "world/post")
    assert mounts[0].body == 1
    # Its offset in the post is the authored camera transform (Gf's row vectors, transposed).
    np.testing.assert_allclose(mounts[0].offset[:3, 3], (-3, 0, 0.25))


def test_the_environment_replaces_what_the_scene_root_references(world, tmp_path):
    pxr = load_pxr()
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    textured = tmp_path / "textured.usda"
    textured.write_text(world.usd)
    usd, _, _, _ = stage_usdcam_scene(_referencing(original), (COLOR,), environment=str(textured))
    stage = pxr.Usd.Stage.Open(str(usd))
    assets = {
        str(reference.assetPath)
        for spec in stage.GetPrimAtPath("/world").GetPrimStack()
        for reference in spec.referenceList.GetAddedOrExplicitItems()
    }
    assert assets == {str(textured)}
    # The same scene is the same file, so usdcam's cache of it stays valid.
    again, _, _, _ = stage_usdcam_scene(_referencing(original), (COLOR,), environment=str(textured))
    assert again == usd


def test_bake_turns_on_the_scene_render_settings_bake(world, tmp_path):
    pxr = load_pxr()
    # A scene with no RenderSettings of its own gets one carrying the bake.
    bare, _, _, _ = stage_usdcam_scene(world, (COLOR,), bake=True)
    bare_stage = pxr.Usd.Stage.Open(str(bare))
    added = bare_stage.GetPrimAtPath("/DimosRenderSettings")
    assert added.GetTypeName() == "RenderSettings"
    assert added.GetAttribute("dimos:look:bake").Get() is True
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    looked = _referencing(
        original,
        '    def RenderSettings "look" {\n        custom float dimos:look:ao = 0.5\n    }\n',
    )
    usd, _, _, _ = stage_usdcam_scene(looked, (COLOR,), bake=True, bake_lamps_per_texel=2)
    stage = pxr.Usd.Stage.Open(str(usd))
    look = stage.GetPrimAtPath("/world/look")
    assert look.GetAttribute("dimos:look:bake").Get() is True
    assert look.GetAttribute("dimos:look:bakeLampsPerTexel").Get() == 2
    assert look.GetAttribute("dimos:look:ao").Get() == pytest.approx(0.5)


def test_bake_is_set_on_the_environment_s_render_settings(world, tmp_path):
    pxr = load_pxr()
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    textured = tmp_path / "textured.usda"
    textured.write_text(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{\n'
        '    def RenderSettings "look" {}\n}\n'
    )
    usd, _, _, _ = stage_usdcam_scene(
        _referencing(original), (COLOR,), environment=str(textured), bake=True
    )
    stage = pxr.Usd.Stage.Open(str(usd))
    assert stage.GetPrimAtPath("/world/look").GetAttribute("dimos:look:bake").Get() is True


def test_an_orthographic_camera_is_refused():
    scene = UsdModel.from_layer(
        _STAGE.replace(
            'def Camera "view" {', 'def Camera "view" {\n token projection = "orthographic"'
        )
    )
    with pytest.raises(ValueError, match="orthographic"):
        stage_usdcam_scene(scene, (POST,))


def test_a_scene_whose_assets_sit_beside_it_on_a_relative_path_still_finds_them(
    world, tmp_path, monkeypatch
):
    (tmp_path / "maps").mkdir()
    (tmp_path / "maps" / "original.usda").write_text(world.usd)
    monkeypatch.chdir(tmp_path)
    scene = UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        'def Xform "world" (prepend references = @original.usda@</world>) {}\n',
        source_path="maps/scene.usda",
    )
    # Its camera is in the referenced file, so it is found only if the reference still resolves.
    usd, _, _, _ = stage_usdcam_scene(scene, (COLOR,))
    assert usd.exists()


def test_a_camera_s_declared_look_is_set_on_the_render_settings():
    pxr = load_pxr()

    def contact_shadow(look: tuple[tuple[str, float], ...]) -> float | None:
        """The staged stage's contactShadow, the scene's camera prim declaring ``look``."""
        stage = pxr.Usd.Stage.Open(pxr.Sdf.Layer.CreateAnonymous())
        stage.GetRootLayer().ImportFromString(_STAGE)
        camera = stage.GetPrimAtPath("/world/post/camera/view")
        for name, value in look:
            camera.CreateAttribute(
                f"{LOOK_NAMESPACE}{name}", pxr.Sdf.ValueTypeNames.Float, custom=True
            ).Set(value)
        usd, _, _, _ = stage_usdcam_scene(
            UsdModel.from_layer(str(stage.GetRootLayer().ExportToString())), (POST,)
        )
        staged = pxr.Usd.Stage.Open(str(usd))
        values = [
            prim.GetAttribute(f"{LOOK_NAMESPACE}contactShadow").Get()
            for prim in staged.Traverse()
            if prim.GetTypeName() == "RenderSettings"
        ]
        return values[0] if values else None

    assert contact_shadow(()) is None
    assert contact_shadow((("contactShadow", 0.0),)) == 0


def test_an_environment_folder_draws_its_scene_file(world, tmp_path):
    pxr = load_pxr()
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    (tmp_path / "textured").mkdir()
    (tmp_path / "textured" / "scene.usda").write_text(world.usd)
    usd, _, _, _ = stage_usdcam_scene(
        _referencing(original), (COLOR,), environment=str(tmp_path / "textured")
    )
    stage = pxr.Usd.Stage.Open(str(usd))
    assets = {
        str(reference.assetPath)
        for spec in stage.GetPrimAtPath("/world").GetPrimStack()
        for reference in spec.referenceList.GetAddedOrExplicitItems()
    }
    assert assets == {str(tmp_path / "textured" / "scene.usda")}


def test_an_environment_needs_a_file_and_a_root_reference_to_replace(world, tmp_path):
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    with pytest.raises(FileNotFoundError, match="does not exist"):
        stage_usdcam_scene(_referencing(original), (COLOR,), environment=str(tmp_path / "none"))
    with pytest.raises(ValueError, match="references no environment"):
        stage_usdcam_scene(world, (COLOR,), environment=str(original))


def test_a_namespaced_body_keeps_its_prim_path_for_usdcam():
    # Traffic sits under its spawn point in the USD, but WorldState names it by its namespace.
    traffic = """    def Xform "spawn" {
        def Xform "agents" (prepend apiSchemas = ["DimosFramesAPI"]) {
            string dimos:namespace = "traffic"
            def Xform "person" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
                def Cube "shape" {
                    double size = 0.5
                }
            }
        }
    }
"""
    scene = UsdModel.from_layer(
        _STAGE.replace('    def Xform "post"', traffic + '    def Xform "post"', 1)
    )
    _, bodies, prims, _ = stage_usdcam_scene(scene, (POST,))
    assert (
        dict(zip(bodies, prims, strict=True))["traffic/agents/person"]
        == "world/spawn/agents/person"
    )


def test_a_camera_on_no_moving_body_rides_the_world():
    scene = UsdModel.from_layer(
        _STAGE.replace('"post" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])', '"post"')
    )
    _, bodies, _, mounts = stage_usdcam_scene(scene, (POST,))
    assert bodies == ("world/box",) and mounts[0].body is None
    np.testing.assert_allclose(mounts[0].offset[:3, 3], (-3, 0, 0.25))


def test_a_name_that_is_no_usd_camera_is_refused():
    with pytest.raises(ValueError, match="not a USD Camera prim"):
        stage_usdcam_scene(
            UsdModel.from_layer(_STAGE),
            (CameraConfig("world/post/camera", usd_frame_id="world/box"),),
        )


def test_two_cameras_declaring_different_looks_are_refused():
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(pxr.Sdf.Layer.CreateAnonymous())
    stage.GetRootLayer().ImportFromString(_STAGE)
    second = pxr.UsdGeom.Camera.Define(stage, "/world/post/camera/second").GetPrim()
    for prim, value in ((stage.GetPrimAtPath("/world/post/camera/view"), 0.0), (second, 1.0)):
        prim.CreateAttribute(
            f"{LOOK_NAMESPACE}contactShadow", pxr.Sdf.ValueTypeNames.Float, custom=True
        ).Set(value)
    scene = UsdModel.from_layer(str(stage.GetRootLayer().ExportToString()))
    other = CameraConfig("world/post/camera/second", usd_frame_id="world/post/camera/second")
    with pytest.raises(ValueError, match="one look for all of its cameras"):
        stage_usdcam_scene(scene, (POST, other))


def test_a_collider_that_touches_nothing_is_undrawn_beside_a_look_and_drawn_alone():
    proxy = """
        def Capsule "proxy" (prepend apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]) {
            bool physics:collisionEnabled = 0
            uniform int mjc:group = 3
        }"""
    scene = _STAGE.replace('def Cube "shape" {', f'{proxy}\n        def Cube "shape" {{').replace(
        'def Xform "camera" {', f'{proxy}\n        def Xform "camera" {{'
    )
    usd, _, _, _ = stage_usdcam_scene(UsdModel.from_layer(scene), (POST,))
    stage = load_pxr().Usd.Stage.Open(str(usd))
    visibility = lambda path: stage.GetPrimAtPath(path).GetAttribute("visibility").Get()  # noqa: E731
    # The box has a look, so its proxy goes undrawn; the post has none, so its proxy is what is drawn.
    assert visibility("/world/box/proxy") == "invisible"
    assert visibility("/world/post/proxy") != "invisible"
