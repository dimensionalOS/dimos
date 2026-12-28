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

import numpy as np
import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer, _matrix, _pose
from dimos.sim2.state import body_rows
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

LEFT = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera"
RIGHT = "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"
COLOR = CameraConfig(LEFT, depth=False)


def _usd_world(world: UsdModel, frame: str) -> np.ndarray:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, world.usd, "fixture", world.asset_root))
    return _matrix(
        pxr.UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath("/" + frame))
    )


def test_a_camera_rides_its_body_from_where_the_usd_puts_it(
    mujoco_usd, world, poses, backend, motor_commands
):
    renderer = UsdcamRenderer()
    _, bodies, mounts = renderer._stage(world, (COLOR,))
    renderer._bodies, renderer._mounts, renderer._cameras = bodies, mounts, {LEFT: 0}
    renderer._revision = poses().model_revision
    # Its bodies are named as the world's samples name them.
    assert set(bodies) == set(poses().body_ids)

    def optical(sample):
        return renderer._optical(LEFT, [_pose(row) for row in renderer._rows(sample)])

    np.testing.assert_allclose(optical(poses()), _usd_world(world, LEFT), atol=1e-6)
    before = optical(poses())
    backend.apply_action(motor_commands(), [])
    for _ in range(300):
        backend.step()
    after = optical(poses())
    carriage = body_rows(poses())[list(poses().body_ids).index(LEFT)]
    np.testing.assert_allclose(after[:3, 3], carriage[:3], atol=1e-6)
    assert np.linalg.norm(after[:3, 3] - before[:3, 3]) > 0.05


def test_a_sample_of_another_scene_is_refused(mujoco_usd, world, poses):
    renderer = UsdcamRenderer()
    _, renderer._bodies, renderer._mounts = renderer._stage(world, (COLOR,))
    renderer._revision = "another scene"
    with pytest.raises(ValueError, match="does not match"):
        renderer._rows(poses())


def test_depth_cameras_fail_at_load(world):
    with pytest.raises(ValueError, match="color cameras only"):
        UsdcamRenderer().load(world, (CameraConfig(LEFT),))


def test_the_environment_replaces_what_the_scene_root_references(world, tmp_path):
    pxr = load_pxr()
    original = tmp_path / "original.usda"
    original.write_text(world.usd)
    textured = tmp_path / "textured.usda"
    textured.write_text(world.usd)
    scene = UsdModel.from_layer(
        '#usda 1.0\n(defaultPrim = "world")\n'
        f'def Xform "world" (prepend references = @{original}@</world>) {{}}\n'
    )
    usd, _, _ = UsdcamRenderer(environment=str(textured))._stage(scene, (COLOR,))
    stage = pxr.Usd.Stage.Open(str(usd))
    references = stage.GetPrimAtPath("/world").GetPrimStack()
    assets = {
        str(reference.assetPath)
        for spec in references
        for reference in spec.referenceList.GetAddedOrExplicitItems()
    }
    assert assets == {str(textured)}
    # The same scene is the same file, so usdcam's cache of it stays valid.
    assert UsdcamRenderer(environment=str(textured))._stage(scene, (COLOR,))[0] == usd


@pytest.mark.self_hosted
def test_usdcam_draws_the_scene_where_its_bodies_are(
    mujoco_usd, world, poses, backend, motor_commands
):
    """Needs a GPU and cargo (the worker is built from this checkout)."""
    with ExitStack() as cleanup:
        renderer = UsdcamRenderer()
        cleanup.callback(renderer.close)
        cameras = (
            COLOR,
            CameraConfig(
                RIGHT, depth=False, width=160, height=120, fx=94.18, fy=94.18, cx=80, cy=60
            ),
        )
        renderer.load(world, cameras)
        sample = poses()
        images = renderer.render(sample, (LEFT, RIGHT))
        rgb, depth = images[LEFT]
        assert rgb.shape == (240, 320, 3) and rgb.std() > 5 and depth.size == 0
        assert images[RIGHT][0].shape == (120, 160, 3)
        backend.apply_action(motor_commands(), [])
        for _ in range(300):
            backend.step()
        after = renderer.render(poses(), (LEFT,))[LEFT][0]
        changed = np.count_nonzero(np.max(np.abs(after.astype(float) - rgb), axis=-1) > 10)
        assert changed > 0.01 * rgb.shape[0] * rgb.shape[1]
        # A returned image is the caller's: a later draw leaves it as it was.
        saved = rgb.copy()
        replay = renderer.render(sample, (LEFT,))[LEFT][0]
        np.testing.assert_array_equal(rgb, saved)
        differs = np.max(np.abs(replay.astype(float) - rgb), axis=-1) > 5
        assert np.count_nonzero(differs) <= 1e-3 * differs.size
