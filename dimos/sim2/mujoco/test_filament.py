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

from dataclasses import replace

import mujoco
import numpy as np
import pytest

from dimos.sim2.camera_config import CameraConfig
from dimos.sim2.mujoco.filament import MujocoRenderer, RenderState
from dimos.sim2.mujoco.filament_native import normalize_legacy_lights
from dimos.sim2.sim import Entity, WorldMirror


@pytest.fixture
def scene(tmp_path):
    path = tmp_path / "cameras.xml"
    path.write_text("""<mujoco><worldbody>
<light pos="0 0 3" dir="0 0 -1"/><geom type="plane" size="5 5 .1" rgba=".7 .7 .7 1"/>
<body name="red" pos="0 0 .4"><freejoint/><geom type="box" size=".3 .3 .4" rgba="1 .1 .1 1"/></body>
<body name="eye1" pos="0 -3 1" quat=".7071068 -.7071068 0 0"/>
<body name="eye2" pos="0 -3 1" quat=".7071068 -.7071068 0 0"/>
<body name="eye3" pos="0 -3 1" quat=".7071068 -.7071068 0 0"/>
</worldbody></mujoco>""")
    return path


@pytest.fixture
def renderer():
    renderer = MujocoRenderer()
    try:
        yield renderer
    finally:
        renderer.close()


def test_render_acquisition_is_unchanged_when_world_moves():
    world = WorldMirror()
    world.time = 1.0
    world.entities[1] = Entity("red", pose=np.array([0, 0, 0.4, 0, 0, 0, 1.0]))
    sample = RenderState.capture(world)
    world.entities[1].pose[0] = 3
    world.time = 2.0
    assert sample.time == 1.0
    np.testing.assert_array_equal(sample.entities[1].pose, [0, 0, 0.4, 0, 0, 0, 1.0])


def test_shared_filament_cameras_preserve_pixels_subsets_calibration_and_moving_poses(
    scene, renderer, renders
):
    first = CameraConfig("eye1", width=96, height=64, fx=64, fy=64, cx=48, cy=32)
    second = replace(first, frame_id="eye2", width=80, height=60, cx=40, cy=30, depth=False)
    third = replace(first, frame_id="eye3", color=False)
    renderer.load(scene, (first, second, third))
    pid = renderer.pid
    sample = RenderState(1.0, {})
    original = renderer.render(sample, ("eye1", "eye2", "eye3"))
    saved = original["eye1"][0].copy()
    subset = renderer.render(sample, ("eye2",))
    np.testing.assert_allclose(original["eye2"][0], subset["eye2"][0], atol=2)
    assert original["eye1"][0].std() > 5
    assert original["eye1"][1].shape == (64, 96)
    assert original["eye2"][1].size == original["eye3"][0].size == 0
    np.testing.assert_allclose(original["eye1"][1], original["eye3"][1], atol=1e-4)
    moved = RenderState(2.0, {1: Entity("red", pose=np.array([1.0, 0, 0.4, 0, 0, 0, 1.0]))})
    current = renderer.render(moved, ("eye1", "eye2", "eye3"))
    assert np.abs(current["eye1"][0].astype(float) - saved).mean() > 1
    np.testing.assert_array_equal(original["eye1"][0], saved)
    assert renderer.pid == pid
    renderer.cancel()
    with pytest.raises(RuntimeError, match="closed"):
        renderer.render(sample, ("eye1",))
    renderer.close()
    assert renderer.pid is None
    renderer.load(scene, (second,))
    assert renderer.render(sample, ("eye2",))["eye2"][0].std() > 5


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
