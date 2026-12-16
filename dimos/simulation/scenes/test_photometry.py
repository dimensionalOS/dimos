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


import numpy as np
import pytest

pytest.importorskip("av")
pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")
from dimos.perception.survey.landmarks import CameraView
from dimos.sim2.description import scene_revision
from dimos.sim2.scene import scene_usd
from dimos.simulation.scenes.photometry import LightPlan, PhotoSet, difference, rectify
from dimos.simulation.scenes.surveyed_room import reviewed_usd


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


def test_separate_light_groups_cannot_edit_the_same_prim():
    with pytest.raises(ValueError, match="disjoint"):
        LightPlan(
            images=("a", "b"),
            groups={"glass": ("/world/L",), "overhead": ("/world/L",)},
            probe_stops=1,
            max_change_stops=2,
        )
