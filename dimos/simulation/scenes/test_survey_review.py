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

"""Visual previews must follow imported shapes and measured rays."""

from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from dimos.perception.survey.landmarks import CameraView
from dimos.simulation.scenes.survey_review import _outline, _paint, inspect_survey


def test_preview_does_not_colour_a_hidden_layer_or_move_returns():
    view = CameraView(
        center=(0, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        width=40,
        height=40,
        intrinsics=(20, 20, 20, 0),
    )
    xyz = np.array([[0, 0, 1], [0, 0, 2], [0, 0, -1], [0.5, 0, 1]], np.float32)
    photo = np.tile(np.array([41, 12, 83], np.uint8), (40, 40, 1))
    seen = np.zeros((len(xyz), 4), np.uint8)
    original = xyz.copy()
    _paint(xyz, view, photo, np.ones((40, 40), bool), seen, np.full(4, np.inf, np.float32))
    np.testing.assert_array_equal(xyz, original)
    np.testing.assert_array_equal(seen[:, 3], [255, 0, 0, 255])
    np.testing.assert_array_equal(seen[0, :3], photo[0, 0])


def test_inspector_keeps_all_sim2_solid_outlines_and_reports_unbounded_planes():
    m = mj.MjModel.from_xml_string("""<mujoco>
    <asset><mesh name="piece" vertex="0 0 0  1 0 0  1 1 0  1 0 1"/></asset>
    <worldbody>
        <geom type="box" size="1 2 3"/>
        <geom type="cylinder" size="1 2"/>
        <geom type="capsule" size="1 2"/>
        <geom type="sphere" size="2"/>
        <geom type="ellipsoid" size="2 2 1"/>
        <geom type="mesh" mesh="piece"/>
        <geom type="plane" size="0 0 .1"/>
    </worldbody></mujoco>""")
    for i, half in enumerate([(1, 2, 3), (1, 1, 2), (1, 1, 3), (2, 2, 2), (2, 2, 1)]):
        edges = _outline(m, i)
        assert edges is not None
        np.testing.assert_allclose(np.max(edges, axis=(0, 1)), half)
        np.testing.assert_allclose(np.min(edges, axis=(0, 1)), np.negative(half))
    mesh = _outline(m, 5)
    assert mesh is not None and mesh.shape == (6, 2, 3)
    assert _outline(m, 6) is None


def test_changed_points_do_not_match_prepared_photos(tmp_path: Path):
    (tmp_path / "survey.json").write_text('{"points_sha256":"old","photos_sha256":"old"}')
    np.save(tmp_path / "points.npy", np.eye(3))
    (tmp_path / "photos.json").write_text("{}")
    with pytest.raises(ValueError, match="differs from the prepared survey"):
        inspect_survey(tmp_path, tmp_path / "view")
