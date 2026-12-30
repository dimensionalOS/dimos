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

import base64
import json
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np
import pytest

from dimos.real2sim.scenes.survey_review import _outline, _paint, inspect_survey, tie_points
from dimos.real2sim.survey.landmarks import CameraView, Reconstruction
from dimos.real2sim.survey.prepare import Calibration
from dimos.real2sim.survey.registration import CameraIntrinsics
from dimos.real2sim.survey.video import Clip, VideoFrame, sha256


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
    _paint(xyz, xyz, view, photo, np.ones((40, 40), bool), seen, np.full(4, np.inf, np.float32))
    np.testing.assert_array_equal(xyz, original)
    np.testing.assert_array_equal(seen[:, 3], [255, 0, 0, 255])
    np.testing.assert_array_equal(seen[0, :3], photo[0, 0])
    # The display sample omits the foreground return.
    subset = np.zeros((1, 4), np.uint8)
    _paint(
        xyz, xyz[1:2], view, photo, np.ones((40, 40), bool), subset, np.full(1, np.inf, np.float32)
    )
    assert not subset.any()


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


def test_tie_editor_keeps_only_registered_originals_and_measured_returns(tmp_path: Path) -> None:
    capture = tmp_path / "capture"
    (capture / "images").mkdir(parents=True)
    view = CameraView(
        center=(0, 0, 1),
        camera_from_world=np.eye(3).tolist(),
        width=32,
        height=24,
        intrinsics=(30, 16, 12, -0.06),
    )
    frames = []
    for i in range(7):
        path = capture / "images" / f"frame_{i:08d}.jpg"
        assert cv2.imwrite(str(path), np.full((24, 32, 3), i * 30, np.uint8))
        frames.append(
            VideoFrame(
                image=path.name,
                sha256=sha256(path),
                frame_index=i,
                timestamp_s=i / 4,
                sharpness=100,
            )
        )
    lens = CameraIntrinsics(
        width=32, height=24, fx=30, fy=30, cx=15.5, cy=11.5, distortion=(-0.06, 0, 0, 0, 0)
    )
    clip = Clip(
        intrinsics=lens,
        sha256="b" * 64,
        frames=tuple(frames),
        width=32,
        height=24,
        rotation_deg=0,
        requested_hz=4,
    )
    (capture / "clip.json").write_text(clip.model_dump_json())
    model = Reconstruction(
        clip_sha256=sha256(capture / "clip.json"),
        video_sha256=clip.sha256,
        colmap="4.2.1",
        model_id=0,
        total_views=7,
        points=301,
        rms_point_error_px=0.6,
        views={frame.image: view for frame in frames[:6]},
    )
    (capture / "cameras.json").write_text(model.model_dump_json())
    points = np.array(
        [[0, 1, 0.75], [1, 1, 0.75], [1, 2, 0.75], [2, 2, 0.75], [3, 4, 0.78]], np.float32
    )
    lidar = tmp_path / "points.npy"
    np.save(lidar, points)
    output = tmp_path / "ties"

    summary = tie_points(capture, lidar, output, max_points=3)

    assert summary["frames"] == sorted(model.views)
    assert summary["total"] == 5
    assert summary["displayed"] == 3
    assert summary["lidar_sha256"] == sha256(lidar)
    assert summary["camera_sha256"] == sha256(capture / "cameras.json")
    assert Calibration.model_validate(summary["calibration"]).intrinsics == lens
    for frame in frames[:6]:
        assert sha256(output / frame.image) == frame.sha256
    assert not (output / frames[-1].image).exists()
    text = (output / "index.html").read_text()
    contents = text.split('<script id="data" type="application/json">')[1].split("</script>")[0]
    packed = base64.b64decode(json.loads(contents)["points"])
    np.testing.assert_array_equal(np.frombuffer(packed, "<f4").reshape(-1, 3), points[::2])
