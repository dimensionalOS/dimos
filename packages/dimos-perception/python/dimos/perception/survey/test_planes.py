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


"""Exercise unscaled proposals and image refinement without running SfM."""

from pathlib import Path

import cv2
import numpy as np
import pytest

pytest.importorskip("av")
from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.planes import Draft, Patch, refine_edges, segment
from dimos.perception.survey.test_landmarks import cameras


@pytest.fixture
def views() -> list[CameraView]:
    return [
        CameraView(
            center=(x, -2, 1.4),
            camera_from_world=((1, 0, 0), (0, 0, -1), (0, 1, 0)),
            intrinsics=(400, 320, 240, 0),
            width=640,
            height=480,
        )
        for x in (-0.6, 0.6)
    ]


def test_recover_small_top_that_cannot_seed_a_full_plane(views: list[CameraView]) -> None:
    rng = np.random.default_rng(216)
    ground = rng.uniform([-2, -2, 0], [2, 2, 0], (1100, 3))
    x, y = np.mgrid[-0.15:0.15:5j, -0.12:0.12:5j]
    top = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 0.71)))
    _, _, patches = segment(np.vstack((ground, top)), views)
    (candidate,) = [p for p in patches.values() if p.kind == "horizontal"]
    assert candidate.span == pytest.approx((0.30, 0.24))
    assert candidate.tracks == 25


def test_recover_disjoint_coplanar_surfaces_and_refuse_a_pan(views: list[CameraView]) -> None:
    rng = np.random.default_rng(42)
    floor = rng.uniform([-2, -2, 0], [2, 2, 0], (1100, 3))
    surf = rng.uniform([-0.39, -0.32, 0.7], [0.39, 0.32, 0.7], (320, 3))
    cloud = np.vstack((floor, surf - [1, 0, 0], surf + np.array([1, 0, 0])))
    origin, axes, patches = segment(cloud, views)
    tops = [p for p in patches.values() if p.kind == "horizontal"]
    assert patches["floor"].kind == "floor"
    assert sorted(round(float((p.center @ axes + origin)[0]), 1) for p in tops) == [-1, 1]
    assert [p.center[2] for p in tops] == pytest.approx([0.7, 0.7])
    with pytest.raises(ValueError, match="translation"):
        segment(cloud, [views[0], views[0]])


@pytest.mark.parametrize("initial_yaw,depth", [(0.0, 0.5), (-0.03, 0.5), (0.034, 0.5), (0.0, 0.35)])
def test_refine_edges_uses_rgb_and_does_not_open_reserved_frames(
    tmp_path: Path, initial_yaw: float, depth: float
) -> None:
    model = cameras()
    top = Patch(
        kind="horizontal",
        center=(0, 0, 2.4),
        span=(0.8, depth),
        yaw=initial_yaw,
        tracks=70,
        rms=0.01,
    )
    draft = Draft(
        camera_sha256="b" * 64,
        points_sha256="a" * 64,
        origin=(0, 0, 0),
        axes=np.eye(3).tolist(),
        patches={"top": top},
        tracks=70,
        unassigned=0,
        check_images=("1", "3", "5"),
    )
    images = tmp_path / "images"
    images.mkdir()
    truth = top.model_copy(update={"span": (0.92, 0.56), "yaw": 0.0})
    for name in model.views.keys() - set(draft.check_images):
        view = model.views[name]
        frame = np.full((480, 640, 3), 34, np.uint8)
        polygon = np.array([view.project(point) for point in truth.corners()])
        cv2.fillConvexPoly(frame, polygon.astype(np.int32), (214, 167, 108))
        (images / name).write_bytes(cv2.imencode(".png", frame)[1].tobytes())
    result, marks = refine_edges(tmp_path, model, draft)
    assert result.patches["top"].span == pytest.approx(truth.span, abs=0.015)
    assert abs(result.patches["top"].yaw) < 0.01
    assert set(marks) == {f"top_{i}" for i in range(4)}
    assert set(marks["top_1"]) == model.views.keys() - set(draft.check_images)
