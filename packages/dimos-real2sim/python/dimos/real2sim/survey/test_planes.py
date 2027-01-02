# Copyright 2026-2027 Dimensional Inc.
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

from concurrent.futures import ProcessPoolExecutor
from importlib.util import find_spec
from pathlib import Path

import cv2
import numpy as np
import pytest

pytest.importorskip("av")
from dimos.real2sim.survey.landmarks import CameraView
from dimos.real2sim.survey.planes import (
    Draft,
    Patch,
    refine_edges,
    segment,
    sparse_model,
    sparse_tracks,
)
from dimos.real2sim.survey.test_landmarks import cameras
from dimos.real2sim.survey.video import load_colmap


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


@pytest.mark.skipif(find_spec("pycolmap") is None, reason="No pycolmap wheel on this platform")
def test_rejected_views_cannot_leave_single_camera_tracks(
    colmap_worker: ProcessPoolExecutor, tmp_path: Path
) -> None:
    colmap_worker.submit(_selected_tracks, tmp_path).result()


def _selected_tracks(tmp_path: Path) -> None:
    pc = load_colmap()
    scene = pc.Reconstruction()
    model = cameras().model_copy(update={"points": 3})
    lens = pc.Camera.create_from_model_name(1, "SIMPLE_RADIAL", 500, 640, 480)
    lens.params = np.array(model.views["0"].intrinsics)
    scene.add_camera_with_trivial_rig(lens)
    for i, (name, view) in enumerate(model.views.items(), start=1):
        image = pc.Image(name=name, keypoints=np.zeros((4, 2)), camera_id=1, image_id=i)
        scene.add_image_with_trivial_frame(
            image, pc.Rigid3d(pc.Rotation3d(), -np.array(view.center))
        )
    # Removing cameras 2 and 3 leaves one, two and six independent viewpoints.
    # Two occurrences in one camera represent distinct SIFT orientations.
    tracks = (
        [(1, 0), (1, 1), (2, 0), (3, 0)],
        [(1, 2), (2, 1), (4, 0), (4, 1)],
        [(1, 3), (4, 2), (5, 0), (6, 0), (7, 0), (8, 0)],
    )
    for z, pairs in enumerate(tracks, start=1):
        track = pc.Track([pc.TrackElement(camera, index) for camera, index in pairs])
        point = scene.add_point3D([0, 0, z], track)
        scene.point3D(point).error = 0.2
    directory = tmp_path / "sparse" / "0"
    directory.mkdir(parents=True)
    scene.write_binary(directory)

    rejected = ("1", "2")
    fit = tuple(name for name in model.views if name not in rejected)
    selected = sparse_model(tmp_path, model, fit)

    assert {selected.image(i).name for i in selected.reg_image_ids()} == set(fit)
    assert sorted(p.xyz[2] for p in selected.points3D.values()) == [2, 3]
    np.testing.assert_array_equal(sparse_tracks(tmp_path, model, rejected), [[0, 0, 3]])
    assert sparse_model(tmp_path, model).num_points3D() == 3
    with pytest.raises(ValueError, match="Sparse solution and camera index disagree"):
        sparse_model(tmp_path, model.model_copy(update={"views": {n: model.views[n] for n in fit}}))


def test_recover_small_top_that_cannot_seed_a_full_plane(views: list[CameraView]) -> None:
    rng = np.random.default_rng(216)
    ground = rng.uniform([-2, -2, 0], [2, 2, 0], (1100, 3))
    x, y = np.meshgrid(np.linspace(-0.15, 0.15, 5), np.linspace(-0.12, 0.12, 5), indexing="ij")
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
