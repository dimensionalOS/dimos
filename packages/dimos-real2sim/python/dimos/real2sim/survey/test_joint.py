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

"""Small analytic bundles with independent point observations and known motion."""

from pathlib import Path

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.real2sim.survey.alignment import Alignment
from dimos.real2sim.survey.joint import (
    LandmarkTrack,
    SquareTag,
    SupportedObject,
    adjust,
    observe_tags,
)
from dimos.real2sim.survey.landmarks import CameraView, Reconstruction
from dimos.real2sim.survey.prepare import (
    Calibration,
    CameraArc,
    Tie,
    _align,
    align_arc,
    arc_camera,
)
from dimos.real2sim.survey.video import Clip, VideoFrame


def test_joint_fit_transfers_shared_pose_to_unobserved_camera() -> None:
    lens = (900, 640, 480, -0.07)
    views = {
        str(k): CameraView(
            center=(0.12 * (k % 5 - 2), 0.1 * (k // 5), 1.5),
            camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
            intrinsics=lens,
            width=1280,
            height=960,
        )
        for k in (0, 1, 3, 4, 5, 6, 8, 9)
    }
    indices = {k: int(k) for k in views}
    truth = [
        Alignment(rotation_xyzw=(0, 0.04, 0.01, 1), translation_m=(0.03, -0.04, 0.0), scale=1.07),
        Alignment(rotation_xyzw=(0.02, 0, -0.01, 1), translation_m=(-0.03, 0.02, 0.01), scale=0.93),
    ]
    calibrated = {k: truth[int(k) // 5].camera(v) for k, v in views.items()}
    landmarks = [(x, y, 0.0) for x in (-0.4, 0.4) for y in (-0.3, 0.3)]
    independent = []
    for i in range(2):
        # Opposite marking errors on the two passes. An independent camera fit
        # can explain them exactly by moving in opposite directions.
        fixed = {
            f"p{j}": Tie(
                lidar_m=p,
                pixels={
                    k: tuple(v.project(np.array(p) + np.array([0.002 * (1 - 2 * i), 0, 0])))
                    for k, v in calibrated.items()
                    if int(k) // 5 == i
                },
            )
            for j, p in enumerate(landmarks)
        }
        arc = CameraArc(first=5 * i, last=5 * i + 4, fit=fixed)
        independent.append(align_arc(arc, views, indices))
    origin = np.array([0.11, 0.04, 0.17])
    rotation = Rotation.from_euler("z", 0.34)
    tracks = {
        f"p{j}": LandmarkTrack(
            local_m=tuple(np.array(p) * 0.4),
            pixels={
                k: tuple(v.project(origin + rotation.apply(np.array(p) * 0.4)))
                for k, v in calibrated.items()
            },
        )
        for j, p in enumerate(landmarks)
    }
    item = SupportedObject(position_m=(0.05, 0.02, 0.17), yaw_rad=0.12, tracks=tracks)
    solved, objects = adjust(views, indices, independent, {"item": item})
    assert objects["item"]["position_m"][2] == origin[2]
    np.testing.assert_allclose(objects["item"]["position_m"], origin, atol=0.001)
    assert objects["item"]["yaw_rad"] == pytest.approx(0.34, abs=0.001)
    for i in (0, 1):
        # Never fit either of the following images.
        test = views[str(5 * i)].model_copy(update={"center": (0, 0.065, 1.5)})
        target = truth[i].camera(test).project(origin)

        errors = [
            np.linalg.norm(arc_camera(test, 5 * i + 2, arcs).project(origin) - target)
            for arcs in (solved, independent)
        ]
        assert errors[0] < errors[1]
        assert solved[i]["correction"] != independent[i]["correction"]
    assert arc_camera(test, 10, solved) == test
    with pytest.raises(ValueError, match="outside the registered fit"):
        track = LandmarkTrack(local_m=(0, 0, 0), pixels={"0": (1, 2), "reserved": (3, 4)})
        adjust(
            views,
            indices,
            independent,
            {"item": item.model_copy(update={"tracks": tracks | {"other": track}})},
        )
    with pytest.raises(ValueError, match="outside the original image"):
        track = LandmarkTrack(local_m=(0, 0, 0), pixels={"0": (1, 2), "1": (1280, 2)})
        adjust(
            views,
            indices,
            independent,
            {"item": item.model_copy(update={"tracks": tracks | {"other": track}})},
        )
    with pytest.raises(ValueError, match="observe yaw"):
        adjust(
            views,
            indices,
            independent,
            {"item": item.model_copy(update={"tracks": {"only": tracks["p0"]}})},
        )


def test_ordered_metric_tag_tracks_from_registered_photos(tmp_path: Path) -> None:
    images = tmp_path / "images"
    images.mkdir()
    codebook = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    tag = cv2.aruco.generateImageMarker(codebook, 3, 120)
    views = {}
    for i in range(2):
        image = np.full((240, 320), 255, np.uint8)
        x = 120 - 40 * i
        image[60:180, x : x + 120] = tag
        name = f"frame_{i:08}.png"
        assert cv2.imwrite(str(images / name), image)
        views[name] = CameraView(
            center=(0.04 * i, 0, 0.6),
            camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
            intrinsics=(600, 160, 120, 0),
            width=320,
            height=240,
        )
    model = Reconstruction(
        clip_sha256="a" * 64,
        video_sha256="b" * 64,
        colmap="test",
        model_id=0,
        total_views=2,
        points=0,
        rms_point_error_px=None,
        views=views,
    )
    obj = SupportedObject(
        position_m=(0, 0, 0),
        yaw_rad=0,
        tag=SquareTag(family="DICT_4X4_50", marker_id=3, width_m=0.12),
    )
    observed = observe_tags(tmp_path, model, {"label": obj})["label"].tracks
    assert len(observed) == 4
    for track in observed.values():
        for name, view in views.items():
            actual = view.project(np.array(track.local_m) + np.array([0.02, 0, 0]))
            np.testing.assert_allclose(track.pixels[name], actual, atol=0.25)


def test_check_tie_measures_the_exported_camera_solution(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    views = {
        f"frame_{i:08d}.jpg": CameraView(
            center=(0.2 * (i - 2), 0.1, 1.5),
            camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
            intrinsics=(900, 640, 480, 0),
            width=1280,
            height=960,
        )
        for i in range(5)
    }
    frames = tuple(
        VideoFrame(image=name, sha256="b" * 64, frame_index=i, timestamp_s=i, sharpness=10)
        for i, name in enumerate(views)
    )
    clip = Clip(
        sha256="a" * 64, frames=frames, width=1280, height=960, rotation_deg=0, requested_hz=1
    )
    (tmp_path / "clip.json").write_text(clip.model_dump_json())
    model = Reconstruction(
        clip_sha256="b" * 64,
        video_sha256=clip.sha256,
        colmap="test",
        model_id=0,
        total_views=len(views),
        points=0,
        rms_point_error_px=None,
        views=views,
    )
    (tmp_path / "cameras.json").write_text(model.model_dump_json())
    points = np.array([[x, y, 0.0] for x in (-0.3, 0.3) for y in (-0.2, 0.2)])
    monkeypatch.setattr("dimos.real2sim.survey.prepare.sparse_tracks", lambda *_: points)

    def tie(xyz: np.ndarray, offset: float = 0) -> Tie:
        return Tie(
            lidar_m=tuple(xyz),
            pixels={
                name: tuple(v.project(xyz + np.array([offset, 0, 0]))) for name, v in views.items()
            },
        )

    fixed = {f"p{i}": tie(p) for i, p in enumerate(points)}
    biased = {f"p{i}": tie(p, 0.025) for i, p in enumerate(points)}
    plan = Calibration(
        fit=fixed, check={"probe": tie(np.zeros(3))}, arcs=(CameraArc(first=0, last=4, fit=biased),)
    )
    reused = CameraArc(first=0, last=4, fit={**biased, "other_id": plan.check["probe"]})
    with pytest.raises(ValueError, match="Repeated LiDAR position"):
        _align(tmp_path, model, points, plan.model_copy(update={"arcs": (reused,)}))
    photos, report = _align(tmp_path, model, points, plan)
    assert report["sparse_track_distance_m"]["p50"] == pytest.approx(0)
    monkeypatch.setattr("dimos.real2sim.survey.prepare.sparse_tracks", lambda *_: np.array([]))
    without_tracks, partial = _align(tmp_path, model, points, plan)
    assert without_tracks == photos
    assert partial["sparse_track_distance_m"] is None
    assert photos.views[frames[0].image].center[0] == pytest.approx(-0.425)
    assert report["ties"]["probe"]["residual_m"] == pytest.approx(0.025)
    assert report["ties"]["p0"]["residual_m"] == pytest.approx(0, abs=1e-10)

    rejected = frames[2].image
    plan = plan.model_copy(update={"reject_views": {rejected: "incorrect camera pose"}})
    selected, review = _align(tmp_path, model, points, plan)
    assert set(selected.fit) == views.keys() - {rejected}
    assert {row["view"] for row in review["arcs"][0]["observations"]} == set(selected.fit)
    assert review["ties"]["probe"]["residual_m"] == pytest.approx(0.025)
    assert rejected in plan.fit["p0"].pixels
