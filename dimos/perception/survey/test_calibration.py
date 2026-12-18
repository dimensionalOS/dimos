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

from pathlib import Path

import cv2
import numpy as np
import pytest

pytest.importorskip("av")
from dimos.perception.survey.calibration import Anchors, PhotoSet, detect_corners, marker_frame
from dimos.perception.survey.landmarks import CameraView, Pixel, Reconstruction
from dimos.perception.survey.video import Clip, VideoFrame, recover, sha256


def _solution() -> Reconstruction:
    views = {
        f"frame_{i:08d}.jpg": CameraView(
            center=(float(x), 0, 1.3),
            camera_from_world=((1, 0, 0), (0, -1, 0), (0, 0, -1)),
            intrinsics=(800.0, 512.0, 384.0, 0.02),
            width=1024,
            height=768,
        )
        for i, x in enumerate(np.linspace(-0.32, 0.32, 9))
    }
    return Reconstruction(
        video_sha256="b" * 64,
        clip_sha256="a" * 64,
        colmap="synthetic",
        model_id=0,
        total_views=9,
        points=120,
        rms_point_error_px=0.1,
        views=views,
    )


def _marks(solution: Reconstruction) -> dict[int, dict[str, tuple[Pixel, ...]]]:
    return {
        i: {
            n: tuple(
                tuple(v.project(np.array([x + a * r, b * r, 0.0])))
                for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))
            )
            for n, v in solution.views.items()
        }
        for i, x, r in ((11, 0.0, 0.05), (10, 0.26, 0.055))
    }


def test_scale_does_not_constrain_verification_or_hide_outliers(tmp_path: Path) -> None:
    model = _solution()
    anchors = Anchors(
        family="DICT_APRILTAG_36h11", reference=11, width_m=0.10, verify=10, verify_width_m=0.10
    )
    marks = _marks(model)
    first = next(iter(model.views))
    marks[11][first] = tuple((x + 15, y) for x, y in marks[11][first])
    fit = marker_frame(model, "1" * 64, anchors, marks)
    assert fit.check_error_m == pytest.approx(0.01)
    assert fit.markers[11].rejected_px[first] > 10
    assert len(fit.markers[11].observations) == 9
    assert fit.scale == pytest.approx(1.0)
    assert np.linalg.det(fit.axes) == pytest.approx(1.0)
    assert np.allclose(fit.transform(np.array([0.26, 0.0, 0.0])), [0.26, 0, 0])
    photos = PhotoSet(
        clip_sha256=model.clip_sha256,
        views=model.views,
        fit=tuple(model.views),
        check=(),
        frame=fit,
    )
    (tmp_path / "cameras.json").write_text("{}")
    with pytest.raises(ValueError, match="revision changed"):
        photos.frames(tmp_path)


def test_missing_scale_poor_overlap_or_insufficient_tag_views() -> None:
    with pytest.raises(ValueError, match="width_m"):
        Anchors.model_validate(
            dict(family="DICT_APRILTAG_36h11", reference=11, verify=10, verify_width_m=0.1)
        )
    model = _solution()
    with pytest.raises(ValueError, match="share one reconstruction"):
        model.model_copy(update={"total_views": 30}).check()
    anchors = Anchors(
        family="DICT_APRILTAG_36h11", reference=11, width_m=0.10, verify=10, verify_width_m=0.10
    )
    marks = _marks(model)
    marks[10] = dict(list(marks[10].items())[:2])
    with pytest.raises(ValueError, match="Marker 10: need three"):
        marker_frame(model, "1" * 64, anchors, marks)


def test_wrong_family_has_no_scale(tmp_path: Path) -> None:
    model = _solution()
    directory = tmp_path / "images"
    directory.mkdir()
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    tag = np.pad(cv2.aruco.generateImageMarker(d, 11, 120), 60, constant_values=255)
    for name in model.views:
        assert cv2.imwrite(str(directory / name), tag)
    anchors = Anchors(
        family="DICT_APRILTAG_36h11", reference=11, width_m=0.10, verify=10, verify_width_m=0.10
    )
    wrong = detect_corners(tmp_path, model, anchors)
    with pytest.raises(ValueError, match="Check family"):
        marker_frame(model, "1" * 64, anchors, wrong)
    assert (
        len(
            detect_corners(tmp_path, model, anchors.model_copy(update={"family": "DICT_4X4_50"}))[
                11
            ]
        )
        == 9
    )


def test_missing_check_image_is_never_counted_and_retry_keeps_source(tmp_path: Path) -> None:
    model = _solution()
    names = tuple(model.views)
    image = tmp_path / "images" / names[0]
    image.parent.mkdir()
    image.write_bytes(b"fixture")
    clip = Clip(
        sha256=model.video_sha256,
        width=1024,
        height=768,
        rotation_deg=0,
        requested_hz=3,
        frames=(
            VideoFrame(
                image=names[0], sha256=sha256(image), frame_index=0, timestamp_s=0, sharpness=1
            ),
        ),
    )
    manifest = tmp_path / "clip.json"
    manifest.write_text(clip.model_dump_json())
    photos = PhotoSet(
        clip_sha256=sha256(manifest), views=model.views, fit=names[:-1], check=(names[-1],)
    )
    with pytest.raises(ValueError, match="Unknown source image"):
        photos.frames(tmp_path)
    cameras = tmp_path / "cameras.json"
    original = model.model_copy(update={"clip_sha256": sha256(manifest)}).model_dump_json()
    cameras.write_text(original)
    target = tmp_path / "retry"
    with pytest.raises(ValueError, match="original feature database"):
        recover(tmp_path, target)
    image.write_bytes(b"mutated")
    with pytest.raises(ValueError, match="image bytes have changed"):
        recover(tmp_path, target)
    assert not target.exists()
    assert cameras.read_text() == original
