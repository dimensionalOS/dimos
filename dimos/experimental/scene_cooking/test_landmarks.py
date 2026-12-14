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

"""Known metric baselines, optical projection and failures in video-based authoring."""

import hashlib
from pathlib import Path

import numpy as np
import pytest

from dimos.experimental.scene_cooking.landmarks import (
    CameraView,
    MetricLength,
    Pixel,
    Reconstruction,
    Review,
    Vec3,
    measure,
    review_regions,
    triangulate,
)


def cameras(baseline: float = 0.15) -> Reconstruction:
    return Reconstruction(
        video_sha256="b" * 64,
        clip_sha256="a" * 64,
        colmap="test",
        model_id=0,
        total_views=8,
        points=1000,
        rms_point_error_px=0.7,
        views={
            str(i): CameraView(
                center=((i - 4) * baseline, 0, 0),
                camera_from_world=((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                intrinsics=(500, 320, 240, -0.05),
                width=640,
                height=480,
            )
            for i in range(8)
        },
    )


def test_oblique_marker_uses_the_diagonals_in_an_undistorted_view() -> None:
    view = cameras().views["4"]
    center = np.array([0.3, -0.1, 2.0])
    right, up = np.array([0.34, 0.0, 0.36]), np.array([0.0, 0.35, 0.0])
    pixels = np.array(
        [view.project(center + a * right + b * up) for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
    )
    expected = view.project(center)
    assert np.linalg.norm(pixels.mean(axis=0) - expected) > 10
    np.testing.assert_allclose(view.quad_center(pixels), expected, atol=1e-8, rtol=0)
    with pytest.raises(ValueError, match="diagonals"):
        view.quad_center(np.ones((4, 2)))
    with pytest.raises(ValueError, match="outside"):
        view.quad_center(pixels - 600)


def project(model: Reconstruction, point: Vec3) -> dict[str, Pixel]:
    pixels = {}
    for name, camera in model.views.items():
        x, y, z = np.asarray(point) - camera.center
        f = 500 * (1 - 0.05 * (x * x + y * y) / (z * z))
        pixels[name] = (320 + f * x / z, 240 + f * y / z)
    return pixels


@pytest.fixture
def survey(tmp_path: Path) -> Review:
    model = cameras()
    data = model.model_dump_json().encode()
    (tmp_path / "cameras.json").write_bytes(data)
    marks = {"one": (0.0, 0.0, 3.0), "two": (0.5, 0.0, 3.0), "three": (0.0, 0.75, 3.0)}
    review = Review(
        camera_sha256=hashlib.sha256(data).hexdigest(),
        observations={name: project(model, xyz) for name, xyz in marks.items()},
        references=(MetricLength(start="one", end="two", length_m=1.0, source="measured rule"),),
    )
    (tmp_path / "review.json").write_text(review.model_dump_json())
    return review


def test_scale_from_one_edge_predicts_an_independent_length(tmp_path: Path, survey: Review) -> None:
    observation = measure(tmp_path)
    assert observation.metres_per_unit == pytest.approx(2)
    a = observation.landmarks["one"]
    b = observation.landmarks["three"]
    assert np.linalg.norm(np.asarray(b.position_m) - a.position_m) == pytest.approx(1.5)
    assert b.max_reprojection_px < 1e-6
    assert b.leave_one_out_m < 1e-6


def test_changed_camera_solution_invalidates_the_review(tmp_path: Path, survey: Review) -> None:
    (tmp_path / "cameras.json").write_text(cameras(0.2).model_dump_json())
    with pytest.raises(ValueError, match="different cameras"):
        measure(tmp_path)


def test_inconsistent_and_missing_scales_never_issue_metric_geometry(
    tmp_path: Path, survey: Review
) -> None:
    with pytest.raises(ValueError):
        Review.model_validate({**survey.model_dump(), "references": []})
    other = MetricLength(start="one", end="three", length_m=1.0, source="wrong ruler")
    conflict = survey.model_copy(update={"references": (*survey.references, other)})
    (tmp_path / "review.json").write_text(conflict.model_dump_json())
    with pytest.raises(ValueError, match="disagree"):
        measure(tmp_path)


def test_rotations_at_a_single_point_do_not_give_depth() -> None:
    model = cameras(0)
    with pytest.raises(ValueError, match="parallax"):
        triangulate(model, project(model, (0, 0, 3)))


def test_mislabeled_landmark_identifies_the_view_to_recheck() -> None:
    model = cameras()
    pixels = project(model, (0, 0, 3))
    pixels["3"] = (408, 249)
    with pytest.raises(ValueError, match="Recheck 3 "):
        triangulate(model, pixels)
    with pytest.raises(ValueError, match="Unregistered"):
        triangulate(model, {**pixels, "9": (320, 220)})


def test_two_disconnected_halves_do_not_form_a_reviewable_task() -> None:
    with pytest.raises(ValueError, match="8 of 16"):
        cameras().model_copy(update={"total_views": 16}).check()


def test_checked_ruler_cannot_pull_the_fit_towards_itself(tmp_path: Path, survey: Review) -> None:
    length = MetricLength(start="one", end="three", length_m=1.48, source="second measurement")
    path = tmp_path / "review.json"
    path.write_text(survey.model_copy(update={"checks": (length,)}).model_dump_json())
    survey_result = measure(tmp_path)
    assert survey_result.metres_per_unit == pytest.approx(2)
    assert survey_result.check_errors_m == pytest.approx((0.020,))
    wrong = length.model_copy(update={"length_m": 1.40})
    path.write_text(survey.model_copy(update={"checks": (wrong,)}).model_dump_json())
    with pytest.raises(ValueError, match=r"one to three differs by \+100.0 mm"):
        measure(tmp_path)


def test_same_ruler_in_reverse_cannot_be_a_check(survey: Review) -> None:
    opposite = survey.references[0].model_copy(update={"start": "two", "end": "one"})
    with pytest.raises(ValueError, match="different pair"):
        Review.model_validate({**survey.model_dump(), "checks": [opposite]})


def test_review_regions_exclude_anchors_and_do_not_establish_a_survey() -> None:
    model = cameras()
    truth = project(model, (0.13, 0.21, 3.2))
    anchors = {name: truth[name] for name in ("0", "7")}
    regions = review_regions(model, anchors)
    assert set(regions) == set(truth) - anchors.keys()
    for name, center in regions.items():
        assert all(coordinate % 10 == 0 for coordinate in center)
        assert np.max(np.abs(np.asarray(center) - truth[name])) <= 5
    with pytest.raises(ValueError, match="three registered"):
        triangulate(model, anchors)
    with pytest.raises(ValueError, match="two distinct"):
        review_regions(model, {"0": truth["0"]})
    with pytest.raises(ValueError, match="parallax"):
        review_regions(model, {name: truth[name] for name in ("0", "1")})


def test_projected_patches_skip_cameras_facing_the_wrong_way() -> None:
    model = cameras()
    marks = project(model, (0, 0, 3))
    model.views["4"] = model.views["4"].model_copy(
        update={"camera_from_world": ((-1, 0, 0), (0, 1, 0), (0, 0, -1))}
    )
    assert "4" not in review_regions(model, {i: marks[i] for i in ("0", "7")})


def test_unused_frame_does_not_change_triangulation_or_scale(
    tmp_path: Path, survey: Review
) -> None:
    marks = {
        name: {k: v for k, v in p.items() if k != "3"} for name, p in survey.observations.items()
    }
    path = tmp_path / "review.json"
    baseline = survey.model_copy(update={"observations": marks})
    path.write_text(baseline.model_dump_json())
    original = measure(tmp_path)
    assert "image_errors_px" not in original.model_dump()
    x, y = survey.observations["one"]["3"]
    check = {"3": {"one": (x + 1.0, y - 2.0)}}
    path.write_text(baseline.model_copy(update={"image_checks": check}).model_dump_json())
    result = measure(tmp_path)
    assert result.landmarks == original.landmarks
    assert result.metres_per_unit == original.metres_per_unit
    assert result.image_errors_px["3"]["one"] == pytest.approx(np.sqrt(5))
    assert result.review_sha256 != original.review_sha256
    check["3"]["one"] = (x + 9.0, y)
    path.write_text(baseline.model_copy(update={"image_checks": check}).model_dump_json())
    with pytest.raises(ValueError, match="one on 3 missed by 9.0 px"):
        measure(tmp_path)


@pytest.mark.parametrize(
    ("view", "code", "pixel", "why"),
    [
        ("1", "one", (300, 240), "already contributed"),
        ("9", "one", (300, 240), "Unregistered"),
        ("3", "absent", (300, 240), "known landmarks"),
        ("3", "one", (320, -1), "lies outside"),
    ],
)
def test_independent_pixels_require_an_unused_view(
    tmp_path: Path, survey: Review, view: str, code: str, pixel: Pixel, why: str
) -> None:
    # Even a different mark in the same frame counts as a used view.
    marks = {
        name: {k: v for k, v in p.items() if k != "3"} for name, p in survey.observations.items()
    }
    del marks["one"]["1"]
    trial = survey.model_copy(update={"observations": marks, "image_checks": {view: {code: pixel}}})
    (tmp_path / "review.json").write_text(trial.model_dump_json())
    with pytest.raises(ValueError, match=why):
        measure(tmp_path)
