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

"""Exercise the optional camera preparation dependency on a decoded clip."""

from pathlib import Path

import cv2
import numpy as np
import pytest

av = pytest.importorskip("av")
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.survey.landmarks import MetricLength, Reconstruction, Review, measure
from dimos.perception.survey.tabletop import RIM, TABLE, fit_table
from dimos.perception.survey.test_landmarks import cameras, project
from dimos.perception.survey.video import (
    Clip,
    VideoFrame,
    colmap_lens,
    extract_views,
    marker_review,
    reconstruct,
    review_sheet,
    review_table,
    sha256,
    verify_fixture,
)


def test_fixed_lens_uses_pixel_centres_and_disallows_silent_projection_changes() -> None:
    lens = CameraIntrinsics(
        width=800, height=600, fx=640, fy=640, cx=415.5, cy=293.5, distortion=(-0.16, 0, 0, 0, 0)
    )
    assert colmap_lens(lens, 800, 600) == (640.0, 416.0, 294.0, -0.16)
    with pytest.raises(ValueError, match="upright"):
        colmap_lens(lens, 600, 800)
    for change in ({"fy": 632}, {"distortion": (0, 0.1, 0, 0, 0)}):
        with pytest.raises(ValueError, match="SIMPLE_RADIAL"):
            colmap_lens(lens.model_copy(update=change), 800, 600)


def test_keep_best_frames_at_source_times_and_reject_mutated_views(tmp_path: Path) -> None:
    movie = tmp_path / "camera.mkv"
    with av.open(str(movie), "w") as stream:
        channel = stream.add_stream("ffv1", rate=12)
        channel.width, channel.height = 480, 320
        channel.pix_fmt = "yuv420p"
        for index in range(24):
            pixels = np.zeros((320, 480, 3), dtype=np.uint8)
            if index % 3 == 1:
                pixels[:, ::4] = 255
            stream.mux(channel.encode(av.VideoFrame.from_ndarray(pixels, format="rgb24")))
        stream.mux(channel.encode())
    folder = tmp_path / "capture"
    result = extract_views(movie, folder, hz=4)
    assert [row.frame_index for row in result.frames] == list(range(1, 24, 3))
    assert result.frames[1].timestamp_s == pytest.approx(4 / 12, abs=0.001)
    assert result.sha256 == sha256(movie)
    first = folder / "images" / result.frames[0].image
    with pytest.raises(FileExistsError):
        extract_views(movie, folder)
    first.write_bytes(b"changed")
    with pytest.raises(ValueError, match="bytes have changed"):
        reconstruct(folder)


def _review_clip(
    tmp_path: Path, markers: tuple[int, ...] = ()
) -> tuple[Reconstruction, tuple[VideoFrame, ...]]:
    folder = tmp_path / "images"
    folder.mkdir()
    model = cameras()
    images = {f"frame_{i:08d}.jpg": view for i, view in enumerate(model.views.values())}
    if markers:
        # These squares are drawn directly in the raster without a lens.
        images = {
            key: view.model_copy(update={"intrinsics": (*view.intrinsics[:3], 0.0)})
            for key, view in images.items()
        }
    frames = []
    for i, name in enumerate(images):
        path = folder / name
        pixels = np.full((480, 640, 3), 255 if markers else i * 20, np.uint8)
        for column, marker in enumerate(markers):
            x = 56 + 144 * column
            tag = cv2.aruco.generateImageMarker(
                cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), marker, 96
            )
            pixels[192:288, x : x + 96] = tag[:, :, None]
        assert cv2.imwrite(str(path), pixels)
        frames.append(
            VideoFrame(
                image=name, sha256=sha256(path), frame_index=i, timestamp_s=i * 0.25, sharpness=0
            )
        )
    clip = Clip(
        sha256=model.video_sha256,
        frames=tuple(frames),
        width=640,
        height=480,
        rotation_deg=0,
        requested_hz=4,
    )
    raw = clip.model_dump_json().encode()
    manifest = tmp_path / "clip.json"
    manifest.write_bytes(raw)
    model = model.model_copy(update={"views": images, "clip_sha256": sha256(manifest)})
    (tmp_path / "cameras.json").write_text(model.model_dump_json())
    return model, clip.frames


def test_marker_observations_keep_check_views_separate_and_require_original_images(
    tmp_path: Path,
) -> None:
    _, frames = _review_clip(tmp_path, (17, 7, 23, 31))
    withheld = (frames[0].image, frames[-1].image)

    def detect() -> Review:
        return marker_review(
            tmp_path,
            {17: "a", 7: "b", 23: "c"},
            references=(MetricLength(start="a", end="b", length_m=0.5, source="ruler"),),
            checks=(MetricLength(start="a", end="c", length_m=1.0, source="tape"),),
            check_views=withheld,
        )

    draft = detect()
    assert set(draft.observations) == {"a", "b", "c"}
    assert set(draft.image_checks) == set(withheld)
    for label, x in zip(("a", "b", "c"), (104, 248, 392), strict=True):
        assert set(draft.observations[label]) == {f.image for f in frames[1:-1]}
        np.testing.assert_allclose(draft.image_checks[withheld[0]][label], (x, 240), atol=0.2)
    assert draft.camera_sha256 == sha256(tmp_path / "cameras.json")
    assert not (tmp_path / "review.json").exists()
    (tmp_path / "images" / frames[3].image).write_bytes(b"edited")
    with pytest.raises(ValueError, match="bytes have changed"):
        detect()


@pytest.mark.parametrize(
    ("markers", "reason"), [((3, 5, 5, 6), "multiple markers"), ((3, 5), "three registered views")]
)
def test_marker_review_refuses_conflicting_or_missing_labels(
    tmp_path: Path, markers: tuple[int, ...], reason: str
) -> None:
    _, frames = _review_clip(tmp_path, markers)
    with pytest.raises(ValueError, match=reason):
        marker_review(
            tmp_path,
            {3: "front", 5: "back", 6: "foot"},
            references=(MetricLength(start="front", end="back", length_m=1, source="ruler"),),
            checks=(MetricLength(start="front", end="foot", length_m=0.7, source="tape"),),
            check_views=(frames[-1].image,),
        )


@pytest.mark.parametrize("changed", ["anchor", "review", "clip"])
def test_review_shows_real_pixels_and_checks_source_identity(tmp_path: Path, changed: str) -> None:
    model, frames = _review_clip(tmp_path)
    truth = project(model, (0.1, 0, 3))
    anchors = {"corner": {frames[i].image: truth[frames[i].image] for i in (0, -1)}}
    selected = [frames[i].image for i in (0, 2, 4)]
    result = review_sheet(tmp_path, anchors, selected)
    anchor, second, fourth = np.hsplit(result, 3)
    assert np.all(second[100:120, 100:120] == 40)
    assert np.all(fourth[100:120, 100:120] == 80)
    assert not np.all(anchor[100:120, 100:120] == 0)
    if changed == "clip":
        manifest = tmp_path / "clip.json"
        manifest.write_bytes(manifest.read_bytes() + b" ")
    else:
        (tmp_path / "images" / frames[-1 if changed == "anchor" else 4].image).write_bytes(
            b"altered"
        )
    with pytest.raises(ValueError, match="different selection|bytes have changed"):
        review_sheet(tmp_path, anchors, selected)


def test_checked_table_overlay_refuses_stale_inputs(tmp_path: Path) -> None:
    model, frames = _review_clip(tmp_path)
    image = frames[3].image
    # Camera sees the worktop from above. Its positive depth points down.
    points = {"foot_left": (0.45, 0.3, 3.72), "foot_right": (0.45, -0.3, 3.72)}
    for names, x, dx, dy, z in [(TABLE, 0, 0.65, 0.45, 3), (RIM, 0.32, 0.15, 0.10, 2.85)]:
        corners = [(x + dx, dy, z), (x + dx, -dy, z), (x - dx, -dy, z), (x - dx, dy, z)]
        points.update(zip(names, corners, strict=True))
    points["mug"] = (0.0, 0.30, 2.9)
    clicks = {name: project(model, xyz) for name, xyz in points.items()}
    checks = {name: marks.pop(image) for name, marks in clicks.items()}
    review = Review(
        camera_sha256=sha256(tmp_path / "cameras.json"),
        observations=clicks,
        references=(
            MetricLength(start="near_left", end="near_right", length_m=0.9, source="tape"),
        ),
        image_checks={image: checks},
    )
    (tmp_path / "review.json").write_text(review.model_dump_json())
    path = tmp_path / "survey.json"
    path.write_text(measure(tmp_path).model_dump_json())
    fixture = fit_table(path, clear_interval_m=(-0.15, 0.0), review="Flat test fixture")
    errors = verify_fixture(tmp_path, fixture, max_error_px=0.1)
    assert set(errors[image]) == set(TABLE + RIM)
    # Preserve the exact same triangulated marks but give the simulation
    # a slightly wider rigid object. Only the proxy check can catch this.
    wider = fit_table(
        path, clear_interval_m=(-0.15, 0.0), review=fixture.review, tote_m=(0.305, 0.20, 0.15)
    )
    with pytest.raises(ValueError, match="Proxy corner rim_"):
        verify_fixture(tmp_path, wider, max_error_px=0.1)
    overlay = review_table(tmp_path, image, fixture)
    assert overlay.shape[0] > 480 and overlay.shape[1:] == (640, 3)
    x, y = checks["rim_a"]
    row, col = int(y), int(x)
    assert (overlay[-480:][row - 3 : row + 4, col - 3 : col + 4] > 100).any()
    cluttered = fit_table(
        path,
        clear_interval_m=(-0.15, 0.0),
        review=fixture.review,
        obstacles_m={"mug": (0.18, 0.12, 0.12)},
    )
    marked = review_table(tmp_path, image, cluttered)
    assert np.count_nonzero(marked != overlay) > 400
    moved = cluttered.obstacles[0].model_copy(update={"offset_m": (-0.15, -0.30)})
    with pytest.raises(ValueError, match="match the checked survey"):
        review_table(tmp_path, image, cluttered.model_copy(update={"obstacles": (moved,)}))
    with pytest.raises(ValueError, match="independent image"):
        review_table(tmp_path, frames[0].image, fixture)
    with pytest.raises(ValueError, match="match the checked survey"):
        review_table(tmp_path, image, fixture.model_copy(update={"yaw_rad": 0.5}))
    (tmp_path / "images" / image).write_bytes(b"altered")
    with pytest.raises(ValueError, match="bytes have changed"):
        review_table(tmp_path, image, fixture)
