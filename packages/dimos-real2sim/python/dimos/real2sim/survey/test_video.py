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

"""Exercise the optional camera preparation dependency on a decoded clip."""

from concurrent.futures import ProcessPoolExecutor
from importlib import resources
from importlib.util import find_spec
import json
import os
from pathlib import Path
import re
import subprocess
import sys

import cv2
import numpy as np
import pytest

av = pytest.importorskip("av")
from dimos.real2sim.survey.landmarks import MetricLength, Reconstruction, Review
from dimos.real2sim.survey.registration import CameraIntrinsics
from dimos.real2sim.survey.test_landmarks import cameras, project
from dimos.real2sim.survey.video import (
    Clip,
    VideoFrame,
    _bridges,
    colmap_lens,
    extract_views,
    fit_review,
    fit_review_summary,
    load_colmap,
    marker_review,
    reconstruct,
    review_sheet,
    sha256,
)


@pytest.mark.skipif(find_spec("pycolmap") is None, reason="No pycolmap wheel on this platform")
@pytest.mark.parametrize("scale", [1.0, 0.125])
def test_fit_review_exposes_a_low_error_excursion_without_changing_coverage(
    colmap_worker: ProcessPoolExecutor, tmp_path: Path, scale: float
) -> None:
    colmap_worker.submit(_fit_excursion, tmp_path, scale).result()


def _fit_excursion(tmp_path: Path, scale: float) -> None:
    clip = Clip(
        sha256="0" * 64,
        frames=tuple(
            VideoFrame(
                image=f"frame_{i:08d}.jpg",
                frame_index=i,
                timestamp_s=t,
                sharpness=i,
                sha256="0" * 64,
            )
            for i, t in enumerate((0, 1, 1.5, 2, 4, 4.5, 5))
        ),
        width=800,
        height=600,
        rotation_deg=0,
        requested_hz=2,
    )
    pc = load_colmap()
    scene = pc.Reconstruction()
    scene.add_camera_with_trivial_rig(
        pc.Camera.create_from_model_name(1, "SIMPLE_RADIAL", 640, 800, 600)
    )
    # Database image IDs run backwards. One frame is missing from the fit.
    for i, x in ((0, 0), (1, 1), (3, 2), (4, 72), (5, 4), (6, 5)):
        image = pc.Image(
            name=clip.frames[i].image, keypoints=np.zeros((3, 2)), camera_id=1, image_id=7 - i
        )
        scene.add_image_with_trivial_frame(image, pc.Rigid3d(pc.Rotation3d(), [-x * scale, 0, 0]))
    # The distant point has low stored error but no support before the excursion.
    near = (0, 1, 3, 5, 6)
    for k, (z, observers) in enumerate(((4, near), (4, near), (400, (4, 5, 6)))):
        track = pc.Track([pc.TrackElement(7 - i, k) for i in observers])
        point_id = scene.add_point3D([k, 0, z * scale], track)
        scene.point3D(point_id).error = 0.25

    review = fit_review(clip, scene)
    (tmp_path / "fit-review.json").write_text(json.dumps(review, allow_nan=False))
    summary = fit_review_summary(tmp_path / "fit-review.json")

    names = [f.image for f in clip.frames]
    assert review["selected"] == 7
    assert review["registered"] == scene.num_reg_images() == 6
    assert review["unregistered"] == [names[2]]
    assert review["median_optical_z"] == 4 * scale
    assert summary["deepest"] == {"image": names[4], "depth_ratio": 100}
    row = review["views"][names[4]]
    assert row["median_point_error_px"] == 0.25
    assert row["tracks"] == 1
    assert row["earlier_peers"] == 0
    assert row["later_peers"] == row["peer_views"] == 2
    assert summary["no_shared_tracks"] == [[names[3], names[4]]]
    assert summary["largest_step"]["step"] == 70 * scale
    assert summary["largest_step"]["speed"] == 35 * scale
    assert summary["fastest_step"]["speed"] == 136 * scale
    assert summary["fastest_step"]["shared_tracks"] == 1


def test_distant_recovery_uses_the_registered_index_on_both_sides() -> None:
    names = list("abcdefgh")
    pairs = list(_bridges(names, set(names[1:-1]), window=1, stride=3))
    assert pairs == [("b", "a"), ("e", "a"), ("h", "b"), ("h", "e"), ("h", "g")]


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


@pytest.mark.parametrize("width", [160, 4112])
def test_review_native_resolution_and_exact_time_boundaries(tmp_path: Path, width: int) -> None:
    movie = tmp_path / "capture.nut"
    with av.open(str(movie), "w") as stream:
        channel = stream.add_stream("ffv1", rate=30)
        channel.width, channel.height = width, 64
        channel.pix_fmt = "yuv420p"
        for index in range(11):
            frame = av.VideoFrame.from_ndarray(np.zeros((64, width, 3), np.uint8), format="rgb24")
            frame.pts = 3000 + index
            stream.mux(channel.encode(frame))
        stream.mux(channel.encode())
    clip = extract_views(movie, tmp_path / "fit", max_size=0)
    reserved = extract_views(movie, tmp_path / "review", max_size=clip.width, include=((0, 10),))
    assert clip.frames[0].timestamp_s == 100
    assert [frame.frame_index for frame in reserved.frames] == [0, 10]
    assert reserved.width == width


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


def test_refinement_preserves_fit_winners_and_reserved_schedule(tmp_path: Path) -> None:
    movie = tmp_path / "turn.nut"
    with av.open(str(movie), "w") as stream:
        channel = stream.add_stream("ffv1", rate=12)
        channel.width, channel.height = 160, 64
        channel.pix_fmt = "yuv420p"
        for index in range(36):
            pixels = np.zeros((64, 160, 3), dtype=np.uint8)
            pixels[:, ::4] = index * 6
            frame = av.VideoFrame.from_ndarray(pixels, format="rgb24")
            frame.pts = 3000 + index
            stream.mux(channel.encode(frame))
        stream.mux(channel.encode())

    excluded = ((4, 7), (25, 29))
    base = extract_views(movie, tmp_path / "base", hz=2, exclude=excluded)
    refined = extract_views(
        movie,
        tmp_path / "dense",
        hz=2,
        exclude=excluded,
        refine=((1, 13), (11, 33)),
        subdivisions=3,
    )
    held = extract_views(
        movie, tmp_path / "held", hz=refined.requested_hz, include=refined.excluded
    )

    assert [f.frame_index for f in base.frames] == [3, 11, 17, 23, 24, 35]
    assert set(base.frames) <= set(refined.frames)
    expected = [1, 3, 9, 11, 13, 15, 17, 19, 21, 23, 24, 31, 33, 35]
    assert [f.frame_index for f in refined.frames] == expected
    assert [f.frame_index for f in held.frames] == [5, 7, 29]
    assert {f.sha256 for f in refined.frames} == {
        sha256(path) for path in (tmp_path / "dense" / "images").glob("*.jpg")
    }
    assert {f.sha256 for f in refined.frames}.isdisjoint(f.sha256 for f in held.frames)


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


@pytest.mark.self_hosted
@pytest.mark.skipif(find_spec("pycolmap") is None, reason="No pycolmap wheel on this platform")
def test_phone_walkthrough_measures_markers_and_places_reserved_views(tmp_path: Path) -> None:
    """Run the published commands outside the checkout using the installed CLI and library."""
    guide = resources.files("dimos.real2sim.survey").joinpath("VIDEO.md").read_text()
    commands = re.findall(r"^```sh\n(.*?)^```$", guide, flags=re.MULTILINE | re.DOTALL)
    subprocess.run(
        ["sh", "-e"],
        input="\n".join(commands),
        text=True,
        cwd=tmp_path,
        env={
            **os.environ,
            "PATH": f"{Path(sys.executable).parent}{os.pathsep}{os.environ['PATH']}",
        },
        check=True,
    )

    fit = json.loads((tmp_path / "fit/fit-review.json").read_bytes())
    assert fit["selected"] == fit["registered"] == 16
    tags = json.loads((tmp_path / "tags/survey.json").read_bytes())
    assert tags["alignment"]["check_error_m"] == pytest.approx(0, abs=0.003)
    survey = json.loads((tmp_path / "survey/survey.json").read_bytes())
    alignment = survey["alignment"]
    assert alignment["measurement"]["check_errors_m"] == pytest.approx([0], abs=0.003)
    assert alignment["landmarks_m"]["back"] == pytest.approx([-0.07, 0.07, 0], abs=0.003)
    registration = json.loads((tmp_path / "heldout/registration.json").read_bytes())
    assert registration["registered"] == registration["requested"] == 4
