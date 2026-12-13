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
pytest.importorskip("pycolmap")
from dimos.experimental.scene_cooking.test_landmarks import cameras, project
from dimos.experimental.scene_cooking.video import (
    Clip,
    VideoFrame,
    extract_views,
    reconstruct,
    review_sheet,
    sha256,
)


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


@pytest.mark.parametrize("changed", ["anchor", "review", "clip"])
def test_review_shows_real_pixels_and_checks_source_identity(tmp_path: Path, changed: str) -> None:
    folder = tmp_path / "images"
    folder.mkdir()
    model = cameras()
    images = {f"frame_{i:08d}.jpg": view for i, view in enumerate(model.views.values())}
    frames = []
    for i, name in enumerate(images):
        path = folder / name
        assert cv2.imwrite(str(path), np.full((480, 640, 3), i * 20, np.uint8))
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
    truth = project(model, (0.1, 0, 3))
    anchors = {"corner": {frames[i].image: truth[frames[i].image] for i in (0, -1)}}
    selected = [frames[i].image for i in (0, 2, 4)]
    result = review_sheet(tmp_path, anchors, selected)
    anchor, second, fourth = np.hsplit(result, 3)
    assert np.all(second[100:120, 100:120] == 40)
    assert np.all(fourth[100:120, 100:120] == 80)
    assert not np.all(anchor[100:120, 100:120] == 0)
    if changed == "clip":
        manifest.write_bytes(raw + b" ")
    else:
        (folder / frames[-1 if changed == "anchor" else 4].image).write_bytes(b"altered")
    with pytest.raises(ValueError, match="different selection|bytes have changed"):
        review_sheet(tmp_path, anchors, selected)
