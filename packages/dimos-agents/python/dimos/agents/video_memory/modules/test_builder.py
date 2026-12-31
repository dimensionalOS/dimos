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

from collections.abc import Iterator
from fractions import Fraction
import json
from pathlib import Path

import av
import numpy as np
import pytest

from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _image(ts: float, value: int) -> Image:
    rgb = np.full((10, 20, 3), value, dtype=np.uint8)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


@pytest.fixture
def builder(tmp_path: Path) -> Iterator[VideoMemoryBuilder]:
    module = VideoMemoryBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        fps=2.0,
        long_side=16,
        keyframe_group=2,
        keyframes_per_segment=2,
        embed_backend="hash",
    )
    yield module
    module.stop()


def test_builder_keeps_only_color_image_input() -> None:
    names = {stream.name for stream in VideoMemoryBuilder.module_info().inputs}
    assert names == {"color_image"}
    assert "odom" not in names
    assert "lidar" not in names


def test_builder_samples_the_stream_at_the_configured_fps(builder: VideoMemoryBuilder) -> None:
    kept = [
        builder.ingest_image(_image(0.0, 10)),
        builder.ingest_image(_image(0.2, 20)),
        builder.ingest_image(_image(0.5, 30)),
        builder.ingest_image(_image(1.0, 40)),
    ]
    assert kept == [0, None, 1, 2]
    snapshot = json.loads(builder.finish_library())
    assert snapshot["config"]["fps"] == 2.0
    assert snapshot["config"]["long_side"] == 16
    assert len(snapshot["frames"]) == 3


def test_builder_ingests_a_directory_of_recording_frames(
    builder: VideoMemoryBuilder, tmp_path: Path
) -> None:
    frames_dir = tmp_path / "src"
    frames_dir.mkdir()
    for index in range(4):
        jpeg = _image(float(index), 15 + index).to_jpeg_bytes(quality=80)
        (frames_dir / f"{index:05d}.jpg").write_bytes(jpeg)
    result = json.loads(builder.ingest_frames_dir(str(frames_dir)))
    assert result["frames"] == 4
    snapshot = json.loads(builder.library_snapshot())
    assert len(snapshot["frames"]) == 4
    hits = json.loads(builder.search_memory("segment"))
    assert hits
    looked = json.loads(builder.look_memory_frames(k=1))
    assert looked[0]["frame_id"] == 0
    assert builder.frame_jpeg_b64(0)


def _write_video(path: Path, frames: int, fps: int) -> None:
    container = av.open(str(path), mode="w")
    stream = container.add_stream("mpeg4", rate=fps)
    stream.width = 16
    stream.height = 16
    stream.pix_fmt = "yuv420p"
    stream.time_base = Fraction(1, fps)
    for index in range(frames):
        rgb = np.full((16, 16, 3), 20 + index, dtype=np.uint8)
        frame = av.VideoFrame.from_ndarray(rgb, format="rgb24").reformat(format="yuv420p")
        frame.pts = index
        for packet in stream.encode(frame):
            container.mux(packet)
    for packet in stream.encode():
        container.mux(packet)
    container.close()


def test_builder_ingests_a_video_file(builder: VideoMemoryBuilder, tmp_path: Path) -> None:
    video_path = tmp_path / "clip.mp4"
    _write_video(video_path, frames=8, fps=4)
    result = json.loads(builder.ingest_video(str(video_path)))
    assert result["frames"] >= 3
    snapshot = json.loads(builder.library_snapshot())
    assert snapshot["config"]["extract_tool"] == "pyav"
    assert len(snapshot["frames"]) == result["frames"]
