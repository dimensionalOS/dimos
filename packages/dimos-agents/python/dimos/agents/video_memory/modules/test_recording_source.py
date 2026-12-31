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
from pathlib import Path

import numpy as np
import pytest

from dimos.agents.video_memory.modules.recording_source import VideoRecordingSource
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _write_jpeg(path: Path, value: int) -> None:
    rgb = np.full((8, 8, 3), value, dtype=np.uint8)
    image = Image.from_numpy(rgb, format=ImageFormat.RGB, ts=0.0)
    path.write_bytes(image.to_jpeg_bytes(quality=80))


@pytest.fixture
def source(tmp_path: Path) -> Iterator[VideoRecordingSource]:
    frames_dir = tmp_path / "frames"
    frames_dir.mkdir()
    _write_jpeg(frames_dir / "00000.jpg", 11)
    _write_jpeg(frames_dir / "00001.jpg", 22)
    module = VideoRecordingSource(frames_dir=str(frames_dir), fps=2.0)
    yield module
    module.stop()


def test_recording_source_publishes_frame_files(source: VideoRecordingSource) -> None:
    seen: list[Image] = []
    source.color_image.subscribe(seen.append)
    count = source.publish_recording()
    assert count == 2
    assert [round(image.ts, 3) for image in seen] == [0.0, 0.5]
    assert seen[0].width == 8
    assert seen[1].height == 8
