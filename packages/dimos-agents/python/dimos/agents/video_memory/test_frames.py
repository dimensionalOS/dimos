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

from fractions import Fraction
from pathlib import Path

import av
import numpy as np
import pytest

from dimos.agents.video_memory.config import VideoMemoryLibraryConfig
from dimos.agents.video_memory.frames import iter_video_frames


def _write_video(path: Path, frames: int, fps: int) -> None:
    with av.open(str(path), mode="w") as container:
        stream = container.add_stream("mpeg4", rate=fps)
        stream.width = 16
        stream.height = 16
        stream.pix_fmt = "yuv420p"
        stream.time_base = Fraction(1, fps)
        for index in range(frames):
            rgb = np.full((16, 16, 3), 20 + (index % 200), dtype=np.uint8)
            frame = av.VideoFrame.from_ndarray(rgb, format="rgb24").reformat(format="yuv420p")
            frame.pts = index
            for packet in stream.encode(frame):
                container.mux(packet)
        for packet in stream.encode():
            container.mux(packet)


def test_missing_presentation_timestamps_still_yield_later_frames(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    video_path = tmp_path / "clip.mp4"
    _write_video(video_path, frames=30, fps=10)
    real_open = av.open

    class _Frame:
        def __init__(self, frame: av.VideoFrame) -> None:
            self._frame = frame
            self.time = None

        def to_ndarray(self, format: str) -> np.ndarray:
            return self._frame.to_ndarray(format=format)

    class _Container:
        def __init__(self, container: av.container.InputContainer) -> None:
            self._container = container
            self.streams = container.streams

        def decode(self, video: int = 0):
            for frame in self._container.decode(video=video):
                yield _Frame(frame)

        def __enter__(self) -> "_Container":
            return self

        def __exit__(self, *_args: object) -> None:
            self._container.close()

    def open_without_timestamps(path: str, *args: object, **kwargs: object) -> _Container:
        return _Container(real_open(path, *args, **kwargs))

    monkeypatch.setattr(av, "open", open_without_timestamps)
    stamps = [
        stamp
        for stamp, _image in iter_video_frames(
            video_path, VideoMemoryLibraryConfig(fps=2.0, long_side=16)
        )
    ]
    assert stamps[0] == 0.0
    assert len(stamps) >= 5
    assert stamps[-1] > stamps[0]
