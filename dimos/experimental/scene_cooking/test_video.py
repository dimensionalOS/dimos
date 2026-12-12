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

import numpy as np
import pytest

av = pytest.importorskip("av")
pytest.importorskip("pycolmap")
from dimos.experimental.scene_cooking.video import extract_views, reconstruct, sha256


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
