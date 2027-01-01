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

"""Sample, resize, and read recording frames using the library config."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.agents.video_memory.config import VideoMemoryLibraryConfig
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

_SAMPLE_SLACK_S = 1e-3
_JPEG_SUFFIXES = {".jpg", ".jpeg"}
# Image LCM decode replaces stamps below one second with wall time.
RECORDING_STAMP_ORIGIN_S = 1.0


def resize_to_long_side(image: Image, config: VideoMemoryLibraryConfig) -> Image:
    longest = max(image.width, image.height)
    if longest <= config.long_side:
        return image
    fitted, _scale = image.resize_to_fit(config.long_side, config.long_side)
    return fitted


def jpeg_bytes(image: Image, config: VideoMemoryLibraryConfig) -> bytes:
    return resize_to_long_side(image, config).to_jpeg_bytes(quality=config.jpeg_quality)


def sharpness(image: Image) -> float:
    gray = image.to_rgb().data.astype(np.float32).mean(axis=2)
    if gray.shape[0] < 3 or gray.shape[1] < 3:
        return 0.0
    lap: NDArray[np.float32] = (
        -4 * gray[1:-1, 1:-1] + gray[:-2, 1:-1] + gray[2:, 1:-1] + gray[1:-1, :-2] + gray[1:-1, 2:]
    )
    return float(lap.var())


def should_sample(ts: float, last_kept_ts: float | None, config: VideoMemoryLibraryConfig) -> bool:
    if last_kept_ts is None:
        return True
    return ts + _SAMPLE_SLACK_S >= last_kept_ts + config.frame_interval_s


def pick_keyframe_index(scores: list[float]) -> int:
    if not scores:
        raise ValueError("keyframe group is empty")
    best = 0
    for index, score in enumerate(scores):
        if score > scores[best]:
            best = index
    return best


def iter_frame_dir(
    directory: str | Path, config: VideoMemoryLibraryConfig
) -> Iterator[tuple[float, Image]]:
    root = Path(directory)
    files = sorted(
        path for path in root.iterdir() if path.is_file() and path.suffix.lower() in _JPEG_SUFFIXES
    )
    for index, path in enumerate(files):
        image = Image.from_file(path, format=ImageFormat.RGB)
        yield config.seconds(index), image


def iter_video_frames(
    path: str | Path, config: VideoMemoryLibraryConfig
) -> Iterator[tuple[float, Image]]:
    if config.extract_tool != "pyav":
        raise ValueError(f"extract_tool {config.extract_tool!r} is not pyav")
    import av

    next_t = 0.0
    last_t = 0.0
    frame_index = 0
    with av.open(str(path)) as container:
        stream = container.streams.video[0]
        rate = float(stream.average_rate) if stream.average_rate else 0.0
        step = 1.0 / rate if rate > 0.0 else config.frame_interval_s
        for frame in container.decode(video=0):
            if frame.time is not None:
                stamp = float(frame.time)
            elif frame_index == 0:
                stamp = 0.0
            else:
                stamp = last_t + step
            last_t = stamp
            frame_index += 1
            if stamp + _SAMPLE_SLACK_S < next_t:
                continue
            rgb = frame.to_ndarray(format="rgb24")
            image = Image.from_numpy(rgb, format=ImageFormat.RGB, ts=stamp)
            yield stamp, image
            next_t += config.frame_interval_s
