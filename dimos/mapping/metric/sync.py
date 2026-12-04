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

"""Pair one OpenEQA ScanNet walk into frames of color, depth, and pose.

A scene directory (or a tar of that directory) holds, per frame ``NNNNNN``:

- ``NNNNNN-rgb.png``
- ``NNNNNN-depth.png`` (uint16 millimeters)
- ``NNNNNN.txt`` (4x4 camera-to-world matrix)

``intrinsic_color.txt`` and ``intrinsic_depth.txt`` are the matching 4x4
intrinsics. ``extrinsic_color.txt`` and ``extrinsic_depth.txt``, when present,
take that camera into the pose frame; a missing file is identity. ScanNet
records at 30 Hz, and this extract starts at frame 0, so
frame ``i`` is at ``i / 30`` seconds. A frame missing depth is skipped.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
import tarfile
from typing import Protocol

import cv2
import numpy as np
from numpy.typing import NDArray
from typing_extensions import Self

from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

SCANNET_FPS = 30.0

_COLOR_NAME = re.compile(r"^(\d+)-rgb\.png$")
_DEPTH_NAME = re.compile(r"^(\d+)-depth\.png$")
_POSE_NAME = re.compile(r"^(\d+)\.txt$")
_COLOR_INTRINSIC = "intrinsic_color.txt"
_DEPTH_INTRINSIC = "intrinsic_depth.txt"
_COLOR_EXTRINSIC = "extrinsic_color.txt"
_DEPTH_EXTRINSIC = "extrinsic_depth.txt"


@dataclass(frozen=True)
class SyncedFrame:
    """One frame whose color, depth, and pose share an index."""

    index: int
    t: float
    pose: NDArray[np.float64]


@dataclass(frozen=True)
class SkippedFrame:
    """A frame index left out of the synced sequence."""

    index: int
    reason: str


class _Bytes(Protocol):
    def names(self) -> tuple[str, ...]: ...

    def read(self, name: str) -> bytes: ...

    def close(self) -> None: ...


class _DirectoryBytes:
    def __init__(self, root: Path) -> None:
        self._root = root
        self._paths = {path.name: path for path in root.iterdir() if path.is_file()}

    def names(self) -> tuple[str, ...]:
        return tuple(self._paths)

    def read(self, name: str) -> bytes:
        return self._paths[name].read_bytes()

    def close(self) -> None:
        return None


class _TarBytes:
    def __init__(self, path: Path) -> None:
        # Held until SceneSync.close. A with-block would close it before reads.
        self._tar = tarfile.open(path, "r:*")
        members: dict[str, tarfile.TarInfo] = {}
        for member in self._tar.getmembers():
            if not member.isfile():
                continue
            name = Path(member.name).name
            if name in members:
                raise ValueError(f"duplicate file name {name} in {path}")
            members[name] = member
        self._members = members

    def names(self) -> tuple[str, ...]:
        return tuple(self._members)

    def read(self, name: str) -> bytes:
        reader = self._tar.extractfile(self._members[name])
        if reader is None:
            raise ValueError(f"could not read {name}")
        return reader.read()

    def close(self) -> None:
        self._tar.close()


def _matrix(text: str, name: str) -> NDArray[np.float64]:
    rows = [line.split() for line in text.splitlines() if line.strip()]
    pose = np.asarray(rows, dtype=np.float64)
    if pose.shape != (4, 4):
        raise ValueError(f"{name} is not a 4x4 matrix")
    return pose


def _matrix_or_eye(source: _Bytes, name: str) -> NDArray[np.float64]:
    if name not in source.names():
        return np.eye(4, dtype=np.float64)
    return _matrix(source.read(name).decode("utf-8"), name)


def _decode(data: bytes, flags: int, name: str) -> NDArray[np.uint8] | NDArray[np.uint16]:
    image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), flags)
    if image is None:
        raise ValueError(f"could not decode {name}")
    return image


class SceneSync:
    """Color, depth, and pose for one scan, paired by frame index."""

    def __init__(self, path: Path, fps: float = SCANNET_FPS, *, frame_limit: int = 0) -> None:
        if fps <= 0:
            raise ValueError("fps must be positive")
        if frame_limit < 0:
            raise ValueError("frame_limit must be nonnegative")
        self._fps = fps
        self._source = _open(path)
        self._by_index = _index_files(self._source.names())
        ready = False
        try:
            self._color_intrinsic = _matrix(
                self._source.read(_COLOR_INTRINSIC).decode("utf-8"), _COLOR_INTRINSIC
            )
            self._depth_intrinsic = _matrix(
                self._source.read(_DEPTH_INTRINSIC).decode("utf-8"), _DEPTH_INTRINSIC
            )
            self._color_extrinsic = _matrix_or_eye(self._source, _COLOR_EXTRINSIC)
            self._depth_extrinsic = _matrix_or_eye(self._source, _DEPTH_EXTRINSIC)
            self._frames, self._skipped = self._pair(frame_limit)
            ready = True
        finally:
            if not ready:
                self._source.close()

    @property
    def frames(self) -> tuple[SyncedFrame, ...]:
        return self._frames

    @property
    def skipped(self) -> tuple[SkippedFrame, ...]:
        return self._skipped

    @property
    def color_intrinsic(self) -> NDArray[np.float64]:
        return self._color_intrinsic

    @property
    def depth_intrinsic(self) -> NDArray[np.float64]:
        return self._depth_intrinsic

    @property
    def color_extrinsic(self) -> NDArray[np.float64]:
        return self._color_extrinsic

    @property
    def depth_extrinsic(self) -> NDArray[np.float64]:
        return self._depth_extrinsic

    def color(self, frame: SyncedFrame) -> Image:
        name = self._by_index[frame.index][0]
        assert name is not None
        image = _decode(self._source.read(name), cv2.IMREAD_COLOR, name)
        return Image.from_numpy(image, format=ImageFormat.BGR, ts=frame.t)

    def depth(self, frame: SyncedFrame) -> Image:
        name = self._by_index[frame.index][1]
        assert name is not None
        image = _decode(self._source.read(name), cv2.IMREAD_UNCHANGED, name)
        return Image.from_numpy(image, format=ImageFormat.DEPTH16, ts=frame.t)

    def problems(self) -> tuple[str, ...]:
        """Frame numbers that are missing, and frames left out of the sequence."""
        found: list[str] = []
        if not self._frames:
            found.append("no frames")
        for skipped in self._skipped:
            found.append(f"frame {skipped.index}: {skipped.reason}")
        previous = self._frames[0].index - 1 if self._frames else -1
        for frame in self._frames:
            missing = range(previous + 1, frame.index)
            if missing:
                found.append(f"frame numbers skip {tuple(missing)}")
            previous = frame.index
        return tuple(found)

    def close(self) -> None:
        self._source.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def _pair(self, frame_limit: int) -> tuple[tuple[SyncedFrame, ...], tuple[SkippedFrame, ...]]:
        frames: list[SyncedFrame] = []
        skipped: list[SkippedFrame] = []
        for index in sorted(self._by_index):
            if frame_limit and len(frames) >= frame_limit:
                break
            color_name, depth_name, pose_name = self._by_index[index]
            if depth_name is None:
                skipped.append(SkippedFrame(index, "missing depth"))
                continue
            if color_name is None:
                skipped.append(SkippedFrame(index, "missing color"))
                continue
            if pose_name is None:
                skipped.append(SkippedFrame(index, "missing pose"))
                continue
            pose = _matrix(self._source.read(pose_name).decode("utf-8"), pose_name)
            if not np.isfinite(pose).all():
                skipped.append(SkippedFrame(index, "pose is not finite"))
                continue
            frames.append(SyncedFrame(index, index / self._fps, pose))
        return tuple(frames), tuple(skipped)


def _open(path: Path) -> _Bytes:
    if path.is_dir():
        root = path
        names = {child.name for child in root.iterdir() if child.is_file()}
        if not any(_frame_name(name) for name in names):
            children = [child for child in root.iterdir() if child.is_dir()]
            if len(children) == 1:
                root = children[0]
        return _DirectoryBytes(root)
    if path.is_file():
        return _TarBytes(path)
    raise ValueError(f"scene path does not exist: {path}")


def _frame_name(name: str) -> bool:
    return (
        _COLOR_NAME.match(name) is not None
        or _DEPTH_NAME.match(name) is not None
        or _POSE_NAME.match(name) is not None
    )


def _index_files(names: tuple[str, ...]) -> dict[int, tuple[str | None, str | None, str | None]]:
    found: dict[int, list[str | None]] = {}
    for name in names:
        matched = _COLOR_NAME.match(name) or _DEPTH_NAME.match(name) or _POSE_NAME.match(name)
        if matched is None:
            continue
        slot = found.setdefault(int(matched.group(1)), [None, None, None])
        if _COLOR_NAME.match(name):
            slot[0] = name
        elif _DEPTH_NAME.match(name):
            slot[1] = name
        else:
            slot[2] = name
    return {index: (slots[0], slots[1], slots[2]) for index, slots in found.items()}
