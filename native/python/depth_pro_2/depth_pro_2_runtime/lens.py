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

"""Straightening a calibrated picture to a pinhole for the model, and its depth back.

Depth Pro 2 asks a calibrated camera's frames to be undistorted and given with fx. A point's
depth along the optical axis is the same in the straightened picture, so the depth maps back
onto the picture's own pixels unchanged. Needs only OpenCV, not torch.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from numpy.typing import NDArray

#: Model inputs are multiples of this (its ViT patch).
PATCH = 16


@dataclass(frozen=True)
class Straightening:
    """How one camera's pictures are straightened, and their depth brought back.

    Attributes:
        P: The straightened pinhole's 3x3 intrinsics (fx unchanged).
        size: The straightened picture's (width, height).
        to_straight: Per straightened pixel, where it is in the picture (x and y maps).
        to_picture: Per picture pixel, where it is in the straightened picture.
        outside: Picture pixels whose rays fall off the straightened canvas (no depth).
    """

    P: NDArray[np.float64]
    size: tuple[int, int]
    to_straight: tuple[NDArray[np.float32], NDArray[np.float32]] | None
    to_picture: tuple[NDArray[np.float32], NDArray[np.float32]] | None
    outside: NDArray[np.bool_] | None = None

    @property
    def fx(self) -> float:
        return float(self.P[0, 0])

    def straighten(self, image: NDArray[np.uint8]) -> NDArray[np.uint8]:
        if self.to_straight is None:
            return image
        return cv2.remap(image, *self.to_straight, cv2.INTER_LINEAR)  # type: ignore[no-any-return]

    def back(self, depth: NDArray[np.float32]) -> NDArray[np.float32]:
        if self.to_picture is None:
            return depth
        # Replicated edges, so a pixel beside the canvas's edge is not blended with nothing.
        back = cv2.remap(depth, *self.to_picture, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        if self.outside is not None:
            back[self.outside] = 0.0
        return back  # type: ignore[no-any-return]


def _undistort(
    points: NDArray[np.float64],
    K: NDArray[np.float64],
    D: NDArray[np.float64],
    model: str,
    P: NDArray[np.float64],
) -> NDArray[np.float64]:
    pts = np.ascontiguousarray(points.reshape(-1, 1, 2))
    if model == "equidistant":
        return cv2.fisheye.undistortPoints(pts, K, D[:4], P=P).reshape(-1, 2)  # type: ignore[no-any-return]
    criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)
    return cv2.undistortPointsIter(pts, K, D, None, P, criteria).reshape(-1, 2)  # type: ignore[no-any-return]


def straightening(
    width: int,
    height: int,
    K: list[float],
    D: list[float] | None,
    distortion_model: str,
    max_canvas_scale: float,
) -> Straightening:
    """The straightening of ``width`` x ``height`` pictures from a camera with ``K`` and ``D``:
    none for a pinhole; else a pinhole with the same fx on a canvas wide enough for the
    picture's edges (at most ``max_canvas_scale`` times its size, in whole patches)."""
    k = np.asarray(K, dtype=np.float64).reshape(3, 3)
    d = np.asarray(D if D is not None else [], dtype=np.float64)
    if not d.size or not np.any(d):
        return Straightening(k, (width, height), None, None)
    border = np.concatenate(
        [
            np.column_stack([np.arange(width), np.zeros(width)]),
            np.column_stack([np.arange(width), np.full(width, height - 1)]),
            np.column_stack([np.zeros(height), np.arange(height)]),
            np.column_stack([np.full(height, width - 1), np.arange(height)]),
        ]
    ).astype(np.float64)
    edge = _undistort(border, k, d, distortion_model, k)
    spans = [
        2 * max(k[0, 2] - edge[:, 0].min(), edge[:, 0].max() - k[0, 2]),
        2 * max(k[1, 2] - edge[:, 1].min(), edge[:, 1].max() - k[1, 2]),
    ]
    size = [
        int(np.clip(span, side, max_canvas_scale * side)) // PATCH * PATCH
        for span, side in zip(spans, (width, height), strict=True)
    ]
    P = k.copy()
    P[0, 2] += (size[0] - width) / 2
    P[1, 2] += (size[1] - height) / 2
    if distortion_model == "equidistant":
        maps = cv2.fisheye.initUndistortRectifyMap(
            k, d[:4], np.eye(3), P, tuple(size), cv2.CV_32FC1
        )
    else:
        maps = cv2.initUndistortRectifyMap(k, d, None, P, tuple(size), cv2.CV_32FC1)
    grid = np.stack(np.meshgrid(np.arange(width), np.arange(height)), -1).astype(np.float64)
    where = _undistort(grid, k, d, distortion_model, P).reshape(height, width, 2).astype(np.float32)
    outside = (
        (where[..., 0] < 0)
        | (where[..., 0] > size[0] - 1)
        | (where[..., 1] < 0)
        | (where[..., 1] > size[1] - 1)
        | ~np.isfinite(where).all(axis=-1)
    )
    return Straightening(
        P,
        (size[0], size[1]),
        (maps[0], maps[1]),
        (np.ascontiguousarray(where[..., 0]), np.ascontiguousarray(where[..., 1])),
        outside,
    )
