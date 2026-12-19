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


"""Learned object locations and attributes on a registered support plane.

A cell pools RGB-D samples on or above its support plane. The model sees only
local heights, return density and colour. Task-specific classes and attribute
semantics belong to the exporter and consumer. Coordinates are X-first.
"""

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

Array = NDArray[np.float32]
Points = NDArray[np.float64]


def associate_centers(current: Points, prior: Points, separation: float) -> NDArray[np.int64]:
    """Match current observations to distinct prior centers, with -1 for a new object.

    A new center costs one object spacing in the same units as both point
    sets. The assignment minimizes total displacement across the view.
    """
    distance = cdist(current, prior)
    births = np.full((len(current), len(current)), separation)
    _, cols = linear_sum_assignment(np.hstack((distance, births)))
    return np.asarray(np.where(cols < len(prior), cols, -1), dtype=np.int64)


def fuse_centers(views: list[Points], separation: float) -> Points:
    """Track stationary centers across registered views of one support.

    Each track gets at most one observation per exposure. The caller
    chooses the interval in which the objects are stationary.
    """
    tracks: list[list[Points]] = []
    for points in views:
        if not len(points):
            continue
        centers = np.asarray([t[-1] for t in tracks]).reshape(-1, 2)
        matches = associate_centers(points, centers, separation)
        for xy, match in zip(points, matches, strict=True):
            if match == -1:
                tracks.append([xy])
            else:
                tracks[match].append(xy)
    return np.asarray([np.median(t, axis=0) for t in tracks]).reshape(-1, 2)


def surface_image(
    xyz: Array, rgb: NDArray[np.uint8], origin: Array, shape: tuple[int, int], pitch: float
) -> Array:
    """Top down RGB-D features on a grid with its lower corner at origin."""
    local = xyz.reshape(-1, 3) - origin
    index = np.floor(local[:, :2] / pitch).astype(np.int32)
    keep = (local[:, 2] >= 0) & ((index >= 0) & (index < shape)).all(axis=1)
    x, y = index[keep].T
    ids = x * shape[1] + y
    size = shape[0] * shape[1]
    result = np.zeros((6, size), dtype=np.float32)
    count = np.bincount(ids, minlength=size)
    height = local[keep, 2]
    np.maximum.at(result[0], ids, height)
    result[1] = np.bincount(ids, weights=height, minlength=size) / np.maximum(1, count)
    result[2] = np.log1p(count)
    for channel, values in enumerate(rgb.reshape(-1, 3)[keep].T):
        result[3 + channel] = np.bincount(ids, weights=values, minlength=size) / (
            255 * np.maximum(1, count)
        )
    return result.reshape(6, *shape)


@dataclass(frozen=True)
class SceneCenter:
    """An object location in the registered frame with model-defined attributes."""

    xy: tuple[float, float]
    label: int
    attributes: tuple[float, ...]


def centers(logits: Array, offsets: Array, origin: Array, step: float) -> tuple[SceneCenter, ...]:
    """Decode local maxima over background and average nearby center votes."""
    labels = logits.argmax(axis=0)
    margin = logits[1:].max(axis=0) - logits[0]
    peaks = (labels != 0) & (margin == cv2.dilate(margin, np.ones((5, 5), np.uint8)))
    result = []
    for x, y in np.argwhere(peaks):
        sx = slice(max(0, x - 1), x + 2)
        sy = slice(max(0, y - 1), y + 2)
        patch = labels[sx, sy] == labels[x, y]
        i, j = np.nonzero(patch)
        votes = offsets[:, sx, sy][:, patch].copy()
        votes[0] += i + sx.start + 0.5
        votes[1] += j + sy.start + 0.5
        vote = votes.mean(axis=1)
        px, py = origin[:2] + step * vote[:2]
        result.append(
            SceneCenter((float(px), float(py)), int(labels[x, y]), tuple(map(float, vote[2:])))
        )
    return tuple(result)


class SceneCenters:
    """Apply a fully convolutional center model to an arbitrary surveyed region."""

    def __init__(self, path: Path) -> None:
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.model = ort.InferenceSession(
            str(path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        meta = self.model.get_modelmeta().custom_metadata_map
        self.pitch = float(meta["pixel_m"])
        self.stride = int(meta["stride"])
        self.outputs = ["logits", "offsets"]
        if any(o.name == "scene_score" for o in self.model.get_outputs()):
            self.outputs.append("scene_score")

    def infer(
        self, xyz: Array, rgb: NDArray[np.uint8], origin: Array, extent: tuple[float, float]
    ) -> tuple[SceneCenter, ...]:
        """Estimate object positions from points and colors in one camera exposure."""
        return self.observe(xyz, rgb, origin, extent)[0]

    def observe(
        self, xyz: Array, rgb: NDArray[np.uint8], origin: Array, extent: tuple[float, float]
    ) -> tuple[tuple[SceneCenter, ...], float | None]:
        """Decode objects and the optional scene classifier logit from the same exposure."""
        step = self.pitch * self.stride
        nx, ny = np.ceil(np.asarray(extent) / step).astype(int) * self.stride
        image = surface_image(xyz, rgb, origin, (int(nx), int(ny)), self.pitch)
        logits, offsets, *score = self.model.run(self.outputs, {"surface": image[None]})
        completion = float(score[0].item()) if score else None
        return centers(logits[0], offsets[0], origin, step), completion
