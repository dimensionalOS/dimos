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

"""RGB-D plane projection and spatial landmark decoding shared by training and inference."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from scipy.special import softmax

Array = NDArray[np.float64]
Pixels = NDArray[np.uint8]
Depth = NDArray[np.float32]


@dataclass(frozen=True)
class Plane:
    """A fixed metric patch around an observed point. Row is X and column is Y.

    The plane height is a focus distance above the support. Remapping is
    continuous in image space, with nearest-neighbour sampling of depth to
    avoid averaging two surfaces at an occlusion.
    """

    shape: tuple[int, int]
    pitch_m: float
    height_m: float

    def pixels(self, xy: Array, center: Array) -> Array:
        return np.asarray(((xy - center) / self.pitch_m + np.array(self.shape) * 0.5)[..., ::-1])

    def points(self, uv: Array, center: Array) -> Array:
        return np.asarray(center + (uv[..., ::-1] - np.array(self.shape) * 0.5) * self.pitch_m)

    def project(
        self,
        rgb: Pixels,
        depth: Depth,
        origin: Array,
        rotation: Array,
        intrinsics: Array,
        center: Array,
        support: float,
    ) -> Pixels:
        """Map RGB and measured height to a common 4-channel metric image.

        Intrinsics are fx, fy, cx, cy. Rotation is optical to gravity frame.
        Depth is optical Z in metres. The last channel stores height in mm,
        with code 20 for the support surface and zero for missing depth.
        """
        rows, cols = self.shape
        y, x = np.mgrid[:rows, :cols]
        xy = self.points(np.stack([x, y], axis=-1), center)
        z = support + self.height_m
        camera = (np.dstack((xy, np.full(self.shape, z))) - origin) @ rotation
        distance = camera[..., 2]
        uv = (camera[..., :2] / distance[..., None] * intrinsics[:2] + intrinsics[2:4]).astype("f")
        color = cv2.remap(
            rgb, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT
        )
        sample = cv2.remap(
            depth, uv[..., 0], uv[..., 1], cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT
        )
        height = self.height_m + (sample - distance) * (z - origin[2]) / distance
        layer = np.rint(np.clip(height * 1000 + 20, 0, 255)).astype(np.uint8)
        layer[sample == 0] = 0
        return np.dstack((color, layer))


def network(path: Path) -> ort.InferenceSession:
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    return ort.InferenceSession(str(path), sess_options=options, providers=["CPUExecutionProvider"])


def image_input(image: Pixels) -> NDArray[np.float32]:
    return np.asarray(
        (image.astype(np.float32) / 127.5 - 1).transpose(2, 0, 1)[None], dtype=np.float32
    )


def coordinates(logits: NDArray[np.float32], stride: int) -> Array:
    """Expected input pixels under one spatial distribution per landmark."""
    count, h, w = logits.shape
    y, x = np.mgrid[:h, :w]
    grid = np.stack((x.ravel(), y.ravel()), axis=1) * stride
    return np.asarray(softmax(logits.reshape(count, -1), axis=1) @ grid, dtype=float)


def locate(net: ort.InferenceSession, image: Pixels, plane: Plane, center: Array) -> Array:
    logits = net.run(["logits"], {"overhead": image_input(image)})[0][0]
    return plane.points(coordinates(logits, stride=4), center)
