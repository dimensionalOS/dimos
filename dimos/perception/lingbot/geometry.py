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

"""Calibrated camera rays and a causal, frozen LiDAR scale for LingBot depth."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, Field, model_validator

FloatArray = NDArray[np.float64]


class DepthGeometryConfig(BaseModel):
    calibration_frames: int = Field(default=20, ge=8)
    min_scale_anchors: int = Field(default=100, ge=3)
    # Relative width of the central 80% of scale ratios. Reject ambiguous fits.
    max_scale_spread: float = Field(default=0.5, gt=0.0)
    min_depth_confidence: float = Field(default=2.0, ge=0.0)
    min_range_m: float = Field(default=0.3, ge=0.0)
    max_range_m: float = Field(default=6.0, gt=0.0)
    decimation: int = Field(default=8, ge=1)
    max_points: int = Field(default=3000, ge=1)
    # Preserve the bottom of a drop rather than fabricating a floor over it.
    min_height_m: float = -1.0
    max_height_m: float = 0.35

    @model_validator(mode="after")
    def valid_intervals(self) -> DepthGeometryConfig:
        if self.min_range_m >= self.max_range_m or self.min_height_m >= self.max_height_m:
            raise ValueError("Range and height intervals must be increasing")
        return self


@dataclass(frozen=True)
class FrameGeometry:
    stamp: float
    frame_id: str
    intrinsics: FloatArray
    image_size: tuple[int, int]
    height_from_camera: FloatArray
    anchors: FloatArray


def transform_points(points: FloatArray, transform: FloatArray) -> FloatArray:
    return np.asarray(points @ transform[:3, :3].T + transform[:3, 3], dtype=np.float64)


def processed_intrinsics(
    intrinsics: FloatArray, image_size: tuple[int, int], depth_size: tuple[int, int]
) -> FloatArray:
    """Apply the released model's aspect-preserving cover resize and centre crop."""
    width, height = image_size
    out_width, out_height = depth_size
    scale = max(out_width / width, out_height / height)
    resized_width, resized_height = round(width * scale), round(height * scale)
    result = intrinsics.copy()
    result[0] *= resized_width / width
    result[1] *= resized_height / height
    result[0, 2] -= (resized_width - out_width) // 2
    result[1, 2] -= (resized_height - out_height) // 2
    return result


class CameraRectifier:
    def __init__(
        self,
        intrinsics: FloatArray,
        distortion: FloatArray,
        source_size: tuple[int, int],
        output_size: tuple[int, int],
    ) -> None:
        if not np.isfinite(intrinsics).all() or min(intrinsics[0, 0], intrinsics[1, 1]) <= 0:
            raise ValueError("CameraInfo has invalid intrinsics")
        self.source_size = source_size
        self.output_size = output_size
        width, height = output_size
        self.intrinsics = np.array(
            [
                [intrinsics[0, 0] * width / source_size[0], 0, width / 2],
                [0, intrinsics[1, 1] * height / source_size[1], height / 2],
                [0, 0, 1],
            ],
            dtype=np.float64,
        )
        self._maps = cv2.initUndistortRectifyMap(
            intrinsics, distortion, None, self.intrinsics, output_size, cv2.CV_32FC1
        )

    def decode(self, encoded: bytes) -> NDArray[np.uint8]:
        bgr = cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or (bgr.shape[1], bgr.shape[0]) != self.source_size:
            raise ValueError("Image size does not match CameraInfo")
        rectified = cv2.remap(bgr, *self._maps, interpolation=cv2.INTER_LINEAR)
        return np.asarray(cv2.cvtColor(rectified, cv2.COLOR_BGR2RGB), dtype=np.uint8)


def scale_ratios(
    depth: FloatArray,
    confidence: FloatArray,
    k: FloatArray,
    anchors: FloatArray,
    config: DepthGeometryConfig,
) -> FloatArray:
    points = anchors[np.isfinite(anchors).all(axis=1)]
    points = points[
        (points[:, 2] > config.min_range_m) & (np.linalg.norm(points, axis=1) < config.max_range_m)
    ]
    height, width = depth.shape
    uv = np.rint(points[:, :2] / points[:, 2:] * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]).astype(
        np.int64
    )
    visible = (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height)
    uv, points = uv[visible], points[visible]
    zbuffer = np.full((height, width), np.inf, dtype=np.float32)
    np.minimum.at(zbuffer, (uv[:, 1], uv[:, 0]), points[:, 2])
    nearest = cv2.erode(zbuffer, np.ones((9, 9), dtype=np.uint8))
    valid = (
        np.isfinite(zbuffer)
        & (zbuffer <= nearest + 0.10)
        & np.isfinite(depth)
        & (depth > 0)
        & np.isfinite(confidence)
        & (confidence >= config.min_depth_confidence)
    )
    return np.asarray(zbuffer[valid] / depth[valid], dtype=np.float64)


class MetricDepth:
    """No inferred cloud is published until a prefix fit is complete and frozen."""

    def __init__(self, config: DepthGeometryConfig) -> None:
        self.config = config
        self.scale: float | None = None
        self.spread: float | None = None
        self._ratios: list[FloatArray] = []

    @property
    def calibrated_frames(self) -> int:
        return len(self._ratios)

    def cloud(
        self,
        depth: FloatArray,
        confidence: FloatArray,
        frame: FrameGeometry,
    ) -> tuple[NDArray[np.float32], NDArray[np.float32]] | None:
        depth, confidence = np.squeeze(depth), np.squeeze(confidence)
        if depth.ndim != 2 or confidence.shape != depth.shape:
            raise ValueError("LingBot depth/confidence dimensions disagree")
        k = processed_intrinsics(
            frame.intrinsics, frame.image_size, (depth.shape[1], depth.shape[0])
        )
        if self.scale is None:
            ratios = scale_ratios(depth, confidence, k, frame.anchors, self.config)
            if len(ratios) >= self.config.min_scale_anchors:
                self._ratios.append(ratios)
                self._ratios = self._ratios[-self.config.calibration_frames :]
            if len(self._ratios) == self.config.calibration_frames:
                low, median, high = np.quantile(np.concatenate(self._ratios), [0.1, 0.5, 0.9])
                self.spread = float((high - low) / median)
                if (
                    np.isfinite(median)
                    and median > 0
                    and self.spread <= self.config.max_scale_spread
                ):
                    self.scale = float(median)
            # Calibration samples never become map evidence retrospectively.
            return None
        vv, uu = np.mgrid[
            0 : depth.shape[0] : self.config.decimation, 0 : depth.shape[1] : self.config.decimation
        ]
        z = depth[vv, uu] * self.scale
        points = np.stack(
            ((uu - k[0, 2]) * z / k[0, 0], (vv - k[1, 2]) * z / k[1, 1], z), axis=-1
        ).reshape(-1, 3)
        scores = confidence[vv, uu].ravel()
        valid = (
            np.isfinite(points).all(axis=1)
            & np.isfinite(scores)
            & (scores >= self.config.min_depth_confidence)
            & (points[:, 2] > self.config.min_range_m)
            & (np.linalg.norm(points, axis=1) < self.config.max_range_m)
        )
        points, scores = points[valid], scores[valid]
        heights = transform_points(points, frame.height_from_camera)[:, 2]
        keep = (heights >= self.config.min_height_m) & (heights <= self.config.max_height_m)
        points, scores = points[keep], scores[keep]
        if len(points) > self.config.max_points:
            indices = np.linspace(0, len(points) - 1, self.config.max_points, dtype=np.int64)
            points, scores = points[indices], scores[indices]
        return points.astype(np.float32), scores.astype(np.float32)
