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


"""Rectify observed materials on surveyed surfaces. Offline authoring only."""

from __future__ import annotations

from importlib import import_module
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

from dimos.perception.survey.landmarks import CameraView, Vec3


class Swatch(BaseModel):
    """Metric rectangle, with image axes pointing right and down on the surface."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    images: tuple[str, ...] = Field(min_length=1)
    origin: Vec3
    right: Vec3
    down: Vec3
    width: int = Field(ge=8, le=4096)
    tolerance_m: float = Field(gt=0)
    min_coverage: float = Field(gt=0, le=1)
    tile: bool = False
    remove_shading: bool = True

    @model_validator(mode="after")
    def rectangle(self) -> Self:
        a, b = np.linalg.norm(self.right), np.linalg.norm(self.down)
        if min(a, b) < 1e-6 or abs(np.dot(self.right, self.down)) > 1e-5 * a * b:
            raise ValueError("Swatch axes must be nonzero and perpendicular")
        if not 8 <= round(self.width * b / a) <= 4096 or len(set(self.images)) != len(self.images):
            raise ValueError("Invalid swatch height or repeated source image")
        return self

    def grid(self) -> NDArray[np.float64]:
        height = round(self.width * np.linalg.norm(self.down) / np.linalg.norm(self.right))
        u = (np.arange(self.width) + 0.5) / self.width
        v = (np.arange(height) + 0.5) / height
        return np.asarray(
            np.array(self.origin) + u[None, :, None] * self.right + v[:, None, None] * self.down,
            dtype=float,
        )


def sample_surface(
    swatch: Swatch,
    view: CameraView,
    photo: NDArray[np.uint8],
    valid: NDArray[np.bool_],
    depth: NDArray[np.float32],
) -> tuple[NDArray[np.uint8], NDArray[np.bool_]]:
    """Only sample the visible front of the plane. Depth is rendered optical Z in metres."""
    if (
        depth.shape != (view.height, view.width)
        or valid.shape != depth.shape
        or photo.shape != (*valid.shape, 3)
    ):
        raise ValueError("Image, mask, depth and intrinsics must agree")
    vector = np.asarray(view.center) - swatch.origin
    if np.dot(vector, np.cross(swatch.down, swatch.right)) <= 0:
        raise ValueError("Camera is behind the swatch")
    xyz = (swatch.grid() - view.center) @ np.asarray(view.camera_from_world).T
    f, cx, cy, _ = view.intrinsics
    z = xyz[:, :, 2]
    uv = (xyz[:, :, :2] * f / np.maximum(z[:, :, None], 1e-6) + [cx - 0.5, cy - 0.5]).astype(
        np.float32
    )
    pixels = cv2.remap(photo, uv[:, :, 0], uv[:, :, 1], cv2.INTER_LINEAR)
    observed_depth = cv2.remap(depth, uv[:, :, 0], uv[:, :, 1], cv2.INTER_NEAREST)
    visible = cv2.remap(valid.astype(np.uint8), uv[:, :, 0], uv[:, :, 1], cv2.INTER_NEAREST).astype(
        bool
    )
    visible &= (observed_depth > 0) & (z > 0) & (np.abs(z - observed_depth) <= swatch.tolerance_m)
    return np.asarray(pixels, dtype=np.uint8), np.asarray(visible, dtype=bool)


def texture(
    swatch: Swatch, samples: list[tuple[NDArray[np.uint8], NDArray[np.bool_]]]
) -> tuple[NDArray[np.uint8], NDArray[np.uint8], dict[str, Any]]:
    """AHa-3D source guards, low-frequency shading removal and tile completion."""
    guards = import_module("aha3d.appearance.texture_guards")
    delight = import_module("aha3d.appearance.delight")
    tiles = import_module("aha3d.appearance.tile_frame")
    if len(samples) != len(swatch.images):
        raise ValueError("Missing source image")
    masks = np.stack([guards.erode(mask, 3) for _, mask in samples])
    known = masks.any(axis=0)
    coverage = float(known.mean())
    if coverage < swatch.min_coverage or known.sum() < 16:
        raise ValueError(f"Insufficient visible surface ({coverage:.1%})")
    colors = np.stack([p for p, _ in samples]).astype(np.float32) / 255
    # Invalid observations have no vote, even when they are the majority.
    combined = np.zeros_like(colors[0])
    combined[known] = np.nanmedian(
        np.where(masks[:, known, None], colors[:, known], np.nan), axis=0
    )
    info: dict[str, Any] = {
        "coverage": coverage,
        "pixels_by_view": dict(zip(swatch.images, masks.sum(axis=(1, 2)).tolist(), strict=True)),
    }
    if swatch.remove_shading:
        combined, info["delight"] = delight.delight(combined, known, delight.default_radius(known))
    result = guards.push_pull_fill(combined, known)
    if swatch.tile:
        result, info["tile"] = tiles.seamless_tile(result)
    info["repeat_size_m"] = [
        float(np.linalg.norm(swatch.right) * result.shape[1] / known.shape[1]),
        float(np.linalg.norm(swatch.down) * result.shape[0] / known.shape[0]),
    ]
    return (
        np.rint(np.clip(result, 0, 1) * 255).astype(np.uint8),
        np.asarray(known * 255, dtype=np.uint8),
        info,
    )
