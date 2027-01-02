# Copyright 2026-2027 Dimensional Inc.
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

from collections.abc import Callable, Iterator
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

from dimos.real2sim.survey.landmarks import CameraView, Vec3

Sample = tuple[NDArray[np.uint8], NDArray[np.bool_]]
Observation = tuple[CameraView, NDArray[np.uint8], NDArray[np.bool_], NDArray[np.float32]]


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
    margin_m: float = Field(default=0, ge=0)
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
) -> Sample:
    """Only sample the visible front of the plane. Depth is rendered optical Z in metres."""
    import cv2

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
    # Test the plane at each source pixel centre. Every ray contributing to
    # the bilinear RGB sample must be visible, including at the image edge.
    normal = np.asarray(view.camera_from_world) @ np.cross(swatch.down, swatch.right)
    horizontal = (np.arange(view.width) + 0.5 - cx) * normal[0] / f
    vertical = (np.arange(view.height) + 0.5 - cy) * normal[1] / f
    denominator = horizontal + vertical[:, None] + normal[2]
    plane_depth = np.divide(
        xyz[0, 0] @ normal,
        denominator,
        out=np.zeros_like(denominator),
        where=denominator != 0,
    )
    usable = (
        valid
        & (depth > 0)
        & (plane_depth > 0)
        & (np.abs(plane_depth - depth) <= swatch.tolerance_m)
    )
    weight = cv2.remap(usable.astype(np.float32), uv[:, :, 0], uv[:, :, 1], cv2.INTER_LINEAR)
    visible = (z > 0) & (weight == 1)
    return np.asarray(pixels, dtype=np.uint8), np.asarray(visible, dtype=bool)


def sample_surfaces(
    swatches: dict[str, Swatch], observe: Callable[[str], Observation]
) -> Iterator[tuple[str, list[Sample]]]:
    """Read each calibrated view once. Retain only the crops still needed by another finish."""
    requests: dict[str, list[str]] = {}
    for key, swatch in swatches.items():
        for name in swatch.images:
            requests.setdefault(name, []).append(key)

    crops: dict[tuple[str, str], Sample] = {}
    for key, swatch in swatches.items():
        for name in swatch.images:
            if name in requests:
                observation = observe(name)
                for target in requests.pop(name):
                    crops[target, name] = sample_surface(swatches[target], *observation)
        yield key, [crops.pop((key, name)) for name in swatch.images]


def linear_rgb(srgb: NDArray[np.float64]) -> NDArray[np.float64]:
    """Convert display sRGB in [0,1] to linear components before mixing light."""
    return np.asarray(
        np.where(srgb <= 0.04045, srgb / 12.92, ((srgb + 0.055) / 1.055) ** 2.4), dtype=float
    )


def display_rgb(linear: NDArray[np.float64]) -> NDArray[np.float64]:
    """Encode linear RGB with the sRGB transfer function."""
    return np.asarray(
        np.where(linear <= 0.0031308, 12.92 * linear, 1.055 * linear ** (1 / 2.4) - 0.055),
        dtype=float,
    )


def _complete(image: NDArray[np.float32], known: NDArray[np.bool_]) -> NDArray[np.float32]:
    """Normalized multiscale interpolation of unobserved texels. Never alter a sample."""
    import cv2

    if known.all():
        return image
    weights = cv2.pyrDown(known.astype(np.float32))
    colors = np.asarray(cv2.pyrDown(image * known[:, :, None]), dtype=np.float32)
    observed = weights > 0
    colors[observed] /= weights[observed, None]
    completed = _complete(np.asarray(colors, dtype=np.float32), observed)
    result = np.asarray(
        cv2.pyrUp(completed, dstsize=(image.shape[1], image.shape[0])), dtype=np.float32
    )
    result[known] = image[known]
    return result


def _remove_shading(image: NDArray[np.float32], known: NDArray[np.bool_]) -> NDArray[np.float32]:
    # Estimate the low frequency illumination on a uniform material. Work in
    # linear light and preserve chromaticity. A label or pattern is not uniform.
    import cv2

    linear = linear_rgb(image.astype(float))
    luminance = linear @ np.array([0.2126, 0.7152, 0.0722])
    width = max(1, min(known.shape) // 6)
    size = (width, width)
    weight = cv2.blur(known.astype(float), size)
    field = cv2.blur(luminance * known, size)
    level = np.median(field[known] / weight[known])
    gain = np.divide(level * weight, field, out=np.ones_like(field), where=field > 0)
    lit = linear * gain[:, :, None]
    return display_rgb(lit).astype(np.float32)


def _observed_crop(known: NDArray[np.bool_]) -> tuple[int, int, int, int]:
    """Largest all-observed rectangle, in linear time via a histogram per row."""
    heights = np.zeros(known.shape[1] + 1, dtype=int)
    best = (0, 0, 0, 0)
    for y, row in enumerate(known):
        heights[:-1] = (heights[:-1] + 1) * row
        stack: list[tuple[int, int]] = []
        for x, h in enumerate(heights.tolist()):
            start = x
            while stack and stack[-1][1] > h:
                start, prev = stack.pop()
                if (x - start) * prev > best[2] * best[3]:
                    best = start, y + 1 - prev, x - start, prev
            if h and (not stack or h > stack[-1][1]):
                stack.append((start, h))
    return best


def _periodic(image: NDArray[np.float32]) -> NDArray[np.float32]:
    """Remove a smooth boundary mismatch by solving the periodic Poisson equation."""
    h, w = image.shape[:2]
    jump = np.zeros_like(image)
    jump[0] = image[-1] - image[0]
    jump[-1] = -jump[0]
    jump[:, 0] += image[:, -1] - image[:, 0]
    jump[:, -1] += image[:, 0] - image[:, -1]
    laplacian = (
        2 * np.cos(2 * np.pi * np.arange(h)[:, None] / h)
        + 2 * np.cos(2 * np.pi * np.arange(w // 2 + 1) / w)
        - 4
    )
    laplacian[0, 0] = np.inf
    correction = np.fft.irfft2(
        np.fft.rfft2(jump, axes=(0, 1)) / laplacian[:, :, None], s=(h, w), axes=(0, 1)
    )
    return np.asarray(image - correction, dtype=np.float32)


def texture(
    swatch: Swatch, samples: list[Sample]
) -> tuple[NDArray[np.uint8], NDArray[np.uint8], dict[str, Any]]:
    """Combine visible observations. Return an independent mask for measured texels."""
    import cv2

    if len(samples) != len(swatch.images):
        raise ValueError("Missing source image")
    # A bilinear sample at the occluder boundary may contain both surfaces.
    radius = 1 + int(np.ceil(swatch.margin_m * swatch.width / np.linalg.norm(swatch.right)))
    kernel = np.ones((2 * radius + 1, 2 * radius + 1), np.uint8)
    masks = np.stack([cv2.erode(mask.astype(np.uint8), kernel) for _, mask in samples]).astype(bool)
    known = np.asarray(masks.any(axis=0), dtype=bool)
    coverage = float(known.mean())
    if coverage < swatch.min_coverage:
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
        combined = _remove_shading(combined, known)
    if swatch.tile:
        # Never repeat a filled-in or unobserved patch across a surface.
        x, y, w, h = _observed_crop(known)
        info["observed_crop_xywh"] = (x, y, w, h)
        result = _periodic(combined[y : y + h, x : x + w])
    else:
        result = _complete(combined, known)
    info.update(remove_shading=swatch.remove_shading, tile=swatch.tile, margin_m=swatch.margin_m)
    info["repeat_size_m"] = [
        float(np.linalg.norm(swatch.right) * result.shape[1] / known.shape[1]),
        float(np.linalg.norm(swatch.down) * result.shape[0] / known.shape[0]),
    ]
    return (
        np.rint(np.clip(result, 0, 1) * 255).astype(np.uint8),
        np.asarray(known * 255, dtype=np.uint8),
        info,
    )
