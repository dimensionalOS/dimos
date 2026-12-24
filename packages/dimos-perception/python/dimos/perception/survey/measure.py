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

"""Fit dimensions to a selected set of returns. All extents describe the observed part."""

from __future__ import annotations

from typing import TYPE_CHECKING, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import find_peaks

from dimos.perception.survey.landmarks import Point, Vec3
from dimos.perception.survey.lidar import Returns
from dimos.perception.survey.planes import Patch, components

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


class Plane(BaseModel):
    """n dot (point - centre) = 0. The largest normal component is positive."""

    model_config = ConfigDict(frozen=True)
    center_m: Vec3
    normal: Vec3
    rms_m: float
    samples: int


class Arc(BaseModel):
    """Vertical cylindrical surface. Angles run counterclockwise from the world X axis."""

    model_config = ConfigDict(frozen=True)
    center_xy_m: tuple[float, float]
    radius_m: float
    z_range_m: tuple[float, float]
    start_rad: float
    sweep_rad: float
    rms_m: float
    samples: int


def crop(points: Returns, low: Vec3, high: Vec3) -> Returns:
    """Select metric returns without changing their coordinates or filling empty space."""
    return points[((points >= low) & (points <= high)).all(axis=1)]


def clusters(points: Returns, radius_m: float) -> list[Returns]:
    """Group a selection above a support by XY proximity. Touching objects can merge."""
    return [points[i] for i in components(points[:, :2].astype(float), radius_m)]


def fit_plane(points: Returns | Point) -> Plane:
    """Orthogonal least squares on one surface, including non-horizontal faces."""
    xyz = np.asarray(points, dtype=float)
    if len(xyz) < 3 or np.linalg.matrix_rank(xyz - xyz[0]) < 2:
        raise ValueError("A plane requires three non-collinear points")
    center = xyz.mean(axis=0)
    _, singular, basis = np.linalg.svd(xyz - center, full_matrices=False)
    normal = basis[-1]
    normal *= np.sign(normal[np.argmax(np.abs(normal))])
    return Plane(
        center_m=center.tolist(),
        normal=normal.tolist(),
        rms_m=float(singular[-1] / np.sqrt(len(xyz))),
        samples=len(xyz),
    )


def footprint(points: Returns | Point) -> Patch:
    """Minimum-area horizontal rectangle. Yaw follows its long axis modulo pi."""
    xy = np.ascontiguousarray(points[:, :2], dtype=np.float32)
    if len(xy) < 3 or np.linalg.matrix_rank(xy - xy[0]) < 2:
        raise ValueError("A footprint needs returns spanning two horizontal directions")
    center, (w, h), angle = cv2.minAreaRect(xy)
    if h > w:
        angle += 90.0
        w, h = h, w
    z = float(np.median(points[:, 2]))
    return Patch(
        kind="horizontal",
        center=(center[0], center[1], z),
        span=(w, h),
        yaw=float(np.deg2rad((angle + 90) % 180 - 90)),
        tracks=len(points),
        rms=float(np.sqrt(np.mean((points[:, 2] - z) ** 2))),
    )


def parallel_faces(points: Returns | Point, normal: Vec3, *, resolution_m: float) -> list[Plane]:
    """Rank parallel faces by support along a specified direction.

    A single bounding box cannot measure the inside of a bin. Project returns
    onto a unit normal and find separate modes at the scanner's resolution.
    Each centre and RMS uses only returns within one resolution of its peak.
    """
    axis = np.asarray(normal, dtype=float)
    if resolution_m <= 0 or not np.linalg.norm(axis) or not len(points):
        raise ValueError("Specify points, a nonzero normal and a positive resolution")
    axis /= np.linalg.norm(axis)
    axis *= np.sign(axis[np.argmax(np.abs(axis))])
    heights = points @ axis
    step = resolution_m / 2
    edges = np.arange(heights.min() - 2 * resolution_m, heights.max() + 3 * resolution_m, step)
    counts, _ = np.histogram(heights, edges)
    peaks = find_peaks(gaussian_filter1d(counts.astype(float), sigma=resolution_m / step))[0]
    order = np.argsort(heights)
    sorted_heights = heights[order]
    faces = []
    for peak in peaks:
        height = edges[peak] + step / 2
        i, j = np.searchsorted(sorted_heights, [height - resolution_m, height + resolution_m])
        if j - i < 3:
            continue
        group = points[order[i:j]]
        faces.append(
            Plane(
                center_m=group.mean(axis=0, dtype=float).tolist(),
                normal=axis.tolist(),
                samples=len(group),
                rms_m=float(np.std(sorted_heights[i:j])),
            )
        )
    return sorted(faces, key=lambda face: face.samples, reverse=True)


def fit_arc(points: Returns | Point) -> Arc:
    """Fit radial residuals, including a partial arc. Never assume an observed diameter."""
    xy = np.asarray(points[:, :2], dtype=float)
    # Algebraic circle for initialization only. Minimise physical radial error.
    matrix = np.column_stack([2 * xy, np.ones(len(xy))])
    initial, _, rank, _ = np.linalg.lstsq(matrix, np.sum(xy**2, axis=1), rcond=None)
    if rank != 3:
        raise ValueError("An arc needs non-collinear samples in XY")

    def residual(parameters: Point) -> Point:
        return np.asarray(np.linalg.norm(xy - parameters[:2], axis=1) - parameters[2], dtype=float)

    radius = float(np.mean(np.linalg.norm(xy - initial[:2], axis=1)))
    solution = least_squares(residual, [*initial[:2], radius])
    x, y, r = solution.x
    angles = np.sort(np.arctan2(xy[:, 1] - y, xy[:, 0] - x))
    gaps = np.diff(angles, append=angles[0] + 2 * np.pi)
    gap = int(gaps.argmax())
    return Arc(
        center_xy_m=(x, y),
        radius_m=r,
        z_range_m=(points[:, 2].min(), points[:, 2].max()),
        start_rad=angles[(gap + 1) % len(angles)],
        sweep_rad=2 * np.pi - gaps[gap],
        rms_m=float(np.sqrt(np.mean(solution.fun**2))),
        samples=len(points),
    )


def measure(points: Returns, kind: Literal["plane", "footprint", "arc"]) -> Plane | Patch | Arc:
    """Use only the requested explicit model. Choose the surface before fitting."""
    if kind == "plane":
        return fit_plane(points)
    if kind == "footprint":
        return footprint(points)
    return fit_arc(points)
