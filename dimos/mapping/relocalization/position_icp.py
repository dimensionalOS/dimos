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


"""Local position updates against a surveyed cloud with independently measured attitude.

CloudRelocalizer is the place-finding operation. This much smaller solve is for
repeated updates *after* registration, in metres in the registered map frame.
A known initial direction also permits a small yaw fit at a floor mark.
"""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

Array = NDArray[np.float64]


@dataclass(frozen=True)
class PositionFix:
    position: Array
    support: float
    residual_m: float


class PositionICP:
    """Local point-to-plane ICP with an optional initial heading fit."""

    def __init__(self, survey: Array) -> None:
        if survey.ndim != 2 or survey.shape[1] != 3 or not np.isfinite(survey).all():
            raise ValueError("Expected finite surveyed XYZ points")
        cells = np.floor(survey / 0.038).astype(np.int64)
        thin = survey[np.unique(cells, axis=0, return_index=True)[1]].astype(float)
        if len(thin) < 80:
            raise ValueError("Insufficient independent map points")
        distance, indices = cKDTree(thin).query(thin, k=16)
        neighborhood = thin[indices]
        centers = neighborhood.mean(axis=1)
        offsets = neighborhood - centers[:, None, :]
        values, axes = np.linalg.eigh(offsets.swapaxes(1, 2) @ offsets / 16)
        # A fused walking survey has range noise and registration scatter. Use
        # the normal-to-tangent variance ratio to distinguish a sheet from a
        # corner, with local thickness bounded by the map cell size. A fixed
        # 6 mm RMS filter previously discarded most of the real wall returns.
        planar = (
            (values[:, 0] < 0.18 * values[:, 1])
            & (values[:, 0] < (0.038 / 2) ** 2)
            & (values[:, 1] > 0.015**2)
            & (distance[:, -1] < 0.16)
        )
        if planar.sum() < 80:
            raise ValueError("Survey lacks locally planar support")
        self._points = centers[planar]
        self._normals = axes[planar, :, 0]
        self._tree = cKDTree(self._points)

    def locate(self, rays: Array, seed: Array) -> PositionFix:
        """Fit map-aligned returns *relative to the sensor*, using a nearby initial position."""
        return self._fit(rays, seed, heading=False)[0]

    def align_heading(self, rays: Array, seed: Array) -> float:
        """Fit yaw in radians from a marked stance. Reject weak or inconsistent constraints.

        Use two disjoint ray sets. A single prominent wall is insufficient to fix the
        floor frame. A reliable estimate must also account for the rest of the room.
        """
        left, a = self._fit(rays[::2], seed, heading=True)
        right, b = self._fit(rays[1::2], seed, heading=True)
        if abs(a - b) > 0.005 or np.linalg.norm(left.position - right.position) > 0.012:
            raise ValueError("Inconsistent lidar alignment at the floor mark")
        return (a + b) / 2

    def _fit(self, rays: Array, seed: Array, *, heading: bool) -> tuple[PositionFix, float]:
        if (
            rays.ndim != 2
            or rays.shape[1] != 3
            or seed.shape != (3,)
            or not np.isfinite(seed).all()
            or not np.isfinite(rays).all()
        ):
            raise ValueError("Expected XYZ returns and a finite sensor position")
        ranges = np.linalg.norm(rays, axis=1)
        points = rays[(ranges > 0.62) & (ranges < 6.0)]
        estimate = seed.astype(float, copy=True)
        yaw = 0.0
        coarse = ((0.22, 0.13), (0.16, 0.095), (0.12, 0.06)) if heading else ()
        fine = ((0.12, 0.08), (0.08, 0.04), (0.063, 0.025), (0.050, 0.016))
        for radius, scale in (*coarse, *fine):
            relative = Rotation.from_euler("z", yaw).apply(points) if heading else points
            placed = relative + estimate
            dist, nearest = self._tree.query(placed, distance_upper_bound=radius)
            use = dist < radius
            if use.sum() < 80:
                raise ValueError("Too few lidar returns overlap the registered survey")
            index = nearest[use]
            normals = self._normals[index]
            error = (normals * (placed[use] - self._points[index])).sum(axis=1)
            weights = np.maximum(0.0, 1 - (error / scale) ** 2) ** 2
            design = normals
            if heading:
                tangent = np.cross([0, 0, 1], relative[use])
                design = np.column_stack((normals, (normals * tangent).sum(axis=1)))
            weighted = design.T * weights
            information = weighted @ design
            support = float(np.linalg.eigvalsh(information)[0])
            if support < 1.0 or weights.sum() < 60:
                raise ValueError("Lidar returns do not constrain all fitted axes")
            delta = np.linalg.solve(information, weighted @ error)
            estimate -= delta[:3]
            if heading:
                yaw -= float(delta[3])
                if abs(yaw) > 0.085:
                    raise ValueError("Outside the marked heading range")
        residual = float(np.sqrt(np.average(error**2, weights=weights)))
        if residual > 0.008 or np.linalg.norm(estimate - seed) > 0.11:
            raise ValueError("Lidar registration exceeds local tracking bounds")
        return PositionFix(estimate, support, residual), yaw
