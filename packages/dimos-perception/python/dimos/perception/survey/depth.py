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

"""Compare registered depth to a scene rendered on the same camera rays."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict
from scipy.spatial.transform import Rotation

from dimos.perception.fiducial.registration import CameraIntrinsics, Registration

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


class DepthComparison(BaseModel):
    """Positive signed errors mean the proxy is farther than the sensor return."""

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)
    pixels: int
    paired: int
    only_observed: int
    only_rendered: int
    neither: int
    median_signed_m: float
    p95_absolute_m: float
    too_near: int
    too_far: int
    tolerance_m: float


def compare_depth(
    observed_m: NDArray[np.floating],
    rendered_m: NDArray[np.floating],
    mask: NDArray[np.bool_],
    *,
    tolerance_m: float,
) -> DepthComparison:
    """Use rectified axial metres. Missing data cannot count as agreement."""
    if not 0 < tolerance_m < float("inf"):
        raise ValueError("Specify a finite positive distance tolerance")
    if (
        mask.ndim != 2
        or mask.dtype != np.bool_
        or any(x.shape != mask.shape or x.dtype.kind != "f" for x in (observed_m, rendered_m))
    ):
        raise ValueError("Provide aligned floating-point depth in metres and a boolean image mask")
    a = mask & np.isfinite(observed_m) & (observed_m > 0)
    b = mask & np.isfinite(rendered_m) & (rendered_m > 0)
    valid = a & b
    if not valid.any():
        raise ValueError("No overlapping valid depth in the selected region")
    e = rendered_m[valid].astype(np.float64) - observed_m[valid]
    return DepthComparison(
        pixels=int(mask.sum()),
        paired=len(e),
        only_observed=int((a & ~b).sum()),
        only_rendered=int((b & ~a).sum()),
        neither=int((mask & ~(a | b)).sum()),
        median_signed_m=float(np.median(e)),
        p95_absolute_m=float(np.percentile(np.abs(e), 95)),
        too_near=int((e < -tolerance_m).sum()),
        too_far=int((e > tolerance_m).sum()),
        tolerance_m=tolerance_m,
    )


def support_depth(
    lens: CameraIntrinsics,
    camera: Registration,
    *,
    x_m: tuple[float, float],
    y_m: tuple[float, float],
    height_m: float,
) -> NDArray[np.float64]:
    """Render an isolated horizontal rectangle. Mask known occluders separately.

    Camera and surface must share a surveyed frame. Resolve the camera pose
    at exposure time before calling this function. Depth bias belongs on the
    measurement side and must be applied exactly once.
    """
    if not np.isfinite([*x_m, *y_m, height_m]).all() or x_m[0] >= x_m[1] or y_m[0] >= y_m[1]:
        raise ValueError("Invalid horizontal support extent")
    u, v = np.meshgrid(np.arange(lens.width), np.arange(lens.height))
    uv = np.stack([u, v], axis=-1).astype(np.float64).reshape(-1, 1, 2)
    xy = cv2.undistortPoints(
        uv, lens.info(camera.optical_frame).get_K_matrix(), np.asarray(lens.distortion)
    ).reshape(-1, 2)
    ray = Rotation.from_quat(camera.rotation_xyzw).apply(np.column_stack([xy, np.ones(len(xy))]))
    origin = np.asarray(camera.origin_m)
    dz = ray[:, 2]
    z = np.divide(height_m - origin[2], dz, out=np.full_like(dz, np.nan), where=np.abs(dz) > 1e-8)
    x, y = (origin[:2] + ray[:, :2] * z[:, None]).T
    valid = (z > 0) & (x >= x_m[0]) & (x <= x_m[1]) & (y >= y_m[0]) & (y <= y_m[1])
    return np.asarray(np.where(valid, z, np.nan).reshape(lens.height, lens.width), dtype=np.float64)
