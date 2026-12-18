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


"""Register an aligned RGB-D camera to metric surveyed points."""

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo

Vec3 = tuple[float, float, float]


class CameraIntrinsics(BaseModel):
    """Image shape and pinhole projection, optionally with Brown-Conrady distortion."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    width: int = Field(gt=0, le=8192)
    height: int = Field(gt=0, le=8192)
    fx: float = Field(gt=0)
    fy: float = Field(gt=0)
    cx: float
    cy: float
    distortion: tuple[float, float, float, float, float] = (0, 0, 0, 0, 0)

    @classmethod
    def from_info(cls, info: CameraInfo) -> Self:
        if len(info.K) != 9 or not info.frame_id:
            raise ValueError("A projection and optical frame are required")
        if not cls._supported(info):
            raise ValueError("Supply rectified RGB-D or the five standard plumb_bob coefficients")
        k1, k2, p1, p2, k3 = info.D or [0.0] * 5
        view = cls(
            width=info.width,
            height=info.height,
            fx=info.K[0],
            fy=info.K[4],
            cx=info.K[2],
            cy=info.K[5],
            distortion=(k1, k2, p1, p2, k3),
        )
        if not view.matches(info):
            raise ValueError("Expected a calibrated pinhole projection with aligned depth")
        return view

    @staticmethod
    def _supported(info: CameraInfo) -> bool:
        return (
            info.distortion_model in ("", "plumb_bob")
            and len(info.D) in (0, 5)
            and (info.distortion_model == "plumb_bob" or not np.any(info.D))
        )

    def info(self, frame_id: str) -> CameraInfo:
        return CameraInfo(
            width=self.width,
            height=self.height,
            frame_id=frame_id,
            K=[self.fx, 0, self.cx, 0, self.fy, self.cy, 0, 0, 1],
            D=list(self.distortion),
            distortion_model="plumb_bob",
        )

    def matches(self, info: CameraInfo) -> bool:
        return bool(
            (info.width, info.height) == (self.width, self.height)
            and len(info.K) == 9
            and np.allclose(info.K, self.info(info.frame_id).K, rtol=0, atol=1e-4)
            and self._supported(info)
            and np.allclose(info.D or [0] * 5, self.distortion, rtol=0, atol=1e-8)
        )


class Correspondence(BaseModel):
    """Same physical point in the survey and deprojected from raw axial depth."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    optical_m: Vec3
    world_m: Vec3


class Registration(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    frame_id: str = Field(min_length=1)
    optical_frame: str = Field(min_length=1)
    origin_m: Vec3
    rotation_xyzw: tuple[float, float, float, float]
    depth_bias_m: float = Field(ge=-0.05, le=0.05)

    @model_validator(mode="after")
    def check_transform(self) -> Self:
        if (
            self.frame_id == self.optical_frame
            or abs(np.linalg.norm(self.rotation_xyzw) - 1) > 1e-5
        ):
            raise ValueError("Check registration frames and unit quaternion")
        return self

    def transform(self) -> Transform:
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat(self.rotation_xyzw).as_matrix()
        matrix[:3, 3] = self.origin_m
        return Transform.from_matrix(
            matrix, frame_id=self.frame_id, child_frame_id=self.optical_frame
        )


class RegistrationFit(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    camera: Registration
    fit_rms_m: float = Field(ge=0)
    validation_errors_m: tuple[float, ...] = Field(min_length=2)


def register_camera(
    fit: tuple[Correspondence, ...],
    validation: tuple[Correspondence, ...],
    *,
    frame_id: str,
    optical_frame: str,
) -> RegistrationFit:
    """Estimate axial bias before rigid alignment. Preserve the supplied metric scale."""
    points = (*fit, *validation)
    raw = np.array([p.optical_m for p in points])
    world = np.array([p.world_m for p in points])
    n = len(fit)
    if n < 4 or len(validation) < 2 or len({p.world_m for p in points}) != len(points):
        raise ValueError("Use four or more distinct fit points and two additional check points")
    if min(raw[:, 2]) < 0.1:
        raise ValueError("Depth measurements must be in front of the camera")
    rays = raw / raw[:, 2:]
    centre = world[:n].mean(axis=0)
    target = world[:n] - centre
    if (
        any(
            np.linalg.svd(samples - samples.mean(axis=0), compute_uv=False)[1] < 0.1
            for samples in (target, raw[:n])
        )
        or np.ptp(rays[:n], axis=0).max() < 0.1
    ):
        raise ValueError("Survey points must span two axes and multiple depth rays")

    def solve(bias: float) -> tuple[Rotation, NDArray[np.float64], NDArray[np.float64]]:
        corrected = raw - bias * rays
        origin = corrected[:n].mean(axis=0)
        rot, _ = Rotation.align_vectors(target, corrected[:n] - origin)
        translation = centre - rot.apply(origin)
        residual = np.linalg.norm(rot.apply(corrected) + translation - world, axis=1)
        return rot, translation, residual

    result = minimize_scalar(
        lambda b: float(np.mean(np.square(solve(b)[2][:n]))),
        method="bounded",
        bounds=(-0.05, 0.05),
        options={"xatol": 1e-9},
    )
    if not result.success or abs(result.x) > 0.0499:
        raise ValueError("Axial bias hit the calibration limit")
    rotation, origin, errors = solve(result.x)
    return RegistrationFit(
        camera=Registration(
            frame_id=frame_id,
            optical_frame=optical_frame,
            origin_m=tuple(origin),
            rotation_xyzw=tuple(rotation.as_quat()),
            depth_bias_m=float(result.x),
        ),
        fit_rms_m=float(np.sqrt(np.mean(np.square(errors[:n])))),
        validation_errors_m=tuple(errors[n:]),
    )
