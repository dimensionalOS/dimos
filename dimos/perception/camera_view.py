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

"""A calibrated camera at one pose: world points to pixels, and pixels back to world rays.

``CameraInfo`` holds a camera's intrinsics and distortion, and tf its optical frame's pose
(OpenCV convention: x right, y down, z forward). :class:`CameraView` binds the two at one
moment. :func:`project_pixels` applies the calibration's distortion and
:meth:`CameraView.pixel_rays` undoes it, so pixels and rays agree with the pictures.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import ArrayLike, NDArray

if TYPE_CHECKING:
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo

FloatArray = NDArray[np.float64]


def project_pixels(points_optical: ArrayLike, info: CameraInfo) -> FloatArray:
    """Pixel coordinates of optical-frame points (N, 3) under the camera's own model.

    Applies the recorded distortion (equidistant fisheye or the radtan family) so the
    pixels land where the image's pixels actually are; an undistorted calibration falls
    through to the pinhole projection. Points beyond the model's monotonic radius get
    out-of-image pixels. Points at or behind the camera give meaningless pixels.
    """
    points = np.atleast_2d(np.asarray(points_optical, dtype=np.float64))
    fx, fy = info.K[0], info.K[4]
    cx, cy = info.K[2], info.K[5]
    coefficients = np.asarray(info.D if info.D is not None else (), dtype=np.float64)
    xy = points[:, :2] / points[:, 2:3]
    if coefficients.size == 0 or not np.any(coefficients):
        return np.column_stack((xy[:, 0] * fx + cx, xy[:, 1] * fy + cy))

    # cv2 loads on first use: message and detection modules import this one.
    import cv2

    fisheye = info.distortion_model == "equidistant"
    # The polynomial is calibrated only out to the image corner; beyond it the projection
    # extrapolates or folds back into the image, so points past the corner's angle (or past
    # the first fold) are unmappable.
    corners = np.array(
        [[0, 0], [info.width, 0], [0, info.height], [info.width, info.height]], dtype=np.float64
    )
    corner_limit = float(np.hypot((corners[:, 0] - cx) / fx, (corners[:, 1] - cy) / fy).max())
    theta = np.linspace(0.0, np.pi / 2 * 0.99, 2048)
    if fisheye:
        k = np.zeros(4)
        k[: min(4, coefficients.size)] = coefficients[:4]
        distorted = theta * (
            1 + k[0] * theta**2 + k[1] * theta**4 + k[2] * theta**6 + k[3] * theta**8
        )
        radius = np.tan(theta)
    else:
        k = np.zeros(3)
        radial = coefficients[[0, 1]].tolist() + (
            [coefficients[4]] if coefficients.size > 4 else []
        )
        k[: len(radial)] = radial
        radius = np.tan(theta)
        distorted = radius * (1 + k[0] * radius**2 + k[1] * radius**4 + k[2] * radius**6)
    beyond = np.nonzero((np.diff(distorted) <= 0) | (distorted[1:] > corner_limit))[0]
    r_max = radius[beyond[0]] if len(beyond) else radius[-1]

    pixels = np.full((len(points), 2), -1.0)
    mappable = (xy**2).sum(axis=1) <= r_max**2
    if mappable.any():
        pts = np.ascontiguousarray(points[mappable, :3])
        camera_matrix = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        zero = np.zeros(3)
        if fisheye:
            projected, _ = cv2.fisheye.projectPoints(
                pts.reshape(-1, 1, 3), zero, zero, camera_matrix, coefficients[:4]
            )
        else:
            projected, _ = cv2.projectPoints(pts, zero, zero, camera_matrix, coefficients)
        pixels[mappable] = projected.reshape(-1, 2)
    return pixels


class CameraView:
    """A calibrated camera with its optical frame posed in the world.

    Args:
        info: The camera's calibration; ``info.frame_id`` is its optical frame.
        world_from_optical: 4x4 pose of the optical frame in the world.
        name: What to call the camera; the optical frame by default.
    """

    def __init__(
        self, info: CameraInfo, world_from_optical: ArrayLike, name: str | None = None
    ) -> None:
        pose = np.array(world_from_optical, dtype=np.float64)
        if pose.shape != (4, 4):
            raise ValueError(f"world_from_optical must be 4x4, got {pose.shape}")
        pose.setflags(write=False)
        self.info = info
        self.name = info.frame_id if name is None else name
        self.world_from_optical = pose
        self._optical_from_world = np.linalg.inv(pose)
        K = np.asarray(info.K, dtype=np.float64).reshape(3, 3)
        K.setflags(write=False)
        self._K = K
        self._K_inv = np.linalg.inv(K)
        self._D = np.asarray(info.D if info.D is not None else (), dtype=np.float64)

    @classmethod
    def from_transform(
        cls, info: CameraInfo, world_to_optical: Transform, name: str | None = None
    ) -> CameraView:
        """From the transform ``tf.get(optical, world)`` gives (world points to optical)."""
        return cls(info, np.linalg.inv(world_to_optical.to_matrix()), name)

    def __repr__(self) -> str:
        x, y, z = self.position
        return (
            f"CameraView({self.name!r}, {self.width}x{self.height}, at ({x:.3f}, {y:.3f}, {z:.3f}))"
        )

    @property
    def K(self) -> FloatArray:
        return self._K

    @property
    def width(self) -> int:
        return int(self.info.width)

    @property
    def height(self) -> int:
        return int(self.info.height)

    @property
    def position(self) -> FloatArray:
        return self.world_from_optical[:3, 3].copy()

    @property
    def rotation(self) -> FloatArray:
        return self.world_from_optical[:3, :3].copy()

    @property
    def forward(self) -> FloatArray:
        """The optical axis (unit vector) in the world."""
        return self.world_from_optical[:3, 2].copy()

    @property
    def distorted(self) -> bool:
        return bool(self._D.size and np.any(self._D))

    def pixel_rays(self, uv: ArrayLike) -> tuple[FloatArray, FloatArray]:
        """The world rays through one or more pixels.

        Returns:
            The camera centre (3,) and unit directions, (3,) for one pixel or (N, 3).
        """
        pixels = np.asarray(uv, dtype=np.float64)
        single = pixels.ndim == 1
        pixels = np.atleast_2d(pixels)
        if self.distorted:
            # cv2 loads on first use: message and detection modules import this one.
            import cv2

            points = np.ascontiguousarray(pixels.reshape(-1, 1, 2))
            # Undistortion iterates to well under a thousandth of a pixel.
            criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-12)
            if self.info.distortion_model == "equidistant":
                normal = cv2.fisheye.undistortPoints(
                    points, self._K, self._D[:4], criteria=criteria
                )
            else:
                identity = np.eye(3)
                normal = cv2.undistortPointsIter(
                    points, self._K, self._D, identity, identity, criteria
                )
            directions_cam = np.column_stack([normal.reshape(-1, 2), np.ones(len(pixels))])
        else:
            homogeneous = np.column_stack([pixels, np.ones(len(pixels))])
            directions_cam = homogeneous @ self._K_inv.T
        directions = directions_cam @ self.world_from_optical[:3, :3].T
        directions /= np.linalg.norm(directions, axis=1, keepdims=True)
        return self.position, directions[0] if single else directions

    def at_depth(self, uv: ArrayLike, depth: float) -> FloatArray:
        """World points ``depth`` along the optical axis on the pixels' rays: (3,) or (N, 3)."""
        origin, directions = self.pixel_rays(uv)
        along = np.atleast_2d(directions) @ self.forward
        points = origin + np.atleast_2d(directions) * (depth / along)[:, None]
        return np.asarray(points[0] if np.ndim(directions) == 1 else points, dtype=np.float64)

    def to_optical(self, points: ArrayLike) -> FloatArray:
        """World points in the optical frame, (N, 3)."""
        world = np.atleast_2d(np.asarray(points, dtype=np.float64))
        return np.asarray(
            world @ self._optical_from_world[:3, :3].T + self._optical_from_world[:3, 3],
            dtype=np.float64,
        )

    def project(self, points: ArrayLike) -> tuple[FloatArray, FloatArray]:
        """Pixels and depths (distance along the optical axis) of world points.

        Points behind the camera get a non-positive depth; their pixels are meaningless.

        Returns:
            ``uv`` (2,) or (N, 2), and ``depth`` () or (N,).
        """
        single = np.asarray(points).ndim == 1
        optical = self.to_optical(points)
        with np.errstate(divide="ignore", invalid="ignore"):
            uv = project_pixels(optical, self.info)
        depth = optical[:, 2]
        if single:
            return uv[0], depth[0]
        return uv, depth

    def in_image(self, uv: ArrayLike, margin: float = 0.0) -> NDArray[np.bool_]:
        """Which pixels lie in the picture, ``margin`` pixels in from its edges.

        In means ``margin <= u < width - margin`` (and alike for ``v``), so an in-image
        pixel truncated to integers indexes the picture.
        """
        pixels = np.atleast_2d(np.asarray(uv, dtype=np.float64))
        return np.asarray(
            (pixels[:, 0] >= margin)
            & (pixels[:, 0] < self.width - margin)
            & (pixels[:, 1] >= margin)
            & (pixels[:, 1] < self.height - margin),
            dtype=bool,
        )

    def on_plane(
        self, uv: ArrayLike, plane_point: ArrayLike, plane_normal: ArrayLike
    ) -> FloatArray:
        """Where pixels' rays meet a plane: (3,) for one pixel or (N, 3), NaN where a ray misses."""
        origin, directions = self.pixel_rays(uv)
        return rays_on_plane(origin, directions, plane_point, plane_normal)


def rays_on_plane(
    origin: ArrayLike, directions: ArrayLike, plane_point: ArrayLike, plane_normal: ArrayLike
) -> FloatArray:
    """Where rays from one origin meet a plane, NaN for a ray parallel to it or facing away.

    Returns:
        (3,) for one direction, else (N, 3).
    """
    d = np.asarray(directions, dtype=np.float64)
    single = d.ndim == 1
    d = np.atleast_2d(d)
    o = np.asarray(origin, dtype=np.float64)
    n = np.asarray(plane_normal, dtype=np.float64)
    facing = d @ n
    with np.errstate(divide="ignore", invalid="ignore"):
        t = float((np.asarray(plane_point, dtype=np.float64) - o) @ n) / facing
        points = o + t[:, None] * d
    points[~(np.isfinite(t) & (t > 0) & (np.abs(facing) >= 1e-12))] = np.nan
    return points[0] if single else points


@dataclass(frozen=True)
class Triangulation:
    """A point seen from several cameras.

    Attributes:
        point: Least-squares closest point to all rays.
        gap: Largest distance from the point to any ray (metres); large means the views disagree.
        min_angle_deg: Smallest angle between any two rays; small means poor depth precision.
    """

    point: FloatArray
    gap: float
    min_angle_deg: float


def triangulate(origins: Sequence[ArrayLike], directions: Sequence[ArrayLike]) -> Triangulation:
    """The point closest to two or more rays, with quality measures."""
    if len(origins) != len(directions) or len(origins) < 2:
        raise ValueError("triangulate needs at least two rays")
    o = np.array(origins, dtype=np.float64)
    d = np.array(directions, dtype=np.float64)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for oi, di in zip(o, d, strict=True):
        projector = np.eye(3) - np.outer(di, di)
        A += projector
        b += projector @ oi
    point = np.asarray(np.linalg.lstsq(A, b, rcond=None)[0], dtype=np.float64)
    offsets = point - o
    along = np.sum(offsets * d, axis=1, keepdims=True)
    gap = float(np.max(np.linalg.norm(offsets - along * d, axis=1)))
    cosines = np.clip(np.abs(d @ d.T), -1.0, 1.0)
    np.fill_diagonal(cosines, -1.0)
    min_angle = float(np.degrees(np.arccos(cosines.max())))
    return Triangulation(point=point, gap=gap, min_angle_deg=min_angle)
