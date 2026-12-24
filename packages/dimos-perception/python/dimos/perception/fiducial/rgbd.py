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


"""Metric fiducial poses from rectified, capture-matched DimOS RGB-D frames."""

from collections.abc import Iterable
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.marker_pose import camera_info_to_cv_matrices, create_aruco_detector
from dimos.perception.fiducial.registration import CameraIntrinsics, Correspondence, Vec3

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


@dataclass(frozen=True)
class TagPose:
    """Centre of the printed square. Local X points right, Y up, Z out of the paper."""

    ts: float
    position_m: NDArray[np.float64]
    rotation: Rotation
    plane_rms_m: float


class TagMount(BaseModel):
    """Printed square with axes parallel to its link. Offset is the centre of its face."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    marker_id: int = Field(ge=0)
    offset_m: Vec3


def rigid_pose(
    poses: dict[int, TagPose], mounts: tuple[TagMount, ...], size_m: float
) -> TagPose | None:
    """Fit one body pose to all currently visible tags of equal size.

    One visible tag is sufficient. When more are visible, their separation
    provides a longer baseline for estimating rotation than one small square.
    Inconsistent detections must never move a grasp to a compromise pose.
    """
    visible = [(poses[m.marker_id], np.asarray(m.offset_m)) for m in mounts if m.marker_id in poses]
    if not visible:
        return None
    first, offset = visible[0]
    if len(visible) == 1:
        return TagPose(
            first.ts,
            first.position_m - first.rotation.apply(offset),
            first.rotation,
            first.plane_rms_m,
        )
    if any(pose.ts != first.ts for pose, _ in visible):
        raise ValueError("Body markers must come from the same exposure")
    corners = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) * (size_m / 2)
    local = np.vstack([offset + corners for _, offset in visible])
    measured = np.vstack([p.position_m + p.rotation.apply(corners) for p, _ in visible])
    src = local.mean(axis=0)
    dst = measured.mean(axis=0)
    u, _, vt = np.linalg.svd((measured - dst).T @ (local - src))
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    orientation = Rotation.from_matrix(u @ vt)
    position = dst - orientation.apply(src)
    if any(
        np.linalg.norm(position + orientation.apply(offset) - p.position_m) > 0.006
        or (orientation.inv() * p.rotation).magnitude() > 0.12
        for p, offset in visible
    ):
        raise ValueError("Observed markers disagree with the rigid mount")
    return TagPose(first.ts, position, orientation, max(p.plane_rms_m for p, _ in visible))


class DepthFiducials:
    """Recover a metric pose directly from decoded corners and registered depth.

    Only aligned axial depth is supported. Never fill a missing tag from a
    previous frame or use the camera pose when the surveyed transform is absent.
    """

    def __init__(
        self,
        info: CameraInfo,
        world_from_optical: Transform,
        size_m: float,
        dictionary: str = "DICT_4X4_50",
        *,
        depth_bias_m: float = 0.0,
    ) -> None:
        self.intrinsics = CameraIntrinsics.from_info(info)
        matrix, distortion = camera_info_to_cv_matrices(info)
        if (
            info.frame_id != world_from_optical.child_frame_id
            or not world_from_optical.frame_id
            or not np.isfinite(size_m)
            or size_m <= 0
            or not -0.05 <= depth_bias_m <= 0.05
        ):
            raise ValueError("Supply a calibrated camera and an optical-to-world transform")
        self.info = info
        self.size_m = size_m
        self.depth_bias_m = depth_bias_m
        self.detector = create_aruco_detector(dictionary)
        params = self.detector.getDetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector.setDetectorParameters(params)
        self._contours = create_aruco_detector(dictionary)
        contour = self._contours.getDetectorParameters()
        contour.adaptiveThreshWinSizeMin = 5
        contour.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
        self._contours.setDetectorParameters(contour)
        self.matrix, self.distortion = matrix, distortion
        self.inverse = np.linalg.inv(matrix)
        self.world_matrix = world_from_optical.to_matrix()
        if not np.isfinite(self.world_matrix).all():
            raise ValueError("Nonfinite camera transform")

    def measure(
        self, image: Image, depth: Image, *, groups: tuple[frozenset[int], ...] = ()
    ) -> dict[int, TagPose]:
        """Try to see at least one tag per rigid body, always in this exposure."""
        if (
            not np.isfinite([image.ts, depth.ts]).all()
            or abs(image.ts - depth.ts) > 0.005
            or any(
                (frame.frame_id, frame.width, frame.height)
                != (self.info.frame_id, self.info.width, self.info.height)
                for frame in (image, depth)
            )
        ):
            raise ValueError("RGB-D capture times, frame IDs or dimensions disagree")
        self._check_depth(depth)
        # A head-on planar tag can have a degenerate IPPE solution even
        # with perfect aligned depth. Decode the ID without a monocular
        # pose estimate. The metric checks below apply to every quad.
        gray = image.to_grayscale().as_numpy()
        poses: dict[int, TagPose] = {}
        outlines: dict[int, NDArray[np.float64]] = {}
        ambiguous: set[int] = set()
        # A three-pixel threshold block can decode the ID on an inner
        # edge of a small printed marker. Only when geometry fails or a
        # body is missing, try fitting the outer ink contour on this image.
        for detector in (self.detector, self._contours):
            corners, ids, _ = detector.detectMarkers(gray)
            if ids is None:
                if not groups:
                    break
                continue
            seen: set[int] = set()
            for quad, marker_id in zip(corners, ids.flat, strict=True):
                key = int(marker_id)
                pixels = quad.reshape(4, 2).astype(np.float64)
                original = outlines.setdefault(key, pixels)
                width = np.linalg.norm(original[1] - original[0])
                if key in seen or np.max(np.linalg.norm(original - pixels, axis=1)) > 0.2 * width:
                    ambiguous.add(key)
                    poses.pop(key, None)
                seen.add(key)
                if key not in ambiguous and key not in poses:
                    pose = self._lift(pixels, depth, image.ts)
                    if pose is not None:
                        poses[key] = pose
            if groups:
                if all(not group.isdisjoint(poses) for group in groups):
                    break
            elif len(poses) == len(outlines):
                break
        return poses

    def backdrop(self, depth: Image) -> NDArray[np.float64]:
        """Subsample registered axial depth into metric points in the calibrated world."""
        self._check_depth(depth)
        stride = max(1, min(depth.width, depth.height) // 112)
        rows, cols = np.mgrid[: depth.height : stride, : depth.width : stride]
        cloud = self._points(depth, rows.ravel(), cols.ravel())
        points: NDArray[np.float64] = cloud @ self.world_matrix[:3, :3].T + self.world_matrix[:3, 3]
        return points

    def _check_depth(self, depth: Image) -> None:
        if (
            depth.frame_id != self.info.frame_id
            or depth.as_numpy().shape != (self.info.height, self.info.width)
            or depth.format not in (ImageFormat.DEPTH16, ImageFormat.DEPTH)
        ):
            raise ValueError("Expected registered millimetre or metre depth")

    def _points(
        self, depth: Image, rows: NDArray[np.intp], cols: NDArray[np.intp]
    ) -> NDArray[np.float64]:
        values = depth.as_numpy()[rows, cols].astype(np.float64)
        if depth.format is ImageFormat.DEPTH16:
            values *= 0.001
        valid = np.isfinite(values) & (values > 0)
        values -= self.depth_bias_m
        valid &= values > 0
        pixels = np.column_stack((cols[valid], rows[valid])).astype(np.float64)
        return self._rays(pixels) * values[valid, None]

    def _rays(self, pixels: NDArray[np.float64]) -> NDArray[np.float64]:
        """Use the color lens model for corners, aligned depth and support points."""
        if len(pixels) and self.distortion.any():
            normalized = cv2.undistortPoints(
                pixels.reshape(-1, 1, 2), self.matrix, self.distortion
            ).reshape(-1, 2)
            return np.column_stack((normalized, np.ones(len(pixels))))
        rays: NDArray[np.float64] = np.column_stack((pixels, np.ones(len(pixels)))) @ self.inverse.T
        return rays

    def _lift(self, pixels: NDArray[np.float64], depth: Image, ts: float) -> TagPose | None:
        center = pixels.mean(axis=0)
        # Sample only the interior. Edge depth can be against the background.
        u, v = np.meshgrid(np.linspace(-0.37, 0.37, 15), np.linspace(-0.37, 0.37, 15))
        grid = (
            center
            + u.reshape(-1, 1) * (pixels[1] - pixels[0])
            + v.reshape(-1, 1) * (pixels[3] - pixels[0])
        )
        cols, rows = np.rint(grid).astype(np.intp).T
        if (
            min(rows.min(), cols.min()) < 0
            or cols.max() >= depth.width
            or rows.max() >= depth.height
        ):
            return None
        cloud = self._points(depth, rows, cols)
        if len(cloud) < 0.8 * len(rows):
            return None
        mean = cloud.mean(axis=0)
        relative = cloud - mean
        values, axes = np.linalg.eigh(relative.T @ relative / len(cloud))
        rms = float(np.sqrt(max(0.0, values[0])))
        if rms > 0.004 or values[1] < (self.size_m * 0.09) ** 2:
            return None
        normal = axes[:, 0]
        if normal @ mean > 0:
            normal = -normal
        corner_rays = self._rays(pixels)
        angles = corner_rays @ normal
        if np.max(angles) > -0.3:
            return None
        xyz = corner_rays * ((mean @ normal) / angles)[:, None]
        lengths = np.linalg.norm(np.roll(xyz, -1, axis=0) - xyz, axis=1)
        if np.max(abs(lengths / self.size_m - 1)) > 0.1:
            return None
        x = xyz[1] + xyz[2] - xyz[0] - xyz[3]
        x /= np.linalg.norm(x)
        y = np.cross(normal, x)
        # Intersect the diagonals for the center of the square in 3D.
        axes_world = self.world_matrix[:3, :3]
        return TagPose(
            ts=ts,
            position_m=axes_world @ xyz.mean(axis=0) + self.world_matrix[:3, 3],
            rotation=Rotation.from_matrix(axes_world @ np.column_stack((x, y, normal))),
            plane_rms_m=rms,
        )


class MarkerSurvey(BaseModel):
    """Fixed tag centres measured in metres in a single surveyed frame."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    tag_size_m: float = Field(gt=0)
    fit: dict[int, Vec3] = Field(min_length=4)
    check: dict[int, Vec3] = Field(min_length=2)

    @model_validator(mode="after")
    def check_labels(self) -> Self:
        if self.fit.keys() & self.check.keys() or not (self.fit.keys() | self.check.keys()) <= set(
            range(50)
        ):
            raise ValueError("Provide separate fit and check IDs in DICT_4X4_50")
        return self

    def measure(
        self, info: CameraInfo, frames: Iterable[tuple[Image, Image]]
    ) -> tuple[tuple[Correspondence, ...], tuple[Correspondence, ...]]:
        """Deproject in the optical frame only. Keep the validation points out of registration."""
        identity = Transform.from_matrix(
            np.eye(4), frame_id="optical", child_frame_id=info.frame_id
        )
        detector = DepthFiducials(info, identity, self.tag_size_m)
        centers: dict[int, list[NDArray[np.float64]]] = {
            k: [] for k in self.fit.keys() | self.check.keys()
        }
        previous = (-np.inf, -np.inf)
        for color, depth in frames:
            if color.ts <= previous[0] or depth.ts <= previous[1]:
                raise ValueError("Use independent, ordered camera captures")
            previous = color.ts, depth.ts
            for key, tag in detector.measure(color, depth).items():
                if key in centers:
                    centers[key].append(tag.position_m)
            if all(len(samples) >= 12 for samples in centers.values()):
                break

        def section(points: dict[int, Vec3]) -> tuple[Correspondence, ...]:
            result = []
            for key, world in points.items():
                samples = np.asarray(centers[key])
                if len(samples) < 12:
                    raise ValueError(
                        f"Marker {key} has only {len(samples)} aligned readings. Need 12"
                    )
                center = np.median(samples, axis=0)
                if np.percentile(np.linalg.norm(samples - center, axis=1), 95) > 0.005:
                    raise ValueError(f"Marker {key} moved or has noisy depth")
                result.append(Correspondence(optical_m=tuple(center), world_m=world))
            return tuple(result)

        return section(self.fit), section(self.check)
