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

"""Review multi-view landmarks in an arbitrary reconstruction, then set the scale."""

from dataclasses import dataclass
import hashlib
from pathlib import Path
from typing import Annotated

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.optimize import least_squares
from typing_extensions import Self

Point = NDArray[np.float64]
Name = Annotated[str, Field(pattern=r"^[A-Za-z][A-Za-z0-9_-]{0,62}$")]

Vec3 = tuple[float, float, float]
Pixel = tuple[float, float]


class CameraView(BaseModel):
    """COLMAP optical convention, x right, y down, z forward. Pixels at the extracted resolution."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    center: Vec3
    camera_from_world: tuple[Vec3, Vec3, Vec3]
    intrinsics: tuple[float, float, float, float]  # SIMPLE_RADIAL f, cx, cy, k
    width: int = Field(gt=0)
    height: int = Field(gt=0)

    @model_validator(mode="after")
    def check_pose(self) -> Self:
        r = np.asarray(self.camera_from_world)
        f, cx, cy, _ = self.intrinsics
        if not np.allclose(r @ r.T, np.eye(3), atol=1e-6) or np.linalg.det(r) < 0:
            raise ValueError("Invalid optical rotation")
        if f <= 0 or not 0 < cx < self.width or not 0 < cy < self.height:
            raise ValueError("Invalid camera intrinsics")
        return self

    def project(self, point: Point) -> Point:
        """Map one point in unscaled reconstruction coordinates to the extracted image."""
        if point.shape != (3,) or not np.isfinite(point).all():
            raise ValueError("Expected a finite 3D point")
        pixel = _project([self], point)[0]
        if not np.isfinite(pixel).all():
            raise ValueError("Point behind the camera")
        return np.asarray(pixel, dtype=np.float64)

    def quad_center(self, pixels: Point) -> Pixel:
        """Project the intersection of the diagonals of a planar marker in COLMAP pixels."""
        if pixels.shape != (4, 2):
            raise ValueError("A marker needs four ordered image corners")
        # A centroid moves with viewing angle. Straight lines intersect at
        # the same physical point only after undoing the lens distortion.
        a, b, c, d = _normalize([self] * 4, pixels)
        try:
            s, t = np.linalg.solve(np.column_stack((c - a, b - d)), b - a)
        except np.linalg.LinAlgError as exc:
            raise ValueError("Degenerate marker diagonals") from exc
        if not (0 < s < 1 and 0 < t < 1):
            raise ValueError("Marker diagonals do not intersect inside the square")
        center = a + s * (c - a)
        f, cx, cy, k = self.intrinsics
        x, y = (cx, cy) + center * (f * (1 + k * (center @ center)))
        return float(x), float(y)


class Reconstruction(BaseModel):
    """An indexed subset of a COLMAP model. Distances are still unscaled."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    video_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    clip_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    colmap: str
    model_id: int = Field(ge=0)
    total_views: int = Field(gt=0)
    points: int = Field(ge=0)
    rms_point_error_px: float | None = Field(ge=0)
    views: dict[str, CameraView]

    def check(self) -> None:
        count = len(self.views)
        if count < 6 or not 0.75 <= count / self.total_views <= 1:
            raise ValueError(f"Only {count} of {self.total_views} views share one reconstruction")
        if self.points < 100 or self.rms_point_error_px is None or self.rms_point_error_px > 2:
            raise ValueError("Insufficient structure or high reprojection error. Inspect the views")


class MetricLength(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    start: Name
    end: Name
    length_m: float = Field(gt=0)
    source: str = Field(min_length=1)


class Review(BaseModel):
    """Confirmed correspondences on the extracted images. At least one real measurement."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    camera_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    observations: dict[Name, dict[str, Pixel]] = Field(min_length=2)
    references: tuple[MetricLength, ...] = Field(min_length=1)
    checks: tuple[MetricLength, ...] = ()
    # Registered frames set aside for a visual check. Key each frame by filename.
    image_checks: dict[str, dict[Name, Pixel]] = Field(default_factory=dict)

    @model_validator(mode="after")
    def unique_lengths(self) -> Self:
        used = {image for pixels in self.observations.values() for image in pixels}
        for image, labels in self.image_checks.items():
            if image in used:
                raise ValueError(f"{image} already contributed to the landmark fit")
            if not labels or labels.keys() - self.observations.keys():
                raise ValueError(f"{image} needs checks of known landmarks")
        segments: set[frozenset[str]] = set()
        for length in (*self.references, *self.checks):
            pair = frozenset((length.start, length.end))
            if len(pair) != 2 or pair in segments:
                raise ValueError("Each measurement must cover a different pair of landmarks")
            segments.add(pair)
        return self


@dataclass(frozen=True)
class Triangulation:
    position: Point
    max_reprojection_px: float
    max_parallax_deg: float
    leave_one_out: float


class Landmark(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    position_m: Vec3
    max_reprojection_px: float = Field(ge=0)
    max_parallax_deg: float = Field(gt=0)
    leave_one_out_m: float = Field(ge=0)


class MetricSurvey(BaseModel):
    """Metric distances in COLMAP's arbitrary orientation. No asserted gravity direction."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    camera_sha256: str
    review_sha256: str
    video_sha256: str
    metres_per_unit: float = Field(gt=0)
    reference_errors_m: tuple[float, ...]
    check_errors_m: tuple[float, ...] = ()
    scale_sensitivity: float = Field(ge=0)
    landmarks: dict[str, Landmark]
    image_errors_px: dict[str, dict[str, float]] = Field(
        default_factory=dict, exclude_if=lambda v: not v
    )


def _intersect(centres: Point, rays: Point) -> Point:
    # Each projector removes the unknown component along the optical ray.
    projectors = np.eye(3) - rays[:, :, None] * rays[:, None, :]
    if np.linalg.cond(projectors.sum(0)) > 1e4:
        raise ValueError("Degenerate camera baseline")
    return np.asarray(
        np.linalg.solve(projectors.sum(0), np.einsum("ijk,ik->j", projectors, centres)),
        dtype=np.float64,
    )


@dataclass(frozen=True)
class _Fit:
    position: Point
    max_reprojection_px: float
    max_parallax_deg: float
    centres: Point
    rays: Point


def _project(views: list[CameraView], xyz: Point) -> Point:
    """Distorted SIMPLE_RADIAL projection, with NaN rows behind the optical plane."""
    rotations = np.array([view.camera_from_world for view in views])
    centres = np.array([view.center for view in views])
    optical = np.einsum("ijk,ik->ij", rotations, xyz - centres)
    depth = optical[:, 2:]
    normalized = optical[:, :2] / np.where(depth > 0, depth, np.nan)
    f, cx, cy, k = np.array([view.intrinsics for view in views]).T
    gain = f * (1 + k * np.sum(normalized**2, axis=1))
    return np.asarray(np.column_stack((cx, cy)) + normalized * gain[:, None], dtype=np.float64)


def _normalize(views: list[CameraView], samples: Point) -> Point:
    """Undo SIMPLE_RADIAL distortion for one pixel per view."""
    dimensions = np.array([(v.width, v.height) for v in views])
    if not np.all((0 <= samples) & (samples < dimensions)):
        raise ValueError("Landmark lies outside an extracted image")
    focal, cx, cy, radial = np.array([v.intrinsics for v in views]).T
    center = np.stack([cx, cy], axis=1)
    distorted = (samples - center) / focal[:, None]
    normal = distorted.copy()
    for _ in range(12):
        normal = distorted / (1 + radial[:, None] * np.sum(normal**2, axis=1, keepdims=True))
    return np.asarray(normal, dtype=np.float64)


def _fit(solution: Reconstruction, pixels: dict[str, Pixel], *, limit_px: float = 4) -> _Fit:
    if len(pixels) < 2:
        raise ValueError("Locate the feature in two distinct views first")
    if missing := pixels.keys() - solution.views.keys():
        raise ValueError(f"Unregistered views {sorted(missing)}")
    views = [solution.views[name] for name in pixels]
    positions = np.array([v.center for v in views], dtype=np.float64)
    rotations = np.array([v.camera_from_world for v in views])
    samples = np.array(list(pixels.values()), dtype=np.float64)
    normal = _normalize(views, samples)
    rays = np.column_stack((normal, np.ones(len(views))))
    rays = np.einsum("ijk,ij->ik", rotations, rays)
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    parallax = float(np.degrees(np.arccos(np.clip(np.abs(rays @ rays.T).min(), 0, 1))))
    if not parallax >= 8:
        raise ValueError(
            f"Insufficient parallax ({parallax:.1f} degrees). Move sideways and keep the feature in view"
        )

    def errors(x: Point) -> Point:
        return (_project(views, x) - samples).ravel()

    start = _intersect(positions, rays)
    if not np.all(np.isfinite(errors(start))):
        raise ValueError("Landmark does not project in front of every camera")
    estimate = least_squares(errors, start, loss="soft_l1")
    if not estimate.success or not np.all(np.isfinite(estimate.fun)):
        raise ValueError("Unable to fit the selected bearings")
    residuals = np.linalg.norm(estimate.fun.reshape(-1, 2), axis=1)
    idx = int(np.argmax(residuals))
    if residuals[idx] > limit_px:
        raise ValueError(
            f"Recheck {list(pixels)[idx]} ({residuals[idx]:.1f} px reprojection error)"
        )
    return _Fit(estimate.x, float(residuals[idx]), parallax, positions, rays)


def review_regions(
    solution: Reconstruction, anchors: dict[str, Pixel]
) -> dict[str, tuple[int, int]]:
    """Approximate crop centres in unused views. Never count them as measured pixels."""
    fit = _fit(solution, anchors)
    views = list(solution.views.values())
    regions = {}
    for (name, view), (x, y) in zip(
        solution.views.items(), _project(views, fit.position), strict=True
    ):
        if name not in anchors and 0 <= x < view.width and 0 <= y < view.height:
            # Show only a patch on an absolute grid. A prediction should not
            # influence which pixel in that patch a reviewer calls the corner.
            regions[name] = (10 * round(float(x) / 10), 10 * round(float(y) / 10))
    return regions


def triangulate(solution: Reconstruction, pixels: dict[str, Pixel]) -> Triangulation:
    """Intersect bearings, refine in the distorted images, check each held-out view."""
    if len(pixels) < 3:
        raise ValueError("Mark the same feature in at least three registered views")
    fitted = _fit(solution, pixels)
    positions, rays = fitted.centres, fitted.rays
    # This sensitivity measures agreement of the selected views. It cannot
    # reveal a wrong length reference, a warped map or a moving object.
    estimates = np.array(
        [
            _intersect(np.delete(positions, i, axis=0), np.delete(rays, i, axis=0))
            for i in range(len(pixels))
        ]
    )
    return Triangulation(
        position=fitted.position,
        max_reprojection_px=fitted.max_reprojection_px,
        max_parallax_deg=fitted.max_parallax_deg,
        leave_one_out=float(np.max(np.linalg.norm(estimates - fitted.position, axis=1))),
    )


def measure(folder: Path, *, exclude: tuple[str, ...] = ()) -> MetricSurvey:
    """Resolve reviewed correspondences to metric distances. Never infer scale from an object name."""
    cameras = (folder / "cameras.json").read_bytes()
    evidence = (folder / "review.json").read_bytes()
    review = Review.model_validate_json(evidence)
    if review.camera_sha256 != hashlib.sha256(cameras).hexdigest():
        raise ValueError("Review was made against different cameras")
    model = Reconstruction.model_validate_json(cameras)
    model.check()
    points: dict[str, Triangulation] = {}
    for name, pixels in review.observations.items():
        try:
            points[name] = triangulate(
                model, {image: pixel for image, pixel in pixels.items() if image not in exclude}
            )
        except ValueError as exc:
            raise ValueError(f"{name}: {exc}") from exc

    def baseline(ref: MetricLength) -> tuple[float, float]:
        if ref.start not in points or ref.end not in points:
            raise ValueError(f"Missing scale endpoints {ref.start}, {ref.end}")
        left, right = points[ref.start], points[ref.end]
        length = float(np.linalg.norm(left.position - right.position))
        if length <= 0 or (left.leave_one_out + right.leave_one_out) / length > 0.08:
            raise ValueError("Scale baseline is too short or landmarks are inconsistent")
        return length, (left.leave_one_out + right.leave_one_out) / length

    distances, spread = zip(*(baseline(ref) for ref in review.references), strict=True)
    known = np.array([ref.length_m for ref in review.references])
    scale = float(np.median(known / distances))
    error = np.asarray(distances) * scale - known
    if np.any(np.abs(error) / known > 0.03):
        raise ValueError("Scale references disagree by more than 3 percent")
    # These comparisons cannot improve the fit, even when the error is small.
    checks = []
    for check in review.checks:
        distance, _ = baseline(check)
        delta = distance * scale - check.length_m
        if abs(delta) > 0.03 * check.length_m:
            raise ValueError(
                f"Check {check.start} to {check.end} differs by {1000 * delta:+.1f} mm"
                " (over 3 percent). Recheck the images and lengths"
            )
        checks.append(delta)
    # Use the independent clicks once, after triangulation. A camera may
    # participate in SfM without contributing any marks to the fitted survey.
    image_errors: dict[str, dict[str, float]] = {}
    for image, labels in review.image_checks.items():
        if image in exclude:
            continue
        view = model.views.get(image)
        if view is None:
            raise ValueError(f"Unregistered check frame {image}")
        image_errors[image] = {}
        for label, (x, y) in labels.items():
            if not (0 <= x < view.width and 0 <= y < view.height):
                raise ValueError(f"{label} lies outside {image}")
            try:
                prediction = view.project(points[label].position)
            except ValueError as exc:
                raise ValueError(f"{label} lies behind the camera in {image}") from exc
            if not np.all((0 <= prediction) & (prediction < (view.width, view.height))):
                raise ValueError(f"{label} projects outside {image}")
            error_px = float(np.linalg.norm(prediction - (x, y)))
            if error_px > 4:
                raise ValueError(f"Check {label} on {image} missed by {error_px:.1f} px")
            image_errors[image][label] = error_px
    return MetricSurvey(
        image_errors_px=image_errors,
        video_sha256=model.video_sha256,
        camera_sha256=review.camera_sha256,
        review_sha256=hashlib.sha256(evidence).hexdigest(),
        metres_per_unit=scale,
        reference_errors_m=tuple(error.tolist()),
        check_errors_m=tuple(checks),
        scale_sensitivity=max(spread),
        landmarks={
            name: Landmark(
                position_m=(p.position * scale).tolist(),
                max_reprojection_px=p.max_reprojection_px,
                max_parallax_deg=p.max_parallax_deg,
                leave_one_out_m=p.leave_one_out * scale,
            )
            for name, p in points.items()
        },
    )
