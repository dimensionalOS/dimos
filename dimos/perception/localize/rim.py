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


"""Track the visible rim of a single, surveyed rectangular open container in metric depth."""

from collections.abc import Sequence

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.localize.support_plane import refine_level_support

Array = NDArray[np.float64]
Cloud = NDArray[np.float32]


def _rim_plane(points: Array, face: Array | None) -> tuple[Array, float]:
    """Fit the dominant near-level sheet with deterministic, bounded RANSAC and a TLS refit."""
    if len(points) < 64:
        raise ValueError("Too little planar rim visible")
    sample = points[np.linspace(0, len(points) - 1, 480, dtype=int)]
    a, b, c = sample[_TRIPLES].transpose(1, 0, 2)
    # A cropped rim can be little more than one line. The measured
    # vertical face supplies the second direction in the top plane.
    normals = np.cross(b - a, c - a if face is None else face * 0.10)
    # Reject tiny triangles and surfaces tilted >15 degrees away from the previous observation.
    stable = (abs(normals[:, 2]) > 0.002) & (
        np.linalg.norm(normals[:, :2], axis=1) < 0.27 * abs(normals[:, 2])
    )
    if not stable.any():
        raise ValueError("Rim points do not span a level plane")
    anchors, normals = a[stable], normals[stable]
    normals /= normals[:, 2:3]
    residuals = sample @ normals.T - np.sum(anchors * normals, axis=1)
    best = int(np.argmax((abs(residuals) < 0.0026).sum(axis=0)))
    center, normal = anchors[best], normals[best]
    for tolerance in (0.0025, 0.0013):
        inliers = points[abs((points - center) @ normal) < tolerance]
        if len(inliers) < max(40, len(points) * 0.3):
            raise ValueError("No dominant rim plane")
        center = inliers.mean(axis=0)
        centered = inliers - center
        covariance = centered.T @ centered
        if face is not None:
            covariance += len(inliers) * 0.05**2 * np.outer(face, face)
        values, vectors = np.linalg.eigh(covariance)
        if values[1] < len(inliers) * 0.012**2:
            raise ValueError("Rim visible along only one line")
        normal = vectors[:, 0] * np.sign(vectors[2, 0])
    y = np.cross(normal, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    return np.column_stack((np.cross(y, normal), y, normal)), float(center @ normal)


_TRIPLES = np.random.default_rng(42).integers(0, 480, (56, 3))


def _face_normal(points: Cloud, size: Array) -> Array | None:
    """Normal of the wall below the near handle, when a broad flat patch is visible."""
    x, y, z = points.transpose(2, 0, 1)
    a, b, h = size
    mask = (abs(x - a / 2) < 0.046) & (abs(y) < b * 0.42) & (z < -h * 0.43) & (z > -h * 0.78)
    face = points[mask][::3].astype(float)
    if len(face) < 60:
        return None
    for tolerance in (0.006, 0.002):
        center = face.mean(axis=0)
        q = face - center
        n = np.linalg.eigh(q.T @ q)[1][:, 0]
        face = face[abs(q @ n) < tolerance]
        if len(face) < 60:
            return None
    if abs(n[0]) < 0.94 or np.ptp(face[:, 1]) < b * 0.55 or np.ptp(face[:, 2]) < h * 0.20:
        return None
    return np.asarray(n * np.sign(n[0]), dtype=float)


def _rectangle(
    points: Array, interior: Array, size: Array, face: Array | None
) -> tuple[float, Array]:
    """Fit the outer envelope. The far edge can leave the view during a carry."""
    if min(len(points), len(interior)) < 32:
        raise ValueError("Missing depth across the rim")
    # Estimate yaw from the interior of planar strips. Isolated pixels at
    # a hand crossing the rim height must not rotate the entire rectangle.
    _, _, angle = cv2.minAreaRect(np.ascontiguousarray(interior[:, :2], np.float32))
    yaw = float((np.deg2rad(angle) + np.pi / 4) % (np.pi / 2) - np.pi / 4)
    if face is not None and abs(face[2]) < 0.13:
        yaw = float(np.arctan2(face[1], face[0]))
    if abs(yaw) > 0.20:
        raise ValueError("Rim yaw changed too quickly")
    turn = Rotation.from_euler("z", yaw).as_matrix()[:2, :2]
    near = interior[:, :2] @ turn
    outline = points[:, :2] @ turn
    keep = np.all((outline > near.min(0) - 0.009) & (outline < near.max(0) + 0.009), axis=1)
    outline = outline[keep]
    lo, hi = np.percentile(outline, [0.25, 99.75], axis=0)
    span = hi - lo
    minimum = size[0] * (0.09 if face is not None else 0.18)
    if np.any(span > size[:2] + 0.012) or span[0] < minimum or span[1] < size[1] - 0.028:
        raise ValueError("Visible rim does not match the reviewed dimensions")
    xy = (lo + hi) / 2
    if span[0] < size[0] - 0.004:
        xy[0] = hi[0] - size[0] / 2
    # A solid top, two side rails alone, or a single edge are insufficient.
    centered = outline - xy
    relative = centered / (size[:2] / 2)
    if (np.max(abs(relative), axis=1) < 0.64).mean() > 0.08 or not (
        (relative[:, 0] > 0.84).sum() >= 8
        and (relative[:, 1] > 0.8).sum() >= 6
        and (relative[:, 1] < -0.8).sum() >= 6
    ):
        raise ValueError("Incomplete or filled container rim")
    return yaw, xy @ turn.T


def _inside(points: Cloud, surface: WorkSurface) -> NDArray[np.bool_]:
    x, y = points[..., 0], points[..., 1]
    return (x > surface.x[0]) & (x < surface.x[1]) & (y > surface.y[0]) & (y < surface.y[1])


_ACQUISITION_BAND_M = 0.016


class RimTracker:
    """Acquire from observed support geometry and re-fit each optical capture.

    The previous *camera-relative* pose limits the search while carrying.
    It cannot produce a measurement without seeing the rim again.
    """

    def __init__(
        self,
        lens: CameraIntrinsics,
        size_m: tuple[float, float, float],
        surfaces: Sequence[WorkSurface],
        *,
        depth_bias_m: float = 0.0,
    ) -> None:
        if not -0.05 <= depth_bias_m <= 0.05:
            raise ValueError("Invalid measured depth bias")
        self.depth_bias_m = depth_bias_m
        self.size = np.array(size_m, dtype=float)
        if not np.isfinite(self.size).all() or min(size_m) <= 0 or size_m[0] <= size_m[1]:
            raise ValueError("Expected finite length > width and a positive height")
        self.surfaces = surfaces
        self.lens = lens
        self.stride = max(1, lens.width // 320)
        v, u = np.mgrid[0 : lens.height : self.stride, 0 : lens.width : self.stride]
        uv = np.stack((u, v), axis=-1).astype(np.float32)
        self.k = np.array([[lens.fx, 0, lens.cx], [0, lens.fy, lens.cy], [0, 0, 1]])
        rays = cv2.undistortPoints(
            uv.reshape(-1, 1, 2), self.k, np.asarray(lens.distortion)
        ).reshape(uv.shape)
        self.rays: Cloud = np.dstack((rays, np.ones_like(u, dtype=np.float32)))
        self.last: Array | None = None
        self.stamp: float | None = None

    def _acquire(self, points: Cloud, camera: Array, *, band: float = _ACQUISITION_BAND_M) -> Array:
        """Search visible worktops without a seed pose, known pixel or designated pickup coordinate."""
        candidates = []
        length, width, height = self.size

        def seed(pixels: Cloud) -> Array | None:
            (x, y), (a, b), degrees = cv2.minAreaRect(np.ascontiguousarray(pixels[:, :2]))
            if abs(max(a, b) - length) > 0.023 or abs(min(a, b) - width) > 0.023:
                return None
            z = float(np.median(pixels[:, 2]) - height)
            yaw = float(np.deg2rad(degrees if a > b else degrees + 90))
            if (camera[:2, 3] - (x, y)) @ np.array([np.cos(yaw), np.sin(yaw)]) < 0:
                yaw += np.pi
            guess = np.eye(4)
            guess[:3, :3] = Rotation.from_euler("z", yaw).as_matrix()
            guess[:3, 3] = (x, y, z)
            return guess

        for support in self.surfaces:
            inside = _inside(points, support)
            mask = inside & (abs(points[:, :, 2] - support.height - height) < band)
            _, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
            sections: list[Cloud] = []
            for i, (left, top, w, h, area) in enumerate(stats[1:], start=1):
                if area < 80:
                    continue
                region = np.s_[top : top + h, left : left + w]
                pixels = points[region][labels[region] == i]
                guess = seed(pixels)
                if guess is None:
                    sections.append(pixels)
                else:
                    candidates.append(guess)
            # A bottle lying across the opening can split both long rails
            # in the image. Keep distinct complete instances separate and
            # fit the combined partial sections on this support as one rim.
            if len(sections) > 1:
                whole = seed(np.concatenate(sections))
                if whole is not None:
                    candidates.append(whole)
        if not candidates and band > 0.004:
            # At a grazing view a standing item can touch the lip in the
            # image. Separate it on the measured plane and re-run the same
            # dimensions, uniqueness and full 3D rim checks.
            return self._acquire(points, camera, band=0.004)
        if len(candidates) != 1:
            raise ValueError(
                f"Expected one open container on a visible worktop, found {len(candidates)}"
            )
        return candidates[0]

    def _planar(self, z: Cloud, depth: Cloud, roi: NDArray[np.bool_]) -> NDArray[np.bool_]:
        # Compare rise with the physical distance spanned by two pixels.
        # Reject the near vertical wall and pixels straddling a depth jump.
        limit = 0.001 + depth[1:-1, 1:-1] * (0.95 * self.stride / self.lens.fx)
        planar = roi.copy()
        planar[1:-1, 1:-1] &= (abs(z[1:-1, 2:] - z[1:-1, :-2]) < limit) & (
            abs(z[2:, 1:-1] - z[:-2, 1:-1]) < limit
        )
        planar[[0, -1]] = False
        planar[:, [0, -1]] = False
        return planar

    def raised_base(
        self,
        points: Cloud,
        depth: Cloud,
        region: NDArray[np.bool_],
        visible: NDArray[np.bool_],
        camera: Cloud,
        *,
        base_m: tuple[float, float] | None = None,
    ) -> tuple[Array, Array, float]:
        """Measure lip and base centers and the height from the lowest corner to the center."""
        # The table is no longer a slope prior. Use local depth tangents to
        # seed the same plane estimator as a tracked rim. Grippers and the
        # visible floor inside the container must not bias a global slope.
        strips = self._planar(points[..., 2], depth, region)
        v, u = np.where(strips)
        normals = np.cross(points[v, u + 1] - points[v, u - 1], points[v + 1, u] - points[v - 1, u])
        if len(normals) < 64:
            raise ValueError("Too little planar rim visible")
        normal = np.median(normals * np.sign(normals[:, 2:]), axis=0)
        prior, _ = Rotation.align_vectors([0, 0, 1], normal)
        # A loaded tote can expose more of the lower rail than the lip.
        # Separate them along the measured normal before fitting a plane.
        high = np.percentile(points[visible] @ prior.as_matrix()[2], 95)
        aligned = prior.apply(points[strips])
        upper = aligned[:, 2] > high - self.size[2] / 2
        basis, offset = _rim_plane(aligned[upper], None)
        basis = prior.inv().as_matrix() @ basis
        # Erosion can remove the last visible corners of the far lip.
        # Recover boundary pixels only where depth agrees with the plane.
        local = points[region] @ basis
        outline = local[abs(local[:, 2] - offset) < 0.0025, :2]
        lip, axes = self._raised_lip(outline, basis, offset, camera)
        floor = self.size[:2] if base_m is None else np.asarray(base_m)
        drop = abs(basis[2, :2] @ axes) @ (floor / 2)
        return lip, lip - self.size[2] * basis[:, 2], float(drop)

    def _raised_lip(
        self, outline: Array, basis: Array, offset: float, camera: Cloud
    ) -> tuple[Array, Array]:
        """Recover a missing long edge only when it projects outside the optical frame."""
        center, sides, angle = cv2.minAreaRect(np.ascontiguousarray(outline, np.float32))
        complete = np.max(np.abs(sorted(sides, reverse=True) - self.size[:2])) <= 0.025
        if complete:
            yaw = angle if sides[0] > sides[1] else angle + 90
            axes = Rotation.from_euler("z", yaw, degrees=True).as_matrix()[:2, :2]
            midpoint = np.array(center)
            width = min(sides)
        else:
            axes = self._cropped_axes(outline)
            xy = outline @ axes
            midpoint = axes @ ((xy.max(axis=0) + xy.min(axis=0)) / 2)
            width = np.ptp(xy[:, 1])
        lip: Array = basis @ np.array([*midpoint, offset])
        if width < self.size[1]:
            # The observed rail has more support than the missing one.
            side = np.sign((outline.mean(axis=0) - midpoint) @ axes[:, 1])
            across = -side * (basis[:, :2] @ axes[:, 1])
            far = lip + (self.size[1] - width / 2) * across
            optical = (far - camera[:3, 3]) @ camera[:3, :3]
            pixel, _ = cv2.projectPoints(
                optical, np.zeros(3), np.zeros(3), self.k, np.asarray(self.lens.distortion)
            )
            u, v = pixel.ravel()
            if not (0 <= u < self.lens.width and 0 <= v < self.lens.height):
                lip += (self.size[1] - width) / 2 * across
            elif not complete:
                raise ValueError("Visible rim dimensions disagree with the reviewed tote")
        return lip, axes

    def _cropped_axes(self, outline: Array) -> Array:
        # A cropped L has a diagonal minimum-area box. Fit the known rectangle
        # to its actual edges, using the full span of the visible long rail.
        hull = cv2.convexHull(np.ascontiguousarray(outline, np.float32)).reshape(-1, 2)
        along = np.roll(hull, -1, axis=0) - hull
        along /= np.linalg.norm(along, axis=1, keepdims=True)
        axes = np.stack((along, along[:, ::-1] * [-1, 1]), axis=2)
        projected = hull @ axes
        lo, hi = projected.min(axis=1), projected.max(axis=1)
        length, width = (hi - lo).T
        candidates = (abs(length - self.size[0]) <= 0.025) & (width < self.size[1])
        if not candidates.any():
            raise ValueError("Visible rim dimensions disagree with the reviewed tote")
        axes = axes[candidates]
        centers = ((lo + hi) / 2)[candidates]
        xy = outline @ axes
        near = np.sign(xy[:, :, 1].mean(axis=1) - centers[:, 1])
        centers[:, 1] -= near * (self.size[1] - width[candidates]) / 2
        # Minimize observed distance to the four sides, not the area of
        # the enclosing box, which rewards the missing part of the lip.
        distance = (abs(xy - centers[:, None]) - self.size[:2] / 2).max(axis=2)
        best = int(abs(distance).mean(axis=1).argmin())
        return np.asarray(axes[best], dtype=np.float64)

    def _fit(self, image: Cloud, depth: Cloud, prior: Array, *, acquiring: bool) -> Array:
        """Fit plane normal first, then yaw and translation within that plane."""
        height = self.size[2]
        aligned = (image - prior[:3, 3].astype(np.float32)) @ prior[:3, :3].astype(np.float32)
        aligned[:, :, 2] -= height
        x, y, z = aligned.transpose(2, 0, 1)
        roi = (
            (depth > 0.09)
            & (abs(x) < self.size[0] / 2 + 0.047)
            & (abs(y) < self.size[1] / 2 + 0.05)
            & (abs(z) < 0.05)
        )
        planar = self._planar(z, depth, roi)
        # A new acquisition measured the lip against the worktop. Do not
        # let the broader tracking window vote for the top of the occluder.
        if acquiring:
            planar &= abs(z) < _ACQUISITION_BAND_M
        strips = aligned[planar].astype(float)
        face = _face_normal(aligned, self.size)
        basis, offset = _rim_plane(strips, face)
        near = strips @ basis
        full = aligned[roi] @ basis
        yaw, xy = _rectangle(
            full[abs(full[:, 2] - offset) < 0.0012],
            near[abs(near[:, 2] - offset) < 0.0012],
            self.size,
            None if face is None else face @ basis,
        )
        delta = np.eye(4)
        delta[:3, :3] = basis @ Rotation.from_euler("z", yaw).as_matrix()
        delta[:3, 3] = basis @ np.array([*xy, offset - height]) + [0.0, 0.0, height]
        return prior @ delta

    def backproject(self, depth: Image) -> Cloud:
        """Return the calibrated optical XYZ image used by this tracker, with zero holes."""
        if depth.format not in (ImageFormat.DEPTH16, ImageFormat.DEPTH) or depth.data.shape != (
            self.lens.height,
            self.lens.width,
        ):
            raise ValueError("Expected registered depth at the calibrated resolution")
        z = depth.data[:: self.stride, :: self.stride].astype(np.float32)
        if depth.format == ImageFormat.DEPTH16:
            z *= 0.001
        valid = np.isfinite(z) & (z > 0)
        z -= self.depth_bias_m
        z[~valid | (z <= 0)] = 0
        return self.rays * z[..., None]

    def observe(
        self, depth: Image, camera: Transform, *, rim_mask: NDArray[np.bool_] | None = None
    ) -> tuple[Transform, float | None]:
        """Return the base-centred container pose and the visible worktop height in map coordinates."""
        if depth.frame_id != camera.child_frame_id or abs(depth.ts - camera.ts) > 0.001:
            raise ValueError("Depth and camera pose must have the same optical frame and capture")
        if not np.isfinite(depth.ts) or (self.stamp is not None and depth.ts <= self.stamp):
            raise ValueError("Depth timestamps must increase")
        points = self.backproject(depth)
        z = points[..., 2]
        pose = camera.to_matrix()
        if not np.isfinite(pose).all():
            raise ValueError("Invalid camera pose")
        start = self.last is None or self.stamp is None or depth.ts - self.stamp > 0.25
        if start:
            world = points @ pose[:3, :3].T.astype(np.float32) + pose[:3, 3].astype(np.float32)
            prior = np.linalg.inv(pose) @ self._acquire(world, pose)
        else:
            assert self.last is not None
            prior = self.last
        # A known rim can be separated from coplanar contents by appearance.
        # Keep the complete depth image for the independent worktop fit.
        lip = points
        if rim_mask is not None:
            lip = points.copy()
            lip[~rim_mask] = 0
        found = self._fit(lip, z, prior, acquiring=start)
        measured = pose @ found
        if measured[2, 2] < 0.90:
            raise ValueError("Container orientation outside tracking range")
        result = Transform.from_matrix(
            measured, frame_id=camera.frame_id, child_frame_id="container", ts=depth.ts
        )
        self.last = found
        self.stamp = depth.ts
        surface = next((s for s in self.surfaces if s.contains(tuple(result.translation))), None)
        datum = None
        if surface is not None and measured[2, 3] < surface.height + 0.04:
            visible = points[::4, ::4] @ pose[:3, :3].T.astype(np.float32) + pose[:3, 3].astype(
                np.float32
            )
            keep = _inside(visible, surface) & (z[::4, ::4] > 0.09)
            xyz = visible[keep].astype(float)
            # Exclude the bin's interior floor. It must not be mistaken for the worktop.
            load = (xyz - measured[:3, 3]) @ measured[:3, :3]
            clear = xyz[np.any(abs(load[:, :2]) > self.size[:2] / 2 + 0.02, axis=1)]
            plane = refine_level_support(clear, surface.height)
            datum = -plane.coefficients[3]
        return result, datum
