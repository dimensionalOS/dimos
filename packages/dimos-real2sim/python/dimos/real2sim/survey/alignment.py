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

"""Register a phone reconstruction to a separate Z-up LiDAR survey.

The surveyed landmarks route fits a similarity (a rigid motion if scale is
known). The automatic route proposes alignments from matching parallel levels
and ranks them using the 3D returns. A symmetric room can have several answers.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares
from scipy.signal import find_peaks
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.real2sim.survey.landmarks import CameraView, Point, Vec3
from dimos.real2sim.survey.lidar import Returns
from dimos.real2sim.survey.measure import footprint
from dimos.real2sim.survey.planes import _planes, components


class Alignment(BaseModel):
    """World XYZ = translation_m + scale * R * SfM XYZ. Rotations are active."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    rotation_xyzw: tuple[float, float, float, float]
    translation_m: Vec3
    scale: float = Field(default=1.0, gt=0)

    @property
    def rotation(self) -> Rotation:
        return Rotation.from_quat(self.rotation_xyzw)

    def apply(self, points: Point) -> Point:
        return np.asarray(
            self.rotation.apply(points) * self.scale + self.translation_m, dtype=float
        )

    def camera(self, view: CameraView) -> CameraView:
        return CameraView(
            center=self.apply(np.array(view.center)).tolist(),
            camera_from_world=(
                np.asarray(view.camera_from_world) @ self.rotation.as_matrix().T
            ).tolist(),
            intrinsics=view.intrinsics,
            width=view.width,
            height=view.height,
        )


def fit_alignment(source: Point, target: Point, scale: float | None = None) -> Alignment:
    """Least-squares proper similarity from matched static positions, never a reflection."""
    a, b = source - source.mean(axis=0), target - target.mean(axis=0)
    if source.shape != target.shape or min(np.linalg.matrix_rank(x) for x in (a, b)) < 2:
        raise ValueError("Registration needs three or more non-collinear static pairs")
    left, _, right = np.linalg.svd(b.T @ a)
    left[:, -1] *= np.sign(np.linalg.det(left @ right))
    rotation = Rotation.from_matrix(left @ right)
    if scale is None:
        scale = float(np.sum(rotation.apply(a) * b) / np.sum(a * a))
    translation = target.mean(axis=0) - rotation.apply(source.mean(axis=0)) * scale
    return Alignment(
        rotation_xyzw=rotation.as_quat().tolist(), translation_m=translation.tolist(), scale=scale
    )


def _resolution(points: Point) -> float:
    # Scale the plane search with the robust scene extent, excluding far matches.
    return float(np.linalg.norm(np.diff(np.percentile(points, [1, 99], axis=0), axis=0)) * 0.002)


def _normals(tree: cKDTree, k: int) -> Point:
    _, indices = tree.query(tree.data, k=min(k, tree.n))
    local = tree.data[indices]
    local -= local.mean(axis=1, keepdims=True)
    covariance = local.transpose(0, 2, 1) @ local
    return np.asarray(np.linalg.eigh(covariance)[1][:, :, 0], dtype=float)


def _levels(points: Point) -> list[Point]:
    """Find peaks along gravity, then separate disconnected patches in each slice.

    Fitting arbitrary planes to a pair of desks can join two tops into a ramp.
    Vertical walls can also leak into a support slice. Use the local normal to
    keep only the approximately horizontal neighbours.
    """
    radius = _resolution(points)
    normals = _normals(cKDTree(points), 16)
    flat = points[np.abs(normals[:, 2]) > np.sqrt(0.5)]
    if len(flat) < 3:
        return []
    z = flat[:, 2]
    # A Gaussian kernel on a height histogram. Use a bounded number of
    # bins even in the presence of isolated far stereo points.
    counts, edges = np.histogram(
        z, bins=1024, range=(np.percentile(z, 1) - 4 * radius, np.percentile(z, 99) + 4 * radius)
    )
    density = gaussian_filter1d(counts.astype(float), sigma=radius / (edges[1] - edges[0]))
    peaks, info = find_peaks(density, prominence=0)
    levels = []
    for i in np.argsort(-info["prominences"])[:5]:
        height = (edges[peaks[i]] + edges[peaks[i] + 1]) / 2
        patch = flat[np.abs(z - height) < radius]
        if len(patch) < 24:
            continue
        distance, _ = cKDTree(patch[:, :2]).query(patch[:, :2], k=6)
        groups = components(patch[:, :2], float(3 * np.median(distance[:, -1])), min_points=24)
        if groups:
            levels.append(patch[np.concatenate(groups)])
    return levels


def _rectangle(points: Point) -> tuple[Point, float]:
    patch = footprint(points)
    return np.array(patch.center), patch.yaw


def _seeds(source: list[Point], target: list[Point], scale: float | None) -> list[Alignment]:
    """Hypotheses from relative level heights, face centres and both rectangle axes."""
    src = sorted(map(_rectangle, source), key=lambda row: row[0][2])
    dst = sorted(map(_rectangle, target), key=lambda row: row[0][2])
    seeds = []
    for i, (a, theta) in enumerate(src):
        for j, (b, phi) in enumerate(dst):
            if scale is not None:
                ratios = [scale]
            else:
                ratios = [
                    (d[2] - b[2]) / (c[2] - a[2])
                    for k, (c, _) in enumerate(src)
                    for l, (d, _) in enumerate(dst)
                    if (k - i) * (l - j) > 0
                ]
            for yaw in phi - theta + np.arange(4) * np.pi / 2:
                rot = Rotation.from_euler("z", yaw)
                for ratio in ratios:
                    seeds.append(
                        Alignment(
                            rotation_xyzw=rot.as_quat().tolist(),
                            translation_m=(b - rot.apply(a) * ratio).tolist(),
                            scale=float(ratio),
                        )
                    )
    return seeds


def _sample_levels(levels: list[Point], rng: np.random.Generator, per_level: int) -> Point:
    # Equal influence for a tabletop and a much larger floor.
    return np.vstack([p[rng.choice(len(p), size=per_level, replace=True)] for p in levels])


def fit_on_support(
    moving: Point,
    target: Point,
    *,
    noise_m: float,
    iterations: int = 25,
) -> Alignment:
    """Robust ICP for a rigid placement. The only degrees of freedom are XY and yaw.

    Supply visible samples of one object and their target surface in world
    metres. For a partial scan use the observations as moving and invert the
    returned correction to move the complete model. Initial poses must overlap.
    """
    tree = cKDTree(target)

    def match(guess: Point, neighbours: Point) -> Point:
        def residual(delta: Point) -> Point:
            moved = Rotation.from_euler("z", delta[2]).apply(moving) + np.array([*delta[:2], 0])
            return np.asarray(np.linalg.norm(moved - neighbours, axis=1), dtype=float)

        return np.asarray(
            least_squares(residual, guess, loss="cauchy", f_scale=noise_m).x, dtype=float
        )

    guess = np.zeros(3)
    previous = None
    for _ in range(iterations):
        placed = Rotation.from_euler("z", guess[2]).apply(moving) + np.array([*guess[:2], 0])
        neighbours = tree.query(placed)[1]
        if previous is not None and np.array_equal(previous, neighbours):
            break
        previous = neighbours
        guess = match(guess, target[neighbours])
    return Alignment(
        rotation_xyzw=Rotation.from_euler("z", guess[2]).as_quat().tolist(),
        translation_m=(guess[0], guess[1], 0.0),
    )


def _refine_surfaces(
    points: Point,
    scan: cKDTree,
    normals: Point,
    transform: Alignment,
    *,
    radius: float,
    fixed_scale: bool,
) -> Alignment:
    """Robust point-to-plane ICP. Estimate one global similarity, never per-view warps.

    Horizontal surfaces only constrain height and tilt. Estimate lateral motion
    from the other observed surfaces, retaining the seed along null directions.
    """
    rotation = transform.rotation
    scale = transform.scale
    translation = np.array(transform.translation_m)
    for distance in np.geomspace(4 * radius, radius, 16):
        placed = rotation.apply(points) * scale + translation
        gaps, idx = scan.query(placed)
        n = normals[idx]
        offset = scan.data[idx] - placed
        residual = np.sum(offset * n, axis=1)
        # Cauchy weights on 3D distance, including tangential misses.
        weight = 1 / np.hypot(1, gaps / distance)
        center = np.average(placed, weights=weight**2, axis=0)
        q = placed - center
        jacobian = np.column_stack([n, np.cross(q, n)])
        if not fixed_scale:
            jacobian = np.column_stack([jacobian, np.sum(q * n, axis=1)])
        system = weight[:, None] * jacobian
        rhs = weight * residual
        if not fixed_scale:
            # The observed level ratio is a scale measurement too. Without it
            # an incorrect match to one flat wall can collapse the whole scene.
            prior = radius * np.sqrt(len(points))
            system = np.vstack([system, [0, 0, 0, 0, 0, 0, prior]])
            rhs = np.append(rhs, prior * np.log(transform.scale / scale))
        delta = np.linalg.lstsq(system, rhs, rcond=None)[0]
        turn = Rotation.from_rotvec(delta[3:6])
        factor = 1.0 if fixed_scale else np.exp(delta[6])
        translation = turn.apply(translation - center) * factor + center + delta[:3]
        rotation = turn * rotation
        scale *= factor
    return Alignment(
        rotation_xyzw=rotation.as_quat().tolist(),
        translation_m=translation.tolist(),
        scale=scale,
    )


def propose_alignment(
    tracks: Point, lidar: Point | Returns, up: Point, *, scale: float | None = None
) -> tuple[Alignment, list[dict[str, Any]]]:
    """Coarse proposals for upright scenes with shared levels. Inspect alternatives.

    Fit both directions so shrinking a partial phone cloud onto one large
    surface cannot win. Use a balanced point set per height and a robust loss.
    """
    rng = np.random.default_rng(218)
    up = up / np.linalg.norm(up)
    sample = tracks[rng.choice(len(tracks), min(len(tracks), 32000), replace=False)]
    scan = np.asarray(
        lidar[rng.choice(len(lidar), min(len(lidar), 32000), replace=False)], dtype=float
    )
    # The leading horizontal plane estimates vertical from the walkthrough.
    planes, _ = _planes(sample, _resolution(sample))
    horizontal = [(n * np.sign(n @ up), p) for n, p in planes if abs(n @ up) > np.sqrt(0.5)]
    if not horizontal:
        raise ValueError("Cannot infer up from the video. Supply static fit pairs.")
    vertical, _ = max(horizontal, key=lambda item: len(item[1]))
    level, _ = Rotation.align_vectors([0, 0, 1], vertical)
    a = _levels(level.apply(sample))
    b = _levels(scan)
    if min(len(a), len(b)) < (1 if scale is not None else 2):
        raise ValueError(
            "Cannot infer alignment from shared horizontal levels. Supply static fit pairs."
        )
    seeds = _seeds(a, b, scale)
    left = _sample_levels(a, rng, 256)
    right = _sample_levels(b, rng, 256)
    left_tree, right_tree = cKDTree(np.vstack(a)), cKDTree(np.vstack(b))

    world = cKDTree(lidar[rng.choice(len(lidar), min(128000, len(lidar)), replace=False)])
    context = level.apply(sample[:512])

    def score(t: Alignment) -> float:
        d1 = right_tree.query(t.apply(left))[0]
        d2 = left_tree.query(t.rotation.inv().apply(right - t.translation_m) / t.scale)[0] * t.scale
        # Score the rest of the scene too. Two rectangular levels alone are
        # unchanged under a half turn. The camera may only see one wall, so
        # this part of the distance goes from measured image points to scan.
        d3 = world.query(t.apply(context))[0]
        # A sub-linear distance limits the influence of changed furniture.
        return float(((np.sqrt(np.r_[d1, d2]).mean() + np.sqrt(d3).mean()) / 2) ** 2)

    ranked = sorted(((score(t), t) for t in seeds), key=lambda row: row[0])
    candidates: list[dict[str, Any]] = []
    # Refine the horizontal registration on measured boundaries. Interior
    # samples alone cannot distinguish translations along a tabletop. Use a
    # robust loss so a cropped floor or a moved object can stay unmatched.
    corners = np.vstack([footprint(p).corners() for p in a])
    landmarks = np.vstack([footprint(p).corners() for p in b])
    tree = cKDTree(landmarks)
    normals = _normals(world, 12)
    fit_points = level.apply(sample[:6144])
    radius = _resolution(scan)
    for cost, seed in ranked[:8]:
        correction = fit_on_support(seed.apply(corners), landmarks, noise_m=radius)
        refined = Alignment(
            rotation_xyzw=(correction.rotation * seed.rotation).as_quat().tolist(),
            translation_m=correction.apply(np.array(seed.translation_m)).tolist(),
            scale=seed.scale,
        )
        refined = _refine_surfaces(
            fit_points, world, normals, refined, radius=radius, fixed_scale=scale is not None
        )
        t = Alignment(
            rotation_xyzw=(refined.rotation * level).as_quat().tolist(),
            scale=refined.scale,
            translation_m=refined.translation_m,
        )
        candidates.append(
            {
                "transform": t.model_dump(),
                "bidirectional_m": score(refined),
                "initial_bidirectional_m": cost,
                "boundary_rms_m": float(
                    np.sqrt(np.mean(tree.query(refined.apply(corners))[0] ** 2))
                ),
            }
        )
    candidates.sort(key=lambda row: row["bidirectional_m"])
    return Alignment.model_validate(candidates[0]["transform"]), candidates
