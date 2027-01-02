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


"""Propose observed rectangular patches from a static, upright, unscaled walkthrough."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Annotated, Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from dimos.real2sim.survey.landmarks import CameraView, Pixel, Point, Reconstruction, Vec3
from dimos.real2sim.survey.video import Clip, load_colmap, sha256

Positive = Annotated[float, Field(gt=0)]
Digest = Annotated[str, Field(pattern=r"^[a-f0-9]{64}$")]


class Patch(BaseModel):
    """Visible extent, in reconstruction units. A patch provides no physical thickness."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    kind: Literal["floor", "horizontal", "vertical"]
    center: Vec3
    span: tuple[Positive, Positive]
    yaw: float
    tracks: int = Field(ge=0)
    rms: float = Field(ge=0)

    def corners(self) -> Point:
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        axes = np.array([[c, s, 0], [0, 0, 1] if self.kind == "vertical" else [-s, c, 0]])
        offsets = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * self.span / 2
        return np.asarray(self.center + offsets @ axes, dtype=np.float64)


class Draft(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    camera_sha256: Digest
    points_sha256: Digest
    origin: Vec3
    axes: tuple[Vec3, Vec3, Vec3]
    patches: dict[str, Patch]
    tracks: int
    unassigned: int
    check_images: tuple[str, ...]

    def project(self, view: CameraView, xyz: Point) -> Point:
        """Project levelled points back through a fixed SIMPLE_RADIAL lens."""
        optical = (
            xyz @ np.asarray(self.axes) + self.origin - np.asarray(view.center)
        ) @ np.asarray(view.camera_from_world).T
        slopes = optical[:, :2] / np.where(optical[:, 2:] > 1e-6, optical[:, 2:], np.nan)
        f, x, y, k = view.intrinsics
        return np.asarray(
            slopes * f * (1 + k * np.sum(slopes**2, axis=1, keepdims=True)) + [x, y],
            dtype=np.float64,
        )


def cameras(folder: Path) -> Reconstruction:
    model = Reconstruction.model_validate_json((folder / "cameras.json").read_bytes())
    model.check()
    clip = Clip.model_validate_json((folder / "clip.json").read_bytes())
    if model.clip_sha256 != sha256(folder / "clip.json") or model.video_sha256 != clip.sha256:
        raise ValueError("Camera solution belongs to a different clip")
    if model.views.keys() - {f.image for f in clip.frames}:
        raise ValueError("Unregistered image in camera solution")
    for frame in clip.frames:
        if sha256(folder / "images" / frame.image) != frame.sha256:
            raise ValueError(f"{frame.image} changed after extraction")
    return model


def _planes(points: Point, tol: float) -> tuple[list[tuple[Point, Point]], Point]:
    """Deterministic RANSAC followed by a total least squares normal estimate."""
    rng = np.random.default_rng(216)
    planes: list[tuple[Point, Point]] = []
    for _ in range(32):
        if len(points) < 30:
            break
        sample = points[rng.choice(len(points), min(3000, len(points)), replace=False)]
        a, b, c = sample[rng.integers(len(sample), size=(3, 450))]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal, axis=1)
        normal /= np.maximum(length[:, None], 1e-12)
        distance = np.abs(sample @ normal.T - (normal * a).sum(axis=1))
        votes = (distance < tol).sum(axis=0) * (length > tol**2)
        i = int(np.argmax(votes))
        inside = np.abs((points - a[i]) @ normal[i]) < tol
        for _ in range(3):
            group = points[inside]
            if len(group) < 26:
                return planes, points
            center = group.mean(axis=0)
            _, _, basis = np.linalg.svd(group - center, full_matrices=False)
            inside = np.abs((points - center) @ basis[2]) < tol
        planes.append((basis[2], points[inside]))
        points = points[~inside]
    return planes, points


def _level_sets(points: Point, up: Point, tol: float) -> list[tuple[Point, Point]]:
    """Small objects can have too few tracks to seed a general three-point plane.
    Once gravity is known, a horizontal surface only needs a height estimate.
    """
    heights = points @ up
    order = np.argsort(heights)
    levels = heights[order]
    groups = []
    for _ in range(32):
        if len(levels) < 24:
            break
        counts = np.searchsorted(levels, levels + tol) - np.arange(len(levels))
        start = int(counts.argmax())
        if counts[start] < 24:
            break
        stop = start + counts[start]
        groups.append((up, points[order[start:stop]]))
        order = np.concatenate((order[:start], order[stop:]))
        levels = heights[order]
    return groups


def components(xy: Point, radius: float, *, min_points: int = 1) -> list[NDArray[np.intp]]:
    """Indices of separate footprints in a plane, largest sample count first.

    Connect representative points within a radius, then return the original
    samples assigned to each island. One site per quarter-radius cell bounds
    memory when many scans observe the same patch.
    """
    if radius <= 0:
        raise ValueError("A positive grouping radius is required")
    _, idx = np.unique(np.floor(xy / (radius / 4)), axis=0, return_index=True)
    sites = xy[idx]
    pairs = cKDTree(sites).query_pairs(radius, output_type="ndarray")
    adj = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(len(idx), len(idx)))
    _, labels = connected_components(adj, directed=False)
    _, near = cKDTree(sites).query(xy)
    ids = labels[near]
    counts = np.bincount(ids)
    ends = counts.cumsum()
    ordered = np.argsort(ids, kind="stable")
    return [
        ordered[ends[i] - counts[i] : ends[i]]
        for i in np.argsort(-counts, kind="stable")
        if counts[i] >= min_points
    ]


def segment(points: Point, views: list[CameraView]) -> tuple[Point, Point, dict[str, Patch]]:
    import cv2

    if (
        len(points) < 100
        or points.ndim != 2
        or points.shape[1] != 3
        or not np.isfinite(points).all()
    ):
        raise ValueError("Need at least 100 reliable multi-view tracks")
    centers = np.asarray([v.center for v in views])
    middle = np.median(centers, axis=0)
    extent = float(np.median(np.linalg.norm(points - middle, axis=1)))
    if extent <= 0 or np.linalg.norm(np.ptp(centers, axis=0)) < extent * 0.05:
        raise ValueError("Too little camera translation to recover structure")
    tol = extent * 0.003
    planes, remaining = _planes(points, tol)
    approximate_up = -np.mean([v.camera_from_world[1] for v in views], axis=0)
    approximate_up /= max(np.linalg.norm(approximate_up), 1e-9)
    horizontal = [
        (n * np.sign(n @ approximate_up), p)
        for n, p in planes
        if abs(n @ approximate_up) > 0.78 and len(p) >= max(40, len(points) * 0.02)
    ]
    if not horizontal:
        raise ValueError(
            "No substantial horizontal plane. Check lens, orientation and floor coverage"
        )
    up, floor = max(horizontal, key=lambda pair: float((middle - pair[1].mean(axis=0)) @ pair[0]))
    origin = np.median(floor, axis=0)
    origin += up * ((floor.mean(axis=0) - origin) @ up)
    if np.min((centers - origin) @ up) <= 0:
        raise ValueError("Floor estimate above camera. Review the walkthrough")
    right = np.mean([v.camera_from_world[0] for v in views], axis=0)
    front = np.cross(up, right)
    if np.linalg.norm(front) < 0.1:
        right = np.asarray(views[0].camera_from_world[0])
        front = np.cross(up, right)
    front /= np.linalg.norm(front)
    axes = np.stack((np.cross(front, up), front, up))
    planes.extend(_level_sets(remaining, up, tol))
    patches: dict[str, Patch] = {}
    for n, cloud in planes:
        local = (cloud - origin) @ axes.T
        vertical = abs(n @ up) < 0.09
        if not vertical and abs(n @ up) < 0.995:
            continue
        if vertical:
            direction = np.cross(up, n) @ axes.T
            direction /= np.linalg.norm(direction)
            basis = np.stack((direction, [0, 0, 1]))
        else:
            basis = np.eye(3)[:2]
        groups = (
            [np.arange(len(local))]
            if cloud is floor
            else components(local @ basis.T, extent * 0.04, min_points=24)
        )
        for group in groups:
            xyz = local[group]
            if vertical:
                orientation = basis
            else:
                _, _, angle = cv2.minAreaRect(xyz[:, :2].astype(np.float32))
                yaw = np.deg2rad((angle + 45) % 90 - 45)
                c, s = np.cos(yaw), np.sin(yaw)
                orientation = np.array([[c, s, 0], [-s, c, 0]])
            normal = np.cross(*orientation)
            low, high = np.quantile(xyz @ orientation.T, [0.002, 0.998], axis=0)
            offset = xyz @ normal
            center = (low + high) / 2 @ orientation + np.median(offset) * normal
            if min(high - low) < tol * 4 or center[2] < -tol * 2:
                continue
            key = "floor" if cloud is floor else f"patch_{len(patches):02d}"
            patches[key] = Patch(
                kind="floor" if cloud is floor else ("vertical" if vertical else "horizontal"),
                center=center.tolist(),
                span=(high - low).tolist(),
                yaw=float(np.arctan2(*orientation[0, 1::-1])),
                tracks=len(xyz),
                rms=float(np.std(offset)),
            )
    if "floor" not in patches:
        raise ValueError("No usable floor patch. Inspect the camera reconstruction")
    return origin, axes, patches


def sparse_model(folder: Path, model: Reconstruction, fit: tuple[str, ...] | None = None) -> Any:
    """Check the full solve against its index and select references in memory only."""
    path = folder / "sparse" / str(model.model_id)
    pc = load_colmap()
    sparse = pc.Reconstruction(path)
    names = {i: sparse.image(i).name for i in sparse.reg_image_ids()}
    if set(names.values()) != model.views.keys() or sparse.num_points3D() != model.points:
        raise ValueError("Sparse solution and camera index disagree")
    for i, name in names.items():
        view = model.views[name]
        img = sparse.image(i)
        if not (
            np.allclose(view.center, img.projection_center())
            and np.allclose(view.camera_from_world, img.cam_from_world().rotation.matrix())
            and np.allclose(view.intrinsics, img.camera.params)
        ):
            raise ValueError(f"Different camera solution for {name}")
    if fit is not None:
        if missing := set(fit) - model.views.keys():
            raise ValueError(f"Unregistered fit cameras: {sorted(missing)}")
        affected: set[int] = set()
        for name in sorted(model.views.keys() - set(fit)):
            image = sparse.find_image_with_name(name)
            affected.update(p.point3D_id for p in image.get_observation_points2D())
            sparse.deregister_frame(image.frame_id)
        # COLMAP removes singleton observations. Multiple SIFT orientations
        # in one remaining image still provide only one triangulation ray.
        for point_id in affected:
            if sparse.exists_point3D(point_id):
                track = sparse.point3D(point_id).track
                if len({e.image_id for e in track.elements}) < 2:
                    sparse.delete_point3D(point_id)
    return sparse


def sparse_tracks(folder: Path, model: Reconstruction, exclude: tuple[str, ...] = ()) -> Point:
    """Triangulated points observed by at least three distinct selected cameras."""
    sparse = sparse_model(folder, model, tuple(name for name in model.views if name not in exclude))
    return np.array(
        [
            pt.xyz
            for pt in sparse.points3D.values()
            if pt.error < 1.5 and len({el.image_id for el in pt.track.elements}) >= 3
        ]
    )


def propose(folder: Path) -> Draft:
    """Reserve inspection images before fitting patches. All images still take part in SfM."""
    model = cameras(folder)
    path = folder / "sparse" / str(model.model_id)
    ordered = sorted(model.views)
    reserved = tuple(ordered[i] for i in (1, len(ordered) // 2, len(ordered) - 2))
    points = sparse_tracks(folder, model, reserved)
    origin, axes, patches = segment(points, [model.views[k] for k in ordered if k not in reserved])
    return Draft(
        camera_sha256=sha256(folder / "cameras.json"),
        points_sha256=sha256(path / "points3D.bin"),
        origin=origin.tolist(),
        axes=axes.tolist(),
        patches=patches,
        tracks=len(points),
        unassigned=len(points) - sum(p.tracks for p in patches.values()),
        check_images=reserved,
    )


def _training_images(model: Reconstruction, draft: Draft, limit: int = 12) -> list[str]:
    names = sorted(model.views.keys() - set(draft.check_images))
    return [names[i] for i in np.linspace(0, len(names) - 1, min(len(names), limit), dtype=int)]


def _image(path: Path) -> NDArray[np.uint8]:
    import cv2

    pixels = cv2.imread(str(path))
    if pixels is None:
        raise ValueError(f"Unable to decode {path.name}")
    return np.asarray(pixels, dtype=np.uint8)


def _edges(
    p: Patch,
    draft: Draft,
    model: Reconstruction,
    frames: dict[str, NDArray[np.uint8]],
    *,
    width: float = 1.0,
) -> tuple[float, list[float], list[dict[str, Point]]]:
    import cv2

    corners = p.corners()
    changes = []
    slopes = []
    # Each line is estimated on its own image. Require two independently
    # detected adjacent lines before suggesting a corner observation.
    per_edge: list[dict[str, Point]] = []
    for i, start in enumerate(corners):
        edge = corners[(i + 1) % 4] - start
        inward = corners[(i - 1) % 4] - start
        inward /= np.linalg.norm(inward)
        base = start + np.linspace(0.12, 0.88, 40)[:, None] * edge
        offsets = np.linspace(-0.24, 0.08, 97) * min(p.span) * width
        strip = base[None] + offsets[:, None, None] * inward
        profiles = {}
        ends = []
        for key, frame in frames.items():
            view = model.views[key]
            xy = draft.project(view, strip.reshape(-1, 3)).reshape(*strip.shape[:2], 2)
            if not np.all((xy > 1) & (xy < (view.width - 1, view.height - 1))):
                continue
            coords = (xy - 0.5).astype(np.float32)
            pixels = cv2.remap(frame, coords[..., 0], coords[..., 1], cv2.INTER_LINEAR)
            # A rotated rectangle has opposite signed offsets at the two
            # ends of a straight edge. Estimate that slope before snapping.
            halves = np.stack([pixels[:, :16].mean(axis=1), pixels[:, -16:].mean(axis=1)])
            ends.append(np.linalg.norm(halves[:, 4:] - halves[:, :-4], axis=2))
            mean = pixels.mean(axis=1)
            profiles[key] = np.linalg.norm(mean[4:] - mean[:-4], axis=1)
        per_edge.append({})
        delta = 0.0
        if len(profiles) >= 3:
            signal = np.median(list(profiles.values()), axis=0)
            peak = int(signal.argmax())
            if signal[peak] > max(12, 2.5 * np.median(signal)) and 0 < peak < len(signal) - 1:
                delta = float(offsets[peak + 2])
                first, last = np.median(ends, axis=0)
                peaks = np.array([first.argmax(), last.argmax()])
                if np.max(np.abs(peaks - peak)) <= 12:
                    gap = np.linalg.norm(edge) * 0.76 * 24 / 39
                    slopes.append(float((offsets[peaks[1] + 2] - offsets[peaks[0] + 2]) / gap))
                for key, profile in profiles.items():
                    pos = int(profile.argmax())
                    if (
                        abs(pos - peak) <= 3
                        and 0 < pos < len(profile) - 1
                        and profile[pos] > max(12, 2 * np.median(profile))
                    ):
                        per_edge[-1][key] = offsets[pos + 2] * inward
        changes.append(delta)
    angle = float(np.arctan(np.median(slopes))) if len(slopes) >= 2 else 0.0
    return angle, changes, per_edge


def refine_edges(
    folder: Path, model: Reconstruction, draft: Draft
) -> tuple[Draft, dict[str, dict[str, Pixel]]]:
    """Snap top edges to repeatable RGB boundaries using only development views.

    Find the strongest *common* transition across each strip in the patch
    plane. Weak or inconsistent evidence retains the original estimate.
    """
    images = _training_images(model, draft)
    frames = {key: _image(folder / "images" / key) for key in images}
    patches = draft.patches.copy()
    observations: dict[str, dict[str, Pixel]] = {}
    for name, p in patches.items():
        if p.kind != "horizontal":
            continue
        angle, changes, per_edge = _edges(p, draft, model, frames)
        if 0.003 < abs(angle) < 0.15:
            p = p.model_copy(update={"yaw": p.yaw + angle})
            _, changes, per_edge = _edges(p, draft, model, frames)
        # Sparse tracks can under-cover a top, especially at grazing angles.
        # Retry unmatched sides with a wider strip and longer contrast baseline.
        if any(len(side) < 3 for side in per_edge):
            _, wide, alternatives = _edges(p, draft, model, frames, width=2.0)
            for i, side in enumerate(per_edge):
                if len(side) < 3 and len(alternatives[i]) >= 3:
                    per_edge[i] = alternatives[i]
                    changes[i] = wide[i]
        corners = p.corners()
        for i, corner in enumerate(corners):
            for key in sorted(per_edge[i].keys() & per_edge[i - 1].keys()):
                obj = corner + per_edge[i][key] + per_edge[i - 1][key]
                view = model.views[key]
                uv = draft.project(view, obj[None])[0]
                if np.all((uv >= 0) & (uv < (view.width, view.height))):
                    observations.setdefault(f"{name}_{i}", {})[key] = (float(uv[0]), float(uv[1]))
        bottom, right, top, left = changes
        c, s = np.cos(p.yaw), np.sin(p.yaw)
        center = (
            np.asarray(p.center)
            + np.array([[c, -s], [s, c], [0, 0]]) @ np.array([left - right, bottom - top]) / 2
        )
        patches[name] = p.model_copy(
            update={
                "center": tuple(center),
                "span": (p.span[0] - left - right, p.span[1] - bottom - top),
            }
        )
    return draft.model_copy(update={"patches": patches}), observations


def overlays(
    folder: Path, model: Reconstruction, draft: Draft, output: Path, *, checks: bool = False
) -> None:
    """Draw proposed surfaces onto the original frames. Wireframes include occluded edges."""
    import cv2

    output.mkdir(exist_ok=False)
    images = list(draft.check_images) if checks else _training_images(model, draft, 6)
    for image in images:
        frame = _image(folder / "images" / image)
        view = model.views[image]
        for name, patch in draft.patches.items():
            color = (238, 219, 75) if patch.kind == "vertical" else (51, 229, 255)
            corners = patch.corners()
            for a, b in zip(corners, np.roll(corners, 1, axis=0), strict=True):
                xy = draft.project(view, np.linspace(a, b, 100))
                keep = np.isfinite(xy).all(axis=1) & (np.abs(xy) < 1e6).all(axis=1)
                for section in np.split(
                    np.flatnonzero(keep), np.where(np.diff(np.flatnonzero(keep)) != 1)[0] + 1
                ):
                    if len(section) > 1:
                        cv2.polylines(
                            frame, [xy[section].astype(np.int32)], False, color, 2, cv2.LINE_AA
                        )
            pos = draft.project(view, np.array([patch.center]))[0]
            if np.all((pos >= 0) & (pos < (view.width, view.height))):
                for ink, size in [((0, 0, 0), 4), (color, 1)]:
                    cv2.putText(
                        frame,
                        name,
                        (int(pos[0]), int(pos[1])),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.52,
                        ink,
                        size,
                        cv2.LINE_AA,
                    )
        if not cv2.imwrite(str(output / image), frame):
            raise OSError("Could not save room overlay")


def prepare(folder: Path) -> Draft:
    """Preserve both the initial geometry and the RGB revision for review."""
    initial = propose(folder)
    model = cameras(folder)
    draft, observations = refine_edges(folder, model, initial)
    with (folder / "suggestions.json").open("x") as stream:
        json.dump(
            {
                "camera_sha256": draft.camera_sha256,
                "observations": observations,
                "references": [],
                "checks": [],
                "image_checks": {},
            },
            stream,
            indent=2,
        )
    with (folder / "initial.json").open("x") as stream:
        stream.write(initial.model_dump_json(indent=2))
    with (folder / "draft.json").open("x") as stream:
        stream.write(draft.model_dump_json(indent=2))
    overlays(folder, model, draft, folder / "overlays")
    return draft
