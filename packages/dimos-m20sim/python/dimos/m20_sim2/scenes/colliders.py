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

"""A scene's colliders replaced by simple shapes, as PimSim's scene cooking (dimos experimental/scene_cooking) makes them: a policy of path globs says what each collider becomes. Ground a robot walks on becomes boxes whose tops follow the authored surface (the largest tilted boxes whose tops stay within a tolerance of it), and where a step crosses a smallest box, convex pieces cut along the step so its edge is where the surface has it; a box-like collider becomes one box (stacked and side-by-side boxes of one shape merged); anything else becomes its one convex hull, which is what MuJoCo collides a mesh as anyway. The shapes are hidden collision prims (MuJoCo group 3); the scene's visual meshes are not touched."""

from __future__ import annotations

from dataclasses import dataclass
import fnmatch
import math
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
from scipy.spatial import ConvexHull, QhullError

from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Float64's resolution: a triangle with less area is degenerate.
_EPS = float(np.finfo(np.float64).eps)
# The usual tolerance for a float64 result of a few operations (its square root): a grid point this close to a triangle's edge is on it.
_SQRT_EPS = _EPS**0.5
# A plane needs 3 points to fit.
_PLANE_MIN_POINTS = 3

ColliderKind = Literal["auto", "support", "box", "hull", "skip"]


@dataclass(frozen=True)
class ColliderPolicy:
    """What a scene's colliders become. ``rules`` are (path glob, kind), first match wins, else ``default``; ``auto`` makes a box of a collider its box fills, else its convex hull."""

    rules: tuple[tuple[str, ColliderKind], ...] = ()
    default: ColliderKind = "auto"
    # A collider becomes a box when its convex hull fills at least this share of its best box; lower it for fewer, cheaper colliders, raise it for truer shapes.
    box_fill: float = 0.85
    # Colliders whose largest side is under this (m) are dropped, too small for a robot to meet; raise it for a bigger robot or a lighter scene.
    tiny_m: float = 0.03
    # Two boxes closer than this (m, in center and size) are one, and boxes this close to touching merge; raise it to merge more of a scene's panels.
    merge_tolerance_m: float = 0.01
    # Two boxes turned within this (rad, per rotation-matrix entry) count as one turn when merging; raise it for a scene whose panels are placed less exactly.
    merge_tolerance_rad: float = 0.001
    # The ground is sampled on a grid this fine (m); finer follows small steps and curbs, coarser builds faster.
    support_sample_m: float = 0.125
    # The largest ground box (m on a side); smaller splits flat ground into more boxes.
    support_cell_max_m: float = 16.0
    # The smallest ground box (m on a side), the finest detail of the ground kept.
    support_cell_min_m: float = 0.25
    # A ground box's top stays within this (m) of every sample of the surface under it; raise it for fewer boxes on a bumpy ground (the AIC loop: 1.5 cm keeps its ground boxes under its source's collider count, 1 cm doubles them).
    support_tolerance_m: float = 0.015
    # The steepest ground (deg) a robot walks: a face steeper than this is a step, a plane up to it is ground; raise it for a robot that climbs steeper ramps.
    support_max_slope_deg: float = 45.0
    # A face of the ground rising at least this (m) and steeper than support_max_slope_deg is a step (a curb, a ledge) whose edge the colliders keep exactly; lower it to keep smaller steps, at more colliders (a scan's ground has many small steep slivers).
    support_step_min_m: float = 0.05
    # Where a step crosses a smallest ground box, the surface is sampled this fine (m) to cut the box along the step; finer puts the cut nearer the true edge, coarser builds faster.
    support_step_sample_m: float = 0.03125
    # A smallest ground box is kept when the surface covers at least this share of it; lower it to keep the ground's ragged edges.
    support_min_coverage: float = 0.5
    # How deep ground boxes reach under their top (m); deeper keeps a fast robot from falling through.
    support_thickness_m: float = 0.3
    # A hull whose smallest side is under this (m) is a box instead, as MuJoCo rejects a flat hull; raise it if MuJoCo still rejects one.
    hull_min_extent_m: float = 0.005

    def kind(self, path: str) -> ColliderKind:
        for pattern, kind in self.rules:
            if fnmatch.fnmatchcase(path, pattern):
                return kind
        return self.default


@dataclass
class _Box:
    """A box in world: center, rotation (columns are its axes) and half sizes along them."""

    center: NDArray[np.float64]
    rotation: NDArray[np.float64]
    half: NDArray[np.float64]


def _world_points(prim: Usd.Prim, xforms: UsdGeom.XformCache) -> NDArray[np.float64] | None:
    world = np.asarray(xforms.GetLocalToWorldTransform(prim), dtype=np.float64)
    if prim.IsA(UsdGeom.Mesh):
        points = UsdGeom.Mesh(prim).GetPointsAttr().Get()
        if points is None or len(points) == 0:
            return None
        local = np.asarray(points, dtype=np.float64)
    elif prim.IsA(UsdGeom.Cube):
        half = (UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0) / 2
        local = np.array(
            [[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)]
        )
    else:
        return None
    placed: NDArray[np.float64] = local @ world[:3, :3] + world[3, :3]
    return placed


def _triangles(prim: Usd.Prim) -> NDArray[np.int64]:
    mesh = UsdGeom.Mesh(prim)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=np.int64)
    starts = np.r_[0, np.cumsum(counts)[:-1]] if len(counts) else np.zeros(0, dtype=np.int64)
    fans = [
        (indices[s], indices[s + k], indices[s + k + 1])
        for s, n in zip(starts, counts, strict=True)
        for k in range(1, n - 1)
    ]
    return np.asarray(fans, dtype=np.int64).reshape(-1, 3)


def _oriented_box(points: NDArray[np.float64], axes: NDArray[np.float64] | None = None) -> _Box:
    """The box around ``points`` along ``axes`` (columns; their principal axes when None), its z axis the one nearest world up (so a flat slab's box lies flat) and its x axis the one nearest world x, so boxes of one turn get one rotation."""
    centered = points - points.mean(0)
    if axes is None:
        _, axes = np.linalg.eigh(np.cov(centered.T) if len(points) > 3 else np.eye(3))
    unit: NDArray[np.float64] = axes / np.linalg.norm(axes, axis=0)
    up = int(np.argmax(np.abs(unit[2])))
    rest = sorted((i for i in range(3) if i != up), key=lambda i: -abs(unit[0, i]))
    axes = unit[:, [*rest, up]]
    for k in (0, 2):
        if axes[k, k] < 0:
            axes[:, k] = -axes[:, k]
    if np.linalg.det(axes) < 0:
        axes[:, 1] = -axes[:, 1]
    local = centered @ axes
    low, high = local.min(0), local.max(0)
    return _Box(points.mean(0) + axes @ ((low + high) / 2), axes, (high - low) / 2)


def _hull(points: NDArray[np.float64]) -> ConvexHull | None:
    try:
        return ConvexHull(points)
    except (QhullError, ValueError):
        return None


def _merge_boxes(boxes: list[_Box], tolerance: float, turn_tolerance: float) -> list[_Box]:
    """Drop repeats and join boxes of one turn that line up along an axis and touch: a facade's stacked panels become one slab."""
    changed = True
    while changed:
        changed = False
        for axis in range(3):
            others = [i for i in range(3) if i != axis]
            groups: dict[tuple[Any, ...], list[_Box]] = {}
            for box in boxes:
                local = box.rotation.T @ box.center
                key = (
                    tuple(np.round(box.rotation.reshape(-1) / turn_tolerance).astype(int)),
                    tuple(np.round(box.half[others] / tolerance).astype(int)),
                    tuple(np.round(local[others] / tolerance).astype(int)),
                )
                groups.setdefault(key, []).append(box)
            merged: list[_Box] = []
            for group in groups.values():
                along = sorted(
                    group, key=lambda b: float((b.rotation.T @ b.center)[axis] - b.half[axis])
                )
                current = along[0]
                for box in along[1:]:
                    a = current.rotation.T @ current.center
                    b = box.rotation.T @ box.center
                    a_low, a_high = a[axis] - current.half[axis], a[axis] + current.half[axis]
                    b_low, b_high = b[axis] - box.half[axis], b[axis] + box.half[axis]
                    if b_low <= a_high + tolerance:
                        low, high = a_low, max(a_high, b_high)
                        local = a.copy()
                        local[axis] = (low + high) / 2
                        half = current.half.copy()
                        half[axis] = (high - low) / 2
                        current = _Box(current.rotation @ local, current.rotation, half)
                        changed = True
                    else:
                        merged.append(current)
                        current = box
                merged.append(current)
            boxes = merged
    return boxes


def _rasterize(
    triangles: NDArray[np.float64], low: NDArray[np.float64], step: float, shape: tuple[int, int]
) -> NDArray[np.float32]:
    """The highest surface over each grid sample (NaN where none), from world triangles (n, 3, 3)."""
    heights = np.full(shape, np.nan, dtype=np.float32)
    for tri in triangles:
        xy = tri[:, :2]
        lo = np.floor((xy.min(0) - low) / step).astype(int)
        hi = np.ceil((xy.max(0) - low) / step).astype(int)
        lo, hi = np.maximum(lo, 0), np.minimum(hi, shape)
        if (hi <= lo).any():
            continue
        gx, gy = np.meshgrid(
            low[0] + (np.arange(lo[0], hi[0]) + 0.5) * step,
            low[1] + (np.arange(lo[1], hi[1]) + 0.5) * step,
            indexing="ij",
        )
        (x0, y0), (x1, y1), (x2, y2) = xy
        det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(det) < _EPS:
            continue
        w0 = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / det
        w1 = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / det
        w2 = 1 - w0 - w1
        inside = (w0 >= -_SQRT_EPS) & (w1 >= -_SQRT_EPS) & (w2 >= -_SQRT_EPS)
        if not inside.any():
            continue
        z = (w0 * tri[0, 2] + w1 * tri[1, 2] + w2 * tri[2, 2]).astype(np.float32)
        window = heights[lo[0] : hi[0], lo[1] : hi[1]]
        np.fmax(window, np.where(inside, z, np.nan), out=window)
    return heights


def _tilted_box(
    a: float,
    b: float,
    c: float,
    center: tuple[float, float],
    size: tuple[float, float],
    thickness: float,
) -> _Box:
    """The box under the plane z = a x + b y + c whose top covers the rectangle ``size`` (x, y, m) at ``center``."""
    cx, cy = center
    normal = np.array([-a, -b, 1.0]) / np.linalg.norm([-a, -b, 1.0])
    ex = np.array([1.0, 0.0, a]) / np.linalg.norm([1.0, 0.0, a])
    ey = np.cross(normal, ex)
    half = np.array(
        [size[0] / 2 * np.hypot(1, a), size[1] / 2 / max(abs(ey[1]), _SQRT_EPS), thickness / 2]
    )
    top = np.array([cx, cy, a * cx + b * cy + c])
    return _Box(top - normal * half[2], np.c_[ex, ey, normal], half)


def _step_cells(
    triangles: NDArray[np.float64],
    low: NDArray[np.float64],
    cell: float,
    shape: tuple[int, int],
    tolerance: float,
    max_slope_deg: float,
) -> NDArray[np.bool_]:
    """The ground cells (``cell`` m squares from ``low``) a step's face crosses: a triangle steeper than ``max_slope_deg`` rising more than ``tolerance``."""
    mask = np.zeros(shape, dtype=bool)
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    rise = np.ptp(triangles[:, :, 2], axis=1)
    steep = (
        (lengths > _EPS)
        & (np.abs(normals[:, 2]) < lengths * math.cos(math.radians(max_slope_deg)))
        & (rise > tolerance)
    )
    for tri in triangles[steep]:
        lo = np.floor((tri[:, :2].min(0) - low) / cell).astype(int)
        hi = np.floor((tri[:, :2].max(0) - low) / cell).astype(int) + 1
        lo, hi = np.maximum(lo, 0), np.minimum(hi, shape)
        if (hi > lo).all():
            # cells the face's footprint (a thin strip along the step) passes through
            for i in range(lo[0], hi[0]):
                for j in range(lo[1], hi[1]):
                    corner = low + np.array([i, j]) * cell
                    if _segment_hits_square(tri[:, :2], corner, cell):
                        mask[i, j] = True
    return mask


def _confirmed_steps(
    candidates: NDArray[np.bool_],
    triangles: NDArray[np.float64],
    low: NDArray[np.float64],
    cell: float,
    policy: ColliderPolicy,
) -> NDArray[np.bool_]:
    """The candidate cells whose surface, sampled every ``support_step_sample_m``, jumps by more than ``support_step_min_m`` between neighbouring samples: a real step, not a steep sliver of a scan's ground."""
    confirmed = np.zeros_like(candidates)
    n = max(2, round(cell / policy.support_step_sample_m))
    tri_low, tri_high = triangles[:, :, :2].min(1), triangles[:, :, :2].max(1)
    for i, j in zip(*np.nonzero(candidates), strict=True):
        corner = low + np.array([i, j]) * cell
        near = (
            (tri_high[:, 0] >= corner[0])
            & (tri_low[:, 0] <= corner[0] + cell)
            & (tri_high[:, 1] >= corner[1])
            & (tri_low[:, 1] <= corner[1] + cell)
        )
        heights = _rasterize(triangles[near], corner, cell / n, (n, n)).astype(np.float64)
        jumps = [np.abs(np.diff(heights, axis=axis)) for axis in (0, 1)]
        confirmed[i, j] = any(
            np.nanmax(j_, initial=0.0) > policy.support_step_min_m for j_ in jumps
        )
    return confirmed


def _segment_hits_square(
    points: NDArray[np.float64], corner: NDArray[np.float64], size: float
) -> bool:
    """Whether the triangle's footprint (its 3 points' xy, a thin strip for a vertical face) touches the square."""
    for k in range(3):
        p, q = points[k], points[(k + 1) % 3]
        # clip the segment p-q to the square (Liang-Barsky)
        t0, t1 = 0.0, 1.0
        d = q - p
        ok = True
        for axis in (0, 1):
            for bound, sign in ((corner[axis], -1.0), (corner[axis] + size, 1.0)):
                num = sign * (bound - p[axis])
                den = sign * d[axis]
                if abs(den) < _EPS:
                    if num < 0:
                        ok = False
                else:
                    t = num / den
                    if den > 0:
                        t1 = min(t1, t)
                    else:
                        t0 = max(t0, t)
        if ok and t0 <= t1:
            return True
    return False


def _support_boxes(
    heights: NDArray[np.float32],
    low: NDArray[np.float64],
    policy: ColliderPolicy,
    steps: NDArray[np.bool_] | None = None,
) -> tuple[list[_Box], list[tuple[float, float]]]:
    """Tilted boxes whose tops follow the sampled surface, as few as fit: the grid is cut into cells of the smallest box, and each box is the largest rectangle of cells, grown from a corner along x then y, whose samples one plane fits within the tolerance. Cells in ``steps`` (a step's face crosses them) get no box: their low corners (x, y) are returned for _stepped_pieces."""
    step = policy.support_sample_m
    per = max(1, round(policy.support_cell_min_m / step))
    most = max(1, round(policy.support_cell_max_m / policy.support_cell_min_m))
    nx, ny = heights.shape[0] // per, heights.shape[1] // per
    grid = heights[: nx * per, : ny * per].astype(np.float64)
    known = np.isfinite(grid)
    # sample coordinates in sample units from the grid's corner, so the sums stay exact
    gx, gy = np.meshgrid(np.arange(nx * per) + 0.5, np.arange(ny * per) + 0.5, indexing="ij")
    z = np.where(known, grid, 0.0)
    k = known.astype(np.float64)
    terms = [k, gx * k, gy * k, z, gx * gx * k, gy * gy * k, gx * gy * k, gx * z, gy * z, z * z]
    # per-cell sums, then their 2D prefix sums: any rectangle of cells sums in O(1)
    cells = np.stack([t.reshape(nx, per, ny, per).sum((1, 3)) for t in terms])
    prefix = np.zeros((len(terms), nx + 1, ny + 1))
    prefix[:, 1:, 1:] = cells.cumsum(1).cumsum(2)
    coverage = cells[0] / (per * per)
    usable = coverage >= policy.support_min_coverage
    taken = np.zeros((nx, ny), dtype=bool)
    # cells a step's face crosses: no box spans them, however their samples fall
    stepped_cells = np.zeros((nx, ny), dtype=bool) if steps is None else steps[:nx, :ny]

    def sums(i: int, j: int, h: int, w: int) -> NDArray[np.float64]:
        return prefix[:, i + h, j + w] - prefix[:, i, j + w] - prefix[:, i + h, j] + prefix[:, i, j]

    def plane(i: int, j: int, h: int, w: int) -> tuple[NDArray[np.float64], float] | None:
        n, sx, sy, sz, sxx, syy, sxy, sxz, syz, szz = sums(i, j, h, w)
        if n < _PLANE_MIN_POINTS:
            return None
        normal = np.array([[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]])
        try:
            abc = np.linalg.solve(normal, [sxz, syz, sz])
        except np.linalg.LinAlgError:
            return None
        a, b, c = abc
        residual = (
            szz
            - 2 * (a * sxz + b * syz + c * sz)
            + a * a * sxx
            + 2 * a * b * sxy
            + b * b * syy
            + 2 * a * c * sx
            + 2 * b * c * sy
            + c * c * n
        )
        return abc, float(np.sqrt(max(residual, 0.0) / n))

    def fits(i: int, j: int, h: int, w: int) -> NDArray[np.float64] | None:
        """The plane (z = a x + b y + c, sample units for x, y) fitting the rectangle's samples within the tolerance, None if none does."""
        fitted = plane(i, j, h, w)
        # the root-mean-square residual is the quick test; the largest one decides
        if fitted is None or fitted[1] > policy.support_tolerance_m:
            return None
        abc = fitted[0]
        window = np.s_[i * per : (i + h) * per, j * per : (j + w) * per]
        seen = known[window]
        error = np.abs(
            abc[0] * gx[window][seen] + abc[1] * gy[window][seen] + abc[2] - grid[window][seen]
        )
        return abc if error.max() <= policy.support_tolerance_m else None

    def free(i: int, j: int, h: int, w: int) -> bool:
        return bool(
            usable[i : i + h, j : j + w].all()
            and not taken[i : i + h, j : j + w].any()
            and not stepped_cells[i : i + h, j : j + w].any()
        )

    def grow(i: int, j: int, abc: NDArray[np.float64]) -> tuple[int, int, NDArray[np.float64]]:
        """The rectangle from cell (i, j) one plane fits, grown along y as far as it fits, then along x."""
        h = w = 1
        for along_y in (True, False):
            while True:
                hh, ww = (h, w + 1) if along_y else (h + 1, w)
                if hh > most or ww > most or i + hh > nx or j + ww > ny:
                    break
                edge = (i, j + w, h, 1) if along_y else (i + h, j, 1, w)
                if not free(*edge) or (grown := fits(i, j, hh, ww)) is None:
                    break
                h, w, abc = hh, ww, grown
        return h, w, abc

    boxes: list[_Box] = []
    stepped: list[tuple[float, float]] = []
    for i in range(nx):
        for j in range(ny):
            if not usable[i, j] or taken[i, j]:
                continue
            h = w = 1
            if stepped_cells[i, j]:
                # a step crosses it: cut along the step into convex pieces later
                taken[i, j] = True
                stepped.append((low[0] + i * per * step, low[1] + j * per * step))
                continue
            abc = fits(i, j, 1, 1)
            if abc is None:
                # a smallest cell no plane fits and no step crosses (rough ground): its best plane across it
                fitted = plane(i, j, 1, 1)
                abc = fitted[0] if fitted is not None else None
            else:
                h, w, abc = grow(i, j, abc)
            taken[i : i + h, j : j + w] = True
            if abc is None:
                continue
            # from sample units (u = (x - low) / step) to world
            a, b = abc[0] / step, abc[1] / step
            c = abc[2] - a * low[0] - b * low[1]
            center = (low[0] + (i + h / 2) * per * step, low[1] + (j + w / 2) * per * step)
            boxes.append(
                _tilted_box(
                    a, b, c, center, (h * per * step, w * per * step), policy.support_thickness_m
                )
            )
    return boxes, stepped


def _plane_fit(samples: NDArray[np.float64]) -> tuple[NDArray[np.float64], float]:
    """The least-squares plane z = a x + b y + c through ``samples`` (n, 3), and its largest residual."""
    design = np.c_[samples[:, :2], np.ones(len(samples))]
    abc = np.asarray(np.linalg.lstsq(design, samples[:, 2], rcond=None)[0], dtype=np.float64)
    return abc, float(np.abs(design @ abc - samples[:, 2]).max())


def _ground_plane(
    samples: NDArray[np.float64], per_side: int, max_slope_deg: float
) -> tuple[NDArray[np.float64], float]:
    """The plane under one side of a step, from its samples (n, 3): their least-squares plane when they span the side (at least a row of ``per_side``) and it is walkable (no steeper than ``max_slope_deg``), else a level one at their mean height; and its largest residual."""
    if len(samples) >= per_side:
        abc, error = _plane_fit(samples)
        if np.hypot(abc[0], abc[1]) <= math.tan(math.radians(max_slope_deg)):
            return abc, error
    level = np.array([0.0, 0.0, samples[:, 2].mean()])
    return level, float(np.abs(samples[:, 2] - level[2]).max())


def _two_planes(
    samples: NDArray[np.float64], tolerance: float, band: float, max_slope_deg: float
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]] | None:
    """Two planes and the line between them (a x + b y + c = 0, the first plane where it is positive) that fit ``samples`` (n, 3) within ``tolerance``, samples within ``band`` of the line excused; None if no two do."""
    abc, _ = _plane_fit(samples)
    design = np.c_[samples[:, :2], np.ones(len(samples))]
    upper = design @ abc < samples[:, 2]
    # each pass moves a sample only to a closer plane, so it settles in at most one pass per sample
    for _ in range(len(samples)):
        if upper.all() or not upper.any():
            return None
        planes = [_plane_fit(samples[side])[0] for side in (upper, ~upper)]
        residuals = np.abs(np.stack([design @ p for p in planes]) - samples[:, 2])
        again = residuals[0] <= residuals[1]
        if (again == upper).all():
            break
        upper = again
    if upper.all() or not upper.any():
        return None
    # the line between the two sides: a least-squares separator, scaled so its value is a distance (m)
    line = np.linalg.lstsq(design, np.where(upper, 1.0, -1.0), rcond=None)[0]
    norm = np.hypot(line[0], line[1])
    if norm < _SQRT_EPS:
        return None
    line = line / norm
    side = design @ line
    for plane, mask in ((planes[0], side > band), (planes[1], side < -band)):
        if np.hypot(plane[0], plane[1]) > math.tan(math.radians(max_slope_deg)):
            return None
        if mask.any() and np.abs(design[mask] @ plane - samples[mask, 2]).max() > tolerance:
            return None
    if (side > band).sum() < _PLANE_MIN_POINTS or (side < -band).sum() < _PLANE_MIN_POINTS:
        return None
    return planes[0], planes[1], line


def _face_line(
    triangles: NDArray[np.float64], tolerance: float, max_slope_deg: float
) -> NDArray[np.float64] | None:
    """The line (a x + b y + c = 0, unit normal) along the top edge of the steep faces among ``triangles``: through their highest corners, by principal axis; None without such a face."""
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    rise = np.ptp(triangles[:, :, 2], axis=1)
    steep = (
        (lengths > _EPS)
        & (np.abs(normals[:, 2]) < lengths * math.cos(math.radians(max_slope_deg)))
        & (rise > tolerance)
    )
    if not steep.any():
        return None
    faces = triangles[steep]
    tops = faces[np.abs(faces[:, :, 2] - faces[:, :, 2].max(1, keepdims=True)) <= tolerance][:, :2]
    if len(tops) < 2 or np.ptp(tops, 0).max() < _SQRT_EPS:
        return None
    middle = tops.mean(0)
    direction = np.linalg.svd(tops - middle)[2][0]
    normal = np.array([-direction[1], direction[0]])
    return np.array([normal[0], normal[1], -normal @ middle])


def _clip(polygon: NDArray[np.float64], line: NDArray[np.float64]) -> NDArray[np.float64]:
    """The part of the convex ``polygon`` (n, 2) where a x + b y + c >= 0."""
    out = []
    values = polygon @ line[:2] + line[2]
    for k in range(len(polygon)):
        p, q, vp, vq = (
            polygon[k],
            polygon[(k + 1) % len(polygon)],
            values[k],
            values[(k + 1) % len(polygon)],
        )
        if vp >= 0:
            out.append(p)
        if (vp >= 0) != (vq >= 0):
            out.append(p + (q - p) * vp / (vp - vq))
    return np.array(out).reshape(-1, 2)


def _along(polygon: NDArray[np.float64], line: NDArray[np.float64]) -> NDArray[np.float64]:
    """The rectangle around the convex ``polygon`` (n, 2) with one side on ``line`` (a x + b y + c = 0, the polygon where it is >= 0): a box with it as its top has its edge on the step, and reaches past the cell only along the step and away from it, never across it."""
    normal = line[:2]
    along = np.array([-normal[1], normal[0]])
    t = polygon @ along
    d = polygon @ normal + line[2]
    foot = -line[2] * normal
    lo, hi, depth = t.min(), t.max(), max(d.max(), 0.0)
    return np.array(
        [
            foot + lo * along,
            foot + hi * along,
            foot + hi * along + depth * normal,
            foot + lo * along + depth * normal,
        ]
    )


def _prism(
    polygon: NDArray[np.float64], abc: NDArray[np.float64], thickness: float
) -> NDArray[np.float64]:
    """The corners of the solid under the plane z = a x + b y + c over ``polygon``, ``thickness`` deep."""
    top = np.c_[polygon, polygon @ abc[:2] + abc[2]]
    corners: NDArray[np.float64] = np.r_[top, top - [0.0, 0.0, thickness]]
    return corners


def _prism_box(points: NDArray[np.float64]) -> _Box:
    """The box of a ``_prism`` over a rectangle (its 4 top corners, then the 4 bottom ones): top face on the plane, sides vertical to it."""
    top = points[:4]
    ex = top[1] - top[0]
    ey = top[3] - top[0]
    normal = np.cross(ex, ey)
    normal /= np.linalg.norm(normal)
    if normal[2] < 0:
        normal = -normal
    ex_unit = ex / np.linalg.norm(ex)
    ey_unit = np.cross(normal, ex_unit)
    depth = float(np.linalg.norm(points[0] - points[4]) * abs(normal[2]))
    half = np.array([np.linalg.norm(ex) / 2, abs(ey @ ey_unit) / 2, depth / 2])
    middle = top.mean(0)
    return _Box(middle - normal * half[2], np.c_[ex_unit, ey_unit, normal], half)


def _stepped_pieces(
    corner: tuple[float, float], size: float, triangles: NDArray[np.float64], policy: ColliderPolicy
) -> list[NDArray[np.float64]]:
    """Convex pieces (each its corner points, for a hull) whose tops follow the surface ``triangles`` over the square cell at ``corner``: one plane where one fits, else two planes cut along the step between them, else the four quarters in turn, down to the ground's sample size."""
    n = max(2, round(size / policy.support_step_sample_m))
    heights = _rasterize(triangles, np.asarray(corner), size / n, (n, n))
    gx, gy = np.meshgrid(
        corner[0] + (np.arange(n) + 0.5) * size / n,
        corner[1] + (np.arange(n) + 0.5) * size / n,
        indexing="ij",
    )
    known = np.isfinite(heights)
    if known.sum() < _PLANE_MIN_POINTS:
        return []
    samples = np.c_[gx[known], gy[known], heights[known].astype(np.float64)]
    square = np.array(
        [
            corner,
            (corner[0] + size, corner[1]),
            (corner[0] + size, corner[1] + size),
            (corner[0], corner[1] + size),
        ]
    )
    tolerance, thickness = policy.support_tolerance_m, policy.support_thickness_m
    abc, error = _plane_fit(samples)
    if error <= tolerance:
        return [_prism(square, abc, thickness)]
    line = _face_line(triangles, policy.support_step_min_m, policy.support_max_slope_deg)
    if line is not None:
        # the step's own edge cuts the cell; each side's top is its samples' plane (a level one at their height when they are too few to tilt it)
        side = samples[:, :2] @ line[:2] + line[2]
        band = size / n
        # at the smallest size the cut along the step is kept even when a side's plane misses some samples: a step is never blended into a ramp
        smallest = size / 2 < policy.support_sample_m
        pieces = []
        for sign in (1.0, -1.0):
            mask = sign * side > band
            if not mask.any():
                continue
            plane, error = _ground_plane(samples[mask], n, policy.support_max_slope_deg)
            piece = _clip(square, sign * line)
            if len(piece) < 3 or (error > tolerance and not smallest):
                break
            pieces.append(_prism(_along(piece, sign * line), plane, thickness))
        else:
            if pieces:
                return pieces
    split = _two_planes(
        samples, tolerance, band=size / n, max_slope_deg=policy.support_max_slope_deg
    )
    if split is not None:
        upper, lower, line = split
        return [
            _prism(_along(piece, side), plane, thickness)
            for piece, plane, side in (
                (_clip(square, line), upper, line),
                (_clip(square, -line), lower, -line),
            )
            if len(piece) >= 3
        ]
    if size / 2 < policy.support_sample_m:
        return [_prism(square, abc, thickness)]
    half = size / 2
    return [
        piece
        for dx in (0.0, half)
        for dy in (0.0, half)
        for piece in _stepped_pieces((corner[0] + dx, corner[1] + dy), half, triangles, policy)
    ]


def _mark_collider(prim: Usd.Prim) -> None:
    UsdPhysics.CollisionAPI.Apply(prim)
    # MuJoCo's USD reader reads a collider's group through MjcCollisionAPI; group 3 is hidden from renders and lidars.
    prim.AddAppliedSchema("MjcCollisionAPI")
    prim.CreateAttribute("mjc:group", Sdf.ValueTypeNames.Int, custom=False).Set(COLLISION_GROUP)


def _author_box(stage: Usd.Stage, path: Sdf.Path, box: _Box, min_half_m: float) -> None:
    """``box`` as a collider cube, each half size at least ``min_half_m`` (MuJoCo rejects a flat one)."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(2.0)
    cube.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*box.center))
    rotation = Gf.Matrix3d(*box.rotation.T.reshape(-1).tolist())
    cube.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(rotation.ExtractRotation().GetQuat())
    cube.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(
        Gf.Vec3d(*np.maximum(box.half, min_half_m))
    )
    _mark_collider(cube.GetPrim())


def _author_hull(
    stage: Usd.Stage, path: Sdf.Path, points: NDArray[np.float64], hull: ConvexHull
) -> None:
    used = np.unique(hull.simplices)
    remap = np.full(len(points), -1, dtype=np.int64)
    remap[used] = np.arange(len(used))
    faces = remap[hull.simplices]
    # qhull's facets face any way: turn each to face away from the hull's middle.
    middle = points[used].mean(0)
    a, b, c = (points[hull.simplices[:, k]] for k in range(3))
    flip = np.einsum("ij,ij->i", np.cross(b - a, c - a), a - middle) < 0
    faces[flip] = faces[flip][:, ::-1]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points[used].tolist()])
    mesh.CreateFaceVertexCountsAttr([3] * len(faces))
    mesh.CreateFaceVertexIndicesAttr(faces.reshape(-1).astype(int).tolist())
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    prim = mesh.GetPrim()
    _mark_collider(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)


def is_collider(prim: Usd.Prim) -> bool:
    enabled = prim.GetAttribute("physics:collisionEnabled")
    return (
        prim.IsA(UsdGeom.Gprim)
        and prim.HasAPI(UsdPhysics.CollisionAPI)
        and not (enabled and enabled.Get() is False)
    )


def simplify_colliders(
    stage: Usd.Stage,
    holder: Sdf.Path,
    policy: ColliderPolicy,
    low: NDArray[np.float64],
    high: NDArray[np.float64],
) -> dict[str, int]:
    """Replace every collider of ``stage`` by the shapes ``policy`` says, authored under ``holder`` (world-placed: ``holder``'s frame must be the world's); ground is kept within the square ``low``..``high`` (x, y). Returns counts of what was made."""
    xforms = UsdGeom.XformCache()
    counts = {
        "colliders_in": 0,
        "skipped": 0,
        "boxes": 0,
        "hulls": 0,
        "ground_boxes": 0,
        "step_cells": 0,
        "step_pieces": 0,
    }
    boxes: list[_Box] = []
    hulls: list[tuple[NDArray[np.float64], ConvexHull]] = []
    ground: list[NDArray[np.float64]] = []
    replaced: list[Sdf.Path] = []
    for prim in stage.Traverse():
        if not is_collider(prim):
            continue
        points = _world_points(prim, xforms)
        if points is None:
            # a sphere, cylinder or capsule is simple already
            continue
        counts["colliders_in"] += 1
        replaced.append(prim.GetPath())
        kind = policy.kind(str(prim.GetPath()))
        if kind == "skip" or np.ptp(points, 0).max() < policy.tiny_m:
            counts["skipped"] += 1
            continue
        if kind == "support" and prim.IsA(UsdGeom.Mesh):
            ground.append(points[_triangles(prim)])
            continue
        if prim.IsA(UsdGeom.Cube):
            world = np.asarray(xforms.GetLocalToWorldTransform(prim), dtype=np.float64)
            boxes.append(_oriented_box(points, world[:3, :3].T))
            continue
        if kind == "box":
            boxes.append(_oriented_box(points))
            continue
        hull = _hull(points)
        box = _oriented_box(points)
        if hull is None or (2 * box.half).min() < policy.hull_min_extent_m:
            boxes.append(box)
            continue
        if kind == "auto" and hull.volume >= policy.box_fill * np.prod(2 * box.half):
            boxes.append(box)
            continue
        hulls.append((points, hull))
    with Sdf.ChangeBlock():
        for path in replaced:
            stage.RemovePrim(path)
    if not stage.GetPrimAtPath(holder):
        UsdGeom.Scope.Define(stage, holder)
    merged = _merge_boxes(boxes, policy.merge_tolerance_m, policy.merge_tolerance_rad)
    for n, box in enumerate(merged):
        _author_box(stage, holder.AppendChild(f"box{n:05d}"), box, policy.hull_min_extent_m / 2)
    counts["boxes"] = len(merged)
    for n, (points, hull) in enumerate(hulls):
        _author_hull(stage, holder.AppendChild(f"hull{n:05d}"), points, hull)
    counts["hulls"] = len(hulls)
    if ground:
        step = policy.support_sample_m
        triangles = np.concatenate(ground)
        shape = tuple(np.ceil((high - low) / step).astype(int))
        heights = _rasterize(triangles, low, step, (int(shape[0]), int(shape[1])))
        cell = round(policy.support_cell_min_m / step) * step
        steps = _step_cells(
            triangles,
            low,
            cell,
            (int(int(shape[0]) * step // cell), int(int(shape[1]) * step // cell)),
            policy.support_step_min_m,
            policy.support_max_slope_deg,
        )
        steps = _confirmed_steps(steps, triangles, low, cell, policy)
        support, stepped = _support_boxes(heights, low, policy, steps)
        for n, box in enumerate(support):
            _author_box(
                stage, holder.AppendChild(f"ground{n:05d}"), box, policy.hull_min_extent_m / 2
            )
        counts["ground_boxes"] = len(support)
        # a stepped cell's pieces come from the triangles over it, found by their footprints
        tri_low, tri_high = triangles[:, :, :2].min(1), triangles[:, :, :2].max(1)
        pieces = 0
        for corner in stepped:
            near = (
                (tri_high[:, 0] >= corner[0])
                & (tri_low[:, 0] <= corner[0] + cell)
                & (tri_high[:, 1] >= corner[1])
                & (tri_low[:, 1] <= corner[1] + cell)
            )
            for points in _stepped_pieces(corner, cell, triangles[near], policy):
                # each piece is a prism under a plane over a rectangle: a tilted box
                _author_box(
                    stage,
                    holder.AppendChild(f"step{pieces:05d}"),
                    _prism_box(points),
                    policy.hull_min_extent_m / 2,
                )
                pieces += 1
        counts["step_cells"] = len(stepped)
        counts["step_pieces"] = pieces
    logger.info("colliders simplified", **counts)
    return counts
