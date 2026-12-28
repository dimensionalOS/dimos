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

"""A scene's colliders replaced by simple shapes, as PimSim's scene cooking (dimos experimental/scene_cooking) makes them: a policy of path globs says what each collider becomes. Ground a robot walks on becomes boxes whose tops follow the authored surface (a quadtree of tilted boxes, split until each box's top is within a tolerance of the surface, so curbs and slopes keep their shape); a box-like collider becomes one box (stacked and side-by-side boxes of one shape merged); anything else becomes its one convex hull, which is what MuJoCo collides a mesh as anyway. The shapes are hidden collision prims (MuJoCo group 3); the scene's visual meshes are not touched."""

from __future__ import annotations

from dataclasses import dataclass
import fnmatch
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


def _support_boxes(
    heights: NDArray[np.float32], low: NDArray[np.float64], policy: ColliderPolicy
) -> list[_Box]:
    """Tilted boxes whose tops follow the sampled surface, as few as fit: the grid is cut into cells of the smallest box, and each box is the largest rectangle of cells, grown from a corner along x then y, whose samples one plane fits within the tolerance."""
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

    def sums(i: int, j: int, h: int, w: int) -> NDArray[np.float64]:
        return prefix[:, i + h, j + w] - prefix[:, i, j + w] - prefix[:, i + h, j] + prefix[:, i, j]

    def plane(i: int, j: int, h: int, w: int) -> tuple[NDArray[np.float64], float] | None:
        n, sx, sy, sz, sxx, syy, sxy, sxz, syz, szz = sums(i, j, h, w)
        if n < 3:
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
        return bool(usable[i : i + h, j : j + w].all() and not taken[i : i + h, j : j + w].any())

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
    for i in range(nx):
        for j in range(ny):
            if not usable[i, j] or taken[i, j]:
                continue
            abc = fits(i, j, 1, 1)
            h = w = 1
            if abc is None:
                # a smallest cell no plane fits (a curb's face): its best plane across it, a ramp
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
    return boxes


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
    counts = {"colliders_in": 0, "skipped": 0, "boxes": 0, "hulls": 0, "ground_boxes": 0}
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
        support = _support_boxes(heights, low, policy)
        for n, box in enumerate(support):
            _author_box(
                stage, holder.AppendChild(f"ground{n:05d}"), box, policy.hull_min_extent_m / 2
            )
        counts["ground_boxes"] = len(support)
    logger.info("colliders simplified", **counts)
    return counts
