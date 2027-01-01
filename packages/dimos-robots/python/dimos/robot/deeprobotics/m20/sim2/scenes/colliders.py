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

"""A scene's colliders replaced by simple shapes, as PimSim's scene cooking (dimos experimental/scene_cooking) makes them: a policy of path globs says what each collider becomes. Ground a robot walks on becomes heightfield tiles sampled from the authored surface (sim2.heightfield: MuJoCo collides them exactly to their sample spacing, curbs, ramps and diagonal edges alike); a box-like collider becomes one box (stacked and side-by-side boxes of one shape merged); anything else becomes its one convex hull, which is what MuJoCo collides a mesh as anyway. The shapes are hidden collision prims (MuJoCo group 3); the scene's visual meshes are not touched."""

from __future__ import annotations

from dataclasses import dataclass
import fnmatch
import itertools
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError

from dimos.sim2.heightfield import author_heightfield
from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Float64's resolution: a triangle with less area is degenerate.
_EPS = float(np.finfo(np.float64).eps)
# The usual tolerance for a float64 result of a few operations (its square root): a grid point this close to a triangle's edge is on it.
_SQRT_EPS = _EPS**0.5
# A box's axes (x, y, z), each one a box can be merged along.
_XYZ = range(3)

ColliderKind = Literal["auto", "support", "box", "hull", "tree", "skip"]


@dataclass(frozen=True)
class ColliderPolicy:
    """What a scene's colliders become. ``rules`` are (path glob, kind), first match wins, else ``default``; ``auto`` makes a box of a collider its box fills, else its convex hull; ``tree`` makes two boxes (a trunk from the ground to the canopy, a canopy around the leaves)."""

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
    # The ground is a heightfield sampled this fine (m); finer follows curbs closer (a step becomes a slope this wide) at more memory (4 bytes a sample, twice: the scene and the physics).
    support_sample_m: float = 0.05
    # The ground's heightfield tiles (m on a side); only tiles with ground are kept, so smaller ones follow a narrow corridor tighter, at more geoms.
    support_tile_m: float = 16.0
    # How deep the ground's solid reaches under its lowest point (m); deeper keeps a fast robot from falling through.
    support_thickness_m: float = 0.3
    # Floors over one another closer than this (m) are one floor (the highest is kept); a floor farther over the lowest is an overhang (an awning, a roof over a walk), left to its own collider. Keep it under the robot's height.
    support_clearance_m: float = 0.5
    # The steepest ground (deg) a sample is taken off: a steeper face (a curb's, a wall's) is no floor, and the heightfield steps between its points instead; raise it for a robot that climbs steeper ramps.
    support_max_slope_deg: float = 45.0
    # A hull whose smallest side is under this (m) is a box instead, as MuJoCo rejects a flat hull; raise it if MuJoCo still rejects one.
    hull_min_extent_m: float = 0.005
    # A ``tree`` collider's trunk is this share of its full height, the canopy the rest; raise it for a scene whose trees are bare-trunked higher up.
    tree_trunk_height_fraction: float = 0.5
    # A ``tree`` collider's trunk is this share of its footprint's width, the canopy its full width; raise it for a scene with thicker trunks.
    tree_trunk_width_fraction: float = 0.2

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
        half = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        local = np.array(list(itertools.product((-half, half), repeat=3)))
    else:
        return None
    placed: NDArray[np.float64] = local @ world[:3, :3] + world[3, :3]
    return placed


def _triangles(prim: Usd.Prim, world: NDArray[np.float64]) -> NDArray[np.int64]:
    """``prim``'s faces as triangles wound counterclockwise seen from their outside in world (its ``orientation`` and a mirroring ``world`` transform undone)."""
    mesh = UsdGeom.Mesh(prim)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=np.int64)
    starts = np.r_[0, np.cumsum(counts)[:-1]] if len(counts) else np.zeros(0, dtype=np.int64)
    fans = [
        (indices[start], indices[start + corner], indices[start + corner + 1])
        for start, count in zip(starts, counts, strict=True)
        for corner in range(1, count - 1)
    ]
    triangles = np.asarray(fans, dtype=np.int64).reshape(-1, 3)
    left_handed = mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded
    if left_handed != (np.linalg.det(world[:3, :3]) < 0):
        triangles = triangles[:, ::-1]
    return triangles


def _oriented_box(points: NDArray[np.float64], axes: NDArray[np.float64] | None = None) -> _Box:
    """The box around ``points`` along ``axes`` (columns; their principal axes when None), its z axis the one nearest world up (so a flat slab's box lies flat) and its x axis the one nearest world x, so boxes of one turn get one rotation."""
    centered = points - points.mean(0)
    if axes is None:
        _, axes = np.linalg.eigh(np.cov(centered.T) if len(points) > 3 else np.eye(3))
    unit: NDArray[np.float64] = axes / np.linalg.norm(axes, axis=0)
    up = int(np.argmax(np.abs(unit[2])))
    rest = sorted(
        (column for column in range(unit.shape[1]) if column != up),
        key=lambda column: -abs(unit[0, column]),
    )
    axes = unit[:, [*rest, up]]
    for axis in (0, 2):
        if axes[axis, axis] < 0:
            axes[:, axis] = -axes[:, axis]
    if np.linalg.det(axes) < 0:
        axes[:, 1] = -axes[:, 1]
    local = centered @ axes
    low, high = local.min(0), local.max(0)
    return _Box(points.mean(0) + axes @ ((low + high) / 2), axes, (high - low) / 2)


def _tree_boxes(points: NDArray[np.float64], policy: ColliderPolicy) -> list[_Box]:
    """A tree's collider (its whole silhouette, trunk to canopy top) split into a thin trunk box and a full-width canopy box above it, by ``policy``'s trunk shares."""
    box = _oriented_box(points)
    up = box.rotation[:, 2]
    bottom = box.center - up * box.half[2]
    trunk_half_up = box.half[2] * policy.tree_trunk_height_fraction
    canopy_half_up = box.half[2] - trunk_half_up
    trunk = _Box(
        bottom + up * trunk_half_up,
        box.rotation,
        np.array([*(box.half[:2] * policy.tree_trunk_width_fraction), trunk_half_up]),
    )
    canopy = _Box(
        bottom + up * (2 * trunk_half_up + canopy_half_up),
        box.rotation,
        np.array([*box.half[:2], canopy_half_up]),
    )
    return [trunk, canopy]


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
        for axis in _XYZ:
            others = [other for other in _XYZ if other != axis]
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
                    group,
                    key=lambda member: float(
                        (member.rotation.T @ member.center)[axis] - member.half[axis]
                    ),
                )
                current = along[0]
                for box in along[1:]:
                    current_local = current.rotation.T @ current.center
                    box_local = box.rotation.T @ box.center
                    current_low = current_local[axis] - current.half[axis]
                    current_high = current_local[axis] + current.half[axis]
                    box_low = box_local[axis] - box.half[axis]
                    box_high = box_local[axis] + box.half[axis]
                    if box_low <= current_high + tolerance:
                        low, high = current_low, max(current_high, box_high)
                        local = current_local.copy()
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
    triangles: NDArray[np.float64],
    low: NDArray[np.float64],
    step: float,
    shape: tuple[int, int],
    ceiling: NDArray[np.float32] | None = None,
) -> NDArray[np.float32]:
    """The highest surface over each grid sample (NaN where none), from world triangles (n, 3, 3); with ``ceiling`` (shape), the highest no higher than it."""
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
        height = (w0 * tri[0, 2] + w1 * tri[1, 2] + w2 * tri[2, 2]).astype(np.float32)
        if ceiling is not None:
            inside &= ~(height > ceiling[lo[0] : hi[0], lo[1] : hi[1]])
        window = heights[lo[0] : hi[0], lo[1] : hi[1]]
        np.fmax(window, np.where(inside, height, np.nan), out=window)
    return heights


def _ground_tiles(
    triangles: NDArray[np.float64],
    low: NDArray[np.float64],
    high: NDArray[np.float64],
    policy: ColliderPolicy,
) -> list[tuple[tuple[float, float], NDArray[np.float32]]]:
    """The ground ``triangles`` (n, 3, 3) as heightfield tiles: each (its first point's x, y; its heights (x, y)), the highest walkable surface (no steeper than ``support_max_slope_deg``) at points every ``support_sample_m`` from ``low``, in squares of ``support_tile_m`` that share their edge points. A point no triangle covers takes its nearest covered point's height (under a building, in a hole of the scan), so the ground has no pits; a square with no ground is left out."""
    step = policy.support_sample_m
    per = max(1, round(policy.support_tile_m / step))
    span = per * step
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    # a floor faces up (a slab's underside is no floor) and is no steeper than walkable
    walkable = normals[:, 2] >= lengths * np.cos(np.radians(policy.support_max_slope_deg))
    triangles = triangles[walkable & (lengths > 0)]
    sunk = triangles.copy()
    sunk[:, :, 2] *= -1
    tri_low, tri_high = triangles[:, :, :2].min(1), triangles[:, :, :2].max(1)
    tiles = []
    for x0 in np.arange(low[0], high[0], span):
        for y0 in np.arange(low[1], high[1], span):
            corner = np.array([x0, y0])
            near = (
                (tri_high[:, 0] >= x0 - step)
                & (tri_low[:, 0] <= x0 + span + step)
                & (tri_high[:, 1] >= y0 - step)
                & (tri_low[:, 1] <= y0 + span + step)
            )
            if not near.any():
                continue
            # _rasterize samples cell centers: cells half a step back put them on the points
            origin, shape = corner - step / 2, (per + 1, per + 1)
            # the floor at each point: the highest within support_clearance_m of the lowest, so an awning or a roof over a walk is not taken for it
            lowest = -_rasterize(sunk[near], origin, step, shape)
            heights = _rasterize(
                triangles[near], origin, step, shape, ceiling=lowest + policy.support_clearance_m
            )
            known = np.isfinite(heights)
            if not known.any():
                continue
            if not known.all():
                nearest = ndimage.distance_transform_edt(
                    ~known, return_distances=False, return_indices=True
                )
                heights = heights[tuple(nearest)]
            tiles.append(((float(x0), float(y0)), heights))
    return tiles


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
    first, second, third = np.moveaxis(points[hull.simplices], 1, 0)
    flip = np.einsum("ij,ij->i", np.cross(second - first, third - first), first - middle) < 0
    faces[flip] = faces[flip][:, ::-1]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*point) for point in points[used].tolist()])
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
        "ground_tiles": 0,
        "trees": 0,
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
            world = np.asarray(xforms.GetLocalToWorldTransform(prim), dtype=np.float64)
            ground.append(points[_triangles(prim, world)])
            continue
        if prim.IsA(UsdGeom.Cube):
            world = np.asarray(xforms.GetLocalToWorldTransform(prim), dtype=np.float64)
            boxes.append(_oriented_box(points, world[:3, :3].T))
            continue
        if kind == "box":
            boxes.append(_oriented_box(points))
            continue
        if kind == "tree":
            boxes.extend(_tree_boxes(points, policy))
            counts["trees"] += 1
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
    for box_index, box in enumerate(merged):
        _author_box(
            stage, holder.AppendChild(f"box{box_index:05d}"), box, policy.hull_min_extent_m / 2
        )
    counts["boxes"] = len(merged)
    for hull_index, (points, hull) in enumerate(hulls):
        _author_hull(stage, holder.AppendChild(f"hull{hull_index:05d}"), points, hull)
    counts["hulls"] = len(hulls)
    if ground:
        tiles = _ground_tiles(np.concatenate(ground), low, high, policy)
        for tile_index, (origin, heights) in enumerate(tiles):
            author_heightfield(
                stage,
                holder.AppendChild(f"ground{tile_index:05d}"),
                origin,
                policy.support_sample_m,
                heights,
                policy.support_thickness_m,
            )
        counts["ground_tiles"] = len(tiles)
    logger.info("colliders simplified", **counts)
    return counts
