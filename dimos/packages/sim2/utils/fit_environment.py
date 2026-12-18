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

"""A sim2 environment from a mapped walk (a .db with its corrected path, lio_odometry, and map, lio_lidar) as primitives, coarse to fine: the ground as one sloped slab per straight stretch, then the N biggest things on it (wall runs and cars as boxes, poles and trees as cylinders), one environment per N in --levels."""

import argparse
import itertools
import json
import math
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.packages.sim2.utils.map_environment import SPAWN, load, to_world

BOX = """        def Cube "{name}" (
            apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]
        )
        {{
            double size = 1
            color3f[] primvars:displayColor = [({r:.2f}, {g:.2f}, {b:.2f})]
            double3 xformOp:translate = ({x:.3f}, {y:.3f}, {z:.3f})
            quatf xformOp:orient = ({qw:.6f}, {qx:.6f}, {qy:.6f}, {qz:.6f})
            float3 xformOp:scale = ({sx:.3f}, {sy:.3f}, {sz:.3f})
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
        }}
"""

CYLINDER = """        def Cylinder "{name}" (
            apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]
        )
        {{
            uniform token axis = "Z"
            double radius = {radius:.3f}
            double height = {height:.3f}
            color3f[] primvars:displayColor = [(0.35, 0.55, 0.35)]
            double3 xformOp:translate = ({x:.3f}, {y:.3f}, {z:.3f})
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
"""


def simplify(xy: np.ndarray, tolerance: float) -> list[int]:
    """Douglas-Peucker: the indices of the path's corners, where it bends more than `tolerance`."""
    keep = {0, len(xy) - 1}
    stack = [(0, len(xy) - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        direction = xy[b] - xy[a]
        length = np.linalg.norm(direction)
        offsets = xy[a + 1 : b] - xy[a]
        if length < 1e-9:
            distance = np.linalg.norm(offsets, axis=1)
        else:
            distance = np.abs(direction[0] * offsets[:, 1] - direction[1] * offsets[:, 0]) / length
        far = int(np.argmax(distance))
        if distance[far] > tolerance:
            keep.add(a + 1 + far)
            stack += [(a, a + 1 + far), (a + 1 + far, b)]
    return sorted(keep)


def ground_slabs(path: np.ndarray, ground: np.ndarray, args) -> list[dict]:
    """One slab per straight stretch of the walk, its top the plane fit (least squares, outliers dropped) through the ground points beside that stretch."""
    corners = simplify(path[:, :2], args.straightness)
    slabs = []
    for a, b in itertools.pairwise(corners):
        start, end = path[a, :2], path[b, :2]
        length = float(np.linalg.norm(end - start))
        if length < 1.0:
            continue
        along = (end - start) / length
        across = np.array([-along[1], along[0]])
        relative = ground[:, :2] - start
        s, t = relative @ along, relative @ across
        beside = (s > -args.margin) & (s < length + args.margin) & (np.abs(t) < args.margin)
        if beside.sum() < 50:
            continue
        s, t, z = s[beside], t[beside], ground[beside, 2]
        fit = np.ones(len(z), dtype=bool)
        for _ in range(3):
            design = np.stack([np.ones(fit.sum()), s[fit], t[fit]], axis=1)
            coefficients = np.linalg.lstsq(design, z[fit], rcond=None)[0]
            residual = np.abs(coefficients[0] + coefficients[1] * s + coefficients[2] * t - z)
            fit = residual < args.ground_tolerance
        height, slope, tilt = coefficients
        # the slab's frame: along the stretch up its slope, across it up its tilt, and the plane's normal
        u = np.array([along[0], along[1], slope])
        v = np.array([across[0], across[1], tilt])
        u /= np.linalg.norm(u)
        v -= u * (u @ v)
        v /= np.linalg.norm(v)
        n = np.cross(u, v)
        # it reaches past each end of its stretch into the next, so corners and crossings have ground
        middle_s = length / 2
        top = np.array([*(start + along * middle_s), height + slope * middle_s])
        slabs.append(
            {
                "center": top - n * args.slab / 2,
                "rotation": np.stack([u, v, n], axis=1),
                "size": (length + 2 * args.margin, 2 * args.margin, args.slab),
                "plane": (start, along, across, height, slope, tilt, length),
            }
        )
    return slabs


def ground_height(slabs: list[dict], xy: np.ndarray) -> np.ndarray:
    """The ground under each point: the plane of the nearest stretch."""
    best = np.full(len(xy), np.inf)
    height = np.zeros(len(xy))
    for slab in slabs:
        start, along, across, h, slope, tilt, length = slab["plane"]
        relative = xy - start
        s, t = relative @ along, relative @ across
        outside = np.maximum(np.maximum(-s, s - length), 0.0)
        distance = np.hypot(outside, t)
        closer = distance < best
        best[closer] = distance[closer]
        height[closer] = (h + slope * s + tilt * t)[closer]
    return height


def split(cells: np.ndarray, fill: float, out: list[np.ndarray]) -> None:
    """Split a connected piece of the plan until each part fills enough of its bounding rectangle (along its own main axis) to be a box."""
    if len(cells) <= 4:
        out.append(cells)
        return
    centered = cells - cells.mean(axis=0)
    axes = np.linalg.svd(centered, full_matrices=False)[2]
    projected = centered @ axes.T
    extent = projected.max(axis=0) - projected.min(axis=0) + 1
    if len(cells) / (extent[0] * extent[1]) >= fill:
        out.append(cells)
        return
    # cut across the main axis at its emptiest point, else its middle
    along = projected[:, 0]
    bins = np.arange(math.floor(along.min()), math.ceil(along.max()) + 2)
    counts = np.histogram(along, bins)[0]
    inner = counts[1:-1]
    cut = bins[1 + int(np.argmin(inner)) + 1] if len(inner) else np.median(along)
    left = along < cut
    if left.all() or not left.any():
        left = along < np.median(along)
    if left.all() or not left.any():
        out.append(cells)
        return
    split(cells[left], fill, out)
    split(cells[~left], fill, out)


def wall_runs(
    cells: np.ndarray, args, rng: np.random.Generator
) -> tuple[list[np.ndarray], np.ndarray]:
    """Building fronts and fences: sequential RANSAC for straight lines through the plan's cells (two cells a few metres apart), each line's longest run with no gap over `--wall-gap` and filled along at least `--wall-fill` of its length, best first, until the best is under `--wall-length`; returns the runs and the cells left."""
    tolerance, gap = args.wall_tolerance / args.cell, args.wall_gap / args.cell
    shortest, reach = args.wall_length / args.cell, 30.0 / args.cell
    remaining = cells.astype(float)
    runs = []
    while len(remaining) > shortest:
        tree = cKDTree(remaining)
        best: np.ndarray | None = None
        for _ in range(args.ransac_tries):
            a = remaining[rng.integers(len(remaining))]
            local = np.asarray(tree.query_ball_point(a, reach))
            pair = remaining[local[rng.integers(len(local))]]
            direction = pair - a
            length = np.linalg.norm(direction)
            if length < 10:
                continue
            u = direction / length
            offsets = remaining[local] - a
            on = np.abs(offsets @ np.array([-u[1], u[0]])) <= tolerance
            along = np.sort(offsets[on] @ u)
            order = np.argsort(offsets[on] @ u)
            breaks = np.flatnonzero(np.diff(along) > gap) + 1
            for chunk, members in zip(
                np.split(along, breaks), np.split(local[on][order], breaks), strict=True
            ):
                span = chunk[-1] - chunk[0] + 1
                filled = len(np.unique(np.floor(chunk))) / span
                if (
                    span >= shortest
                    and filled >= args.wall_fill
                    and (best is None or len(members) > len(best))
                ):
                    best = members
        if best is None:
            break
        runs.append(remaining[best].astype(np.int64))
        remaining = np.delete(remaining, best, axis=0)
    return runs, remaining.astype(np.int64)


def obstacles(points: np.ndarray, slabs: list[dict], args) -> tuple[list[dict], int]:
    """What stands on the ground (its plan as cells), split into box-like pieces, each a box, or a cylinder when small and round; biggest first."""
    above = points[:, 2] - ground_height(slabs, points[:, :2])
    standing = points[(above > args.ground_band) & (above < args.tallest)]
    cell = args.cell
    keys = np.floor(standing[:, :2] / cell).astype(np.int64)
    corner = keys.min(axis=0)
    keys -= corner
    unique, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    tops = np.full(len(unique), -np.inf)
    np.maximum.at(tops, inverse.ravel(), standing[:, 2])
    solid = counts >= args.min_hits
    unique, tops = unique[solid], tops[solid]
    plan = np.zeros(unique.max(axis=0) + 1, dtype=bool)
    plan[unique[:, 0], unique[:, 1]] = True
    top = np.full(plan.shape, -np.inf)
    top[unique[:, 0], unique[:, 1]] = tops
    pieces, rest = wall_runs(unique, args, np.random.default_rng(0))
    print(f"walls: {len(pieces)} runs, {sum(len(p) for p in pieces):,} of {len(unique):,} cells")
    plan[:] = False
    plan[rest[:, 0], rest[:, 1]] = True
    labels, _ = ndimage.label(plan, structure=np.ones((3, 3)))
    for label, found in enumerate(ndimage.find_objects(labels), start=1):
        i, j = np.nonzero(labels[found] == label)
        split(np.stack([i + found[0].start, j + found[1].start], axis=1), args.fill, pieces)
    shapes = []
    for piece in pieces:
        centered = piece - piece.mean(axis=0)
        axes = np.linalg.svd(centered, full_matrices=False)[2] if len(piece) > 1 else np.eye(2)
        projected = centered @ axes.T
        low, high = projected.min(axis=0), projected.max(axis=0)
        middle = piece.mean(axis=0) + ((low + high) / 2) @ axes
        xy = (middle + corner + 0.5) * cell
        length, width = (high - low + 1) * cell
        bottom = float(ground_height(slabs, xy[None])[0])
        summit = float(np.percentile(top[piece[:, 0], piece[:, 1]], 90))
        height = max(summit - bottom, cell)
        round_ = (
            length < args.round_size and width < args.round_size and length / max(width, 1e-6) < 1.6
        )
        shapes.append(
            {
                "kind": "cylinder" if round_ else "box",
                "xy": xy,
                "yaw": math.atan2(axes[0, 1], axes[0, 0]),
                "size": (length, max(width, cell)),
                "bottom": bottom,
                "height": height,
                "cells": len(piece),
            }
        )
    shapes.sort(key=lambda shape: -shape["cells"])
    return shapes, len(unique)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("db", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--levels", type=int, nargs="+", default=[0, 10, 100, 1000])
    parser.add_argument("--odometry", default="lio_odometry")
    parser.add_argument("--lidar", default="lio_lidar")
    parser.add_argument("--name", default="dimpi5_loop")
    parser.add_argument("--margin", type=float, default=10.0)
    parser.add_argument("--corridor", type=float, default=0.7)
    parser.add_argument("--sensor-height", type=float, default=1.0)
    # how far the walk may stray from a straight line and still be one stretch of ground
    parser.add_argument("--straightness", type=float, default=4.0)
    parser.add_argument("--ground-tolerance", type=float, default=0.15)
    parser.add_argument("--ground-band", type=float, default=0.3)
    parser.add_argument("--slab", type=float, default=0.5)
    parser.add_argument("--tallest", type=float, default=3.0)
    parser.add_argument("--cell", type=float, default=0.2)
    parser.add_argument("--min-hits", type=int, default=3)
    parser.add_argument("--fill", type=float, default=0.5)
    parser.add_argument("--wall-tolerance", type=float, default=0.3)
    parser.add_argument("--wall-gap", type=float, default=1.0)
    parser.add_argument("--wall-length", type=float, default=2.0)
    parser.add_argument("--wall-fill", type=float, default=0.5)
    parser.add_argument("--ransac-tries", type=int, default=200)
    parser.add_argument("--round-size", type=float, default=1.0)
    parser.add_argument("--pedestrians", type=int, default=4)
    parser.add_argument("--route-length", type=float, default=10.0)
    args = parser.parse_args()

    poses, clouds, frames = load(args.db, args.odometry, args.lidar)
    body_frame = not all(frame.endswith("odom") or frame == "world" for frame in frames)
    world = to_world(poses, clouds, body_frame)
    # the walk's start is the environment's origin
    shift = poses[0, 1:4].copy()
    world -= shift
    path = poses[:, 1:4] - shift
    walked = np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    )
    dense = path[np.unique(np.searchsorted(walked, np.arange(0.0, walked[-1], 0.2)))]
    tree = cKDTree(dense[:, :2])
    distance, nearest = tree.query(world[:, :2])
    world, distance, nearest = (
        world[distance < args.margin],
        distance[distance < args.margin],
        nearest[distance < args.margin],
    )
    reference = dense[nearest, 2] - args.sensor_height
    # the walker carrying the sensor: whatever stood above the ground right on the path
    carrier = (distance < args.corridor) & (world[:, 2] > reference + args.ground_band)
    world, reference = world[~carrier], reference[~carrier]
    ground = world[np.abs(world[:, 2] - reference) < args.ground_band]
    print(f"{len(world):,} points, {len(ground):,} of them ground; path {walked[-1]:.0f} m")

    slabs = ground_slabs(path, ground, args)
    shapes, plan_cells = obstacles(world, slabs, args)
    print(
        f"ground: {len(slabs)} slabs; standing on it: {len(shapes):,} pieces over {plan_cells:,} cells of {args.cell} m"
    )

    # spawn points and pedestrian routes on the walk
    spawns, routes = [], {}

    def spawn_at(name: str, index: int, size: float, height: float) -> tuple[float, float]:
        x, y = path[index, :2]
        z = float(ground_height(slabs, np.array([[x, y]]))[0])
        spawns.append(
            SPAWN.format(name=name, x=x, y=y, z=z + 0.02, vz=height / 2, vx=size, vh=height)
        )
        return x, y

    total = walked[-1]
    spawn_at("robot", int(np.searchsorted(walked, min(2.0, total))), 1.0, 2.0)
    for p in range(args.pedestrians):
        start = max(total * (p + 1) / (args.pedestrians + 1) - args.route_length / 2, 0.0)
        a = int(np.searchsorted(walked, start))
        b = int(np.searchsorted(walked, min(start + args.route_length, total)))
        sx, sy = spawn_at(f"walker_{p}", a, 0.8, 1.9)
        picks = np.searchsorted(walked, np.arange(walked[a], walked[b], 1.5))
        routes[f"walker_{p}"] = [
            (round(float(path[k, 0] - sx), 2), round(float(path[k, 1] - sy), 2)) for k in picks
        ]

    ground_usd = []
    for n, slab in enumerate(slabs):
        qx, qy, qz, qw = Rotation.from_matrix(slab["rotation"]).as_quat()
        x, y, z = slab["center"]
        sx, sy, sz = slab["size"]
        ground_usd.append(
            BOX.format(
                name=f"ground{n}",
                r=0.45,
                g=0.5,
                b=0.6,
                x=x,
                y=y,
                z=z,
                qw=qw,
                qx=qx,
                qy=qy,
                qz=qz,
                sx=sx,
                sy=sy,
                sz=sz,
            )
        )
    for level in args.levels:
        chosen = shapes[:level]
        covered = sum(shape["cells"] for shape in chosen)
        standing_usd = []
        for n, shape in enumerate(chosen):
            x, y = shape["xy"]
            z = shape["bottom"] + shape["height"] / 2
            if shape["kind"] == "cylinder":
                standing_usd.append(
                    CYLINDER.format(
                        name=f"s{n}",
                        radius=max(shape["size"]) / 2,
                        height=shape["height"],
                        x=x,
                        y=y,
                        z=z,
                    )
                )
            else:
                qx, qy, qz, qw = Rotation.from_euler("z", shape["yaw"]).as_quat()
                standing_usd.append(
                    BOX.format(
                        name=f"s{n}",
                        r=0.75,
                        g=0.7,
                        b=0.55,
                        x=x,
                        y=y,
                        z=z,
                        qw=qw,
                        qx=qx,
                        qy=qy,
                        qz=qz,
                        sx=shape["size"][0],
                        sy=shape["size"][1],
                        sz=shape["height"],
                    )
                )
        usda = f"""#usda 1.0
(
    defaultPrim = "{args.name}"
    doc = "A sim2 environment from a map of {args.db.name}: {len(slabs)} ground slabs and the {len(chosen)} biggest things standing on them ({covered / max(plan_cells, 1):.0%} of what stands there)"
    kilogramsPerUnit = 1
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "{args.name}" (
    kind = "component"
)
{{
    def Scope "ground"
    {{
{"".join(ground_usd)}    }}

    def Scope "Geometry"
    {{
{"".join(standing_usd)}    }}

    def Scope "spawns"
    {{
{"".join(spawns)}    }}
}}

def PhysicsScene "PhysicsScene"
{{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}}
"""
        out = args.out / f"shapes_{level}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "scene.usda").write_text(usda)
        (out / "routes.json").write_text(json.dumps(routes, indent=1))
        (out / "shapes.json").write_text(
            json.dumps(
                {
                    "slabs": [
                        {
                            "center": s["center"].tolist(),
                            "rotation": s["rotation"].tolist(),
                            "size": s["size"],
                        }
                        for s in slabs
                    ],
                    "shapes": [{**s, "xy": s["xy"].tolist()} for s in chosen],
                    "path": path[:, :2].round(2).tolist(),
                }
            )
        )
        print(
            f"{level} shapes: {covered / max(plan_cells, 1):.0%} of what stands on the ground, {out / 'scene.usda'}"
        )


if __name__ == "__main__":
    main()
