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

"""A sim2 environment of modelled objects placed where a mapped walk saw them: the ground as sidewalk, road and grass pieces laid along each straight stretch (whichever most of the ground under a piece was labelled), each wall as a row of panels of its kind (concrete, brick, storefront, fence, hedge), and each labelled thing (vehicles, dumpsters, benches, bins, bollards, ...) as its model, turned to the thing's long axis and scaled to its size; models are asset_usd.py layers referenced from the scene."""

import argparse
import json
import math
from pathlib import Path
import shutil

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.packages.sim2.utils.fit_environment import (
    ground_height,
    ground_slabs,
    merge_overlaps,
    split,
    wall_runs,
)
from dimos.packages.sim2.utils.map_environment import SPAWN, load, to_world
from dimos.robot.assets.model import UsdModel

# what each label is placed as; walls and ground are handled apart
OBJECTS = {
    "car": "car",
    "van": "van",
    "truck": "truck",
    "bus": "bus",
    "motorcycle": "motorcycle",
    "bicycle": "bicycle",
    "tree": "tree",
    "street light": "street_light",
    "traffic sign": "traffic_sign",
    "stop sign": "stop_sign",
    "fire hydrant": "fire_hydrant",
    "trash can": "trash_can",
    "dumpster": "dumpster",
    "bench": "bench",
    "parking meter": "parking_meter",
    "bollard": "bollard",
    "mailbox": "mailbox",
    "door": "door",
    "garage door": "garage_door",
}
WALLS = {
    "concrete wall": "concrete_wall",
    "brick wall": "brick_wall",
    "storefront window": "storefront",
    "fence": "fence",
    "hedge": "hedge",
}
GROUND = {"sidewalk": "sidewalk", "road": "road", "grass": "grass"}
# vehicles take the camera's color on their paint; the rest keep their model's colors
PAINTED = {"car", "van", "truck", "bus"}
TRANSIENT = {"person"}

REFERENCE = """        def Xform "{name}" (
            prepend references = @assets/{asset}.usda@
        )
        {{
            double3 xformOp:translate = ({x:.3f}, {y:.3f}, {z:.3f})
            quatf xformOp:orient = ({qw:.6f}, {qx:.6f}, {qy:.6f}, {qz:.6f})
            float3 xformOp:scale = ({sx:.3f}, {sy:.3f}, {sz:.3f})
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
{override}        }}
"""


def ground_tilt(slabs: list[dict], xy: np.ndarray) -> np.ndarray:
    """The turn that lays a flat piece on the ground plane of the stretch nearest xy (its up onto the plane's normal)."""
    best, normal = np.inf, np.array([0.0, 0.0, 1.0])
    for slab in slabs:
        start, along, across, _, _, _, length = slab["plane"]
        s, t = (xy - start) @ along, (xy - start) @ across
        distance = math.hypot(max(-s, s - length, 0.0), t)
        if distance < best:
            best, normal = distance, slab["rotation"][:, 2]
    up = np.array([0.0, 0.0, 1.0])
    axis = np.cross(up, normal)
    if np.linalg.norm(axis) < 1e-9:
        return np.eye(3)
    return Rotation.from_rotvec(
        axis / np.linalg.norm(axis) * math.acos(np.clip(up @ normal, -1, 1))
    ).as_matrix()


def asset_sizes(assets: Path) -> dict[str, dict]:
    """Each asset's size and its visuals' colors, from its layer's doc line and meshes."""
    out = {}
    for layer in assets.glob("*.usda"):
        text = layer.read_text()
        size = [
            float(v)
            for v in text.split('doc = "', 1)[1].split(":", 1)[1].split("m,", 1)[0].split("x")
        ]
        colors = []
        for chunk in text.split('def Scope "collision"')[0].split("primvars:displayColor = [(")[1:]:
            colors.append(tuple(float(c) for c in chunk.split(")", 1)[0].split(",")))
        out[layer.stem] = {"size": size, "colors": colors}
    return out


def place(
    name: str,
    asset: str,
    sizes: dict,
    xy,
    z: float,
    yaw: float,
    length: float,
    width: float,
    height: float,
    rotation=None,
    paint=None,
    exact: bool = False,
) -> str:
    """The asset turned so its long horizontal axis runs along yaw, and scaled to length x width x height (each within a factor of the model's own, so a thing seen in part keeps its shape)."""
    sx, sy, sz = sizes[asset]["size"]
    long_on_y = sy > sx
    along, across = (sy, sx) if long_on_y else (sx, sy)
    # a surface piece fills its spot exactly; a thing keeps within a factor of its model's shape
    limit = (0.01, 100.0) if exact else (0.6, 1.8)
    scale_along = float(np.clip(length / along, *limit))
    scale_across = float(np.clip(width / across, *limit))
    scale_up = float(np.clip(height / sz, *limit))
    scale = (
        (scale_across, scale_along, scale_up)
        if long_on_y
        else (scale_along, scale_across, scale_up)
    )
    turn = Rotation.from_euler("z", yaw - (math.pi / 2 if long_on_y else 0.0))
    if rotation is not None:
        turn = Rotation.from_matrix(rotation) * turn
    qx, qy, qz, qw = turn.as_quat()
    override = ""
    if paint is not None and sizes[asset]["colors"]:
        # the model's most saturated color is its paint
        colors = np.array(sizes[asset]["colors"])
        k = int(np.argmax(colors.max(axis=1) - colors.min(axis=1)))
        override = (
            f'            over "visuals"\n            {{\n                over "v{k}"\n                {{\n'
            f"                    color3f[] primvars:displayColor = [({paint[0]:.3f}, {paint[1]:.3f}, {paint[2]:.3f})]\n"
            "                }\n            }\n"
        )
    return REFERENCE.format(
        name=name,
        asset=asset,
        x=xy[0],
        y=xy[1],
        z=z,
        qw=qw,
        qx=qx,
        qy=qy,
        qz=qz,
        sx=scale[0],
        sy=scale[1],
        sz=scale[2],
        override=override,
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "db", type=Path, help="the walk's corrected path (lio_odometry) and map (lio_lidar)"
    )
    parser.add_argument("labels", type=Path, help="label_points.py's output for the map's points")
    parser.add_argument("assets", type=Path, help="asset_usd.py layers, one per model")
    parser.add_argument("out", type=Path)
    parser.add_argument("--name", default="dimpi5_loop")
    parser.add_argument("--margin", type=float, default=10.0)
    parser.add_argument("--corridor", type=float, default=0.7)
    parser.add_argument("--sensor-height", type=float, default=1.0)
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
    parser.add_argument("--merge-turn", type=float, default=6.0)
    parser.add_argument("--merge-gap", type=float, default=0.3)
    parser.add_argument("--merge-offset", type=float, default=0.5)
    parser.add_argument(
        "--tile", type=float, default=4.0, help="ground pieces this many metres a side"
    )
    parser.add_argument("--panel", type=float, default=2.0, help="wall panels about this long")
    parser.add_argument("--pedestrians", type=int, default=4)
    parser.add_argument("--route-length", type=float, default=10.0)
    args = parser.parse_args()

    poses, clouds, frames = load(args.db, "lio_odometry", "lio_lidar")
    body_frame = not all(frame.endswith("odom") or frame == "world" for frame in frames)
    world = to_world(poses, clouds, body_frame)
    labelled = np.load(args.labels)
    labels, classes = labelled["labels"].astype(int), [str(c) for c in labelled["classes"]]
    colors = (
        labelled["colors"].astype(float)
        if "colors" in labelled
        else np.full((len(world), 3), np.nan)
    )
    shift = poses[0, 1:4].copy()
    world -= shift
    path = poses[:, 1:4] - shift
    walked = np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    )
    dense = path[np.unique(np.searchsorted(walked, np.arange(0.0, walked[-1], 0.2)))]
    distance, nearest = cKDTree(dense[:, :2]).query(world[:, :2])
    keep = distance < args.margin
    world, labels, colors, distance, nearest = (
        world[keep],
        labels[keep],
        colors[keep],
        distance[keep],
        nearest[keep],
    )
    reference = dense[nearest, 2] - args.sensor_height
    carrier = (distance < args.corridor) & (world[:, 2] > reference + args.ground_band)
    people = np.isin(np.array([classes[c] if c >= 0 else "" for c in labels]), list(TRANSIENT))
    drop = carrier | people
    world, labels, colors, reference = world[~drop], labels[~drop], colors[~drop], reference[~drop]
    on_ground = np.abs(world[:, 2] - reference) < args.ground_band
    names = np.array([classes[c] if c >= 0 else "" for c in labels])
    slabs = ground_slabs(path, world[on_ground], args)
    sizes = asset_sizes(args.assets)
    print(
        f"{len(world):,} points; {len(slabs)} ground stretches; models: {', '.join(sorted(sizes))}"
    )

    # ground: pieces along each stretch, each the kind most of the labelled ground under it is
    ground_xy, ground_names = world[on_ground, :2], names[on_ground]
    known = np.isin(ground_names, list(GROUND))
    tree = cKDTree(ground_xy[known])
    ground_usd, counts = [], {}
    # one grid over the whole walk, so stretches that overlap do not lay ground twice; each piece at the ground under its centre
    walk = cKDTree(dense[:, :2])
    low, high = world[:, :2].min(axis=0), world[:, :2].max(axis=0)
    for i, x in enumerate(np.arange(low[0] + args.tile / 2, high[0], args.tile)):
        for j, y in enumerate(np.arange(low[1] + args.tile / 2, high[1], args.tile)):
            xy = np.array([x, y])
            if walk.query(xy)[0] > args.margin:
                continue
            near = tree.query_ball_point(xy, args.tile * 0.75)
            if near:
                found = list(ground_names[known][near])
                kind = GROUND[max(set(found), key=found.count)]
            else:
                kind = "sidewalk"
            z = float(ground_height(slabs, xy[None])[0])
            counts[kind] = counts.get(kind, 0) + 1
            ground_usd.append(
                place(
                    f"g{i}_{j}",
                    kind,
                    sizes,
                    xy,
                    z - sizes[kind]["size"][2],
                    0.0,
                    args.tile,
                    args.tile,
                    sizes[kind]["size"][2],
                    rotation=ground_tilt(slabs, xy),
                    exact=True,
                )
            )
    print("ground pieces: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))

    # what stands on the ground, by label
    rise = world[:, 2] - ground_height(slabs, world[:, :2])
    up = (rise > args.ground_band) & (rise < args.tallest + 2.0)
    standing, standing_names, standing_colors, standing_rise = (
        world[up],
        names[up],
        colors[up],
        rise[up],
    )
    things_usd, counts = [], {}
    taken = np.zeros(len(standing), dtype=bool)
    vehicle_names = [n for n in OBJECTS if n in PAINTED]
    for label, asset in OBJECTS.items():
        if asset not in sizes or (label in PAINTED and label != "car"):
            continue
        # every vehicle label together; each vehicle's model is chosen by its measured size
        mine = np.isin(standing_names, vehicle_names) if label == "car" else standing_names == label
        if mine.sum() < 20:
            continue
        cells = np.floor(standing[mine, :2] / args.cell).astype(np.int64)
        corner = cells.min(axis=0)
        cells -= corner
        plan = np.zeros(cells.max(axis=0) + 1, dtype=bool)
        plan[cells[:, 0], cells[:, 1]] = True
        groups, _ = ndimage.label(plan, structure=ndimage.generate_binary_structure(2, 1))
        member = groups[cells[:, 0], cells[:, 1]]
        index = np.flatnonzero(mine)
        for g in range(1, member.max() + 1):
            points = index[member == g]
            if len(points) < 20:
                continue
            taken[points] = True
            xy = standing[points, :2]
            centred = xy - xy.mean(axis=0)
            axes = np.linalg.svd(centred, full_matrices=False)[2]
            projected = centred @ axes.T
            low, high = projected.min(axis=0), projected.max(axis=0)
            length, width = high - low
            middle = xy.mean(axis=0) + ((low + high) / 2) @ axes
            height = float(np.percentile(standing_rise[points], 85))
            yaw = math.atan2(axes[0, 1], axes[0, 0])
            seen = standing_colors[points]
            paint = (
                np.nanmedian(seen, axis=0)
                if label in PAINTED and np.isfinite(seen).all(axis=1).sum() > 10
                else None
            )
            count = 1
            if label == "car":
                # a row of parked vehicles touching in the plan: one per car length along it, unless one is as big as a bus or truck
                if length > 8.0 and height > 2.6:
                    asset = "bus"
                elif length > 5.5 and height > 2.3:
                    asset = "truck"
                elif height > 2.0:
                    asset = "van"
                    count = max(1, round(length / 5.0))
                else:
                    asset = "car"
                    count = max(1, round(length / 4.6))
            for k in range(count):
                offset = (k + 0.5) / count - 0.5
                spot = middle + axes[0] * offset * length
                z = float(ground_height(slabs, spot[None])[0])
                counts[asset] = counts.get(asset, 0) + 1
                things_usd.append(
                    place(
                        f"{asset}_{counts[asset]}",
                        asset,
                        sizes,
                        spot,
                        z,
                        yaw,
                        length / count,
                        width,
                        height,
                        paint=paint,
                    )
                )
    print("things: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))

    # walls: the rest of what stands, fit as wall runs, each a row of panels of the kind most of its points are
    rest = ~taken & (standing_rise < args.tallest)
    keys = np.floor(standing[rest, :2] / args.cell).astype(np.int64)
    corner = keys.min(axis=0)
    keys -= corner
    unique, inverse, hits = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    solid = hits >= args.min_hits
    tops = np.full(len(unique), -np.inf)
    np.maximum.at(tops, inverse.ravel(), standing[rest, 2])
    unique, tops = unique[solid], tops[solid]
    runs, left = wall_runs(unique, args, np.random.default_rng(0))
    plan = np.zeros(unique.max(axis=0) + 1, dtype=bool)
    plan[left[:, 0], left[:, 1]] = True
    pieces = list(runs)
    groups, _ = ndimage.label(plan, structure=np.ones((3, 3)))
    for g, found in enumerate(ndimage.find_objects(groups), start=1):
        i, j = np.nonzero(groups[found] == g)
        split(np.stack([i + found[0].start, j + found[1].start], axis=1), args.fill, pieces)
    top = np.full(plan.shape, -np.inf)
    top[unique[:, 0], unique[:, 1]] = tops
    walls = []
    for piece in pieces:
        if len(piece) < 5:
            continue
        centred = piece - piece.mean(axis=0)
        axes = np.linalg.svd(centred, full_matrices=False)[2]
        projected = centred @ axes.T
        low, high = projected.min(axis=0), projected.max(axis=0)
        middle = piece.mean(axis=0) + ((low + high) / 2) @ axes
        xy = (middle + corner + 0.5) * args.cell
        length, width = (high - low + 1) * args.cell
        bottom = float(ground_height(slabs, xy[None])[0])
        walls.append(
            {
                "kind": "box",
                "xy": xy,
                "yaw": math.atan2(axes[0, 1], axes[0, 0]),
                "size": (length, max(width, args.cell)),
                "bottom": bottom,
                "height": max(
                    float(np.percentile(top[piece[:, 0], piece[:, 1]], 90)) - bottom, 0.5
                ),
                "cells": len(piece),
            }
        )
    walls = merge_overlaps(walls, args)
    rest_xy, rest_names, rest_colors = (
        standing[rest, :2],
        standing_names[rest],
        standing_colors[rest],
    )
    rest_tree = cKDTree(rest_xy)
    walls_usd, counts = [], {}
    for n, wall in enumerate(walls):
        along = np.array([math.cos(wall["yaw"]), math.sin(wall["yaw"])])
        near = np.asarray(rest_tree.query_ball_point(wall["xy"], math.hypot(*wall["size"]) / 2))
        kind = "concrete_wall"
        if len(near):
            found = rest_names[near]
            walled = [f for f in found if f in WALLS]
            if len(walled) > len(near) * 0.2:
                kind = WALLS[max(set(walled), key=walled.count)]
            else:
                seen = rest_colors[near]
                seen = seen[np.isfinite(seen).all(axis=1)]
                # red-brown and not grey: brick
                if len(seen) > 10 and np.median(seen[:, 0] - seen[:, 2]) > 0.08:
                    kind = "brick_wall"
        if kind not in sizes:
            kind = "concrete_wall"
        length = wall["size"][0]
        # an unlabelled short piece is clutter, not a wall
        if kind == "concrete_wall" and length < 1.5:
            continue
        count = max(1, round(length / args.panel))
        panel_height = sizes[kind]["size"][2]
        for k in range(count):
            spot = wall["xy"] + along * ((k + 0.5) / count - 0.5) * length
            counts[kind] = counts.get(kind, 0) + 1
            walls_usd.append(
                place(
                    f"w{n}_{k}",
                    kind,
                    sizes,
                    spot,
                    wall["bottom"],
                    wall["yaw"],
                    length / count,
                    wall["size"][1],
                    wall["height"] if kind != "hedge" else min(wall["height"], 1.8 * panel_height),
                    exact=True,
                )
            )
    print("wall panels: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))

    # spawn points and walker routes on the walk, as fit_environment.py lays them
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

    args.out.mkdir(parents=True, exist_ok=True)
    if (args.out / "assets").exists():
        shutil.rmtree(args.out / "assets")
    shutil.copytree(args.assets, args.out / "assets")
    (args.out / "scene.usda").write_text(f"""#usda 1.0
(
    defaultPrim = "{args.name}"
    doc = "A sim2 environment of modelled objects placed where a mapped walk saw them: {len(ground_usd)} ground pieces, {len(walls_usd)} wall panels, {len(things_usd)} things"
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

    def Scope "walls"
    {{
{"".join(walls_usd)}    }}

    def Scope "things"
    {{
{"".join(things_usd)}    }}

    def Scope "spawns"
    {{
{"".join(spawns)}    }}
}}

def PhysicsScene "PhysicsScene"
{{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}}
""")
    # Each prim naming a model declares its file's sha256, as a served scene must.
    scene = args.out / "scene.usda"
    scene.write_text(UsdModel.from_file(scene).with_hashes().usd)
    (args.out / "routes.json").write_text(json.dumps(routes, indent=1))
    print(f"wrote {scene}")


if __name__ == "__main__":
    main()
