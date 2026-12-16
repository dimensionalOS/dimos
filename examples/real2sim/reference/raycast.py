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

"""Blender-only evaluation for the synthetic bench, after packing.

Run from a fresh directory containing the generated reference textures.
Arguments after '--' are the stored answer key, the registered check cameras
and an empty destination. This tool never opens the candidate USD.
"""

import json
import os
from pathlib import Path
import runpy
import sys
from typing import Any

import bpy  # type: ignore[import-not-found]
from mathutils import Vector  # type: ignore[import-not-found]
from mathutils.bvhtree import BVHTree  # type: ignore[import-not-found]
import numpy as np


def visible_scene() -> tuple[BVHTree, list[int]]:
    groups = [
        {"base", "long", "short", "lip", "end", "handle", "badge"},
        {"Flask", "Ring", "Knurl"},
        {"Spool", "Seal", "Hub"},
        {"Maple top", "Veneer", "Post", "Rail", "Apron", "Ref4", "Ref9"},
    ]
    depsgraph = bpy.context.evaluated_depsgraph_get()
    vertices: list[Any] = []
    faces: list[list[int]] = []
    owners: list[int] = []
    for ob in bpy.context.scene.objects:
        if ob.type != "MESH":
            continue
        name = ob.name.partition(".")[0]
        group = next((i + 1 for i, names in enumerate(groups) if name in names), 0)
        evaluated = ob.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        offset = len(vertices)
        vertices.extend(ob.matrix_world @ v.co for v in mesh.vertices)
        for poly in mesh.polygons:
            faces.append([offset + v for v in poly.vertices])
            owners.append(group)
        evaluated.to_mesh_clear()
    return BVHTree.FromPolygons(vertices, faces), owners


def directions(view: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """Recover the original video rays falling on the reviewer's rectified pixel grid."""
    width, height = view["width"], view["height"]
    camera = bpy.context.scene.camera.data
    focal = width * camera.lens / camera.sensor_width
    f, cx, cy, k = view["intrinsics"]
    y, x = np.indices((height, width))
    u, v = (x + 0.5 - cx), (y + 0.5 - cy)
    scale = 1 + k * (u * u + v * v) / (f * f)
    src_x, src_y = cx + scale * u, cy + scale * v
    valid = (src_x >= 0.5) & (src_y >= 0.5) & (src_x <= width - 0.5) & (src_y <= height - 0.5)
    # Blender looks down its local -Z axis. The image's first row is at the top.
    rays = np.stack(
        ((src_x - width / 2) / focal, (height / 2 - src_y) / focal, -np.ones_like(u)), axis=-1
    )
    return rays, valid


def main(truth: Path, cameras: Path, output: Path) -> None:
    script = Path(__file__).resolve().with_name("reference.py")
    os.environ["FIRST"] = "30"
    os.environ.pop("SCAN", None)
    runpy.run_path(str(script))
    key = json.loads(truth.read_bytes())
    # Regenerating the same scene on another system can change floating point roundoff.
    rebuilt = json.loads(Path("reference/truth.json").read_bytes())
    for name in key:
        if name != "poses":
            np.testing.assert_allclose(key[name], rebuilt[name])
    np.testing.assert_allclose(
        np.array([p[1] for p in key["poses"]]), [p[1] for p in rebuilt["poses"]], atol=1e-6
    )
    photos = json.loads(cameras.read_bytes())
    tree, labels = visible_scene()
    output.mkdir()
    for name in photos["check"]:
        view = photos["views"][name]
        n = int(name.split("_")[1].split(".")[0])
        pose = np.asarray(key["poses"][n][1])
        rays, valid = directions(view)
        origin = Vector(pose[:3, 3])
        world = (rays.reshape(-1, 3) @ pose[:3, :3].T).tolist()
        owners = np.zeros(len(world), dtype=np.uint8)
        depth = np.zeros(len(world), dtype=np.float32)
        axis = Vector(-pose[:3, 2])
        for i, ray in enumerate(world):
            hit, _, face, _ = tree.ray_cast(origin, Vector(ray))
            if hit is not None:
                owners[i] = labels[face]
                depth[i] = (hit - origin).dot(axis)
        np.savez(
            output / f"{name}.npz",
            owners=owners.reshape(valid.shape),
            depth=depth.reshape(valid.shape),
            valid=valid,
        )
        print(name, int((depth > 0).sum()), "hits", np.bincount(owners).tolist(), flush=True)


if __name__ == "__main__":
    main(*(Path(x) for x in sys.argv[sys.argv.index("--") + 1 :]))
