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

"""A dim-world-builder asset folder (cooker/cook.py's: visual_<k>.obj per color, hull_<k>.obj convex pieces, meta.json) as one USD layer a scene references: its visuals colored meshes touched by nothing, its hulls the collision, seen by nothing (alpha 0, so rays and cameras skip them)."""

import json
from pathlib import Path
import sys

import numpy as np
import trimesh

MESH = """        def Mesh "{name}" (
            apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]
        )
        {{
            int[] faceVertexCounts = [{counts}]
            int[] faceVertexIndices = [{indices}]
            point3f[] points = [{points}]
            color3f[] primvars:displayColor = [({r:.3f}, {g:.3f}, {b:.3f})]
            float[] primvars:displayOpacity = [{a:.3f}]
{extra}        }}
"""


def mesh_usd(path: Path, name: str, rgba, extra: str) -> str:
    mesh = trimesh.load(path, force="mesh", process=False)
    return MESH.format(
        name=name,
        counts=", ".join(["3"] * len(mesh.faces)),
        indices=", ".join(map(str, mesh.faces.ravel())),
        points=", ".join(f"({x:.4f}, {y:.4f}, {z:.4f})" for x, y, z in np.asarray(mesh.vertices)),
        r=rgba[0],
        g=rgba[1],
        b=rgba[2],
        a=rgba[3],
        extra=extra,
    )


def asset_usd(folder: Path) -> str:
    meta = json.loads((folder / "meta.json").read_text())
    name = meta["id"]
    visuals = "".join(
        mesh_usd(
            folder / v["file"],
            f"v{k}",
            v["rgba"],
            "            int mjc:contype = 0\n            int mjc:conaffinity = 0\n",
        )
        for k, v in enumerate(meta["visuals"])
    )
    hulls = "".join(
        mesh_usd(folder / hull, f"h{k}", (0.5, 0.5, 0.5, 0.0), "")
        for k, hull in enumerate(
            sorted(meta["hulls"], key=lambda f: int(f.split("_")[1].split(".")[0]))
        )
    )
    size = meta["size"]
    return f"""#usda 1.0
(
    defaultPrim = "{name}"
    doc = "{meta.get("name", name)}: {size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f} m, {len(meta["visuals"])} visual meshes, {len(meta["hulls"])} collision hulls; {meta.get("source", "")} ({meta.get("license", "")})"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "{name}"
{{
    def Scope "visuals"
    {{
{visuals}    }}

    def Scope "collision"
    {{
{hulls}    }}
}}
"""


def main() -> None:
    cooked, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for folder in sorted(p for p in cooked.iterdir() if (p / "meta.json").exists()):
        (out / f"{folder.name}.usda").write_text(asset_usd(folder))
        print(f"{folder.name}: {out / f'{folder.name}.usda'}")


if __name__ == "__main__":
    main()
