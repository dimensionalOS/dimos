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

"""Coarse on/inside edges from live object boxes."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

_CONTAINERS = {
    "cardboard",
    "refrigerator",
    "backpack",
    "handbag",
    "suitcase",
    "bowl",
    "cup",
    "sink",
    "oven",
}


def build_relations(objects_dir: Path, places_dir: Path) -> dict[str, int]:
    """Write on/inside edges from object boxes. Returns the edge count."""
    payload = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))
    objs = payload["records"] if isinstance(payload, dict) and "records" in payload else payload
    static = [row for row in objs if row.get("kind") != "agent" and "box" in row]
    edges: list[dict[str, object]] = []
    for a in static:
        ba = np.array(a["box"])
        a_bottom = ba[0, 2]
        for b in static:
            if a["id"] == b["id"]:
                continue
            bb = np.array(b["box"])
            xy_overlap = min(ba[1, 0], bb[1, 0]) > max(ba[0, 0], bb[0, 0]) and min(
                ba[1, 1], bb[1, 1]
            ) > max(ba[0, 1], bb[0, 1])
            if xy_overlap and abs(a_bottom - bb[1, 2]) < 0.25 and a_bottom >= bb[1, 2] - 0.05:
                edges.append({"type": "on", "a": a["id"], "b": b["id"]})
            if b.get("label") in _CONTAINERS:
                vol_b = float(np.prod(np.maximum(bb[1] - bb[0], 1e-6)))
                vol_a = float(np.prod(np.maximum(ba[1] - ba[0], 1e-6)))
                if vol_b <= 1.0 and vol_a < 0.5 * vol_b:
                    if np.all(ba[0] >= bb[0] - 0.05) and np.all(ba[1] <= bb[1] + 0.05):
                        edges.append({"type": "inside", "a": a["id"], "b": b["id"]})
    (objects_dir / "relations.json").write_text(
        json.dumps({"edges": edges}, indent=1),
        encoding="utf-8",
    )
    scene_path = places_dir / "scene-both.json"
    if scene_path.exists():
        scene = json.loads(scene_path.read_text(encoding="utf-8"))
        scene["n_relation_edges"] = len(edges)
        scene_path.write_text(json.dumps(scene, indent=1), encoding="utf-8")
    return {"n_edges": len(edges)}
