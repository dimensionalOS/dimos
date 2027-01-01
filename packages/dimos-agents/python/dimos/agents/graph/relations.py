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
    for supported in static:
        supported_box = np.array(supported["box"])
        supported_bottom = supported_box[0, 2]
        for support in static:
            if supported["id"] == support["id"]:
                continue
            if int(supported.get("map_session") or 0) != int(support.get("map_session") or 0):
                continue
            support_box = np.array(support["box"])
            xy_overlap = min(supported_box[1, 0], support_box[1, 0]) > max(
                supported_box[0, 0], support_box[0, 0]
            ) and min(supported_box[1, 1], support_box[1, 1]) > max(
                supported_box[0, 1], support_box[0, 1]
            )
            if (
                xy_overlap
                and abs(supported_bottom - support_box[1, 2]) < 0.25
                and supported_bottom >= support_box[1, 2] - 0.05
            ):
                edges.append({"type": "on", "a": supported["id"], "b": support["id"]})
            if support.get("label") in _CONTAINERS:
                support_volume = float(np.prod(np.maximum(support_box[1] - support_box[0], 1e-6)))
                supported_volume = float(
                    np.prod(np.maximum(supported_box[1] - supported_box[0], 1e-6))
                )
                if support_volume <= 1.0 and supported_volume < 0.5 * support_volume:
                    if np.all(supported_box[0] >= support_box[0] - 0.05) and np.all(
                        supported_box[1] <= support_box[1] + 0.05
                    ):
                        edges.append({"type": "inside", "a": supported["id"], "b": support["id"]})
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
