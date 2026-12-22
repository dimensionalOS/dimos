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

"""Load compact object centers from already-built graph artifacts."""

from __future__ import annotations

from collections import defaultdict
import json
from pathlib import Path
from typing import Any

from dimos.agents.graph.observation import GraphDetection
from dimos.agents.graph.paths import openeqa_optimized_out, openeqa_tars


def default_episode_dir(episode: str) -> Path:
    return openeqa_optimized_out() / "full" / "work" / episode


def default_scene_path(episode: str) -> Path:
    return openeqa_tars() / f"{episode}.tar"


def load_index(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise TypeError(f"retrieval index at {path} is not an object")
    return payload


def detections_by_frame(episode_dir: Path) -> dict[int, list[GraphDetection]]:
    """Object centers visible in each scheduled frame, from ``objects.json``."""
    objects_path = episode_dir / "moshi-objects" / "objects.json"
    payload = json.loads(objects_path.read_text(encoding="utf-8"))
    records = payload["records"] if isinstance(payload, dict) and "records" in payload else payload
    rooms = _rooms_by_object(episode_dir)
    by_frame: dict[int, list[GraphDetection]] = defaultdict(list)
    for rec in records:
        oid = int(rec["id"])
        label = str(rec.get("label") or "?")
        kind = str(rec.get("kind") or "object")
        center = rec.get("center")
        center_list = [float(x) for x in center] if center else None
        seen: set[int] = set()
        for item in rec.get("obs_regions") or []:
            if item:
                seen.add(int(item[0]))
        if not seen:
            for item in rec.get("track") or []:
                if item:
                    seen.add(int(item[0]))
        detection = GraphDetection(
            label=label,
            object_id=oid,
            center=center_list,
            kind=kind,
            room=rooms.get(oid),
        )
        for frame_id in seen:
            by_frame[frame_id].append(detection)
    return dict(by_frame)


def rooms_by_object(episode_dir: Path) -> dict[int, dict[str, Any]]:
    return _rooms_by_object(episode_dir)


def object_to_room_map(scene: dict[str, Any]) -> dict[int, dict[str, Any]]:
    """Public object_id → ``{id, name}`` map from a places ``scene-both`` payload.

    Prefer room.objects when present; otherwise map object→place→room.
    """
    rooms = scene.get("rooms") or []
    place_to_room: dict[int, dict[str, Any]] = {}
    for room in rooms:
        rid = int(room["id"])
        info = {"id": rid, "name": str(room.get("name") or f"room_{rid}")}
        for pid in room.get("places") or room.get("place_ids") or []:
            place_to_room[int(pid)] = info
    object_to_room: dict[int, dict[str, Any]] = {}
    for room in rooms:
        info = {
            "id": int(room["id"]),
            "name": str(room.get("name") or f"room_{room['id']}"),
        }
        for oid in room.get("objects") or []:
            object_to_room[int(oid)] = info
    for oid, pid in (scene.get("object_place") or {}).items():
        object_id = int(oid)
        if object_id in object_to_room:
            continue
        place_id = int(pid)
        if place_id in place_to_room:
            object_to_room[object_id] = place_to_room[place_id]
    return object_to_room


def _rooms_by_object(episode_dir: Path) -> dict[int, dict[str, Any]]:
    scene_path = episode_dir / "moshi-places" / "scene-both.json"
    if not scene_path.is_file():
        return {}
    scene = json.loads(scene_path.read_text(encoding="utf-8"))
    return object_to_room_map(scene)
