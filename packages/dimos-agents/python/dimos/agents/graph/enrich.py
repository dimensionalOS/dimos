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

"""Fill rooms, captions, and relations on a live GraphIndex.

Rooms use a stream-agnostic place writer. Captions call a small JPEG caption
helper with ``OPENAI_API_KEY``.
"""

from __future__ import annotations

from collections.abc import Callable
import json
from pathlib import Path
import shutil
import tempfile
from typing import Any, Literal

import numpy as np

from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.relations import build_relations
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CaptionFn = Callable[[int, float, str], tuple[str, str]]
RoomsBackend = Literal["stream", "skip"]


_ROOM_LINK_M = 3.0
_CAPTION_RETRY_LIMIT = 3
_RELATION_RETRY_LIMIT = 3


def enrich_rooms(index: GraphIndex) -> dict[str, Any]:
    """Cluster objects with centers into rooms by horizontal distance."""
    records = [row for row in index.objects_records() if row.get("center")]
    if not records:
        return {"ran": False, "reason": "no_object_centers", "n_rooms": 0, "n_objects": 0}
    object_to_room = _cluster_rooms(records)
    filled = index.apply_rooms(object_to_room)
    room_ids = {int(room["id"]) for room in object_to_room.values()}
    return {
        "ran": True,
        "backend": "stream",
        "n_rooms": len(room_ids),
        "n_objects": filled,
    }


def _cluster_rooms(records: list[dict[str, Any]]) -> dict[int, dict[str, Any]]:
    parent = {int(row["id"]): int(row["id"]) for row in records if "id" in row}

    def find(oid: int) -> int:
        while parent[oid] != oid:
            parent[oid] = parent[parent[oid]]
            oid = parent[oid]
        return oid

    centers = {
        int(row["id"]): np.asarray(row["center"], dtype=np.float64)
        for row in records
        if "id" in row and row.get("center")
    }
    ids = sorted(centers)
    for index, left_id in enumerate(ids):
        left = centers[left_id]
        for right_id in ids[index + 1 :]:
            right = centers[right_id]
            delta = left[:2] - right[:2]
            if float(np.linalg.norm(delta)) <= _ROOM_LINK_M:
                root_left = find(left_id)
                root_right = find(right_id)
                if root_left != root_right:
                    parent[root_right] = root_left
    clusters: dict[int, list[int]] = {}
    for oid in ids:
        clusters.setdefault(find(oid), []).append(oid)
    previous_room = {
        int(row["id"]): int(row["room"]["id"])
        for row in records
        if "id" in row and isinstance(row.get("room"), dict) and "id" in row["room"]
    }
    assigned = _stable_room_ids(clusters, previous_room)
    return {oid: {"id": assigned[find(oid)], "name": f"room_{assigned[find(oid)]}"} for oid in ids}


def _stable_room_ids(
    clusters: dict[int, list[int]],
    previous_room: dict[int, int],
) -> dict[int, int]:
    """Keep a cluster's previous room id when that room still has members here."""
    claims: list[tuple[int, int, int]] = []
    for root, members in clusters.items():
        counts: dict[int, int] = {}
        for oid in members:
            old = previous_room.get(oid)
            if old is None:
                continue
            counts[old] = counts.get(old, 0) + 1
        for old, count in counts.items():
            claims.append((count, root, old))
    claims.sort(key=lambda item: (-item[0], item[1], item[2]))
    assigned: dict[int, int] = {}
    used_rooms: set[int] = set()
    for _count, root, old in claims:
        if root in assigned or old in used_rooms:
            continue
        assigned[root] = old
        used_rooms.add(old)
    next_id = 0
    if previous_room:
        next_id = max(previous_room.values()) + 1
    if used_rooms:
        next_id = max(next_id, max(used_rooms) + 1)
    for root in sorted(clusters):
        if root in assigned:
            continue
        while next_id in used_rooms:
            next_id += 1
        assigned[root] = next_id
        used_rooms.add(next_id)
        next_id += 1
    return assigned


def enrich_captions(
    index: GraphIndex,
    *,
    caption_fn: CaptionFn | None = None,
    require_api_key: bool = True,
    max_frames: int = 0,
    should_stop: Callable[[], bool] | None = None,
    skip_trim_victim: bool = False,
) -> dict[str, Any]:
    """Caption persisted keyframe JPEGs via a small live caption helper."""
    from dimos.agents.graph.captions import caption_keyframe, openai_api_key

    # A caller-supplied caption_fn is a test/offline hook and does not need a key.
    if caption_fn is None and require_api_key:
        try:
            key = openai_api_key()
        except (OSError, UnicodeDecodeError):
            key = None
        if not key:
            logger.warning("graph caption enrich skipped: OPENAI_API_KEY missing")
            return {
                "ran": False,
                "reason": "missing_openai_api_key",
                "n_captions": 0,
                "hook": "caption_keyframe",
            }
    fn: CaptionFn = caption_fn or caption_keyframe
    filled = 0
    errors = 0
    attempts = 0
    attempted: set[int] = set()
    # Re-read the bank before each request so a trim during an earlier call
    # cannot spend the rest of the batch on frames that already left.
    while True:
        if should_stop is not None and should_stop():
            break
        if max_frames and attempts >= max_frames:
            break
        snapshot = index.snapshot()
        jpegs = index.jpeg_items()
        frames = _caption_order(
            index,
            snapshot.get("frames") or [],
            skip_trim_victim=skip_trim_victim,
        )
        chosen: dict[str, Any] | None = None
        payload = ""
        for frame in frames:
            frame_id = int(frame["frame_id"])
            if frame_id in attempted or not index.has_frame(frame_id):
                continue
            if frame.get("caption") or index.caption_failed(frame_id):
                continue
            candidate = jpegs.get(frame_id)
            if not candidate:
                continue
            chosen = frame
            payload = candidate
            break
        if chosen is None:
            break
        frame_id = int(chosen["frame_id"])
        t = float(chosen.get("t") or 0.0)
        attempted.add(frame_id)
        attempts += 1
        index.pin_caption_frame(frame_id)
        try:
            try:
                _, text = fn(frame_id, t, payload)
            except Exception:
                errors += 1
                if index.has_frame(frame_id):
                    index.note_caption_error(frame_id, limit=_CAPTION_RETRY_LIMIT)
                logger.exception("graph caption failed for frame %s", frame_id)
                continue
            if text:
                if index.has_frame(frame_id):
                    filled += index.apply_captions({frame_id: text})
            else:
                errors += 1
                if index.has_frame(frame_id):
                    index.mark_caption_failed(frame_id)
        finally:
            index.unpin_caption_frame(frame_id)
    return {
        "ran": True,
        "n_captions": filled,
        "n_errors": errors,
        "n_attempts": attempts,
        "hook": "caption_keyframe",
    }


def _caption_order(
    index: GraphIndex,
    frames: list[Any],
    *,
    skip_trim_victim: bool = False,
) -> list[Any]:
    """Return caption candidates oldest-first.

    Skip the current trim victim only when a newer frame is about to evict it.
    A paused or stopped stream still captions the oldest retained frame.
    """
    ordered = sorted(frames, key=lambda frame: int(frame["frame_id"]))
    if (
        not skip_trim_victim
        or index.max_frames() <= 0
        or index.frame_count() < index.max_frames()
        or len(ordered) <= 1
    ):
        return ordered
    oldest = int(ordered[0]["frame_id"])
    return [frame for frame in ordered if int(frame["frame_id"]) != oldest]


def enrich_relations(
    index: GraphIndex,
    *,
    work_dir: Path | None = None,
) -> dict[str, Any]:
    """Run box relations on live object 3D boxes and copy snippets back."""
    owns_dir = work_dir is None
    root = work_dir or Path(tempfile.mkdtemp(prefix="graph-enrich-rel-"))
    try:
        objects_dir = root / "moshi-objects"
        places_dir = root / "moshi-places"
        objects_dir.mkdir(parents=True, exist_ok=True)
        places_dir.mkdir(parents=True, exist_ok=True)
        # build_relations optionally updates scene-both.json; seed an empty one.
        scene_path = places_dir / "scene-both.json"
        if not scene_path.is_file():
            scene_path.write_text(
                json.dumps(
                    {"places": [], "rooms": [], "object_place": {}, "floor_z": 0.0},
                    indent=1,
                ),
                encoding="utf-8",
            )
        records: list[dict[str, Any]] = []
        boxed: list[dict[str, Any]] = []
        generation = 0
        edges: list[dict[str, Any]] = []
        rel_sum: dict[str, Any] = {}
        n_snippets = 0
        for _attempt in range(_RELATION_RETRY_LIMIT):
            records, generation = index.relation_snapshot()
            boxed = [row for row in records if row.get("box") is not None]
            (objects_dir / "objects.json").write_text(
                json.dumps({"records": records}, indent=1),
                encoding="utf-8",
            )
            if not boxed:
                (objects_dir / "relations.json").write_text(
                    json.dumps({"edges": []}, indent=1),
                    encoding="utf-8",
                )
                n_snippets = index.apply_relations([], generation=generation)
                if index.generation() == generation:
                    return {
                        "ran": True,
                        "n_edges": 0,
                        "n_boxed": 0,
                        "reason": "no_3d_boxes",
                        "work_dir": str(root),
                    }
                continue
            rel_sum = build_relations(objects_dir, places_dir)
            edges_path = objects_dir / "relations.json"
            edges = []
            if edges_path.is_file():
                payload = json.loads(edges_path.read_text(encoding="utf-8"))
                edges = list(payload.get("edges") or [])
            n_snippets = index.apply_relations(edges, generation=generation)
            if index.generation() == generation:
                return {
                    "ran": True,
                    "n_edges": int(rel_sum.get("n_edges") or len(edges)),
                    "n_snippets": n_snippets,
                    "n_boxed": len(boxed),
                    "work_dir": str(root) if owns_dir else str(work_dir),
                }
        live = index.live_object_ids()
        kept = [
            edge
            for edge in edges
            if all(value is None or int(value) in live for value in (edge.get("a"), edge.get("b")))
        ]
        # A generation change means the snapshot is stale. Do not publish those
        # edges; keep the last relations whose geometry is still current.
        if index.generation() != generation:
            index.mark_relations_pending()
            return {
                "ran": True,
                "n_edges": _visible_relation_edges(index),
                "n_snippets": 0,
                "n_boxed": len(boxed),
                "work_dir": str(root) if owns_dir else str(work_dir),
            }
        n_snippets = index.apply_relations(kept, generation=generation)
        if index.generation() != generation:
            index.mark_relations_pending()
            n_edges = _visible_relation_edges(index)
        else:
            n_edges = len(kept)
        return {
            "ran": True,
            "n_edges": n_edges,
            "n_snippets": n_snippets,
            "n_boxed": len(boxed),
            "work_dir": str(root) if owns_dir else str(work_dir),
        }
    finally:
        if owns_dir:
            shutil.rmtree(root, ignore_errors=True)


def enrich_index(
    index: GraphIndex,
    *,
    caption_fn: CaptionFn | None = None,
    captions: bool = True,
    rooms: bool = True,
    rooms_backend: RoomsBackend = "stream",
    relations: bool = True,
    work_dir: Path | None = None,
    max_captions: int = 0,
    should_stop: Callable[[], bool] | None = None,
    skip_trim_victim: bool = False,
) -> dict[str, Any]:
    """Fill rooms/captions/relations. Live default rooms backend is stream-agnostic."""
    summary: dict[str, Any] = {"rooms_backend": rooms_backend}
    root = work_dir
    if root is not None:
        root.mkdir(parents=True, exist_ok=True)
    if rooms:
        if rooms_backend == "skip":
            summary["rooms"] = {"ran": False, "reason": "rooms_skipped"}
            logger.info("graph room enrich skipped: rooms_backend=skip")
        else:
            summary["rooms"] = enrich_rooms(index)
    if relations:
        summary["relations"] = enrich_relations(index, work_dir=root)
    if captions:
        summary["captions"] = enrich_captions(
            index,
            caption_fn=caption_fn,
            max_frames=max_captions,
            should_stop=should_stop,
            skip_trim_victim=skip_trim_victim,
        )
    return summary


def _visible_relation_edges(index: GraphIndex) -> int:
    """Count relation snippets that queries can still return."""
    stats = index.snapshot().get("stats") or {}
    return int(stats.get("n_relation_edges") or 0)
