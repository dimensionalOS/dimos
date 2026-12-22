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

"""Fill rooms, captions, and relations on a live GraphIndex.

Live / production path is stream-first: rooms use a stream-agnostic place writer
(no ScanNet tar, never SceneSync). Captions call a small JPEG caption helper with
``OPENAI_API_KEY``. ScanNet room geometry from the metric-map places pipeline is
out of scope; the optional ScanNet backend reports a structured skip.
"""

from __future__ import annotations

from collections.abc import Callable
import json
from pathlib import Path
import shutil
import tempfile
from typing import Any, Literal

from dimos.agents.graph.artifacts import default_episode_dir, default_scene_path, rooms_by_object
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.relations import build_relations
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CaptionFn = Callable[[int, float, str], tuple[str, str]]
RoomsBackend = Literal["stream", "scannet", "skip"]


def enrich_rooms(index: GraphIndex) -> dict[str, Any]:
    """Stream-agnostic places: label objects with centers as ``room_0``.

    Does not open a ScanNet tar or call ``SceneSync``. Callers that need
    ScanNet geometry should use :func:`enrich_rooms_from_scannet` on a replay path.
    """
    records = [row for row in index.objects_records() if row.get("center")]
    if not records:
        return {"ran": False, "reason": "no_object_centers", "n_rooms": 0, "n_objects": 0}
    room = {"id": 0, "name": "room_0"}
    object_to_room = {int(row["id"]): dict(room) for row in records if "id" in row}
    filled = index.apply_rooms(object_to_room)
    return {
        "ran": True,
        "backend": "stream",
        "n_rooms": 1,
        "n_objects": filled,
    }


def enrich_rooms_from_scannet(
    index: GraphIndex,
    *,
    episode: str,
    work_dir: Path | None = None,
) -> dict[str, Any]:
    """Optional ScanNet room adapter. Live rooms stay on the stream backend.

    Loads ``moshi-places/scene-both.json`` from the episode artifact dir when
    that file is already present. The metric-map places pipeline itself is not
    rebuilt here. A missing places file is a structured skip, not a stream-room
    fill labeled as ScanNet geometry.
    """
    records = [row for row in index.objects_records() if row.get("center")]
    if not records:
        return {"ran": False, "reason": "no_object_centers", "n_rooms": 0, "n_objects": 0}
    if not episode or not str(episode).strip():
        return {"ran": False, "reason": "missing_episode", "n_rooms": 0, "n_objects": 0}
    scene_path = default_scene_path(episode)
    if not scene_path.is_file():
        return {
            "ran": False,
            "reason": f"missing_scene:{scene_path}",
            "n_rooms": 0,
            "n_objects": 0,
        }
    episode_dir = work_dir or default_episode_dir(episode)
    rooms = rooms_by_object(episode_dir)
    if not rooms:
        logger.info("graph ScanNet room enrich skipped: no scene-both.json under %s", episode_dir)
        return {
            "ran": False,
            "backend": "scannet",
            "reason": "missing_scannet_places",
            "n_rooms": 0,
            "n_objects": 0,
            "scene": str(scene_path),
        }
    filled = index.apply_rooms(rooms)
    names = {str(room.get("name") or "") for room in rooms.values() if room}
    return {
        "ran": True,
        "backend": "scannet",
        "n_rooms": len({name for name in names if name}),
        "n_objects": filled,
        "scene": str(scene_path),
    }


def enrich_captions(
    index: GraphIndex,
    *,
    caption_fn: CaptionFn | None = None,
    require_api_key: bool = True,
    max_frames: int = 0,
) -> dict[str, Any]:
    """Caption persisted keyframe JPEGs via a small live caption helper."""
    from dimos.agents.graph.captions import caption_keyframe, openai_api_key

    # A caller-supplied caption_fn is a test/offline hook and does not need a key.
    if caption_fn is None and require_api_key and not openai_api_key():
        logger.warning("graph caption enrich skipped: OPENAI_API_KEY missing")
        return {
            "ran": False,
            "reason": "missing_openai_api_key",
            "n_captions": 0,
            "hook": "caption_keyframe",
        }
    fn: CaptionFn = caption_fn or caption_keyframe
    snapshot = index.snapshot()
    jpegs = index.jpeg_items()
    captions: dict[int, str] = {}
    errors = 0
    for frame in snapshot.get("frames") or []:
        if max_frames and len(captions) >= max_frames:
            break
        frame_id = int(frame["frame_id"])
        if frame.get("caption"):
            continue
        payload = jpegs.get(frame_id)
        if not payload:
            continue
        t = float(frame.get("t") or 0.0)
        try:
            _, text = fn(frame_id, t, payload)
        except Exception:
            errors += 1
            logger.exception("graph caption failed for frame %s", frame_id)
            continue
        if text:
            captions[frame_id] = text
    filled = index.apply_captions(captions)
    return {
        "ran": True,
        "n_captions": filled,
        "n_errors": errors,
        "hook": "caption_keyframe",
    }


def enrich_relations(
    index: GraphIndex,
    *,
    work_dir: Path | None = None,
) -> dict[str, Any]:
    """Run box relations on live object 3D boxes and copy snippets back."""
    records = index.objects_records()
    boxed = [row for row in records if row.get("box") is not None]
    owns_dir = work_dir is None
    root = work_dir or Path(tempfile.mkdtemp(prefix="graph-enrich-rel-"))
    try:
        objects_dir = root / "moshi-objects"
        places_dir = root / "moshi-places"
        objects_dir.mkdir(parents=True, exist_ok=True)
        places_dir.mkdir(parents=True, exist_ok=True)
        (objects_dir / "objects.json").write_text(
            json.dumps({"records": records}, indent=1),
            encoding="utf-8",
        )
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
        if not boxed:
            (objects_dir / "relations.json").write_text(
                json.dumps({"edges": []}, indent=1),
                encoding="utf-8",
            )
            index.apply_relations([])
            return {
                "ran": True,
                "n_edges": 0,
                "n_boxed": 0,
                "reason": "no_3d_boxes",
                "work_dir": str(root),
            }
        rel_sum = build_relations(objects_dir, places_dir)
        edges_path = objects_dir / "relations.json"
        edges = []
        if edges_path.is_file():
            payload = json.loads(edges_path.read_text(encoding="utf-8"))
            edges = list(payload.get("edges") or [])
        n_snippets = index.apply_relations(edges)
        return {
            "ran": True,
            "n_edges": int(rel_sum.get("n_edges") or len(edges)),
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
    episode: str | None = None,
    caption_fn: CaptionFn | None = None,
    captions: bool = True,
    rooms: bool = True,
    rooms_backend: RoomsBackend = "stream",
    relations: bool = True,
    work_dir: Path | None = None,
    max_captions: int = 0,
) -> dict[str, Any]:
    """Fill rooms/captions/relations. Live default rooms backend is stream-agnostic."""
    summary: dict[str, Any] = {"episode": episode, "rooms_backend": rooms_backend}
    root = work_dir
    if root is not None:
        root.mkdir(parents=True, exist_ok=True)
    if rooms:
        if rooms_backend == "skip":
            summary["rooms"] = {"ran": False, "reason": "rooms_skipped"}
            logger.info("graph room enrich skipped: rooms_backend=skip")
        elif rooms_backend == "scannet":
            if not episode:
                summary["rooms"] = {"ran": False, "reason": "missing_episode"}
                logger.info("graph ScanNet room enrich skipped: no episode configured")
            else:
                summary["rooms"] = enrich_rooms_from_scannet(index, episode=episode, work_dir=root)
        else:
            summary["rooms"] = enrich_rooms(index)
    if relations:
        summary["relations"] = enrich_relations(index, work_dir=root)
    if captions:
        summary["captions"] = enrich_captions(index, caption_fn=caption_fn, max_frames=max_captions)
    return summary
