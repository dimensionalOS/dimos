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

ScanNet / OpenEQA / moshi555 writers are optional adapters loaded only when
the matching enrich path runs. Live graphs without an episode skip rooms
clearly instead of labeling from a wrong scene.
"""

from __future__ import annotations

import json
import shutil
import tempfile
from collections.abc import Callable
from pathlib import Path
from typing import Any

from dimos.agents.graph.artifacts import default_scene_path, object_to_room_map
from dimos.agents.graph.index import GraphIndex
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CaptionFn = Callable[[int, float, str], tuple[str, str]]


def enrich_rooms(
    index: GraphIndex,
    *,
    episode: str,
    work_dir: Path | None = None,
) -> dict[str, Any]:
    """Dump live objects, run ``build_places`` on the ScanNet scene, copy rooms back."""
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

    try:
        from dimos.mapping.metric.moshi555.openeqa_moshi_optimized import build_places
        from dimos.mapping.metric.sync import SceneSync
    except ImportError as exc:
        logger.warning("graph room enrich unavailable: %s", exc)
        return {
            "ran": False,
            "reason": f"missing_scannet_adapter:{exc}",
            "n_rooms": 0,
            "n_objects": 0,
        }

    owns_dir = work_dir is None
    root = work_dir or Path(tempfile.mkdtemp(prefix="graph-enrich-places-"))
    place_sum: dict[str, Any] = {}
    try:
        objects_dir = root / "moshi-objects"
        places_dir = root / "moshi-places"
        objects_dir.mkdir(parents=True, exist_ok=True)
        places_dir.mkdir(parents=True, exist_ok=True)
        (objects_dir / "objects.json").write_text(
            json.dumps({"records": records}, indent=1),
            encoding="utf-8",
        )

        scene = SceneSync(scene_path)
        try:
            place_sum = build_places(scene, scene.frames, objects_dir, places_dir)
        finally:
            scene.close()

        scene_file = places_dir / "scene-both.json"
        if not scene_file.is_file():
            return {
                "ran": True,
                "reason": "places_missing_scene",
                "n_rooms": 0,
                "n_objects": 0,
                **place_sum,
            }
        scene_obj = json.loads(scene_file.read_text(encoding="utf-8"))
        object_to_room = object_to_room_map(scene_obj)
        filled = index.apply_rooms(object_to_room)
        return {
            "ran": True,
            "n_rooms": len(scene_obj.get("rooms") or []),
            "n_objects": filled,
            "places": place_sum,
            "work_dir": str(root),
        }
    finally:
        if owns_dir:
            shutil.rmtree(root, ignore_errors=True)


def enrich_captions(
    index: GraphIndex,
    *,
    caption_fn: CaptionFn | None = None,
    require_api_key: bool = True,
    max_frames: int = 0,
) -> dict[str, Any]:
    """Call ``caption_one`` on persisted keyframe JPEGs and store the sentences."""
    if require_api_key:
        try:
            from dimos.mapping.metric.moshi555.paths import openai_api_key
        except ImportError as exc:
            logger.warning("graph caption enrich unavailable: %s", exc)
            return {
                "ran": False,
                "reason": f"missing_caption_adapter:{exc}",
                "n_captions": 0,
                "hook": "caption_one",
            }
        if not openai_api_key():
            logger.warning("graph caption enrich skipped: OPENAI_API_KEY missing")
            return {
                "ran": False,
                "reason": "missing_openai_api_key",
                "n_captions": 0,
                "hook": "caption_one",
            }
    if caption_fn is None:
        try:
            from dimos.mapping.metric.moshi555.eqa_frame_captions import caption_one
        except ImportError as exc:
            logger.warning("graph caption enrich unavailable: %s", exc)
            return {
                "ran": False,
                "reason": f"missing_caption_adapter:{exc}",
                "n_captions": 0,
                "hook": "caption_one",
            }
        fn: CaptionFn = caption_one
    else:
        fn = caption_fn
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
        "hook": "caption_one",
    }


def enrich_relations(
    index: GraphIndex,
    *,
    work_dir: Path | None = None,
) -> dict[str, Any]:
    """Run ``build_relations`` on live object 3D boxes and copy snippets back."""
    try:
        from dimos.mapping.metric.moshi555.openeqa_moshi_optimized import build_relations
    except ImportError as exc:
        logger.warning("graph relation enrich unavailable: %s", exc)
        return {
            "ran": False,
            "reason": f"missing_relations_adapter:{exc}",
            "n_edges": 0,
            "n_boxed": 0,
        }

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
    relations: bool = True,
    work_dir: Path | None = None,
    max_captions: int = 0,
) -> dict[str, Any]:
    """Run the existing writers and write results into the live index."""
    summary: dict[str, Any] = {"episode": episode}
    root = work_dir
    if root is not None:
        root.mkdir(parents=True, exist_ok=True)
    if rooms:
        if not episode:
            summary["rooms"] = {"ran": False, "reason": "missing_episode"}
            logger.info("graph room enrich skipped: no episode configured")
        else:
            summary["rooms"] = enrich_rooms(index, episode=episode, work_dir=root)
    if relations:
        summary["relations"] = enrich_relations(index, work_dir=root)
    if captions:
        summary["captions"] = enrich_captions(
            index, caption_fn=caption_fn, max_frames=max_captions
        )
    return summary
