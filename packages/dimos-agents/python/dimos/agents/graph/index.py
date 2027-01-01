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

"""In-memory ``dimos.retrieval_index.v1`` builder and graph query tools."""

from __future__ import annotations

import base64
from collections import defaultdict
import json
import re
import threading
from typing import Any

import numpy as np

from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    lift_bbox,
    lift_bbox_box,
    lift_uv,
    scale_intrinsic,
)

SCHEMA = "dimos.retrieval_index.v1"
LOOK_K = 3
_ASSOCIATE_M = 0.75
_ASSOCIATE_IOU = 0.3
_ASSOCIATE_RECENT_S = 2.0
_ASSOCIATE_POSE_M = 0.75
_ASSOCIATE_POSE_RAD = 0.35


class GraphIndex:
    """Builds and queries one retrieval index from Image, pose, and compact geometry."""

    def __init__(self, *, max_frames: int = 400, source: dict[str, Any] | None = None) -> None:
        self._lock = threading.Lock()
        self._max_frames = max_frames
        self._source = source or {"kind": "m20-graph-agent"}
        self._frames: dict[int, dict[str, Any]] = {}
        self._objects: dict[int, dict[str, Any]] = {}
        self._jpegs: dict[int, str] = {}
        self._next_id = 0
        self._restored_ids: set[int] = set()
        self._restored_fallbacks: dict[tuple[int, str], int] = {}
        self._explicit_remap: dict[int, int] = {}
        self._freeze_restored = False
        self._map_session = 0
        self._relations_applied = False
        self._captions_unavailable = False
        self._caption_failed: set[int] = set()
        self._caption_attempts: dict[int, int] = {}
        self._generation = 0
        self._jpeg_dirty: set[int] = set()
        self._caption_pins: set[int] = set()

    def set_source(self, source: dict[str, Any]) -> None:
        with self._lock:
            self._source = dict(source)

    def ingest_observation(self, observation: GraphObservation) -> None:
        """Add one keyframe from a live stream sample."""
        detections = [self._resolve_center(observation, det) for det in observation.detections]
        jpeg = _jpeg_b64(observation)
        with self._lock:
            visible: list[int] = []
            kept: list[GraphDetection] = []
            claimed: set[int] = set()
            # Explicit ids in this frame stay reserved until that detection is
            # associated, so a frozen fallback cannot take a later object's id.
            reserved = self._reserved_ids_locked(detections)
            claimed_explicit: set[int] = set()
            geometry_changed = False
            for det in detections:
                oid = self._associate(det, claimed, observation, reserved, claimed_explicit)
                if oid is None:
                    continue
                if det.object_id is not None:
                    claimed_explicit.add(int(det.object_id))
                claimed.add(oid)
                visible.append(oid)
                kept.append(det)
                if self._touch_object(oid, det, observation):
                    geometry_changed = True
            if geometry_changed:
                self._relations_applied = False
            room = _room_from_objects(self._objects, visible)
            regions: dict[str, list[int]] = {}
            for det, oid in zip(kept, visible, strict=True):
                if det.bbox is not None:
                    regions[str(oid)] = [int(value) for value in det.bbox]
            self._frames[observation.frame_id] = {
                "frame_id": observation.frame_id,
                "t": observation.t,
                "caption": None,
                "objects": sorted(set(visible)),
                "room": room,
                "relations": [],
                "object_regions": regions,
                "pose": _pose_xyz(observation.pose),
            }
            if jpeg is not None:
                self._jpegs[observation.frame_id] = jpeg
                self._jpeg_dirty.add(int(observation.frame_id))
            self._relations_applied = False
            self._generation += 1
            self._trim_locked()

    def apply_rooms(self, rooms_by_oid: dict[int, dict[str, Any]]) -> int:
        """Write room labels onto objects and refresh frame rooms. Returns filled count."""
        with self._lock:
            filled = 0
            for oid, room in rooms_by_oid.items():
                obj = self._objects.get(int(oid))
                if obj is None or not room:
                    continue
                obj["room"] = dict(room)
                filled += 1
            for frame in self._frames.values():
                frame["room"] = _room_from_objects(self._objects, list(frame.get("objects") or []))
            return filled

    def apply_captions(self, captions_by_frame: dict[int, str]) -> int:
        """Write caption sentences onto keyframes. Returns filled count."""
        with self._lock:
            filled = 0
            for frame_id, caption in captions_by_frame.items():
                frame = self._frames.get(int(frame_id))
                text = (caption or "").strip()
                if frame is None or not text:
                    continue
                frame["caption"] = text
                self._caption_failed.discard(int(frame_id))
                self._caption_attempts.pop(int(frame_id), None)
                filled += 1
            return filled

    def apply_relations(
        self,
        edges: list[dict[str, Any]],
        *,
        generation: int | None = None,
    ) -> int:
        """Write relation snippets onto objects and frames. Returns unique snippet count."""
        with self._lock:
            if generation is not None and generation != self._generation:
                return 0
            labels = {int(oid): str(obj.get("label") or "?") for oid, obj in self._objects.items()}
            obj_rel: dict[int, list[str]] = defaultdict(list)
            snippets: set[str] = set()
            for edge in edges:
                endpoints = [
                    int(value) for value in (edge.get("a"), edge.get("b")) if value is not None
                ]
                if any(oid not in self._objects for oid in endpoints):
                    continue
                snippet = _edge_snippet(edge, labels)
                snippets.add(snippet)
                for oid in endpoints:
                    obj_rel[oid].append(snippet)
            for oid, obj in self._objects.items():
                obj["relations"] = list(obj_rel.get(int(oid), []))[:32]
            for frame in self._frames.values():
                visible = {int(oid) for oid in frame.get("objects") or []}
                rels: list[str] = []
                for edge in edges:
                    endpoints = [
                        int(value) for value in (edge.get("a"), edge.get("b")) if value is not None
                    ]
                    if any(oid not in self._objects for oid in endpoints):
                        continue
                    if endpoints and all(oid in visible for oid in endpoints):
                        rels.append(_edge_snippet(edge, labels))
                frame["relations"] = rels[:32]
            self._relations_applied = True
            return len(snippets)

    def objects_records(self) -> list[dict[str, Any]]:
        """Compact object rows for the offline places/relations writers."""
        with self._lock:
            return self._objects_records_locked()

    def relation_snapshot(self) -> tuple[list[dict[str, Any]], int]:
        """Object rows and generation captured in one lock."""
        with self._lock:
            return self._objects_records_locked(), int(self._generation)

    def mark_relations_stale(self) -> None:
        """Drop visible relations and keep enrichment pending after a raced write."""
        with self._lock:
            self._relations_applied = False
            for obj in self._objects.values():
                obj["relations"] = []
            for frame in self._frames.values():
                frame["relations"] = []

    def mark_relations_pending(self) -> None:
        """Keep the last live edges visible and ask for another relation pass."""
        with self._lock:
            self._relations_applied = False

    def live_object_ids(self) -> set[int]:
        with self._lock:
            return set(self._objects)

    def _objects_records_locked(self) -> list[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        for oid, obj in sorted(self._objects.items()):
            row: dict[str, Any] = {
                "id": int(oid),
                "label": obj.get("label"),
                "kind": obj.get("kind") or "object",
                "center": obj.get("center"),
            }
            if obj.get("box") is not None:
                row["box"] = obj.get("box")
            if obj.get("room"):
                row["room"] = dict(obj["room"])
            row["map_session"] = int(obj.get("map_session") or 0)
            rows.append(row)
        return rows

    def mark_captions_unavailable(self) -> None:
        """Stop requiring captions after captioning cannot run."""
        with self._lock:
            self._captions_unavailable = True

    def needs_enrichment(self, *, captions: bool = True, rooms: bool = True) -> bool:
        """True when rooms, captions, or relations still need a pass."""
        with self._lock:
            if not self._frames:
                return False
            missing_caption = (
                captions
                and not self._captions_unavailable
                and any(
                    not frame.get("caption")
                    and int(frame_id) not in self._caption_failed
                    and int(frame_id) in self._jpegs
                    for frame_id, frame in self._frames.items()
                )
            )
            missing_room = rooms and any(
                obj.get("center") and not obj.get("room") for obj in self._objects.values()
            )
            has_box = any(obj.get("box") for obj in self._objects.values())
            missing_relation = has_box and not self._relations_applied
            return missing_caption or missing_room or missing_relation

    def load_snapshot(self, index: dict[str, Any]) -> None:
        """Replace the live index with an already-built ``retrieval_index.v1``."""
        if index.get("schema") not in (None, SCHEMA):
            raise ValueError(f"unsupported index schema {index.get('schema')!r}")
        with self._lock:
            self._source = dict(index.get("source") or self._source)
            self._frames = {
                int(frame["frame_id"]): dict(frame) for frame in index.get("frames") or []
            }
            self._objects = {}
            max_id = -1
            for obj in index.get("objects") or []:
                oid = int(obj["id"])
                self._objects[oid] = dict(obj)
                max_id = max(max_id, oid)
            self._next_id = max_id + 1
            self._jpegs = {}
            self._restored_ids = set()
            self._restored_fallbacks = {}
            self._explicit_remap = {}
            self._freeze_restored = False
            sessions = [int(obj.get("map_session") or 0) for obj in self._objects.values()]
            self._map_session = max(sessions) if sessions else 0
            for oid, obj in self._objects.items():
                explicit = obj.get("explicit_id")
                if explicit is not None and int(explicit) != int(oid):
                    self._explicit_remap[int(explicit)] = int(oid)
            # A partial save can keep one pair's snippets and omit another.
            # Boxed objects need a fresh relation pass after reload.
            self._relations_applied = not any(obj.get("box") for obj in self._objects.values())
            self._captions_unavailable = False
            self._caption_failed = set()
            self._caption_attempts = {}
            self._generation += 1
            self._jpeg_dirty = set()
            self._caption_pins = set()

    def mark_caption_failed(self, frame_id: int) -> None:
        """Stop retrying a frame whose caption call returned empty text."""
        with self._lock:
            if int(frame_id) in self._frames:
                self._caption_failed.add(int(frame_id))

    def note_caption_error(self, frame_id: int, *, limit: int) -> None:
        """Count a caption exception and stop retrying after ``limit`` failures."""
        with self._lock:
            fid = int(frame_id)
            if fid not in self._frames:
                return
            attempts = self._caption_attempts.get(fid, 0) + 1
            self._caption_attempts[fid] = attempts
            if attempts >= limit:
                self._caption_failed.add(fid)

    def caption_failed(self, frame_id: int) -> bool:
        """True when this retained frame already exhausted caption retries."""
        with self._lock:
            return int(frame_id) in self._caption_failed

    def mark_restored(self) -> None:
        """Keep restored objects frozen so a restart cannot merge them into new detections."""
        with self._lock:
            self._restored_ids = set(self._objects)
            self._freeze_restored = True
            self._explicit_remap = {}
            self._map_session += 1

    def snapshot(self) -> dict[str, Any]:
        """Current ``retrieval_index.v1`` dict."""
        with self._lock:
            return self._snapshot_locked()

    def snapshot_json(self) -> str:
        return json.dumps(self.snapshot())

    def frame_jpeg_b64(self, frame_id: int) -> str:
        with self._lock:
            if int(frame_id) not in self._frames:
                return ""
            return self._jpegs.get(int(frame_id), "")

    def jpeg_items(self) -> dict[int, str]:
        """Copy of stored keyframe JPEGs, keyed by frame id."""
        with self._lock:
            return dict(self._jpegs)

    def dirty_jpeg_ids(self) -> set[int]:
        """Frame ids whose JPEG bytes changed since the last successful save."""
        with self._lock:
            return set(self._jpeg_dirty)

    def mark_jpegs_saved(self, frame_ids: set[int] | None = None) -> None:
        """Clear dirty JPEG ids after they have been written to disk."""
        with self._lock:
            if frame_ids is None:
                self._jpeg_dirty.clear()
                return
            self._jpeg_dirty.difference_update(int(frame_id) for frame_id in frame_ids)

    def restore_jpegs(self, jpegs: dict[int, str]) -> None:
        """Replace the in-memory JPEG ring with frames loaded from disk."""
        with self._lock:
            self._jpegs = {int(frame_id): payload for frame_id, payload in jpegs.items()}
            self._jpeg_dirty.clear()

    def next_frame_id(self) -> int:
        """Next unused keyframe id after a reload or a live ingest."""
        with self._lock:
            if not self._frames:
                return 0
            return max(self._frames) + 1

    def has_frames(self) -> bool:
        with self._lock:
            return bool(self._frames)

    def frame_count(self) -> int:
        with self._lock:
            return len(self._frames)

    def max_frames(self) -> int:
        return int(self._max_frames)

    def pin_caption_frame(self, frame_id: int) -> None:
        """Keep a frame in the bank until its in-flight caption write lands."""
        with self._lock:
            fid = int(frame_id)
            if fid in self._frames:
                self._caption_pins.add(fid)

    def unpin_caption_frame(self, frame_id: int) -> None:
        """Release a caption pin and trim frames that overflowed the bank."""
        with self._lock:
            self._caption_pins.discard(int(frame_id))
            self._trim_locked()

    def generation(self) -> int:
        """Monotonic ingest generation used to reject stale relation writes."""
        with self._lock:
            return int(self._generation)

    def has_frame(self, frame_id: int) -> bool:
        with self._lock:
            return int(frame_id) in self._frames

    def has_time(self, t: float, tol: float = 1e-3) -> bool:
        """Whether a keyframe with this timestamp is already stored."""
        with self._lock:
            return any(
                abs(float(frame.get("t") or 0.0) - float(t)) <= tol
                for frame in self._frames.values()
            )

    def labels(self) -> dict[str, int]:
        counts: dict[str, int] = defaultdict(int)
        with self._lock:
            for obj in self._objects.values():
                counts[str(obj.get("label") or "?")] += 1
        return dict(sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])))

    def rooms(self) -> list[dict[str, Any]]:
        grouped: dict[int, dict[str, Any]] = {}
        with self._lock:
            for obj in self._objects.values():
                room = obj.get("room") or {}
                if not room:
                    continue
                rid = int(room["id"])
                entry = grouped.setdefault(
                    rid,
                    {
                        "id": rid,
                        "name": room.get("name") or f"room_{rid}",
                        "n_objects": 0,
                        "labels": {},
                    },
                )
                entry["n_objects"] += 1
                label = str(obj.get("label") or "?")
                labels: dict[str, int] = entry["labels"]
                labels[label] = labels.get(label, 0) + 1
        return [grouped[key] for key in sorted(grouped)]

    def objects(self, label: str | None = None, limit: int = 40) -> list[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        with self._lock:
            for oid, obj in sorted(self._objects.items()):
                if label and str(obj.get("label") or "") != label:
                    continue
                frames = list(obj.get("frames") or [])
                rows.append(
                    {
                        "id": oid,
                        "label": obj.get("label"),
                        "room": obj.get("room"),
                        "frames": frames[:12],
                        "n_frames": len(frames),
                        "relations": list(obj.get("relations") or [])[:8],
                        "center": obj.get("center"),
                    }
                )
                if len(rows) >= limit:
                    break
        return rows

    def search(self, text: str, k: int = 12) -> list[dict[str, Any]]:
        query = text.lower().strip()
        hits: list[tuple[int, int, dict[str, Any]]] = []
        with self._lock:
            items = list(self._objects.items())
        for oid, obj in items:
            label = str(obj.get("label") or "").lower()
            score = 0
            if query and query in label:
                score = 2
            elif any(tok and tok in label for tok in query.replace("-", " ").split()):
                score = 1
            if score:
                hits.append((score, oid, obj))
        hits.sort(key=lambda item: (-item[0], item[1]))
        return [
            {
                "id": oid,
                "label": obj.get("label"),
                "room": obj.get("room"),
                "frames": list(obj.get("frames") or [])[:8],
            }
            for _score, oid, obj in hits[:k]
        ]

    def describe(self, oid: int) -> dict[str, Any]:
        with self._lock:
            obj = dict(self._objects.get(int(oid)) or {})
        if not obj:
            return {"error": f"unknown object id {oid}"}
        return {
            "id": int(oid),
            "label": obj.get("label"),
            "kind": obj.get("kind"),
            "room": obj.get("room"),
            "center": obj.get("center"),
            "box": obj.get("box"),
            "frames": list(obj.get("frames") or []),
            "relations": list(obj.get("relations") or []),
            "first_seen": obj.get("first_seen"),
            "last_seen": obj.get("last_seen"),
        }

    def related(self, oid: int) -> list[str]:
        with self._lock:
            obj = self._objects.get(int(oid)) or {}
            return list(obj.get("relations") or [])

    def frame_summary(self, frame_id: int) -> dict[str, Any]:
        with self._lock:
            frame = self._frames.get(int(frame_id))
            if frame is None:
                return {"error": f"unknown frame_id {frame_id}"}
            return {
                "frame_id": frame["frame_id"],
                "t": frame.get("t"),
                "room": frame.get("room"),
                "objects": list(frame.get("objects") or []),
                "relations": list(frame.get("relations") or []),
                "caption": frame.get("caption"),
            }

    def look_frames(
        self,
        oid: int | None = None,
        frame_ids: list[int] | None = None,
        k: int = LOOK_K,
    ) -> list[dict[str, Any]]:
        if frame_ids:
            ids = [int(x) for x in frame_ids][:k]
        elif oid is not None:
            with self._lock:
                obj = self._objects.get(int(oid)) or {}
                visible = list(obj.get("frames") or [])
            if not visible:
                return [{"error": f"object {oid} has no visible frames"}]
            ids = _pick_frames(visible, k)
        else:
            return [{"error": "provide id or frame_ids"}]
        out: list[dict[str, Any]] = []
        with self._lock:
            for frame_id in ids:
                frame = self._frames.get(frame_id)
                if frame is None:
                    out.append({"frame_id": frame_id, "error": f"unknown frame_id {frame_id}"})
                    continue
                jpeg = self._jpegs.get(frame_id)
                row: dict[str, Any] = {
                    "frame_id": frame_id,
                    "t": frame.get("t"),
                    "room": frame.get("room"),
                    "objects": list(frame.get("objects") or []),
                }
                if jpeg:
                    row["image_b64"] = jpeg
                else:
                    row["error"] = "no RGB stored for this frame"
                out.append(row)
        return out

    def call_tool(self, name: str, args: dict[str, Any] | None = None) -> Any:
        """Dispatch one graph tool by the offline EpisodeMemory names."""
        payload = args or {}
        if name == "labels":
            return self.labels()
        if name == "rooms":
            return self.rooms()
        if name == "objects":
            return self.objects(label=payload.get("label"), limit=int(payload.get("limit") or 40))
        if name == "search":
            return self.search(str(payload["text"]), k=int(payload.get("k") or 12))
        if name == "describe":
            return self.describe(int(payload["id"]))
        if name == "related":
            return self.related(int(payload["id"]))
        if name == "frame_summary":
            return self.frame_summary(int(payload["frame_id"]))
        if name == "look_frames":
            oid = payload.get("id")
            return self.look_frames(
                oid=int(oid) if oid is not None else None,
                frame_ids=payload.get("frame_ids"),
                k=int(payload.get("k") or LOOK_K),
            )
        raise KeyError(name)

    def _resolve_center(self, observation: GraphObservation, det: GraphDetection) -> GraphDetection:
        if det.center is not None and det.box is not None:
            return det
        if observation.sparse_depth is None or observation.pose is None:
            return det
        metric_k = observation.depth_intrinsic
        if metric_k is None and observation.color_intrinsic is not None:
            metric_k = observation.color_intrinsic
            if observation.color is not None and observation.sparse_depth is not None:
                color_hw = observation.color.data.shape[:2]
                depth_hw = observation.sparse_depth.data.shape[:2]
                if tuple(color_hw) != tuple(depth_hw):
                    metric_k = scale_intrinsic(
                        observation.color_intrinsic,
                        (int(color_hw[0]), int(color_hw[1])),
                        (int(depth_hw[0]), int(depth_hw[1])),
                    )
        if metric_k is None:
            return det
        center = det.center
        box = det.box
        if det.bbox is not None and observation.color is not None:
            height = int(observation.color.data.shape[0])
            width = int(observation.color.data.shape[1])
            shape = (height, width)
            if center is None:
                center = lift_bbox(
                    det.bbox,
                    shape,
                    observation.sparse_depth,
                    observation.pose,
                    metric_k,
                )
            if box is None:
                box = lift_bbox_box(
                    det.bbox,
                    shape,
                    observation.sparse_depth,
                    observation.pose,
                    metric_k,
                )
        elif det.uv is not None and center is None:
            uv = det.uv
            if observation.color is not None:
                uv = _scale_uv(
                    det.uv,
                    observation.color.data.shape[:2],
                    observation.sparse_depth.data.shape[:2],
                )
                metric_for_point = metric_k
            else:
                color_k = observation.color_intrinsic
                metric_for_point = color_k if color_k is not None else metric_k
            if metric_for_point is None:
                return det
            center = lift_uv(uv, observation.sparse_depth, observation.pose, metric_for_point)
        if center is None and box is None:
            return det
        return GraphDetection(
            label=det.label,
            object_id=det.object_id,
            center=center,
            kind=det.kind,
            uv=det.uv,
            bbox=det.bbox,
            box=box,
            room=det.room,
        )

    def _reserved_ids_locked(self, detections: list[GraphDetection]) -> set[int]:
        """Graph ids this frame's explicit detections still need to claim."""
        reserved: set[int] = set()
        for det in detections:
            if det.object_id is None:
                continue
            oid = int(det.object_id)
            remapped = self._explicit_remap.get(oid)
            if remapped is not None and remapped in self._objects:
                reserved.add(int(remapped))
            elif not self._association_blocked(oid):
                reserved.add(oid)
        return reserved

    def _owned_by_other_explicit(self, oid: int, det: GraphDetection) -> bool:
        """True when this object already belongs to a different explicit id."""
        if det.object_id is None:
            return False
        explicit = (self._objects.get(oid) or {}).get("explicit_id")
        return explicit is not None and int(explicit) != int(det.object_id)

    def _associate(
        self,
        det: GraphDetection,
        claimed: set[int] | None = None,
        observation: GraphObservation | None = None,
        reserved: set[int] | None = None,
        claimed_explicit: set[int] | None = None,
    ) -> int | None:
        taken = claimed or set()
        held = set(taken)
        if reserved:
            held.update(reserved)
        seen_explicit = claimed_explicit if claimed_explicit is not None else set()
        blocked_explicit = False
        if det.object_id is not None:
            oid = int(det.object_id)
            remapped = self._explicit_remap.get(oid)
            if remapped is not None and remapped in self._objects:
                if not self._association_blocked(remapped):
                    # Reuse the mapped object unless another detection already
                    # claimed it and this explicit id was not seen in the frame.
                    if remapped not in taken or oid in seen_explicit:
                        seen_explicit.add(oid)
                        return remapped
                    blocked_explicit = True
            if oid in taken:
                # The same explicit id twice in one frame is one object.
                return oid
            if not self._association_blocked(oid) and self._explicit_id_available(oid):
                self._next_id = max(self._next_id, oid + 1)
                seen_explicit.add(oid)
                return oid
            blocked_explicit = True
        if det.center is not None:
            observation_t = None if observation is None else float(observation.t)
            pose = None if observation is None else _pose_sample(observation.pose)
            if det.bbox is not None:
                recovered = self._associate_recent_box(
                    det,
                    held,
                    observation_t=observation_t,
                    pose=pose,
                )
                if recovered is not None:
                    self._remember_explicit_binding(det, recovered, blocked_explicit)
                    return recovered
            candidates: list[tuple[float, int]] = []
            for oid, obj in self._objects.items():
                if oid in held or self._association_blocked(oid):
                    continue
                if self._owned_by_other_explicit(oid, det):
                    continue
                if str(obj.get("label") or "") != det.label:
                    continue
                center = obj.get("center")
                if not center:
                    continue
                dist = _distance(center, det.center)
                if dist <= _ASSOCIATE_M:
                    candidates.append((dist, oid))
            candidates.sort()
            if len(candidates) == 1:
                matched = candidates[0][1]
                self._remember_explicit_binding(det, matched, blocked_explicit)
                return matched
            recovered = self._associate_recent_box(
                det,
                held,
                observation_t=observation_t,
                pose=pose,
                require_missing_center=True,
            )
            if recovered is not None:
                self._remember_explicit_binding(det, recovered, blocked_explicit)
                return recovered
            return self._allocate_for_detection(det, held, blocked_explicit)
        recovered = self._associate_recent_box(
            det,
            held,
            observation_t=None if observation is None else float(observation.t),
            pose=None if observation is None else _pose_sample(observation.pose),
        )
        if recovered is not None:
            self._remember_explicit_binding(det, recovered, blocked_explicit)
            return recovered
        if det.bbox is None and not blocked_explicit:
            return None
        if blocked_explicit and det.object_id is not None:
            reused = self._reuse_restored_fallback(int(det.object_id), det.label, held)
            if reused is not None:
                return reused
        return self._allocate_for_detection(det, held, blocked_explicit)

    def _allocate_for_detection(
        self,
        det: GraphDetection,
        held: set[int],
        blocked_explicit: bool,
    ) -> int:
        oid = self._allocate_object_id(held)
        self._remember_explicit_binding(det, oid, blocked_explicit)
        return oid

    def _remember_explicit_binding(
        self,
        det: GraphDetection,
        oid: int,
        blocked_explicit: bool,
    ) -> None:
        if not blocked_explicit or det.object_id is None:
            return
        explicit = int(det.object_id)
        if self._association_blocked(explicit):
            self._restored_fallbacks[(explicit, det.label)] = oid
        elif oid != explicit:
            self._explicit_remap[explicit] = oid

    def _reuse_restored_fallback(self, frozen_id: int, label: str, taken: set[int]) -> int | None:
        oid = self._restored_fallbacks.get((int(frozen_id), label))
        if oid is None or oid in taken or oid not in self._objects:
            return None
        if self._association_blocked(oid):
            return None
        return oid

    def _allocate_object_id(self, taken: set[int]) -> int:
        while (
            self._next_id in taken
            or self._next_id in self._objects
            or self._association_blocked(self._next_id)
        ):
            self._next_id += 1
        oid = self._next_id
        self._next_id += 1
        return oid

    def _associate_recent_box(
        self,
        det: GraphDetection,
        taken: set[int],
        *,
        observation_t: float | None,
        pose: list[float] | None,
        require_missing_center: bool = False,
    ) -> int | None:
        if det.bbox is None:
            return None
        best_oid: int | None = None
        best_iou = _ASSOCIATE_IOU
        for oid, obj in self._objects.items():
            if oid in taken or self._association_blocked(oid):
                continue
            if self._owned_by_other_explicit(oid, det):
                continue
            if str(obj.get("label") or "") != det.label:
                continue
            if require_missing_center and obj.get("center"):
                continue
            if det.center is not None and obj.get("center"):
                if _distance(obj["center"], det.center) > _ASSOCIATE_M:
                    continue
            if not self._box_match_allowed(obj, observation_t, pose):
                continue
            previous = obj.get("bbox") or self._object_bbox_locked(oid)
            if previous is None:
                continue
            iou = _bbox_iou(previous, det.bbox)
            if iou >= best_iou:
                best_iou = iou
                best_oid = oid
        return best_oid

    def _box_match_allowed(
        self,
        obj: dict[str, Any],
        observation_t: float | None,
        pose: list[float] | None,
    ) -> bool:
        last_seen = obj.get("last_seen")
        if observation_t is not None and last_seen is not None:
            if abs(float(observation_t) - float(last_seen)) > _ASSOCIATE_RECENT_S:
                return False
        last_pose = obj.get("last_pose")
        if pose is not None and last_pose:
            previous = [float(value) for value in last_pose]
            if _distance(pose[:3], previous[:3]) > _ASSOCIATE_POSE_M:
                return False
            if len(pose) >= 7 and len(previous) >= 7:
                if _quat_angle(pose[3:7], previous[3:7]) > _ASSOCIATE_POSE_RAD:
                    return False
        return True

    def _association_blocked(self, oid: int) -> bool:
        return self._freeze_restored and oid in self._restored_ids

    def _explicit_id_available(self, oid: int) -> bool:
        """True when this explicit id may create or update the object stored at oid."""
        obj = self._objects.get(oid)
        if obj is None:
            return True
        explicit = obj.get("explicit_id")
        if explicit is not None:
            return int(explicit) == int(oid)
        # A live synthetic id after restart is a different object from a later
        # detection that happens to reuse the same number.
        return not self._freeze_restored

    def _object_bbox_locked(self, oid: int) -> tuple[int, int, int, int] | None:
        obj = self._objects.get(oid) or {}
        frames = list(obj.get("frames") or [])
        if not frames:
            return None
        frame = self._frames.get(int(frames[-1])) or {}
        region = (frame.get("object_regions") or {}).get(str(oid))
        if not region or len(region) < 4:
            return None
        return (int(region[0]), int(region[1]), int(region[2]), int(region[3]))

    def _touch_object(self, oid: int, det: GraphDetection, observation: GraphObservation) -> bool:
        """Update one object. Returns True when its center or box changed."""
        obj = self._objects.get(oid)
        created = obj is None
        if obj is None:
            obj = {
                "id": oid,
                "label": det.label,
                "kind": det.kind,
                "center": det.center,
                "box": det.box,
                "room": None,
                "frames": [],
                "relations": [],
                "views": [],
                "bbox": list(det.bbox) if det.bbox is not None else None,
                "last_pose": _pose_sample(observation.pose),
                "first_seen": observation.t,
                "last_seen": observation.t,
                "map_session": int(self._map_session),
            }
            if det.object_id is not None:
                obj["explicit_id"] = int(det.object_id)
            self._objects[oid] = obj
        frames: list[int] = list(obj.get("frames") or [])
        if observation.frame_id not in frames:
            frames.append(observation.frame_id)
            frames.sort()
        obj["frames"] = frames
        obj["last_seen"] = observation.t
        pose = _pose_sample(observation.pose)
        if pose is not None:
            obj["last_pose"] = pose
        if obj.get("first_seen") is None:
            obj["first_seen"] = observation.t
        geometry_changed = created and (det.center is not None or det.box is not None)
        box_changed = False
        if det.center is not None:
            center = _mean_center(obj.get("center"), det.center)
            if obj.get("center") != center:
                geometry_changed = True
            obj["center"] = center
        if det.box is not None:
            box = _merge_box(obj.get("box"), det.box)
            if obj.get("box") != box:
                geometry_changed = True
                box_changed = True
            obj["box"] = box
        if det.bbox is not None:
            obj["bbox"] = [int(value) for value in det.bbox]
        if det.room is not None:
            obj["room"] = dict(det.room)
        if not obj.get("label"):
            obj["label"] = det.label
        if det.object_id is not None and obj.get("explicit_id") is None:
            obj["explicit_id"] = int(det.object_id)
        # Relations use boxes, labels, and kinds. A median-center shift alone
        # does not make a visible on/inside snippet stale.
        if box_changed and not created:
            self._clear_relations_for_locked(oid)
        return geometry_changed

    def _trim_locked(self) -> None:
        if len(self._frames) <= self._max_frames:
            return
        overflow = len(self._frames) - self._max_frames
        newest = max(self._frames)
        drop: list[int] = []
        for frame_id in sorted(self._frames):
            if len(drop) >= overflow:
                break
            if frame_id in self._caption_pins:
                continue
            # A caption pin must not make eviction discard the frame that just arrived.
            if frame_id == newest and self._caption_pins:
                continue
            drop.append(frame_id)
        for frame_id in drop:
            self._frames.pop(frame_id, None)
            self._jpegs.pop(frame_id, None)
            self._jpeg_dirty.discard(frame_id)
            self._caption_failed.discard(frame_id)
            self._caption_attempts.pop(frame_id, None)
        if drop:
            self._generation += 1
            self._relations_applied = False
        keep = set(self._frames)
        empty: list[int] = []
        for oid, obj in self._objects.items():
            obj["frames"] = [fid for fid in obj.get("frames") or [] if fid in keep]
            if not obj["frames"]:
                empty.append(oid)
        deleted = set(empty)
        for oid in empty:
            self._objects.pop(oid, None)
            self._restored_ids.discard(oid)
            stale = [explicit for explicit, mapped in self._explicit_remap.items() if mapped == oid]
            for explicit in stale:
                self._explicit_remap.pop(explicit, None)
        if deleted:
            self._drop_relations_locked(deleted)

    def _clear_relations_for_locked(self, oid: int) -> None:
        """Drop snippets that mention an object whose geometry just changed."""
        self._objects[oid]["relations"] = []
        for other in self._objects.values():
            other["relations"] = [
                snippet
                for snippet in other.get("relations") or []
                if not _snippet_mentions(snippet, {int(oid)})
            ]
        for frame in self._frames.values():
            frame["relations"] = [
                snippet
                for snippet in frame.get("relations") or []
                if not _snippet_mentions(snippet, {int(oid)})
            ]

    def _drop_relations_locked(self, deleted: set[int]) -> None:
        for obj in self._objects.values():
            obj["relations"] = [
                snippet
                for snippet in obj.get("relations") or []
                if not _snippet_mentions(snippet, deleted)
            ]
        for frame in self._frames.values():
            frame["relations"] = [
                snippet
                for snippet in frame.get("relations") or []
                if not _snippet_mentions(snippet, deleted)
            ]
            frame["objects"] = [
                int(oid) for oid in frame.get("objects") or [] if int(oid) not in deleted
            ]

    def _snapshot_locked(self) -> dict[str, Any]:
        frames = [_copy_record(self._frames[fid]) for fid in sorted(self._frames)]
        objects = [_copy_record(self._objects[oid]) for oid in sorted(self._objects)]
        visibility = [
            [int(frame["frame_id"]), int(oid)]
            for frame in frames
            for oid in frame.get("objects") or []
        ]
        n_caption = sum(1 for frame in frames if frame.get("caption"))
        relation_edges = {
            snippet for obj in objects for snippet in obj.get("relations") or [] if snippet
        }
        return {
            "schema": SCHEMA,
            "source": dict(self._source),
            "stats": {
                "n_frames": len(frames),
                "n_objects": len(objects),
                "n_visibility": len(visibility),
                "n_relation_edges": len(relation_edges),
                "n_frames_with_caption": n_caption,
            },
            "frames": frames,
            "objects": objects,
            "visibility": visibility,
        }


def _copy_record(record: dict[str, Any]) -> dict[str, Any]:
    copied: dict[str, Any] = {}
    for key, value in record.items():
        copied[key] = _copy_value(value)
    return copied


def _copy_value(value: Any) -> Any:
    if isinstance(value, dict):
        return {key: _copy_value(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_copy_value(item) for item in value]
    return value


def _pose_xyz(pose: Any) -> list[float] | None:
    if pose is None:
        return None
    return [float(pose.x), float(pose.y), float(pose.z)]


def _pose_sample(pose: Any) -> list[float] | None:
    xyz = _pose_xyz(pose)
    if xyz is None:
        return None
    orientation = getattr(pose, "orientation", None)
    if orientation is None:
        return xyz
    return [
        xyz[0],
        xyz[1],
        xyz[2],
        float(orientation.x),
        float(orientation.y),
        float(orientation.z),
        float(orientation.w),
    ]


def _quat_angle(left: list[float], right: list[float]) -> float:
    dot = abs(
        float(left[0]) * float(right[0])
        + float(left[1]) * float(right[1])
        + float(left[2]) * float(right[2])
        + float(left[3]) * float(right[3])
    )
    clamped = min(1.0, max(0.0, dot))
    return float(2.0 * np.arccos(clamped))


def _bbox_iou(
    left: tuple[int, int, int, int] | list[int],
    right: tuple[int, int, int, int] | list[int],
) -> float:
    ax1, ay1, ax2, ay2 = (int(left[0]), int(left[1]), int(left[2]), int(left[3]))
    bx1, by1, bx2, by2 = (int(right[0]), int(right[1]), int(right[2]), int(right[3]))
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter <= 0:
        return 0.0
    area_a = max(0, ax2 - ax1) * max(0, ay2 - ay1)
    area_b = max(0, bx2 - bx1) * max(0, by2 - by1)
    union = area_a + area_b - inter
    if union <= 0:
        return 0.0
    return float(inter) / float(union)


def _jpeg_b64(observation: GraphObservation) -> str | None:
    if observation.color is None:
        return None
    try:
        encoded = observation.color.to_jpeg_bytes(quality=80)
    except Exception:
        return None
    if not encoded:
        return None
    return base64.b64encode(encoded).decode("ascii")


def _distance(left: list[float], right: list[float]) -> float:
    dx = float(left[0]) - float(right[0])
    dy = float(left[1]) - float(right[1])
    dz = float(left[2]) - float(right[2])
    return float((dx * dx + dy * dy + dz * dz) ** 0.5)


def _mean_center(old: list[float] | None, new: list[float]) -> list[float]:
    if not old:
        return [float(new[0]), float(new[1]), float(new[2])]
    return [
        (float(old[0]) + float(new[0])) / 2.0,
        (float(old[1]) + float(new[1])) / 2.0,
        (float(old[2]) + float(new[2])) / 2.0,
    ]


def _merge_box(old: list[list[float]] | None, new: list[list[float]]) -> list[list[float]]:
    if not old:
        return [
            [float(new[0][0]), float(new[0][1]), float(new[0][2])],
            [float(new[1][0]), float(new[1][1]), float(new[1][2])],
        ]
    return [
        [
            min(float(old[0][0]), float(new[0][0])),
            min(float(old[0][1]), float(new[0][1])),
            min(float(old[0][2]), float(new[0][2])),
        ],
        [
            max(float(old[1][0]), float(new[1][0])),
            max(float(old[1][1]), float(new[1][1])),
            max(float(old[1][2]), float(new[1][2])),
        ],
    ]


def _edge_snippet(edge: dict[str, Any], labels: dict[int, str]) -> str:
    endpoint_a = edge.get("a")
    endpoint_b = edge.get("b")
    label_a = (
        edge.get("a_label")
        or (labels.get(int(endpoint_a)) if endpoint_a is not None else None)
        or "?"
    )
    label_b = edge.get("b_label") or (
        labels.get(int(endpoint_b)) if endpoint_b is not None else "surface"
    )
    relation = edge.get("type") or "related"
    snippet_a = f"{label_a}-{endpoint_a}" if endpoint_a is not None else str(label_a)
    snippet_b = f"{label_b}-{endpoint_b}" if endpoint_b is not None else str(label_b)
    return f"{snippet_a} {relation} {snippet_b}"


def _snippet_mentions(snippet: str, deleted: set[int]) -> bool:
    for oid in deleted:
        if re.search(rf"-{int(oid)}(?:\s|$)", snippet):
            return True
    return False


def _room_from_objects(
    objects: dict[int, dict[str, Any]], visible: list[int]
) -> dict[str, Any] | None:
    for oid in visible:
        room = (objects.get(oid) or {}).get("room")
        if room:
            return dict(room)
    return None


def _scale_uv(
    uv: tuple[int, int],
    color_hw: tuple[int, ...],
    depth_hw: tuple[int, ...],
) -> tuple[int, int]:
    color_h, color_w = int(color_hw[0]), int(color_hw[1])
    depth_h, depth_w = int(depth_hw[0]), int(depth_hw[1])
    if color_w <= 0 or color_h <= 0:
        return uv
    u = int(np.clip(round(uv[0] * depth_w / color_w), 0, max(depth_w - 1, 0)))
    v = int(np.clip(round(uv[1] * depth_h / color_h), 0, max(depth_h - 1, 0)))
    return u, v


def _pick_frames(ids: list[int], k: int) -> list[int]:
    if len(ids) <= k:
        return ids
    pick = {ids[0], ids[len(ids) // 2], ids[-1]}
    for frame_id in ids:
        if len(pick) >= k:
            break
        pick.add(frame_id)
    return sorted(pick)[:k]
