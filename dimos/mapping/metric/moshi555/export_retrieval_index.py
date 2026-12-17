#!/usr/bin/env python3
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

"""Export a retrieval JSON index after moshi-aligned graph build (SceneMemory artifacts).

Stage: after Relations / when objects.json + relations.json + scene-both.json exist.

Output schema (JSON):
  {
    "source": {...},
    "frames": [
      {
        "frame_id": int,          # scheduled observation index
        "t": float | null,        # seconds if known
        "caption": str | null,    # optional sidecar
        "objects": [oid, ...],    # object ids visible in this frame
        "room": {"id", "name"} | null,
        "relations": ["chair-1 on floor", ...],
        "object_regions": {oid: [region_id, ...]}
      },
      ...
    ],
    "objects": [
      {
        "id", "label", "kind",
        "room": {...} | null,
        "frames": [frame_id, ...],   # visibility
        "relations": [...],
        "views": [...]               # from object-views.json if present
      },
      ...
    ],
    "visibility": [[frame_id, object_id], ...]  # flat pairs
  }

Presets:
  --preset moshi555
  --preset openeqa-aligned --episode 157-scannet-scene0015_00
"""

from __future__ import annotations

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

from dimos.mapping.metric.moshi555.paths import dimos_data, eqa_out, objects_dir, places_scene

DATA = dimos_data()


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _normalize_edges(raw: dict) -> list[dict]:
    """Accept moshi (subject/relation/object) and aligned (type/a/b) edge schemas."""
    edges = raw.get("edges") or []
    out = []
    for e in edges:
        if "relation" in e or "subject" in e:
            out.append(
                {
                    "type": e.get("relation") or e.get("type") or "related",
                    "a": e.get("subject"),
                    "b": e.get("object"),
                    "a_label": e.get("subject_label"),
                    "b_label": e.get("object_label"),
                    "share": e.get("share"),
                }
            )
        else:
            out.append(
                {
                    "type": e.get("type") or "related",
                    "a": e.get("a"),
                    "b": e.get("b"),
                    "a_label": e.get("a_label"),
                    "b_label": e.get("b_label"),
                    "share": e.get("share"),
                }
            )
    return out


def _edge_snippet(e: dict, labels: dict[int, str]) -> str:
    a, b = e.get("a"), e.get("b")
    la = e.get("a_label") or (labels.get(int(a)) if a is not None else None) or "?"
    lb = e.get("b_label") or (labels.get(int(b)) if b is not None else "surface")
    rel = e.get("type") or "related"
    a_s = f"{la}-{a}" if a is not None else la
    b_s = f"{lb}-{b}" if b is not None else lb
    return f"{a_s} {rel} {b_s}"


def _room_maps(scene: dict) -> tuple[dict[int, dict], dict[int, int]]:
    """place_id → room info; object_id → place_id."""
    rooms = scene.get("rooms") or []
    place_to_room: dict[int, dict] = {}
    for room in rooms:
        rid = int(room["id"])
        info = {"id": rid, "name": room.get("name") or f"room_{rid}"}
        place_ids = room.get("places") or room.get("place_ids") or []
        for pid in place_ids:
            place_to_room[int(pid)] = info
        # some scenes list objects on the room directly
    object_place_raw = scene.get("object_place") or {}
    object_to_place = {int(k): int(v) for k, v in object_place_raw.items()}
    # if room.objects present, prefer that for object→room
    object_to_room: dict[int, dict] = {}
    for room in rooms:
        info = {"id": int(room["id"]), "name": room.get("name") or f"room_{room['id']}"}
        for oid in room.get("objects") or []:
            object_to_room[int(oid)] = info
    for oid, pid in object_to_place.items():
        if oid not in object_to_room and pid in place_to_room:
            object_to_room[oid] = place_to_room[pid]
    return object_to_room, object_to_place


def _captions_by_time(captions_path: Path | None) -> list[tuple[float, str]]:
    if captions_path is None or not captions_path.is_file():
        return []
    data = _load_json(captions_path)
    rows: list[tuple[float, str]] = []
    if isinstance(data, dict) and "frames" in data:
        frames = data["frames"]
        if isinstance(frames, dict):
            for v in frames.values():
                if isinstance(v, dict) and "t" in v and "caption" in v:
                    rows.append((float(v["t"]), str(v["caption"])))
        elif isinstance(frames, list):
            for v in frames:
                if "t" in v and "caption" in v:
                    rows.append((float(v["t"]), str(v["caption"])))
    rows.sort()
    return rows


def _caption_near(t: float | None, captions: list[tuple[float, str]], tol: float = 2.0) -> str | None:
    if t is None or not captions:
        return None
    best = min(captions, key=lambda x: abs(x[0] - t))
    if abs(best[0] - t) <= tol:
        return best[1]
    return None


def _frame_time_hints(records: list[dict], views: dict | None) -> dict[int, float]:
    """Best-effort map scheduled frame index → time (seconds)."""
    times: dict[int, list[float]] = defaultdict(list)
    if views:
        for _oid, entries in views.items():
            if not isinstance(entries, list):
                continue
            for ent in entries:
                if isinstance(ent, dict) and "i" in ent and "t" in ent:
                    times[int(ent["i"])].append(float(ent["t"]))
    for rec in records:
        # OpenEQA-aligned / moshi: obs_regions are [i, regions]; no t there
        # track rows sometimes [i, ...] without t
        if "obs_regions" in rec:
            pass
        # visits are time ranges, not per-frame
    # Prefer views; else leave missing (caller may estimate)
    return {i: float(sum(vs) / len(vs)) for i, vs in times.items() if vs}


def export_retrieval_index(
    *,
    objects_dir: Path,
    places_scene: Path,
    out_path: Path,
    captions_path: Path | None = None,
    views_path: Path | None = None,
    masks_dir: Path | None = None,
    source: dict | None = None,
    hz: float | None = None,
    t0: float | None = None,
) -> dict:
    objects_path = objects_dir / "objects.json"
    relations_path = objects_dir / "relations.json"
    if not objects_path.is_file():
        raise FileNotFoundError(objects_path)
    if not places_scene.is_file():
        raise FileNotFoundError(places_scene)

    payload = _load_json(objects_path)
    records = payload["records"] if isinstance(payload, dict) and "records" in payload else payload
    relations_raw = _load_json(relations_path) if relations_path.is_file() else {"edges": []}
    edges = _normalize_edges(relations_raw if isinstance(relations_raw, dict) else {"edges": relations_raw})
    scene = _load_json(places_scene)
    object_to_room, _object_to_place = _room_maps(scene)
    labels = {int(r["id"]): str(r.get("label") or "?") for r in records}

    views = None
    vp = views_path or (objects_dir / "object-views.json")
    if vp.is_file():
        views = _load_json(vp)
        if not isinstance(views, dict):
            views = None

    captions = _captions_by_time(captions_path)
    time_hints = _frame_time_hints(records, views)

    # object → frames + regions; frame → objects
    obj_frames: dict[int, list[int]] = {}
    frame_objects: dict[int, set[int]] = defaultdict(set)
    frame_regions: dict[int, dict[int, list[int]]] = defaultdict(dict)

    for rec in records:
        oid = int(rec["id"])
        seen: list[int] = []
        for item in rec.get("obs_regions") or []:
            if not item:
                continue
            fi = int(item[0])
            regions = [int(x) for x in (item[1] if len(item) > 1 else [])]
            seen.append(fi)
            frame_objects[fi].add(oid)
            if regions:
                frame_regions[fi][oid] = regions
        # fallback: track indices
        if not seen:
            for item in rec.get("track") or []:
                if item:
                    fi = int(item[0])
                    seen.append(fi)
                    frame_objects[fi].add(oid)
        obj_frames[oid] = sorted(set(seen))

    # estimate missing times: if hz+t0 given, t = t0 + i/hz
    def frame_t(fi: int) -> float | None:
        if fi in time_hints:
            return time_hints[fi]
        if hz and hz > 0 and t0 is not None:
            return float(t0) + float(fi) / float(hz)
        return None

    # relation snippets per object / per frame
    obj_rel: dict[int, list[str]] = defaultdict(list)
    for e in edges:
        snip = _edge_snippet(e, labels)
        for key in ("a", "b"):
            v = e.get(key)
            if v is not None:
                obj_rel[int(v)].append(snip)

    def room_for_objects(oids: set[int]) -> dict | None:
        votes: Counter = Counter()
        names: dict[int, str] = {}
        for oid in oids:
            room = object_to_room.get(oid)
            if not room:
                continue
            votes[room["id"]] += 1
            names[room["id"]] = room["name"]
        if not votes:
            return None
        rid = votes.most_common(1)[0][0]
        return {"id": int(rid), "name": names[rid]}

    frames_out = []
    visibility: list[list[int]] = []
    for fi in sorted(frame_objects):
        oids = frame_objects[fi]
        t = frame_t(fi)
        # relations where both endpoints are visible in this frame
        rels = []
        for e in edges:
            a, b = e.get("a"), e.get("b")
            endpoints = [int(x) for x in (a, b) if x is not None]
            if endpoints and all(x in oids for x in endpoints):
                rels.append(_edge_snippet(e, labels))
        frame_entry = {
            "frame_id": fi,
            "t": t,
            "caption": _caption_near(t, captions),
            "objects": sorted(oids),
            "room": room_for_objects(oids),
            "relations": rels[:32],
            "object_regions": {str(k): v for k, v in sorted(frame_regions.get(fi, {}).items())},
        }
        if masks_dir is not None:
            # optional existence flags for mask files (moshi: panoptic-{seg}-{index:06d}.npz;
            # aligned: panoptic-{i:05d}.npz)
            aligned = masks_dir / f"panoptic-{fi:05d}.npz"
            frame_entry["mask_exists"] = aligned.is_file() or any(
                masks_dir.glob(f"panoptic-*-*{fi:06d}.npz")
            )
        frames_out.append(frame_entry)
        for oid in oids:
            visibility.append([fi, oid])

    objects_out = []
    for rec in records:
        oid = int(rec["id"])
        objects_out.append(
            {
                "id": oid,
                "label": rec.get("label"),
                "kind": rec.get("kind"),
                "center": rec.get("center"),
                "room": object_to_room.get(oid),
                "frames": obj_frames.get(oid, []),
                "relations": obj_rel.get(oid, [])[:32],
                "views": (views or {}).get(str(oid)) or (views or {}).get(oid) or [],
                "first_seen": rec.get("first_seen"),
                "last_seen": rec.get("last_seen"),
            }
        )

    index = {
        "schema": "dimos.retrieval_index.v1",
        "source": source
        or {
            "objects_dir": str(objects_dir),
            "places_scene": str(places_scene),
            "captions": str(captions_path) if captions_path else None,
            "views": str(vp) if vp.is_file() else None,
            "masks_dir": str(masks_dir) if masks_dir else None,
        },
        "stats": {
            "n_frames": len(frames_out),
            "n_objects": len(objects_out),
            "n_visibility": len(visibility),
            "n_relation_edges": len(edges),
            "n_frames_with_caption": sum(1 for f in frames_out if f.get("caption")),
        },
        "frames": frames_out,
        "objects": objects_out,
        "visibility": visibility,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(index, indent=2), encoding="utf-8")
    return index


def resolve_preset(args: argparse.Namespace) -> dict:
    if args.preset == "moshi555":
        objs = objects_dir()
        places = places_scene()
        captions = eqa_out() / "framepack-dt4-e512.captions.json"
        masks = DATA / "viewers/moshi-livox-full-2cm/temporal/masks"
        out = Path(args.out) if args.out else eqa_out() / "retrieval_index.json"
        return dict(
            objects_dir=objs,
            places_scene=places,
            captions_path=captions if captions.is_file() else None,
            masks_dir=masks if masks.is_dir() else None,
            out_path=out,
            hz=3.0,
            t0=1.0,
            source={"kind": "moshi555", "objects_dir": str(objs)},
        )
    if args.preset in ("openeqa-aligned", "openeqa-optimized"):
        if not args.episode:
            raise SystemExit(f"--episode required for {args.preset} (e.g. 157-scannet-scene0015_00)")
        kind = "openeqa-moshi-aligned" if args.preset == "openeqa-aligned" else "openeqa-moshi-optimized"
        root = DATA / "runs/metric-map" / kind / "work" / args.episode
        objs = root / "moshi-objects"
        places = root / "moshi-places/scene-both.json"
        out = Path(args.out) if args.out else root / "retrieval_index.json"
        return dict(
            objects_dir=objs,
            places_scene=places,
            captions_path=Path(args.captions) if args.captions else None,
            masks_dir=None,
            out_path=out,
            hz=3.0,
            t0=0.0,
            source={"kind": kind, "episode": args.episode, "root": str(root)},
        )
    # manual paths
    if not args.objects_dir or not args.places_scene:
        raise SystemExit("provide --preset or both --objects-dir and --places-scene")
    return dict(
        objects_dir=Path(args.objects_dir),
        places_scene=Path(args.places_scene),
        captions_path=Path(args.captions) if args.captions else None,
        masks_dir=Path(args.masks_dir) if args.masks_dir else None,
        out_path=Path(args.out) if args.out else Path(args.objects_dir) / "retrieval_index.json",
        hz=args.hz,
        t0=args.t0,
        source={"kind": "manual"},
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--preset", choices=("moshi555", "openeqa-aligned", "openeqa-optimized"))
    ap.add_argument("--episode", default="", help="OpenEQA aligned episode folder name")
    ap.add_argument("--objects-dir", type=Path)
    ap.add_argument("--places-scene", type=Path)
    ap.add_argument("--captions", type=Path)
    ap.add_argument("--masks-dir", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--hz", type=float, default=None)
    ap.add_argument("--t0", type=float, default=None)
    args = ap.parse_args()
    cfg = resolve_preset(args)
    index = export_retrieval_index(**cfg)
    stats = index["stats"]
    print(
        f"wrote {cfg['out_path']}  frames={stats['n_frames']} objects={stats['n_objects']} "
        f"visibility={stats['n_visibility']} captions={stats['n_frames_with_caption']}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
