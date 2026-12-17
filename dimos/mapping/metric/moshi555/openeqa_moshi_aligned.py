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

"""OpenEQA ScanNet → moshi555-aligned build + per-stage profile.

Coupling: OpenEQA tar → SceneSync (rgb/depth/pose) → moshi stages:
  SegMasks → ObjAssoc/ObjGraph → (Absence ∥ ObjFeats ∥ Places) → Relations

Does NOT use WindowMap/Fragments. Streams frames from tar (no full RGB dump).
Subsample at HZ=3 (every 10th @30Hz). Clean intermediates per episode.

Artifacts under ``DIMOS_DATA/runs/metric-map/openeqa-moshi-aligned/``.
"""

from __future__ import annotations

import json
import os
import resource
import shutil
import time
import traceback
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from dimos.mapping.metric.moshi555.export_retrieval_index import export_retrieval_index
from dimos.mapping.metric.moshi555.paths import dimos_data, openeqa_aligned_out, openeqa_tars

DATA = dimos_data()
OUT = openeqa_aligned_out()
TARS = openeqa_tars()
SELECTED = DATA / "runs/metric-map/openeqa-profile5/selected_episodes.json"
PRIOR = DATA / "runs/metric-map/openeqa-profile5/bottleneck_summary.json"

os.environ.setdefault("HF_HOME", str(DATA / "cache/huggingface"))
os.environ.setdefault("DIMOS_DATA", str(DATA))
_lib = "/home/wms/micromamba/envs/dimos-tools/lib"
_prev = os.environ.get("LD_LIBRARY_PATH", "")
if _lib not in _prev.split(":"):
    os.environ["LD_LIBRARY_PATH"] = _lib + ((":" + _prev) if _prev else "")

# Moshi-like schedule: OpenEQA ScanNet is 30 Hz → stride 10 ≈ 3 Hz
SRC_FPS = 30.0
HZ = 3.0
STRIDE = int(round(SRC_FPS / HZ))  # 10
VOXEL = 0.10
MIN_BOX_POINTS = 30
MIN_OBS = 3
MIN_OVERLAP = 0.25
ONEFORMER = "shi-labs/oneformer_coco_swin_large"
# Cap frames per episode for disk/time (full 3Hz on 20s = 60). Allow all 60.
MAX_FRAMES = 60
# Skip SAM (moshi optional); panoptic-only like objects path
AGENTS = {"person"}
FIXED_THINGS = {"toilet", "sink", "oven", "refrigerator"}
LOOSE_STUFF = {
    "paper-merged",
    "cardboard",
    "pillow",
    "blanket",
    "towel",
    "food-other-merged",
    "fruit",
    "flower",
}
ANCHOR = {"door-stuff", "window-other", "window-blind"}


def rss_gb() -> float:
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / (1024 * 1024)


def dir_gb(path: Path) -> float:
    if not path.exists():
        return 0.0
    if path.is_file():
        return path.stat().st_size / (1024**3)
    total = 0
    for f in path.rglob("*"):
        if f.is_file():
            try:
                total += f.stat().st_size
            except OSError:
                pass
    return total / (1024**3)


def depth_m(scene, frame) -> np.ndarray:
    d = scene.depth(frame).data.astype(np.float32) / 1000.0
    d[(d < 0.4) | (d > 5.0)] = 0.0
    return d


def rgb_pil(scene, frame) -> Image.Image:
    bgr = scene.color(frame).data
    return Image.fromarray(bgr[:, :, ::-1])


def role_of(name: str, things: set[str]) -> str:
    if name in ANCHOR:
        return "anchor"
    if name in things - FIXED_THINGS or name in LOOSE_STUFF:
        return "movable"
    return "static"


def voxels(points: np.ndarray) -> set[tuple[int, int, int]]:
    keys = np.unique(np.floor(points / VOXEL).astype(np.int64), axis=0)
    return {tuple(k) for k in keys.tolist()}


class StageTimer:
    def __init__(self) -> None:
        self.stages: dict[str, dict] = {}
        self.peak_rss = 0.0

    def run(self, name: str, fn, *, output_path: Path | None = None):
        t0 = time.perf_counter()
        result = fn()
        wall = time.perf_counter() - t0
        self.peak_rss = max(self.peak_rss, rss_gb())
        out_gb = dir_gb(output_path) if output_path else 0.0
        self.stages[name] = {"wall_s": wall, "output_gb": out_gb, "peak_rss_gb": self.peak_rss}
        print(f"  [{name}] {wall:.2f}s  out={out_gb*1024:.1f}MB  rss={self.peak_rss:.2f}GB", flush=True)
        return result


def build_segmasks(scene, frames, mask_dir: Path, model_bundle) -> list[dict]:
    """2D OneFormer panoptic → moshi-like panoptic-*.npz"""
    import torch

    processor, model, id2label, things = model_bundle
    mask_dir.mkdir(parents=True, exist_ok=True)
    metas = []
    device = next(model.parameters()).device
    with torch.inference_mode():
        for i, frame in enumerate(frames):
            path = mask_dir / f"panoptic-{i:05d}.npz"
            rgb = rgb_pil(scene, frame)
            if path.exists():
                with np.load(path) as f:
                    metas.append(
                        {
                            "i": i,
                            "t": float(frame.t),
                            "path": str(path),
                            "n_regions": int(len(f["region"])),
                            "inference_s": float(f["inference_s"]) if "inference_s" in f.files else None,
                        }
                    )
                continue
            t0 = time.perf_counter()
            inputs = processor(images=rgb, task_inputs=["panoptic"], return_tensors="pt")
            inputs = {k: v.to(device) if hasattr(v, "to") else v for k, v in inputs.items()}
            with torch.autocast("cuda", dtype=torch.float16, enabled=device.type == "cuda"):
                prediction = model(**inputs)
            result = processor.post_process_panoptic_segmentation(
                prediction, target_sizes=[(rgb.height, rgb.width)], threshold=0.45
            )[0]
            canvas = np.asarray(result["segmentation"].cpu())
            regions = result["segments_info"]
            inf_s = time.perf_counter() - t0
            np.savez_compressed(
                path,
                ids=canvas.astype(np.int16),
                region=[x["id"] for x in regions],
                labels=[id2label[x["label_id"]] for x in regions],
                scores=[x["score"] for x in regions],
                inference_s=inf_s,
            )
            metas.append({"i": i, "t": float(frame.t), "path": str(path), "n_regions": len(regions), "inference_s": inf_s})
            if i % 10 == 0:
                print(f"    seg {i}/{len(frames)} regions={len(regions)} {inf_s:.2f}s", flush=True)
    return metas


def load_oneformer():
    import torch
    from transformers import OneFormerForUniversalSegmentation, OneFormerProcessor

    t0 = time.perf_counter()
    processor = OneFormerProcessor.from_pretrained(ONEFORMER)
    processor.image_processor.size = {"shortest_edge": 480, "longest_edge": 860}
    model = (
        OneFormerForUniversalSegmentation.from_pretrained(ONEFORMER, torch_dtype=torch.float16)
        .eval()
        .cuda()
    )
    meta = processor.image_processor.metadata
    id2label = {int(k): v for k, v in meta.items() if str(k).isdigit()}
    things = {id2label[i] for i in meta["thing_ids"]}
    load_s = time.perf_counter() - t0
    print(f"  OneFormer loaded in {load_s:.1f}s", flush=True)
    return processor, model, id2label, things, load_s


def build_objects(scene, frames, mask_dir: Path, things: set[str], out_dir: Path) -> dict:
    """Lift panoptic masks → voxel associate → objects.json + object-voxels.npz (moshi ObjAssoc)."""
    from dimos.mapping.metric.fragments import lift_mask

    kinds = {}
    for name in things | FIXED_THINGS | LOOSE_STUFF | ANCHOR:
        role = role_of(name, things)
        if role == "static" and name not in FIXED_THINGS:
            continue
        kinds[name] = "agent" if name in AGENTS else ("anchor" if role == "anchor" else "object")

    # fragment store: list of {label, kind, voxels, obs, labels Counter}
    fragments: list[dict] = []

    def overlap_score(vox_new: set, frag: dict) -> float:
        if not vox_new or not frag["voxels"]:
            return 0.0
        inter = len(vox_new & frag["voxels"])
        return inter / len(vox_new)

    for i, frame in enumerate(frames):
        path = mask_dir / f"panoptic-{i:05d}.npz"
        if not path.exists():
            continue
        with np.load(path) as f:
            ids = f["ids"]
            labels = dict(zip(f["region"].tolist(), f["labels"].tolist(), strict=True))
            scores = dict(zip(f["region"].tolist(), f["scores"].tolist(), strict=True))
        depth = depth_m(scene, frame)
        pose = np.asarray(frame.pose, dtype=np.float64)
        t = float(frame.t)
        for region, label in labels.items():
            kind = kinds.get(label)
            if kind is None:
                continue
            mask = cv2.erode((ids == region).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            pts = lift_mask(
                mask,
                depth,
                scene.depth_intrinsic,
                scene.color_intrinsic,
                pose,
                scene.depth_extrinsic,
                scene.color_extrinsic,
            )
            if len(pts) < MIN_BOX_POINTS:
                continue
            vox = voxels(pts)
            box = np.percentile(pts, [5, 95], axis=0)
            center = np.median(pts, axis=0)
            # associate
            best_k, best_s = None, 0.0
            for k, frag in enumerate(fragments):
                if frag["kind"] == "agent" or kind == "agent":
                    # agents: centroid gate
                    if frag["label"] != label:
                        continue
                    d = float(np.linalg.norm(center - frag["center"]))
                    if d < 1.0 and (t - frag["last_t"]) < 2.0:
                        score = 1.0 / (1.0 + d)
                        if score > best_s:
                            best_k, best_s = k, score
                else:
                    if frag["label"] != label and label not in frag["labels"]:
                        # allow confusable soft match only via voxel
                        pass
                    s = overlap_score(vox, frag)
                    if frag["label"] == label and s >= MIN_OVERLAP and s > best_s:
                        best_k, best_s = k, s
            ob = dict(i=i, t=t, box=box, center=center, n=len(pts), regions=[int(region)], score=float(scores[region]))
            if best_k is None:
                fragments.append(
                    dict(
                        label=label,
                        kind=kind,
                        labels=Counter({label: 1}),
                        voxels=vox,
                        center=center,
                        last_t=t,
                        obs=[ob],
                    )
                )
            else:
                frag = fragments[best_k]
                frag["voxels"] |= vox
                frag["labels"][label] += 1
                frag["center"] = 0.7 * frag["center"] + 0.3 * center
                frag["last_t"] = t
                frag["obs"].append(ob)

    records = []
    solid = {}
    for fid, frag in enumerate(fragments):
        if len(frag["obs"]) < MIN_OBS and frag["kind"] != "agent":
            continue
        label = frag["labels"].most_common(1)[0][0]
        obs = frag["obs"]
        rec = dict(
            id=len(records),
            label=label,
            kind=frag["kind"],
            first_seen=round(obs[0]["t"], 3),
            last_seen=round(obs[-1]["t"], 3),
            confirmed_t=round(obs[min(MIN_OBS - 1, len(obs) - 1)]["t"], 3),
            visits=len(obs),
            observations=len(obs),
            center=np.round(frag["center"], 3).tolist(),
        )
        if frag["kind"] == "agent":
            rec["trajectory"] = [[round(o["t"], 2), *np.round(o["center"], 3).tolist()] for o in obs]
        else:
            v = np.array(list(frag["voxels"]), float)
            if len(v) == 0:
                continue
            rec["box"] = np.round([v.min(axis=0) * VOXEL, (v.max(axis=0) + 1) * VOXEL], 3).tolist()
            solid[str(rec["id"])] = v.astype(np.int32)
            total = sum(frag["labels"].values())
            rec["label_votes"] = {k: round(v / total, 2) for k, v in frag["labels"].most_common(3)}
            rec["obs_regions"] = [[o["i"], o["regions"]] for o in obs]
        records.append(rec)

    out_dir.mkdir(parents=True, exist_ok=True)
    objects_path = out_dir / "objects.json"
    voxels_path = out_dir / "object-voxels.npz"
    summary = dict(
        n_fragments=len(fragments),
        n_persistent=len(records),
        labels=dict(Counter(r["label"] for r in records)),
        kinds=dict(Counter(r["kind"] for r in records)),
        params=dict(voxel_m=VOXEL, min_obs=MIN_OBS, min_overlap=MIN_OVERLAP, hz=HZ, stride=STRIDE),
    )
    objects_path.write_text(json.dumps(dict(summary=summary, records=records), indent=1), encoding="utf-8")
    if solid:
        np.savez_compressed(voxels_path, voxel=VOXEL, **solid)
    else:
        np.savez_compressed(voxels_path, voxel=VOXEL)
    return summary


def build_absence(scene, frames, objects_dir: Path) -> dict:
    """Khronos-style presence via depth rays at object centers (simplified)."""
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    records = []
    for rec in objs:
        if rec["kind"] == "agent":
            continue
        center = np.array(rec["center"], dtype=np.float64)
        timeline = []
        for frame in frames:
            pose = np.asarray(frame.pose, dtype=np.float64)
            cam = np.linalg.inv(pose)
            p = cam[:3, :3] @ center + cam[:3, 3]
            if p[2] < 0.4 or p[2] > 5.0:
                timeline.append([round(float(frame.t), 3), "?"])
                continue
            # project with depth intrinsics (approx: treat pose as depth camera)
            K = scene.depth_intrinsic
            u = int(round(K[0, 0] * p[0] / p[2] + K[0, 2]))
            v = int(round(K[1, 1] * p[1] / p[2] + K[1, 2]))
            depth = depth_m(scene, frame)
            h, w = depth.shape
            if not (0 <= u < w and 0 <= v < h):
                timeline.append([round(float(frame.t), 3), "?"])
                continue
            z = float(depth[v, u])
            if z <= 0:
                timeline.append([round(float(frame.t), 3), "?"])
            elif z < p[2] - 0.25:
                timeline.append([round(float(frame.t), 3), "absent"])
            else:
                timeline.append([round(float(frame.t), 3), "present"])
        states = [s for _, s in timeline if s != "?"]
        final = states[-1] if states else "unknown"
        records.append(dict(id=rec["id"], label=rec["label"], timeline=timeline, final=final, rays=len(timeline)))
    path = objects_dir / "presence.json"
    path.write_text(json.dumps(dict(records=records), indent=1), encoding="utf-8")
    return dict(n=len(records))


def build_features(scene, frames, mask_dir: Path, objects_dir: Path, model_bundle) -> dict:
    """ObjFeats: OneFormer query embeddings aggregated per object (moshi _moshi_features analogue)."""
    import torch
    import torch.nn.functional as F

    processor, model, id2label, _things = model_bundle
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    static = [r for r in objs if r["kind"] != "agent" and "obs_regions" in r]
    if not static:
        np.savez_compressed(objects_dir / "object-features.npz", ids=np.zeros(0, np.int32))
        return dict(n=0)

    # frames needed
    needed = sorted({int(obs[0]) for r in static for obs in r["obs_regions"]})
    device = next(model.parameters()).device
    # per-frame region → query embedding
    frame_feats: dict[int, dict[int, np.ndarray]] = {}
    with torch.inference_mode():
        for i in needed:
            if i >= len(frames):
                continue
            frame = frames[i]
            rgb = rgb_pil(scene, frame)
            inputs = processor(images=rgb, task_inputs=["panoptic"], return_tensors="pt")
            inputs = {k: v.to(device) if hasattr(v, "to") else v for k, v in inputs.items()}
            with torch.autocast("cuda", dtype=torch.float16, enabled=device.type == "cuda"):
                out = model(**inputs)
            queries = F.normalize(out.transformer_decoder_object_queries[0].float(), dim=-1).cpu().numpy()
            masks = out.masks_queries_logits[0].float().sigmoid().cpu().numpy()
            path = mask_dir / f"panoptic-{i:05d}.npz"
            if not path.exists():
                continue
            with np.load(path) as f:
                ids = f["ids"]
                regions = f["region"].tolist()
            # match region id to best query by soft IoU on downsampled mask
            H, W = ids.shape
            mh, mw = masks.shape[-2:]
            mapping = {}
            for ri, region in enumerate(regions):
                target = (ids == region).astype(np.float32)
                target_r = cv2.resize(target, (mw, mh), interpolation=cv2.INTER_AREA)
                if target_r.sum() < 1:
                    continue
                # pick query with max soft IoU approx via mask sum product
                scores = []
                for q in range(masks.shape[0]):
                    m = masks[q]
                    inter = float((m * target_r).sum())
                    union = float(m.sum() + target_r.sum() - inter) + 1e-6
                    scores.append(inter / union)
                qid = int(np.argmax(scores))
                mapping[int(region)] = queries[qid]
            frame_feats[i] = mapping

    ids = []
    means = []
    latests = []
    class_names = sorted({r["label"] for r in static})
    for r in static:
        embs = []
        for fi, regions in r["obs_regions"]:
            fmap = frame_feats.get(int(fi), {})
            for region in regions:
                if int(region) in fmap:
                    embs.append(fmap[int(region)])
        if not embs:
            continue
        stack = np.stack(embs, axis=0)
        ids.append(r["id"])
        means.append(stack.mean(axis=0))
        latests.append(stack[-1])
    if not ids:
        np.savez_compressed(objects_dir / "object-features.npz", ids=np.zeros(0, np.int32))
        return dict(n=0, n_frames=len(needed))
    np.savez_compressed(
        objects_dir / "object-features.npz",
        ids=np.array(ids, np.int32),
        feature_mean=np.stack(means).astype(np.float32),
        feature_latest=np.stack(latests).astype(np.float32),
        class_names=np.array(class_names),
    )
    return dict(n=len(ids), n_frames=len(needed), n_classes=len(class_names))


def build_places(scene, frames, objects_dir: Path, places_dir: Path) -> dict:
    """Depth-only places (moshi --source depth analogue) via library extract_places."""
    from dimos.mapping.metric.fragments import unproject_depth
    from dimos.mapping.metric.places import extract_places

    places_dir.mkdir(parents=True, exist_ok=True)
    # accumulate surface + free-space segments (camera → hit)
    surfaces = []
    segments = []
    traj = []
    for frame in frames[::2]:  # half rate for places to save time
        pose = np.asarray(frame.pose, dtype=np.float64)
        depth = depth_m(scene, frame)
        pts = unproject_depth(depth, scene.depth_intrinsic, pose, scene.depth_extrinsic)
        if len(pts) == 0:
            continue
        # subsample surface
        if len(pts) > 20000:
            pts = pts[:: max(1, len(pts) // 20000)]
        surfaces.append(pts)
        origin = pose[:3, 3]
        # rays: origin to point, stop slightly before hit
        direction = pts - origin
        length = np.linalg.norm(direction, axis=1, keepdims=True)
        length = np.maximum(length, 1e-6)
        ends = origin + direction * ((length - 0.15) / length)
        segs = np.stack([np.repeat(origin[None, :], len(ends), axis=0), ends], axis=1)
        segments.append(segs)
        traj.append(origin)

    if not surfaces:
        scene_path = places_dir / "scene-both.json"
        scene_path.write_text(json.dumps(dict(places=[], rooms=[], object_place={}, floor_z=0.0), indent=1))
        return dict(n_places=0, n_edges=0)

    surface = np.concatenate(surfaces, axis=0)
    segs = np.concatenate(segments, axis=0)
    if len(segs) > 80000:
        segs = segs[:: max(1, len(segs) // 80000)]
    camera = traj[len(traj) // 2]
    places, edges, archived = extract_places(
        surface,
        segs,
        camera,
        clearance_m=0.25,
        window_radius_m=12.0,
        voxel_m=0.10,
    )
    # attach objects to nearest place
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    object_place = {}
    if len(places):
        for r in objs:
            if r["kind"] == "agent":
                continue
            c = np.array(r["center"])
            d = np.linalg.norm(places - c[None, :], axis=1)
            object_place[str(r["id"])] = int(np.argmin(d))
    # simple rooms: one room if few places
    rooms = [dict(id=0, name="room_0", place_ids=list(range(len(places))))]
    place_records = [
        dict(id=i, xyz=np.round(p, 3).tolist(), room=0) for i, p in enumerate(places)
    ]
    floor_z = float(np.percentile(surface[:, 2], 5)) if len(surface) else 0.0
    scene_obj = dict(
        places=place_records,
        rooms=rooms,
        edges=np.asarray(edges, dtype=np.int32).tolist() if len(edges) else [],
        object_place=object_place,
        floor_z=floor_z,
        archived_places=int(len(archived)),
        source="depth",
    )
    (places_dir / "scene-both.json").write_text(json.dumps(scene_obj, indent=1), encoding="utf-8")
    np.savez_compressed(places_dir / "places.npz", places=places.astype(np.float32), edges=edges.astype(np.int32))
    return dict(n_places=len(places), n_edges=int(len(edges)), n_objects_linked=len(object_place))


def build_relations(objects_dir: Path, places_dir: Path) -> dict:
    """on/inside edges from boxes (DovSG-style simplified)."""
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    static = [r for r in objs if r["kind"] != "agent" and "box" in r]
    edges = []
    containers = {"cardboard", "refrigerator", "backpack", "handbag", "suitcase", "bowl", "cup", "sink", "oven"}
    for a in static:
        ba = np.array(a["box"])
        a_bottom = ba[0, 2]
        a_top = ba[1, 2]
        for b in static:
            if a["id"] == b["id"]:
                continue
            bb = np.array(b["box"])
            # on: a sits above b, xy overlap
            xy_overlap = (
                min(ba[1, 0], bb[1, 0]) > max(ba[0, 0], bb[0, 0])
                and min(ba[1, 1], bb[1, 1]) > max(ba[0, 1], bb[0, 1])
            )
            if xy_overlap and abs(a_bottom - bb[1, 2]) < 0.25 and a_bottom >= bb[1, 2] - 0.05:
                edges.append(dict(type="on", a=a["id"], b=b["id"]))
            # inside
            if b["label"] in containers:
                vol_b = float(np.prod(np.maximum(bb[1] - bb[0], 1e-6)))
                vol_a = float(np.prod(np.maximum(ba[1] - ba[0], 1e-6)))
                if vol_b <= 1.0 and vol_a < 0.5 * vol_b:
                    if np.all(ba[0] >= bb[0] - 0.05) and np.all(ba[1] <= bb[1] + 0.05):
                        edges.append(dict(type="inside", a=a["id"], b=b["id"]))
    path = objects_dir / "relations.json"
    path.write_text(json.dumps(dict(edges=edges), indent=1), encoding="utf-8")
    # touch places scene for SceneMemory shape
    scene_path = places_dir / "scene-both.json"
    if scene_path.exists():
        scene = json.loads(scene_path.read_text(encoding="utf-8"))
        scene["n_relation_edges"] = len(edges)
        scene_path.write_text(json.dumps(scene, indent=1), encoding="utf-8")
    return dict(n_edges=len(edges))


def profile_episode(ep: dict, model_state) -> dict:
    from dimos.mapping.metric.sync import SceneSync

    tar = TARS / ep["tar"]
    ep_out = OUT / "work" / ep["episode"]
    if ep_out.exists():
        shutil.rmtree(ep_out, ignore_errors=True)
    masks = ep_out / "masks"
    objects_dir = ep_out / "moshi-objects"
    places_dir = ep_out / "moshi-places"
    objects_dir.mkdir(parents=True, exist_ok=True)
    places_dir.mkdir(parents=True, exist_ok=True)

    timer = StageTimer()
    result = {
        "episode": ep["episode"],
        "tar_gb": ep["size_gb"],
        "duration_s": ep["duration_s_est"],
        "hz": HZ,
        "stride": STRIDE,
        "stages": {},
        "errors": [],
    }

    # Adapter / SceneSync
    def sync_open():
        scene = SceneSync(tar)
        all_frames = list(scene.frames)
        scheduled = all_frames[::STRIDE][:MAX_FRAMES]
        return scene, scheduled, len(all_frames)

    scene, frames, n_all = timer.run("SceneSync_Adapter", sync_open)
    result["n_source_frames"] = n_all
    result["n_scheduled_frames"] = len(frames)
    result["stages"]["SceneSync_Adapter"] = timer.stages["SceneSync_Adapter"]
    result["stages"]["SceneSync_Adapter"]["note"] = (
        f"OpenEQA tar→SceneSync; schedule every {STRIDE} frames ≈{HZ}Hz; n={len(frames)}"
    )

    processor, model, id2label, things, load_s = model_state
    bundle = (processor, model, id2label, things)

    # SegMasks
    def seg():
        return build_segmasks(scene, frames, masks, bundle)

    seg_meta = timer.run("SegMasks", seg, output_path=masks)
    result["stages"]["SegMasks"] = timer.stages["SegMasks"]
    result["stages"]["SegMasks"]["n_masks"] = len(seg_meta)
    result["stages"]["SegMasks"]["model_load_s_excluded"] = load_s
    inf = [m["inference_s"] for m in seg_meta if m.get("inference_s") is not None]
    if inf:
        result["stages"]["SegMasks"]["s_per_frame_mean"] = float(np.mean(inf))

    # ObjAssoc
    def obj():
        return build_objects(scene, frames, masks, things, objects_dir)

    summary = timer.run("ObjAssoc_ObjGraph", obj, output_path=objects_dir)
    result["stages"]["ObjAssoc_ObjGraph"] = timer.stages["ObjAssoc_ObjGraph"]
    result["stages"]["ObjAssoc_ObjGraph"]["summary"] = summary

    # Absence ∥ ObjFeats ∥ Places (run sequential but report separately; parallel would need threads)
    def absence():
        return build_absence(scene, frames, objects_dir)

    abs_sum = timer.run("Absence", absence, output_path=objects_dir / "presence.json")
    result["stages"]["Absence"] = timer.stages["Absence"]
    result["stages"]["Absence"]["summary"] = abs_sum

    def feats():
        return build_features(scene, frames, masks, objects_dir, bundle)

    feat_sum = timer.run("ObjFeats", feats, output_path=objects_dir / "object-features.npz")
    result["stages"]["ObjFeats"] = timer.stages["ObjFeats"]
    result["stages"]["ObjFeats"]["summary"] = feat_sum

    def places():
        return build_places(scene, frames, objects_dir, places_dir)

    place_sum = timer.run("PlacesESDF_PlaceGraph", places, output_path=places_dir)
    result["stages"]["PlacesESDF_PlaceGraph"] = timer.stages["PlacesESDF_PlaceGraph"]
    result["stages"]["PlacesESDF_PlaceGraph"]["summary"] = place_sum

    def rel():
        return build_relations(objects_dir, places_dir)

    rel_sum = timer.run("Relations", rel, output_path=objects_dir / "relations.json")
    result["stages"]["Relations"] = timer.stages["Relations"]
    result["stages"]["Relations"]["summary"] = rel_sum

    # Retrieval index export (agent-facing) — after Relations / SceneMemory artifacts
    def retrieval():
        out_path = ep_out / "retrieval_index.json"
        return export_retrieval_index(
            objects_dir=objects_dir,
            places_scene=places_dir / "scene-both.json",
            out_path=out_path,
            hz=HZ,
            t0=0.0,
            source={
                "kind": "openeqa-moshi-aligned",
                "episode": ep["episode"],
                "objects_dir": str(objects_dir),
            },
        )

    try:
        idx = timer.run("RetrievalIndex", retrieval, output_path=ep_out / "retrieval_index.json")
        result["stages"]["RetrievalIndex"] = timer.stages["RetrievalIndex"]
        result["stages"]["RetrievalIndex"]["summary"] = idx.get("stats")
    except Exception as exc:
        result["errors"].append(f"RetrievalIndex: {exc}")
        result["stages"]["RetrievalIndex"] = {"wall_s": None, "error": str(exc)}

    # SceneMemory-shaped check
    sm_ok = all(
        (objects_dir / n).exists()
        for n in ("objects.json", "presence.json", "relations.json", "object-voxels.npz")
    ) and (places_dir / "scene-both.json").exists()
    result["scenememory_artifacts_ok"] = sm_ok
    result["retrieval_index_ok"] = (ep_out / "retrieval_index.json").is_file()
    result["peak_rss_gb"] = timer.peak_rss

    # normalize per-minute
    rec_min = max(ep["duration_s_est"] / 60.0, 1e-9)
    covered_s = len(frames) / HZ
    covered_min = max(covered_s / 60.0, 1e-9)
    for name, st in result["stages"].items():
        st["covered_recording_s"] = covered_s
        st["per_min_recording_s"] = st["wall_s"] / covered_min
        st["full_episode_extrapolated_s"] = st["per_min_recording_s"] * rec_min

    # cleanup masks (largest intermediate) after success
    mask_gb = dir_gb(masks)
    result["masks_gb_before_cleanup"] = mask_gb
    if masks.exists():
        shutil.rmtree(masks, ignore_errors=True)
    result["work_gb_after_cleanup"] = dir_gb(ep_out)
    result["retained_breakdown_gb"] = {
        "moshi-objects": dir_gb(objects_dir),
        "moshi-places": dir_gb(places_dir),
    }
    scene.close()
    return result


def main() -> None:
    selected = json.loads(SELECTED.read_text(encoding="utf-8"))
    episodes = selected["episodes"]
    print(f"moshi-aligned profile on {len(episodes)} eps → {OUT}", flush=True)
    (OUT / "work").mkdir(exist_ok=True)

    # load OF once
    processor, model, id2label, things, load_s = load_oneformer()
    model_state = (processor, model, id2label, things, load_s)

    all_results = []
    for i, ep in enumerate(episodes):
        print(f"\n=== [{i+1}/{len(episodes)}] {ep['episode']} ===", flush=True)
        try:
            r = profile_episode(ep, model_state)
        except Exception as exc:
            r = {"episode": ep["episode"], "fatal": str(exc), "traceback": traceback.format_exc()}
            print("FATAL", exc, flush=True)
            traceback.print_exc()
        all_results.append(r)
        (OUT / f"episode_{ep['episode']}.json").write_text(json.dumps(r, indent=2), encoding="utf-8")
        if "stages" in r:
            brief = {k: round(v["wall_s"], 2) for k, v in r["stages"].items()}
            print("brief_s", brief, "retained_GB", r.get("work_gb_after_cleanup"), flush=True)

    # aggregate
    stage_names = [
        "SceneSync_Adapter",
        "SegMasks",
        "ObjAssoc_ObjGraph",
        "Absence",
        "ObjFeats",
        "PlacesESDF_PlaceGraph",
        "Relations",
    ]
    means = {}
    for name in stage_names:
        walls = []
        pms = []
        gbs = []
        for r in all_results:
            st = (r.get("stages") or {}).get(name)
            if not st:
                continue
            walls.append(st["wall_s"])
            pms.append(st["per_min_recording_s"])
            gbs.append(st.get("output_gb") or 0.0)
        if walls:
            means[name] = dict(
                n=len(walls),
                wall_s_mean=float(np.mean(walls)),
                per_min_recording_s_mean=float(np.mean(pms)),
                output_gb_mean=float(np.mean(gbs)),
            )
    total_pm = sum(m["per_min_recording_s_mean"] for m in means.values()) or 1.0
    time_pct = {k: 100.0 * v["per_min_recording_s_mean"] / total_pm for k, v in means.items()}

    # space % from retained breakdown (objects+places), averaged
    space_obj = []
    space_places = []
    for r in all_results:
        bd = r.get("retained_breakdown_gb") or {}
        if bd:
            space_obj.append(bd.get("moshi-objects", 0.0))
            space_places.append(bd.get("moshi-places", 0.0))
    space = {
        "ObjGraph_bundle": float(np.mean(space_obj)) if space_obj else 0.0,
        "PlaceGraph": float(np.mean(space_places)) if space_places else 0.0,
    }
    # attribute SegMasks as cleaned (0 retained) — noted separately via masks_before_cleanup
    mask_peak = [r.get("masks_gb_before_cleanup", 0.0) for r in all_results if "masks_gb_before_cleanup" in r]
    space_total = sum(space.values()) or 1e-12
    space_pct = {k: 100.0 * v / space_total for k, v in space.items()}

    prior = json.loads(PRIOR.read_text(encoding="utf-8")) if PRIOR.exists() else {}

    summary = {
        "episodes": [e["episode"] for e in episodes],
        "config": {"hz": HZ, "stride": STRIDE, "max_frames": MAX_FRAMES, "oneformer": ONEFORMER},
        "model_load_s": load_s,
        "stage_means": means,
        "time_pct": time_pct,
        "space_gb_retained_mean": space,
        "space_pct_retained": space_pct,
        "masks_gb_peak_mean": float(np.mean(mask_peak)) if mask_peak else 0.0,
        "episodes_detail": all_results,
        "compare": {
            "prior_fragments_stack_time_pct": prior.get("openeqa_time_pct_base_stack"),
            "prior_moshi555_time_pct": prior.get("moshi_time_pct"),
            "prior_moshi555_space_pct": prior.get("moshi_space_pct"),
        },
    }
    (OUT / "profile_raw.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    (OUT / "selected_episodes.json").write_text(json.dumps(selected, indent=2), encoding="utf-8")
    print("\nTIME%", json.dumps(time_pct, indent=2), flush=True)
    print("SPACE%", json.dumps(space_pct, indent=2), flush=True)
    print("wrote", OUT / "profile_raw.json", flush=True)


if __name__ == "__main__":
    main()
