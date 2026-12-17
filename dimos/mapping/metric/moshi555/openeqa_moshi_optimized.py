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

"""OpenEQA ScanNet → moshi-aligned **optimized** build + per-stage profile.

ScanNet-adapted path (no Livox / Scans / mesh demos):

  SceneSync → OneFormer(mask+feat together) → ObjAssoc → Places(depth)
            → Relations(optional, coarse) → retrieval_index

Cuts vs prior aligned path (`openeqa-moshi-aligned`):
  - No second ObjFeats OneFormer pass (features cached during SegMasks)
  - No Absence / presence.json
  - No Livox / ScansNPZ / heavy mesh demos

Frame stride configurable via --stride / --hz / --max-frames.
Artifacts under ``DIMOS_DATA/runs/metric-map/openeqa-moshi-optimized/``.
"""

from __future__ import annotations

import argparse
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
from dimos.mapping.metric.moshi555.paths import (
    dimos_data,
    openeqa_aligned_out,
    openeqa_optimized_out,
    openeqa_tars,
)

DATA = dimos_data()
OUT = openeqa_optimized_out()
TARS = openeqa_tars()
SELECTED = OUT / "selected_episodes.json"
ALIGNED_PROFILE = openeqa_aligned_out() / "profile_raw.json"

os.environ.setdefault("HF_HOME", str(DATA / "cache/huggingface"))
os.environ.setdefault("DIMOS_DATA", str(DATA))
_lib = "/home/wms/micromamba/envs/dimos-tools/lib"
_prev = os.environ.get("LD_LIBRARY_PATH", "")
if _lib not in _prev.split(":"):
    os.environ["LD_LIBRARY_PATH"] = _lib + ((":" + _prev) if _prev else "")

SRC_FPS = 30.0
DEFAULT_HZ = 3.0
DEFAULT_STRIDE = int(round(SRC_FPS / DEFAULT_HZ))  # 10
VOXEL = 0.10
MIN_BOX_POINTS = 30
MIN_OBS = 3
MIN_OVERLAP = 0.25
ONEFORMER = "shi-labs/oneformer_coco_swin_large"
DEFAULT_MAX_FRAMES = 60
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


def _match_region_feats(ids: np.ndarray, regions: list[int], masks: np.ndarray, queries: np.ndarray) -> np.ndarray:
    """Match panoptic regions → query embeddings via soft IoU on downsampled masks."""
    H, W = ids.shape
    mh, mw = masks.shape[-2:]
    feats = []
    for region in regions:
        target = (ids == region).astype(np.float32)
        target_r = cv2.resize(target, (mw, mh), interpolation=cv2.INTER_AREA)
        if target_r.sum() < 1:
            feats.append(np.zeros(queries.shape[-1], dtype=np.float32))
            continue
        scores = []
        for q in range(masks.shape[0]):
            m = masks[q]
            inter = float((m * target_r).sum())
            union = float(m.sum() + target_r.sum() - inter) + 1e-6
            scores.append(inter / union)
        qid = int(np.argmax(scores))
        feats.append(queries[qid].astype(np.float32))
    return np.stack(feats, axis=0) if feats else np.zeros((0, queries.shape[-1]), np.float32)


def build_segmasks_and_feats(scene, frames, mask_dir: Path, model_bundle) -> list[dict]:
    """Single OneFormer pass: panoptic masks + per-region query features together."""
    import torch
    import torch.nn.functional as F

    processor, model, id2label, _things = model_bundle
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
                            "has_feats": "region_feat" in f.files,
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
            regions_info = result["segments_info"]
            region_ids = [x["id"] for x in regions_info]
            labels = [id2label[x["label_id"]] for x in regions_info]
            scores = [x["score"] for x in regions_info]
            # features from same forward
            queries = F.normalize(prediction.transformer_decoder_object_queries[0].float(), dim=-1).cpu().numpy()
            masks = prediction.masks_queries_logits[0].float().sigmoid().cpu().numpy()
            region_feat = _match_region_feats(canvas, region_ids, masks, queries)
            inf_s = time.perf_counter() - t0
            np.savez_compressed(
                path,
                ids=canvas.astype(np.int16),
                region=region_ids,
                labels=labels,
                scores=scores,
                region_feat=region_feat.astype(np.float32),
                inference_s=inf_s,
            )
            metas.append(
                {
                    "i": i,
                    "t": float(frame.t),
                    "path": str(path),
                    "n_regions": len(regions_info),
                    "has_feats": True,
                    "inference_s": inf_s,
                }
            )
            if i % 10 == 0:
                print(
                    f"    seg+feat {i}/{len(frames)} regions={len(regions_info)} {inf_s:.2f}s",
                    flush=True,
                )
    return metas


def build_objects(scene, frames, mask_dir: Path, things: set[str], out_dir: Path, *, hz: float, stride: int) -> dict:
    """Lift panoptic masks → voxel associate → objects.json + object-voxels.npz."""
    from dimos.mapping.metric.fragments import lift_mask

    kinds = {}
    for name in things | FIXED_THINGS | LOOSE_STUFF | ANCHOR:
        role = role_of(name, things)
        if role == "static" and name not in FIXED_THINGS:
            continue
        kinds[name] = "agent" if name in AGENTS else ("anchor" if role == "anchor" else "object")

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
            best_k, best_s = None, 0.0
            for k, frag in enumerate(fragments):
                if frag["kind"] == "agent" or kind == "agent":
                    if frag["label"] != label:
                        continue
                    d = float(np.linalg.norm(center - frag["center"]))
                    if d < 1.0 and (t - frag["last_t"]) < 2.0:
                        score = 1.0 / (1.0 + d)
                        if score > best_s:
                            best_k, best_s = k, score
                else:
                    s = overlap_score(vox, frag)
                    if frag["label"] == label and s >= MIN_OVERLAP and s > best_s:
                        best_k, best_s = k, s
            ob = dict(
                i=i,
                t=t,
                box=box,
                center=center,
                n=len(pts),
                regions=[int(region)],
                score=float(scores[region]),
            )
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
    for frag in fragments:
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
            rec["label_votes"] = {k: round(vv / total, 2) for k, vv in frag["labels"].most_common(3)}
            rec["obs_regions"] = [[o["i"], o["regions"]] for o in obs]
        records.append(rec)

    out_dir.mkdir(parents=True, exist_ok=True)
    summary = dict(
        n_fragments=len(fragments),
        n_persistent=len(records),
        labels=dict(Counter(r["label"] for r in records)),
        kinds=dict(Counter(r["kind"] for r in records)),
        params=dict(voxel_m=VOXEL, min_obs=MIN_OBS, min_overlap=MIN_OVERLAP, hz=hz, stride=stride),
    )
    (out_dir / "objects.json").write_text(
        json.dumps(dict(summary=summary, records=records), indent=1), encoding="utf-8"
    )
    if solid:
        np.savez_compressed(out_dir / "object-voxels.npz", voxel=VOXEL, **solid)
    else:
        np.savez_compressed(out_dir / "object-voxels.npz", voxel=VOXEL)
    return summary


def aggregate_feats_from_masks(mask_dir: Path, objects_dir: Path) -> dict:
    """Aggregate cached per-region features → object-features.npz (no second OF pass)."""
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    static = [r for r in objs if r["kind"] != "agent" and "obs_regions" in r]
    if not static:
        np.savez_compressed(objects_dir / "object-features.npz", ids=np.zeros(0, np.int32))
        return dict(n=0, source="cached_region_feat")

    frame_feats: dict[int, dict[int, np.ndarray]] = {}
    needed = sorted({int(obs[0]) for r in static for obs in r["obs_regions"]})
    for i in needed:
        path = mask_dir / f"panoptic-{i:05d}.npz"
        if not path.exists():
            continue
        with np.load(path) as f:
            if "region_feat" not in f.files:
                continue
            regions = f["region"].tolist()
            feats = f["region_feat"]
            frame_feats[i] = {int(r): feats[j] for j, r in enumerate(regions) if j < len(feats)}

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
        return dict(n=0, n_frames=len(needed), source="cached_region_feat")
    np.savez_compressed(
        objects_dir / "object-features.npz",
        ids=np.array(ids, np.int32),
        feature_mean=np.stack(means).astype(np.float32),
        feature_latest=np.stack(latests).astype(np.float32),
        class_names=np.array(class_names),
    )
    return dict(
        n=len(ids),
        n_frames=len(needed),
        n_classes=len(class_names),
        source="cached_region_feat",
        n_frames_with_feats=len(frame_feats),
    )


def build_places(scene, frames, objects_dir: Path, places_dir: Path) -> dict:
    """Depth-only places (no Livox ESDF)."""
    from dimos.mapping.metric.fragments import unproject_depth
    from dimos.mapping.metric.places import extract_places

    places_dir.mkdir(parents=True, exist_ok=True)
    surfaces = []
    segments = []
    traj = []
    for frame in frames[::2]:
        pose = np.asarray(frame.pose, dtype=np.float64)
        depth = depth_m(scene, frame)
        pts = unproject_depth(depth, scene.depth_intrinsic, pose, scene.depth_extrinsic)
        if len(pts) == 0:
            continue
        if len(pts) > 20000:
            pts = pts[:: max(1, len(pts) // 20000)]
        surfaces.append(pts)
        origin = pose[:3, 3]
        direction = pts - origin
        length = np.linalg.norm(direction, axis=1, keepdims=True)
        length = np.maximum(length, 1e-6)
        ends = origin + direction * ((length - 0.15) / length)
        segs = np.stack([np.repeat(origin[None, :], len(ends), axis=0), ends], axis=1)
        segments.append(segs)
        traj.append(origin)

    if not surfaces:
        (places_dir / "scene-both.json").write_text(
            json.dumps(dict(places=[], rooms=[], object_place={}, floor_z=0.0), indent=1)
        )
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
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    object_place = {}
    if len(places):
        for r in objs:
            if r["kind"] == "agent":
                continue
            c = np.array(r["center"])
            d = np.linalg.norm(places - c[None, :], axis=1)
            object_place[str(r["id"])] = int(np.argmin(d))
    rooms = [dict(id=0, name="room_0", place_ids=list(range(len(places))), objects=[int(k) for k in object_place])]
    place_records = [dict(id=i, xyz=np.round(p, 3).tolist(), room=0) for i, p in enumerate(places)]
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
    """Coarse on/inside edges from boxes (optional stage)."""
    objs = json.loads((objects_dir / "objects.json").read_text(encoding="utf-8"))["records"]
    static = [r for r in objs if r["kind"] != "agent" and "box" in r]
    edges = []
    containers = {"cardboard", "refrigerator", "backpack", "handbag", "suitcase", "bowl", "cup", "sink", "oven"}
    for a in static:
        ba = np.array(a["box"])
        a_bottom = ba[0, 2]
        for b in static:
            if a["id"] == b["id"]:
                continue
            bb = np.array(b["box"])
            xy_overlap = (
                min(ba[1, 0], bb[1, 0]) > max(ba[0, 0], bb[0, 0])
                and min(ba[1, 1], bb[1, 1]) > max(ba[0, 1], bb[0, 1])
            )
            if xy_overlap and abs(a_bottom - bb[1, 2]) < 0.25 and a_bottom >= bb[1, 2] - 0.05:
                edges.append(dict(type="on", a=a["id"], b=b["id"]))
            if b["label"] in containers:
                vol_b = float(np.prod(np.maximum(bb[1] - bb[0], 1e-6)))
                vol_a = float(np.prod(np.maximum(ba[1] - ba[0], 1e-6)))
                if vol_b <= 1.0 and vol_a < 0.5 * vol_b:
                    if np.all(ba[0] >= bb[0] - 0.05) and np.all(ba[1] <= bb[1] + 0.05):
                        edges.append(dict(type="inside", a=a["id"], b=b["id"]))
    (objects_dir / "relations.json").write_text(json.dumps(dict(edges=edges), indent=1), encoding="utf-8")
    scene_path = places_dir / "scene-both.json"
    if scene_path.exists():
        scene = json.loads(scene_path.read_text(encoding="utf-8"))
        scene["n_relation_edges"] = len(edges)
        scene_path.write_text(json.dumps(scene, indent=1), encoding="utf-8")
    return dict(n_edges=len(edges))


def export_retrieval(ep_out: Path, objects_dir: Path, places_dir: Path, episode: str, hz: float) -> dict:
    out_path = ep_out / "retrieval_index.json"
    return export_retrieval_index(
        objects_dir=objects_dir,
        places_scene=places_dir / "scene-both.json",
        out_path=out_path,
        hz=hz,
        t0=0.0,
        source={"kind": "openeqa-moshi-optimized", "episode": episode, "objects_dir": str(objects_dir)},
    )


def discover_scannet_episodes(tars_dir: Path) -> list[dict]:
    """All OpenEQA ScanNet tars (exclude HM3D). Episode id = tar stem."""
    eps = []
    for tar in sorted(tars_dir.glob("*-scannet-*.tar")):
        name = tar.name
        if "hm3d" in name.lower():
            continue
        stem = tar.stem  # e.g. 157-scannet-scene0015_00
        eps.append(
            dict(
                tar=name,
                episode=stem,
                size_gb=tar.stat().st_size / (1024**3),
                duration_s_est=20.0,  # OpenEQA ScanNet clips are typically ~20s @30Hz
                rgb=None,
                geometry_ok=True,
            )
        )
    return eps


def profile_episode(ep: dict, model_state, cfg: dict) -> dict:
    from dimos.mapping.metric.sync import SceneSync

    hz = cfg["hz"]
    stride = cfg["stride"]
    max_frames = cfg["max_frames"]
    do_relations = cfg["relations"]
    out_root = Path(cfg.get("out_root") or OUT)

    tar = TARS / ep["tar"]
    ep_out = out_root / "work" / ep["episode"]
    if ep_out.exists() and not cfg.get("resume_reuse"):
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
        "hz": hz,
        "stride": stride,
        "max_frames": max_frames,
        "pipeline": "openeqa-moshi-optimized",
        "skipped": ["Absence", "ObjFeats_second_pass", "Livox", "ScansNPZ", "mesh_demos"],
        "stages": {},
        "errors": [],
    }

    def sync_open():
        scene = SceneSync(tar)
        all_frames = list(scene.frames)
        scheduled = all_frames[::stride][:max_frames]
        return scene, scheduled, len(all_frames)

    scene, frames, n_all = timer.run("SceneSync_Adapter", sync_open)
    result["n_source_frames"] = n_all
    result["n_scheduled_frames"] = len(frames)
    result["stages"]["SceneSync_Adapter"] = timer.stages["SceneSync_Adapter"]
    result["stages"]["SceneSync_Adapter"]["note"] = (
        f"OpenEQA tar→SceneSync; stride={stride} ≈{hz}Hz; n={len(frames)}"
    )

    processor, model, id2label, things, load_s = model_state
    bundle = (processor, model, id2label, things)

    def seg():
        return build_segmasks_and_feats(scene, frames, masks, bundle)

    seg_meta = timer.run("SegMasks_Feat", seg, output_path=masks)
    result["stages"]["SegMasks_Feat"] = timer.stages["SegMasks_Feat"]
    result["stages"]["SegMasks_Feat"]["n_masks"] = len(seg_meta)
    result["stages"]["SegMasks_Feat"]["model_load_s_excluded"] = load_s
    result["stages"]["SegMasks_Feat"]["note"] = "single OneFormer: panoptic + region_feat"
    inf = [m["inference_s"] for m in seg_meta if m.get("inference_s") is not None]
    if inf:
        result["stages"]["SegMasks_Feat"]["s_per_frame_mean"] = float(np.mean(inf))

    def obj():
        return build_objects(scene, frames, masks, things, objects_dir, hz=hz, stride=stride)

    summary = timer.run("ObjAssoc_ObjGraph", obj, output_path=objects_dir)
    result["stages"]["ObjAssoc_ObjGraph"] = timer.stages["ObjAssoc_ObjGraph"]
    result["stages"]["ObjAssoc_ObjGraph"]["summary"] = summary

    def feat_agg():
        return aggregate_feats_from_masks(masks, objects_dir)

    feat_sum = timer.run("FeatAggregate", feat_agg, output_path=objects_dir / "object-features.npz")
    result["stages"]["FeatAggregate"] = timer.stages["FeatAggregate"]
    result["stages"]["FeatAggregate"]["summary"] = feat_sum

    def places():
        return build_places(scene, frames, objects_dir, places_dir)

    place_sum = timer.run("Places_depth", places, output_path=places_dir)
    result["stages"]["Places_depth"] = timer.stages["Places_depth"]
    result["stages"]["Places_depth"]["summary"] = place_sum

    if do_relations:
        def rel():
            return build_relations(objects_dir, places_dir)

        rel_sum = timer.run("Relations", rel, output_path=objects_dir / "relations.json")
        result["stages"]["Relations"] = timer.stages["Relations"]
        result["stages"]["Relations"]["summary"] = rel_sum
    else:
        # empty relations so retrieval export still works
        (objects_dir / "relations.json").write_text(json.dumps(dict(edges=[])), encoding="utf-8")
        result["stages"]["Relations"] = {"wall_s": 0.0, "output_gb": 0.0, "skipped": True}

    def retrieval():
        return export_retrieval(ep_out, objects_dir, places_dir, ep["episode"], hz)

    try:
        idx = timer.run("RetrievalIndex", retrieval, output_path=ep_out / "retrieval_index.json")
        result["stages"]["RetrievalIndex"] = timer.stages["RetrievalIndex"]
        result["stages"]["RetrievalIndex"]["summary"] = idx.get("stats")
    except Exception as exc:
        result["errors"].append(f"RetrievalIndex: {exc}")
        result["stages"]["RetrievalIndex"] = {"wall_s": None, "error": str(exc)}

    sm_ok = all(
        (objects_dir / n).exists() for n in ("objects.json", "relations.json", "object-voxels.npz", "object-features.npz")
    ) and (places_dir / "scene-both.json").exists()
    result["artifacts_ok"] = sm_ok
    result["retrieval_index_ok"] = (ep_out / "retrieval_index.json").is_file()
    result["peak_rss_gb"] = timer.peak_rss

    covered_s = len(frames) / max(hz, 1e-9)
    covered_min = max(covered_s / 60.0, 1e-9)
    rec_min = max(ep["duration_s_est"] / 60.0, 1e-9)
    for _name, st in result["stages"].items():
        if st.get("wall_s") is None:
            continue
        st["covered_recording_s"] = covered_s
        st["per_min_recording_s"] = st["wall_s"] / covered_min
        st["full_episode_extrapolated_s"] = st["per_min_recording_s"] * rec_min

    mask_gb = dir_gb(masks)
    result["masks_gb_before_cleanup"] = mask_gb
    if masks.exists():
        shutil.rmtree(masks, ignore_errors=True)
    result["work_gb_after_cleanup"] = dir_gb(ep_out)
    result["retained_breakdown_gb"] = {
        "moshi-objects": dir_gb(objects_dir),
        "moshi-places": dir_gb(places_dir),
        "retrieval_index": dir_gb(ep_out / "retrieval_index.json"),
    }
    scene.close()
    return result


def aggregate(all_results: list[dict], load_s: float, cfg: dict) -> dict:
    stage_names = [
        "SceneSync_Adapter",
        "SegMasks_Feat",
        "ObjAssoc_ObjGraph",
        "FeatAggregate",
        "Places_depth",
        "Relations",
        "RetrievalIndex",
    ]
    means = {}
    for name in stage_names:
        walls, pms, gbs = [], [], []
        for r in all_results:
            st = (r.get("stages") or {}).get(name)
            if not st or st.get("wall_s") is None:
                continue
            walls.append(st["wall_s"])
            pms.append(st.get("per_min_recording_s") or 0.0)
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

    space_obj, space_places, space_idx = [], [], []
    for r in all_results:
        bd = r.get("retained_breakdown_gb") or {}
        if bd:
            space_obj.append(bd.get("moshi-objects", 0.0))
            space_places.append(bd.get("moshi-places", 0.0))
            space_idx.append(bd.get("retrieval_index", 0.0))
    space = {
        "ObjGraph_bundle": float(np.mean(space_obj)) if space_obj else 0.0,
        "PlaceGraph": float(np.mean(space_places)) if space_places else 0.0,
        "retrieval_index": float(np.mean(space_idx)) if space_idx else 0.0,
    }
    space_total = sum(space.values()) or 1e-12
    space_pct = {k: 100.0 * v / space_total for k, v in space.items()}
    mask_peak = [r.get("masks_gb_before_cleanup", 0.0) for r in all_results if "masks_gb_before_cleanup" in r]

    # compare to prior aligned path
    compare = {"prior_aligned_path": None, "speedup_vs_aligned": None}
    if ALIGNED_PROFILE.exists():
        prior = json.loads(ALIGNED_PROFILE.read_text(encoding="utf-8"))
        prior_means = prior.get("stage_means") or {}
        prior_total = sum(v["wall_s_mean"] for v in prior_means.values()) or 1.0
        opt_total = sum(v["wall_s_mean"] for v in means.values()) or 1.0
        # map comparable stages
        prior_of = (prior_means.get("SegMasks") or {}).get("wall_s_mean", 0) + (
            prior_means.get("ObjFeats") or {}
        ).get("wall_s_mean", 0)
        opt_of = (means.get("SegMasks_Feat") or {}).get("wall_s_mean", 0)
        compare = {
            "prior_aligned_time_pct": prior.get("time_pct"),
            "prior_aligned_wall_s_mean_sum": prior_total,
            "optimized_wall_s_mean_sum": opt_total,
            "speedup_total": prior_total / opt_total if opt_total else None,
            "prior_SegMasks_plus_ObjFeats_s": prior_of,
            "optimized_SegMasks_Feat_s": opt_of,
            "speedup_oneformer_stack": prior_of / opt_of if opt_of else None,
            "cut_stages": ["Absence", "ObjFeats_second_pass"],
            "prior_Absence_s": (prior_means.get("Absence") or {}).get("wall_s_mean"),
            "prior_ObjFeats_s": (prior_means.get("ObjFeats") or {}).get("wall_s_mean"),
        }

    return {
        "episodes": [r.get("episode") for r in all_results],
        "config": {
            "hz": cfg["hz"],
            "stride": cfg["stride"],
            "max_frames": cfg["max_frames"],
            "relations": cfg["relations"],
            "oneformer": ONEFORMER,
            "pipeline": "SceneSync→SegMasks_Feat→ObjAssoc→FeatAggregate→Places→Relations?→RetrievalIndex",
            "skipped": ["Absence", "ObjFeats_second_pass", "Livox", "ScansNPZ", "mesh_demos"],
        },
        "model_load_s": load_s,
        "stage_means": means,
        "time_pct": time_pct,
        "space_gb_retained_mean": space,
        "space_pct_retained": space_pct,
        "masks_gb_peak_mean": float(np.mean(mask_peak)) if mask_peak else 0.0,
        "episodes_detail": all_results,
        "compare_vs_aligned": compare,
    }


def _episode_done(out_root: Path, episode: str) -> bool:
    ep_out = out_root / "work" / episode
    return (
        (ep_out / "retrieval_index.json").is_file()
        and (ep_out / "moshi-objects" / "objects.json").is_file()
        and (ep_out / "moshi-places" / "scene-both.json").is_file()
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--episode", default="", help="Run one episode id (prove); default=selected list")
    ap.add_argument(
        "--all-scannet",
        action="store_true",
        help="Run every *-scannet-*.tar under downloads (exclude HM3D)",
    )
    ap.add_argument(
        "--workdir",
        default="",
        help="Artifact root under openeqa-moshi-optimized (default: . ; use 'full' for full ScanNet)",
    )
    ap.add_argument("--resume", action="store_true", help="Skip episodes that already have retrieval_index")
    ap.add_argument("--stride", type=int, default=DEFAULT_STRIDE, help="Frame stride on 30Hz source (default 10≈3Hz)")
    ap.add_argument("--hz", type=float, default=None, help="Override schedule Hz; sets stride=round(30/hz) if --stride default")
    ap.add_argument("--max-frames", type=int, default=DEFAULT_MAX_FRAMES)
    ap.add_argument("--no-relations", action="store_true", help="Skip coarse Relations stage")
    args = ap.parse_args()

    hz = float(args.hz) if args.hz is not None else (SRC_FPS / args.stride)
    stride = int(args.stride)
    if args.hz is not None and args.stride == DEFAULT_STRIDE:
        stride = max(1, int(round(SRC_FPS / float(args.hz))))
        hz = SRC_FPS / stride

    out_root = OUT / args.workdir if args.workdir else OUT
    out_root.mkdir(parents=True, exist_ok=True)

    cfg = {
        "hz": hz,
        "stride": stride,
        "max_frames": int(args.max_frames),
        "relations": not args.no_relations,
        "out_root": str(out_root),
        "resume_reuse": False,
    }

    if args.all_scannet:
        episodes = discover_scannet_episodes(TARS)
        (out_root / "scannet_episodes.json").write_text(
            json.dumps({"n": len(episodes), "episodes": episodes}, indent=2), encoding="utf-8"
        )
    else:
        selected = json.loads(SELECTED.read_text(encoding="utf-8"))
        episodes = selected["episodes"]
        if args.episode:
            episodes = [e for e in episodes if e["episode"] == args.episode]
            if not episodes:
                raise SystemExit(f"episode not in selected list: {args.episode}")

    print(f"moshi-optimized on {len(episodes)} eps → {out_root}", flush=True)
    print(f"  config { {k: v for k, v in cfg.items() if k != 'out_root'} } resume={args.resume}", flush=True)
    (out_root / "work").mkdir(exist_ok=True)

    processor, model, id2label, things, load_s = load_oneformer()
    model_state = (processor, model, id2label, things, load_s)

    all_results = []
    progress_path = out_root / "progress.json"
    t_run0 = time.perf_counter()
    for i, ep in enumerate(episodes):
        print(f"\n=== [{i+1}/{len(episodes)}] {ep['episode']} ===", flush=True)
        if args.resume and _episode_done(out_root, ep["episode"]):
            prior = out_root / f"episode_{ep['episode']}.json"
            if prior.is_file():
                r = json.loads(prior.read_text(encoding="utf-8"))
                r["resumed_skip"] = True
            else:
                r = {
                    "episode": ep["episode"],
                    "resumed_skip": True,
                    "artifacts_ok": True,
                    "retrieval_index_ok": True,
                    "stages": {},
                }
            print("  skip (resume: retrieval_index present)", flush=True)
            all_results.append(r)
        else:
            try:
                r = profile_episode(ep, model_state, cfg)
            except Exception as exc:
                r = {"episode": ep["episode"], "fatal": str(exc), "traceback": traceback.format_exc()}
                print("FATAL", exc, flush=True)
                traceback.print_exc()
            all_results.append(r)
            (out_root / f"episode_{ep['episode']}.json").write_text(json.dumps(r, indent=2), encoding="utf-8")
            if "stages" in r:
                brief = {
                    k: round(v["wall_s"], 2)
                    for k, v in r["stages"].items()
                    if v.get("wall_s") is not None
                }
                print("brief_s", brief, "retained_GB", r.get("work_gb_after_cleanup"), flush=True)

        done = i + 1
        elapsed = time.perf_counter() - t_run0
        rate = elapsed / done
        eta = rate * (len(episodes) - done)
        progress = {
            "done": done,
            "total": len(episodes),
            "elapsed_s": elapsed,
            "eta_s": eta,
            "last_episode": ep["episode"],
            "ok": sum(1 for x in all_results if x.get("artifacts_ok") or x.get("resumed_skip")),
            "failed": sum(1 for x in all_results if x.get("fatal")),
        }
        progress_path.write_text(json.dumps(progress, indent=2), encoding="utf-8")
        print(
            f"  progress {done}/{len(episodes)} elapsed={elapsed/60:.1f}m eta={eta/60:.1f}m",
            flush=True,
        )

    summary = aggregate(all_results, load_s, cfg)
    summary["out_root"] = str(out_root)
    summary["resume"] = bool(args.resume)
    summary["all_scannet"] = bool(args.all_scannet)
    summary["wall_clock_s"] = time.perf_counter() - t_run0
    (out_root / "profile_raw.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\nTIME%", json.dumps(summary["time_pct"], indent=2), flush=True)
    print("COMPARE", json.dumps(summary.get("compare_vs_aligned"), indent=2), flush=True)
    print("wrote", out_root / "profile_raw.json", flush=True)


if __name__ == "__main__":
    main()
