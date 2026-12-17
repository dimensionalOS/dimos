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

"""OpenEQA ScanNet EQA over optimized moshi graphs + retrieval_index.

Per question:
  1) Agent tools over episode ``retrieval_index`` / objects / places / relations
  2) Optional RGB look via SceneSync on the OpenEQA tar (scheduled frames)
  3) OpenEQA LLM-Match judge (same rubric as ``eqa_run.grade``)

Artifacts expected under::
  ``DIMOS_DATA/runs/metric-map/openeqa-moshi-optimized/full/work/<episode>/``

Results::
  ``…/full/eqa/<run_name>/``  (answers.json, summary.json)
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import os
import threading
import time
import traceback
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from dimos.agents.basic_harness import BasicAgentHarness, ToolResult, flush_otel, setup_otel
from dimos.mapping.metric.moshi555 import paths
from dimos.mapping.metric.moshi555.eqa_run import JUDGE
from dimos.mapping.metric.moshi555.paths import dimos_data, openeqa_optimized_out, openeqa_tars

ANN_DEFAULT = dimos_data() / "downloads/eqa-probe/ann/openeqa/open-eqa-v0.json"
FULL = openeqa_optimized_out() / "full"
TARS = openeqa_tars()
MODEL = paths.DEFAULT_MODEL
SRC_FPS = 30.0
DEFAULT_STRIDE = 10
MAX_ROUNDS = 12
LOOK_K = 3
LONG_EDGE = 512
WORKERS_DEFAULT = 4

SYSTEM = """You answer questions about an indoor ScanNet scene reconstructed into a metric object/place graph.
Use tools to inspect objects, rooms, relations, and RGB frames when appearance/state matters.
Answer in a few words (OpenEQA open-phrase style). Prefer concrete labels over coordinates.
If unsure after looking, give your best short guess — do not refuse.
"""

TOOLS = [
    dict(
        name="labels",
        description="Object label histogram for this episode.",
        parameters=dict(type="object", properties={}),
    ),
    dict(
        name="rooms",
        description="Rooms with names and object counts.",
        parameters=dict(type="object", properties={}),
    ),
    dict(
        name="objects",
        description="List objects (optional exact label filter). Returns id, label, room, relations, frame_ids.",
        parameters=dict(
            type="object",
            properties=dict(label=dict(type="string"), limit=dict(type="integer")),
        ),
    ),
    dict(
        name="search",
        description="Substring search over object labels (case-insensitive).",
        parameters=dict(
            type="object",
            properties=dict(text=dict(type="string"), k=dict(type="integer")),
            required=["text"],
        ),
    ),
    dict(
        name="describe",
        description="One object: label, room, relations, visible frames, center.",
        parameters=dict(
            type="object",
            properties=dict(id=dict(type="integer")),
            required=["id"],
        ),
    ),
    dict(
        name="related",
        description="Relation snippets involving an object id.",
        parameters=dict(
            type="object",
            properties=dict(id=dict(type="integer")),
            required=["id"],
        ),
    ),
    dict(
        name="frame_summary",
        description="Summarize a scheduled frame: objects, room, relations.",
        parameters=dict(
            type="object",
            properties=dict(frame_id=dict(type="integer")),
            required=["frame_id"],
        ),
    ),
    dict(
        name="look_frames",
        description="Load up to k RGB frames (JPEG) for an object or explicit frame_ids. Use for color/state/appearance.",
        parameters=dict(
            type="object",
            properties=dict(
                id=dict(type="integer"),
                frame_ids=dict(type="array", items=dict(type="integer")),
                k=dict(type="integer"),
            ),
        ),
    ),
]

_lock = threading.Lock()
_episode_cache: dict[str, "EpisodeMemory"] = {}
_cache_lock = threading.Lock()


def _encode_rgb(rgb: Image.Image, long_edge: int = LONG_EDGE) -> str:
    w, h = rgb.size
    scale = long_edge / max(w, h)
    if scale < 1:
        rgb = rgb.resize((max(1, int(w * scale)), max(1, int(h * scale))))
    buf = io.BytesIO()
    rgb.save(buf, format="JPEG", quality=85)
    return base64.b64encode(buf.getvalue()).decode()


class EpisodeMemory:
    """Lightweight graph+retrieval memory for one OpenEQA ScanNet episode."""

    def __init__(self, episode: str, work_root: Path, stride: int = DEFAULT_STRIDE) -> None:
        self.episode = episode
        self.ep_dir = work_root / episode
        self.stride = stride
        self.index = json.loads((self.ep_dir / "retrieval_index.json").read_text(encoding="utf-8"))
        objs_path = self.ep_dir / "moshi-objects" / "objects.json"
        self.records = {
            int(r["id"]): r
            for r in json.loads(objs_path.read_text(encoding="utf-8"))["records"]
        }
        rel_path = self.ep_dir / "moshi-objects" / "relations.json"
        self.edges = json.loads(rel_path.read_text(encoding="utf-8")).get("edges") or []
        scene_path = self.ep_dir / "moshi-places" / "scene-both.json"
        self.scene = json.loads(scene_path.read_text(encoding="utf-8"))
        self.by_id = {int(o["id"]): o for o in self.index.get("objects") or []}
        self.frames = {int(f["frame_id"]): f for f in self.index.get("frames") or []}
        self._scene = None
        self._scheduled = None
        self._scene_lock = threading.Lock()

    def _ensure_scene(self):
        from dimos.mapping.metric.sync import SceneSync

        with self._scene_lock:
            if self._scene is not None:
                return
            tar = TARS / f"{self.episode}.tar"
            if not tar.is_file():
                raise FileNotFoundError(tar)
            scene = SceneSync(tar)
            all_frames = list(scene.frames)
            scheduled = all_frames[:: self.stride]
            self._scene = scene
            self._scheduled = scheduled

    def close(self) -> None:
        with self._scene_lock:
            if self._scene is not None:
                try:
                    self._scene.close()
                except Exception:
                    pass
                self._scene = None
                self._scheduled = None

    def labels(self) -> dict[str, int]:
        counts: dict[str, int] = defaultdict(int)
        for r in self.records.values():
            counts[str(r.get("label") or "?")] += 1
        return dict(sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])))

    def rooms(self) -> list[dict]:
        out = []
        for room in self.scene.get("rooms") or []:
            oids = room.get("objects") or []
            if not oids:
                place_ids = set(room.get("place_ids") or room.get("places") or [])
                oids = [
                    int(oid)
                    for oid, pid in (self.scene.get("object_place") or {}).items()
                    if int(pid) in place_ids
                ]
            lab: dict[str, int] = defaultdict(int)
            for oid in oids:
                rec = self.records.get(int(oid))
                if rec:
                    lab[str(rec.get("label") or "?")] += 1
            out.append(
                dict(
                    id=int(room["id"]),
                    name=room.get("name") or f"room_{room['id']}",
                    n_objects=len(oids),
                    labels=dict(lab),
                )
            )
        return out

    def objects(self, label: str | None = None, limit: int = 40) -> list[dict]:
        rows = []
        for oid, meta in sorted(self.by_id.items()):
            if label and str(meta.get("label") or "") != label:
                continue
            rows.append(
                dict(
                    id=oid,
                    label=meta.get("label"),
                    room=meta.get("room"),
                    frames=(meta.get("frames") or [])[:12],
                    n_frames=len(meta.get("frames") or []),
                    relations=(meta.get("relations") or [])[:8],
                    center=(self.records.get(oid) or {}).get("center"),
                )
            )
            if len(rows) >= limit:
                break
        return rows

    def search(self, text: str, k: int = 12) -> list[dict]:
        q = text.lower().strip()
        hits = []
        for oid, meta in self.by_id.items():
            lab = str(meta.get("label") or "").lower()
            score = 0
            if q in lab:
                score = 2
            elif any(tok and tok in lab for tok in q.replace("-", " ").split()):
                score = 1
            if score:
                hits.append((score, oid, meta))
        hits.sort(key=lambda x: (-x[0], x[1]))
        return [
            dict(id=oid, label=m.get("label"), room=m.get("room"), frames=(m.get("frames") or [])[:8])
            for _s, oid, m in hits[:k]
        ]

    def describe(self, oid: int) -> dict:
        meta = self.by_id.get(oid) or {}
        rec = self.records.get(oid) or {}
        return dict(
            id=oid,
            label=meta.get("label") or rec.get("label"),
            kind=rec.get("kind"),
            room=meta.get("room"),
            center=rec.get("center"),
            box=rec.get("box"),
            frames=meta.get("frames") or [],
            relations=meta.get("relations") or [],
            first_seen=rec.get("first_seen"),
            last_seen=rec.get("last_seen"),
        )

    def related(self, oid: int) -> list[str]:
        meta = self.by_id.get(oid) or {}
        return list(meta.get("relations") or [])

    def frame_summary(self, frame_id: int) -> dict:
        f = self.frames.get(int(frame_id))
        if not f:
            return dict(error=f"unknown frame_id {frame_id}")
        return dict(
            frame_id=f["frame_id"],
            t=f.get("t"),
            room=f.get("room"),
            objects=f.get("objects"),
            relations=f.get("relations"),
            caption=f.get("caption"),
        )

    def look_frames(
        self,
        oid: int | None = None,
        frame_ids: list[int] | None = None,
        k: int = LOOK_K,
    ) -> list[dict]:
        if frame_ids:
            ids = [int(x) for x in frame_ids][:k]
        elif oid is not None:
            meta = self.by_id.get(int(oid)) or {}
            ids = list(meta.get("frames") or [])
            if not ids:
                return [dict(error=f"object {oid} has no visible frames")]
            # diversify: first, mid, last
            if len(ids) <= k:
                pick = ids
            else:
                pick = sorted({ids[0], ids[len(ids) // 2], ids[-1]})
                for x in ids:
                    if len(pick) >= k:
                        break
                    pick.append(x)
                pick = sorted(set(pick))[:k]
            ids = pick
        else:
            return [dict(error="provide id or frame_ids")]

        self._ensure_scene()
        assert self._scene is not None and self._scheduled is not None
        out = []
        for fi in ids:
            if fi < 0 or fi >= len(self._scheduled):
                out.append(dict(frame_id=fi, error="out of range"))
                continue
            frame = self._scheduled[fi]
            bgr = self._scene.color(frame).data
            rgb = Image.fromarray(bgr[:, :, ::-1])
            out.append(
                dict(
                    frame_id=fi,
                    t=float(frame.t),
                    image_b64=_encode_rgb(rgb),
                    room=(self.frames.get(fi) or {}).get("room"),
                    objects=(self.frames.get(fi) or {}).get("objects"),
                )
            )
        return out


def get_memory(episode: str, work_root: Path, stride: int) -> EpisodeMemory:
    with _cache_lock:
        mem = _episode_cache.get(episode)
        if mem is None:
            mem = EpisodeMemory(episode, work_root, stride=stride)
            _episode_cache[episode] = mem
        return mem


def call_tool(mem: EpisodeMemory, name: str, args: dict) -> Any:
    if name == "labels":
        return mem.labels()
    if name == "rooms":
        return mem.rooms()
    if name == "objects":
        return mem.objects(label=args.get("label"), limit=int(args.get("limit") or 40))
    if name == "search":
        return mem.search(str(args["text"]), k=int(args.get("k") or 12))
    if name == "describe":
        return mem.describe(int(args["id"]))
    if name == "related":
        return mem.related(int(args["id"]))
    if name == "frame_summary":
        return mem.frame_summary(int(args["frame_id"]))
    if name == "look_frames":
        return mem.look_frames(
            oid=int(args["id"]) if args.get("id") is not None else None,
            frame_ids=args.get("frame_ids"),
            k=int(args.get("k") or LOOK_K),
        )
    raise KeyError(name)


def harness(agent_name: str = "openeqa_scannet") -> BasicAgentHarness:
    return BasicAgentHarness(
        model=MODEL,
        api_key=paths.openai_api_key(),
        max_rounds=MAX_ROUNDS,
        agent_name=agent_name,
    )


def grade(case: dict, response: str) -> int:
    ans = case["reference_outputs"]["answer"]
    prompt = JUDGE.format(
        question=case["inputs"],
        answer=ans["text"],
        aliases="; ".join(ans.get("aliases") or []),
        response=response,
    )
    text, _ = harness(agent_name="eqa_judge").complete(prompt, case_id=case["id"])
    digits = [int(ch) for ch in text if ch in "12345"]
    return digits[0] if digits else 1


def load_cases(ann_path: Path) -> list[dict]:
    rows = json.loads(ann_path.read_text(encoding="utf-8"))
    cases = []
    for r in rows:
        hist = str(r.get("episode_history") or "")
        if not hist.startswith("scannet-v0/"):
            continue
        episode = hist.split("/", 1)[1]
        cases.append(
            dict(
                id=str(r["question_id"]),
                inputs=str(r["question"]),
                category=str(r.get("category") or "unknown"),
                episode=episode,
                reference_outputs=dict(
                    answer=dict(text=str(r.get("answer") or ""), aliases=[]),
                ),
            )
        )
    return cases


def _look_followup(rows: list[dict]) -> ToolResult:
    content: list[dict] = [
        dict(type="input_text", text="look_frames — RGB evidence; answer from pixels when needed:"),
    ]
    meta = []
    for row in rows:
        if row.get("error"):
            meta.append(row)
            content.append(dict(type="input_text", text=json.dumps(row)))
            continue
        info = {k: v for k, v in row.items() if k != "image_b64"}
        meta.append(info)
        content.append(dict(type="input_text", text=json.dumps(info)))
        if row.get("image_b64"):
            content.append(
                dict(type="input_image", image_url=f"data:image/jpeg;base64,{row['image_b64']}")
            )
    return ToolResult(output=dict(n_views=len(meta), frames=meta), followup=[dict(role="user", content=content)])


def answer(mem: EpisodeMemory, case: dict) -> tuple[str, list, dict]:
    agent = harness()
    stats = mem.index.get("stats") or {}
    tools = [dict(type="function", **t) for t in TOOLS]
    items = [
        dict(role="system", content=SYSTEM),
        dict(
            role="user",
            content=(
                f"Episode {mem.episode}. Graph stats: {json.dumps(stats)}. "
                f"Question: {case['inputs']}"
            ),
        ),
    ]

    def on_tool(name: str, args: dict):
        result = call_tool(mem, name, args)
        if name == "look_frames" and isinstance(result, list):
            return _look_followup(result)
        return result

    text, trace = agent.run(
        input=items,
        tools=tools,
        on_tool=on_tool,
        case_id=case["id"],
    )
    return text, trace.as_tool_list(), trace.as_dict()


def summarize(done: dict) -> dict:
    by: dict[str, list[float]] = defaultdict(list)
    for r in done.values():
        by[r["category"]].append((r["mark"] - 1) / 4 * 100)
    summary = {
        k: dict(n=len(v), score=round(float(np.mean(v)), 1)) for k, v in sorted(by.items())
    }
    scores = [(r["mark"] - 1) / 4 * 100 for r in done.values()]
    summary["all"] = dict(
        n=len(done),
        score=round(float(np.mean(scores)), 1) if scores else 0.0,
        tool_calls_mean=round(float(np.mean([r.get("tool_calls") or 0 for r in done.values()])), 2)
        if done
        else 0.0,
        model=MODEL,
        pipeline="openeqa-moshi-optimized/full + retrieval_index tools + tar look_frames",
        judge="openeqa-llm-match",
    )
    return summary


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--ann", type=Path, default=ANN_DEFAULT)
    ap.add_argument("--work-root", type=Path, default=FULL / "work")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--ids", default="", help="Comma-separated question_ids")
    ap.add_argument("--episode", default="", help="Only one episode id")
    ap.add_argument("--workers", type=int, default=WORKERS_DEFAULT)
    ap.add_argument("--stride", type=int, default=DEFAULT_STRIDE)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--run-name", default="")
    args = ap.parse_args()

    os.environ.setdefault("DIMOS_DATA", str(dimos_data()))
    if not paths.openai_api_key():
        raise SystemExit("OPENAI_API_KEY missing")

    cases = load_cases(args.ann)
    work_root = args.work_root
    # keep only episodes with graphs
    cases = [
        c
        for c in cases
        if (work_root / c["episode"] / "retrieval_index.json").is_file()
    ]
    if args.episode:
        cases = [c for c in cases if c["episode"] == args.episode]
    if args.ids.strip():
        want = {x.strip() for x in args.ids.split(",") if x.strip()}
        cases = [c for c in cases if c["id"] in want]
    if args.limit and args.limit > 0:
        cases = cases[: args.limit]
    if not cases:
        raise SystemExit("no cases selected")

    stamp = args.run_name or time.strftime("%Y%m%d_%H%M%S")
    out = args.out or (FULL / "eqa" / f"scannet_retrieval_{MODEL.replace('/', '-')}_{stamp}")
    out.mkdir(parents=True, exist_ok=True)
    answers_path = out / "answers.json"
    summary_path = out / "summary.json"
    progress_path = out / "progress.json"
    (out / "manifest.json").write_text(
        json.dumps(
            dict(
                n_cases=len(cases),
                work_root=str(work_root),
                model=MODEL,
                stride=args.stride,
                ann=str(args.ann),
            ),
            indent=2,
        ),
        encoding="utf-8",
    )

    setup_otel(service_name="openeqa-scannet-eqa", trace_dir=out / "otel")
    done: dict = json.loads(answers_path.read_text(encoding="utf-8")) if args.resume and answers_path.exists() else {}
    pending = [c for c in cases if c["id"] not in done]
    print(f"OpenEQA ScanNet EQA: {len(pending)} pending / {len(cases)} selected → {out}", flush=True)

    t0 = time.perf_counter()

    def one(case: dict) -> None:
        if case["id"] in done:
            return
        try:
            mem = get_memory(case["episode"], work_root, args.stride)
            response, tool_trace, agent_trace = answer(mem, case)
            mark = grade(case, response)
            row = dict(
                category=case["category"],
                episode=case["episode"],
                question=case["inputs"],
                reference=case["reference_outputs"]["answer"]["text"],
                response=response,
                mark=mark,
                tool_calls=len(tool_trace),
                trace=tool_trace,
                agent_trace=agent_trace,
                model=MODEL,
            )
        except Exception as exc:
            row = dict(
                category=case["category"],
                episode=case["episode"],
                question=case["inputs"],
                reference=case["reference_outputs"]["answer"]["text"],
                response="",
                mark=1,
                tool_calls=0,
                error=str(exc),
                traceback=traceback.format_exc(),
                model=MODEL,
            )
            print("FAIL", case["id"], exc, flush=True)
        with _lock:
            done[case["id"]] = row
            answers_path.write_text(json.dumps(done, indent=1), encoding="utf-8")
            summary = summarize(done)
            summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
            elapsed = time.perf_counter() - t0
            n_done = len(done)
            rate = elapsed / max(n_done, 1)
            progress_path.write_text(
                json.dumps(
                    dict(
                        done=n_done,
                        total=len(cases),
                        pending_at_start=len(pending),
                        elapsed_s=elapsed,
                        eta_s=rate * (len(cases) - n_done),
                        score=summary["all"]["score"],
                        last_id=case["id"],
                        last_mark=row.get("mark"),
                    ),
                    indent=2,
                ),
                encoding="utf-8",
            )
            print(
                f"{row.get('mark')}  {case['id'][:8]}…  {case['episode']}  "
                f"{(row.get('response') or '')[:80]!r}  "
                f"[{n_done}/{len(cases)} score~{summary['all']['score']}]",
                flush=True,
            )

    with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
        futs = [pool.submit(one, c) for c in pending]
        for f in as_completed(futs):
            f.result()

    flush_otel()
    for mem in list(_episode_cache.values()):
        mem.close()
    summary = summarize(done)
    summary["wall_clock_s"] = time.perf_counter() - t0
    summary["out"] = str(out)
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2), flush=True)
    print("wrote", summary_path, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
