# Copyright 2025-2026 Dimensional Inc.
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

"""Answer the 48 Moshi 555 EQA questions with a tool-using LLM over the scene memory, then grade.

Uses the local basic agent harness (thin OpenAI Responses loop — not DimOS Agent).
Memory nominates places/candidates; answers about appearance and open-vocab identity are confirmed
from selected frames via look / look_place / look_around / look_together — no open-vocab embedding bank.
Configurations:
  blind        no memory at all (OpenEQA's blind-LLM floor)
  graph        query tools + pixel look tools (default)
  look         alias of graph
  graph-pack   same tools as graph, plus the openai-frames uniform RGB pack in the user turn
  pack-prompt  same pack + same system copy as graph-pack, tools off (prompt ablation)
Grading is OpenEQA's LLM-Match: mean (mark - 1) / 4 in percent, per category.

openai-frames baseline lives in ``eqa_frames.py`` and is intentionally separate.
"""

import argparse
import base64
import io
import json
import threading
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from dimos.agents.basic_harness import BasicAgentHarness, ToolResult
from dimos.agents.basic_harness.otel import flush_otel, otel_trace_dir, setup_otel
from dimos.mapping.metric.moshi555 import paths
from dimos.mapping.metric.moshi555.data import image, mask_path
from dimos.mapping.metric.moshi555.query import SceneMemory

QUESTIONS = paths.eqa_questions()
OUT = paths.eqa_out()
OTEL = OUT / "otel"
MODEL = paths.DEFAULT_MODEL
RUNS = paths.runs()
MAX_ROUNDS = 12
LOOK_VIEWS = 4
LOOK_MIN_DT = 4.0
LOOK_CONTEXT = 2.5
LOOK_PLACE_K = 4
LOOK_AROUND_K = 4
LOOK_AROUND_RADIUS = 2.5
PLACE_LONG_EDGE = 640
WORKERS = 6

ONTOLOGY = """You answer questions about an office building that a robot walked through for 164 seconds
(times t from 0 to 163.6 s).

Workflow (scene first, then pixels):
1) Use rooms / objects / related / object_by_text only to nominate a place or candidate ids.
2) When object_by_text abstains, or the thing may be open-vocab (ladder, trash, clothes, whiteboard,
   stove, rug, …), call look_place(room=… or near_id=…) to see informative area frames — do NOT guess.
3) To inspect what is near a known id (including mislabeled substitutes), call look_around(id).
4) For left/right/behind on a desk, call relative(a,b). If it abstains (not co-visible), call
   look_together(a,b) and answer from that image. Never invent left/right without co-visibility.
5) For color/material/open/closed/on/off/writing, prefer look / look_around / look_place pixels.
6) When locating something, prefer describe().where / landmarks (stairs, doors, TVs, tables) over raw xyz.
7) If pixels still do not settle it, say you cannot tell — do not invent cardboard/chair/towel/fridge.

Memory: closed COCO labels; appearance/state unknown until a look* tool. People are kind=agent.
Presence present/absent/unknown; relations on/inside; places/rooms/robot_pose for layout.
Answer in a few words."""

BLIND = """You answer questions about an office building that a robot walked through for 164 seconds.
You have no access to the recording or any memory of it. Answer in a few words with your best guess."""

LOOK_NOTE = (
    "\nPixel tools: look(id) object crops; look_around(id) neighbor context; "
    "look_place(room|near_id|t) area frames after abstain; look_together(a,b) co-visible pair view."
)

PACK_NOTE = (
    "\nTrajectory RGB frames (uniform samples, labeled by time) are attached below. "
    "Use them for coverage; still use tools to nominate ids and look* for crops when needed."
)

# Same pack as openai-frames (eqa_frames.FRAME_DT / LONG_EDGE).
PACK_FRAME_DT = 4.0
PACK_LONG_EDGE = 512
PACK_CONFIG = "graph-pack"
PACK_PROMPT_CONFIG = "pack-prompt"  # arm D: pack + graph-pack system copy, no tools
PACK_CONFIGS = frozenset({PACK_CONFIG, PACK_PROMPT_CONFIG})

TOOLS = [
    dict(name="labels", description="Count of objects per label.", parameters=dict(type="object", properties={})),
    dict(name="rooms", description="Rooms with name, area, center and object label counts.",
         parameters=dict(type="object", properties={})),
    dict(name="objects", description="Objects, optionally filtered by exact label, room id, or confirmed by time t.",
         parameters=dict(type="object", properties=dict(label=dict(type="string"), room=dict(type="integer"),
                                                         t=dict(type="number")))),
    dict(name="object_by_text",
         description="Candidate objects via closed class-name match. May abstain — then look_place, do not trust a wrong top hit.",
         parameters=dict(type="object", properties=dict(text=dict(type="string"), t=dict(type="number"),
                                                         k=dict(type="integer")), required=["text"])),
    dict(name="describe",
         description="Geometry/label plus where/landmarks. appearance/state unknown until a look* tool.",
         parameters=dict(type="object", properties=dict(id=dict(type="integer"), t=dict(type="number")),
                         required=["id"])),
    dict(name="presence", description="Whether an object was present at time t.",
         parameters=dict(type="object", properties=dict(id=dict(type="integer"), t=dict(type="number")),
                         required=["id", "t"])),
    dict(name="related", description="on / inside edges both ways and the nearest objects with distances.",
         parameters=dict(type="object", properties=dict(id=dict(type="integer")), required=["id"])),
    dict(name="relative",
         description="Where b is relative to a in a co-visible frame. Abstains if never seen together — use look_together.",
         parameters=dict(type="object", properties=dict(a=dict(type="integer"), b=dict(type="integer")),
                         required=["a", "b"])),
    dict(name="distance", description="Centroid distance in meters between two objects.",
         parameters=dict(type="object", properties=dict(a=dict(type="integer"), b=dict(type="integer")),
                         required=["a", "b"])),
    dict(name="places_between", description="Walkable route between two objects: length, places, rooms crossed.",
         parameters=dict(type="object", properties=dict(a=dict(type="integer"), b=dict(type="integer")),
                         required=["a", "b"])),
    dict(name="robot_pose", description="Robot position, heading, height above floor and room at time t.",
         parameters=dict(type="object", properties=dict(t=dict(type="number")), required=["t"])),
    dict(name="collapse", description="Fold object parts into their parent object.",
         parameters=dict(type="object", properties=dict(ids=dict(type="array", items=dict(type="integer"))),
                         required=["ids"])),
]

LOOK_TOOLS = [
    dict(name="look",
         description="Judgable object crops (time-diverse, mid-scale preferred) for identity/color/state.",
         parameters=dict(type="object", properties=dict(id=dict(type="integer")), required=["id"])),
    dict(name="look_around",
         description="Wide crops of an object and its nearest neighbors — use when the id may be wrong/open-vocab.",
         parameters=dict(type="object",
                         properties=dict(id=dict(type="integer"),
                                         radius_m=dict(type="number"),
                                         k=dict(type="integer")),
                         required=["id"])),
    dict(name="look_place",
         description="Informative full-ish frames for a room or near an object/time — use after abstain or for area search.",
         parameters=dict(type="object",
                         properties=dict(room=dict(type="integer"),
                                         near_id=dict(type="integer"),
                                         t=dict(type="number"),
                                         k=dict(type="integer")))),
    dict(name="look_together",
         description="One co-visible frame crop covering objects a and b — required when relative() abstains.",
         parameters=dict(type="object",
                         properties=dict(a=dict(type="integer"), b=dict(type="integer")),
                         required=["a", "b"])),
]

JUDGE = """You are an AI assistant who will help me to evaluate the response given the question and the
correct answer. To mark a response, you should output a single integer between 1 and 5 (including 1, 5).
5 means that the response perfectly matches the answer. 1 means that the response is completely
different from the answer.

Example 1:
Question: Is it overcast?
Answer: no
Response: yes
Your mark: 1

Example 2:
Question: Who is standing at the table?
Answer: woman
Response: Jessica
Your mark: 3

Example 3:
Question: Are there drapes to the right of the bed?
Answer: yes
Response: yes
Your mark: 5

Your Turn:
Question: {question}
Answer: {answer}
Extra Answers: {aliases}
Response: {response}
Your mark:"""

lock = threading.Lock()


def harness(agent_name: str = "eqa_memory") -> BasicAgentHarness:
    return BasicAgentHarness(
        model=MODEL, api_key=paths.openai_api_key(), max_rounds=MAX_ROUNDS, agent_name=agent_name,
    )


_pack_cache: tuple[list[float], list[str]] | None = None


def load_frame_pack() -> tuple[list[float], list[str]]:
    """Reuse openai-frames pack cache (FRAME_DT=4, LONG_EDGE=512) under eqa_out()."""
    global _pack_cache
    if _pack_cache is not None:
        return _pack_cache
    cache = OUT / f"framepack-dt{PACK_FRAME_DT:g}-e{PACK_LONG_EDGE}.json"
    if not cache.exists():
        raise FileNotFoundError(
            f"missing frame pack {cache}; run eqa_frames.py once to build it"
        )
    data = json.loads(cache.read_text(encoding="utf-8"))
    _pack_cache = (data["times"], data["images"])
    return _pack_cache


def pack_user_content(question: str) -> list[dict]:
    """User turn: same uniform trajectory frames as openai-frames, then the question."""
    times, images = load_frame_pack()
    content = [
        dict(
            type="input_text",
            text=(
                "These are frames from a robot's RGB camera as it walked through an indoor office "
                f"for about 164 seconds (uniform sample every {PACK_FRAME_DT:g}s). "
                "Each image is labeled with its time in seconds."
            ),
        ),
    ]
    for t, b64 in zip(times, images):
        content += [
            dict(type="input_text", text=f"t={t}s"),
            dict(type="input_image", image_url=f"data:image/jpeg;base64,{b64}"),
        ]
    content.append(dict(type="input_text", text=f"Question: {question}"))
    return content


_views_cache: dict | None = None


def object_views() -> dict:
    global _views_cache
    if _views_cache is None:
        _views_cache = json.loads((paths.objects_dir() / "object-views.json").read_text())
    return _views_cache


def _select_views(views: list[dict], n: int = LOOK_VIEWS, min_dt: float = LOOK_MIN_DT) -> list[dict]:
    """Prefer judgable mid-scale segments, spread in time — not only the largest mask peaks."""
    if not views:
        return []
    pix = np.array([v["pixels"] for v in views], float)
    lo, hi = np.percentile(pix, 25), np.percentile(pix, 85)
    # Mid-scale first (state/open-closed readable), then fallback to largest.
    mid = [v for v in views if lo <= v["pixels"] <= hi] or list(views)
    ranked = sorted(mid, key=lambda v: -v["pixels"]) + sorted(
        (v for v in views if v not in mid), key=lambda v: -v["pixels"]
    )
    chosen: list[dict] = []
    for v in ranked:
        if any(abs(v["t"] - c["t"]) < min_dt for c in chosen):
            continue
        chosen.append(v)
        if len(chosen) >= n:
            break
    if len(chosen) < n:
        for v in sorted(views, key=lambda v: -v["pixels"]):
            if v in chosen:
                continue
            chosen.append(v)
            if len(chosen) >= n:
                break
    return sorted(chosen, key=lambda v: v["t"])


def _encode_rgb(rgb, long_edge: int = 512) -> str:
    w, h = rgb.size
    scale = long_edge / max(w, h)
    if scale < 1:
        rgb = rgb.resize((max(1, int(w * scale)), max(1, int(h * scale))))
    buf = io.BytesIO()
    rgb.save(buf, format="JPEG", quality=85)
    return base64.b64encode(buf.getvalue()).decode()


def _mask_box(row, regions, context: float = LOOK_CONTEXT):
    rgb = image(row)
    with np.load(mask_path("panoptic", row)) as f:
        ys, xs = np.nonzero(np.isin(f["ids"], regions))
    if not len(xs):
        return None
    cx, cy = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2
    w, h = np.ptp(xs) + 1, np.ptp(ys) + 1
    half = max(w, h, 120) * context / 2
    box = [int(max(cx - half, 0)), int(max(cy - half, 0)),
           int(min(cx + half, rgb.width)), int(min(cy + half, rgb.height))]
    return rgb.crop(box)


def crops(memory, oid):
    """Pixel evidence for one object: time-diverse, mid-scale crops with context."""
    views = object_views().get(str(oid), [])
    out = []
    for v in _select_views(views):
        row = memory.frames[v["i"]]
        crop = _mask_box(row, v["regions"])
        if crop is None:
            continue
        out.append((v["t"], _encode_rgb(crop)))
    return out


def _pick_diverse(cands: list[dict], k: int, min_dt: float, prefer_t: float | None = None) -> list[dict]:
    if prefer_t is not None:
        cands = sorted(cands, key=lambda c: (abs(c["t"] - prefer_t), -c["score"]))
    else:
        cands = sorted(cands, key=lambda c: -c["score"])
    chosen = []
    for c in cands:
        if any(abs(c["t"] - x["t"]) < min_dt for x in chosen):
            continue
        chosen.append(c)
        if len(chosen) >= k:
            break
    return sorted(chosen, key=lambda c: c["t"])


def place_frames(memory, room=None, near_id=None, t=None, k: int = LOOK_PLACE_K):
    """Informative area frames from object-view times in a room / near an id (no open-vocab index)."""
    if room is None and near_id is None and t is None:
        return [], dict(reason="pass room, near_id, and/or t")
    scoped = []
    for r in memory.static():
        if near_id is not None:
            if memory.distance(int(near_id), r["id"]) > LOOK_AROUND_RADIUS * 1.6:
                continue
        if room is not None:
            rr = memory.room_of(r["id"])
            if not rr or rr["id"] != int(room):
                continue
        scoped.append(r["id"])
    if near_id is not None and int(near_id) not in scoped:
        scoped.append(int(near_id))
    # Score frames by total object-view pixels (proxy for informative content).
    scores: dict[int, float] = defaultdict(float)
    times: dict[int, float] = {}
    for oid in scoped:
        for v in object_views().get(str(oid), []):
            scores[v["i"]] += float(v["pixels"])
            times[v["i"]] = float(v["t"])
    if t is not None and not scores:
        # Fall back to nearest robot times around t.
        idx = int(np.argmin([abs(row["t"] - float(t)) for row in memory.frames]))
        for j in range(max(0, idx - 6), min(len(memory.frames), idx + 7), 3):
            scores[j] = 1.0
            times[j] = float(memory.frames[j]["t"])
    cands = [dict(i=i, t=times[i], score=s) for i, s in scores.items()]
    chosen = _pick_diverse(cands, k=k, min_dt=LOOK_MIN_DT, prefer_t=float(t) if t is not None else None)
    out = []
    for c in chosen:
        row = memory.frames[c["i"]]
        out.append((c["t"], _encode_rgb(image(row), long_edge=PLACE_LONG_EDGE)))
    meta = dict(room=room, near_id=near_id, t=t, n_objects_scoped=len(scoped), frames=[c["t"] for c in chosen])
    return out, meta


def around_frames(memory, oid, radius_m: float = LOOK_AROUND_RADIUS, k: int = LOOK_AROUND_K):
    """Anchor object crop plus nearest neighbors — for open-vocab near a wrong/right id."""
    oid = int(oid)
    got = []
    # Wider context on the anchor first.
    views = _select_views(object_views().get(str(oid), []), n=2)
    for v in views:
        crop = _mask_box(memory.frames[v["i"]], v["regions"], context=LOOK_CONTEXT + 1.0)
        if crop is not None:
            got.append((v["t"], _encode_rgb(crop), f"anchor id={oid} label={memory.records[oid]['label']}"))
    for n in memory.nearest(oid, k=max(k, 6)):
        if n["distance_m"] > radius_m:
            continue
        vs = _select_views(object_views().get(str(n["id"]), []), n=1)
        if not vs:
            continue
        v = vs[0]
        crop = _mask_box(memory.frames[v["i"]], v["regions"], context=LOOK_CONTEXT)
        if crop is None:
            continue
        got.append((v["t"], _encode_rgb(crop),
                    f"near id={n['id']} label={n['label']} dist={n['distance_m']}m"))
        if len(got) >= k + 1:
            break
    return got


def together_frame(memory, a: int, b: int):
    """One co-visible frame with a box covering both masks (or abstain meta)."""
    a, b = int(a), int(b)
    both = memory.co_visible_frames(a, b)
    if not both:
        return None, dict(a=a, b=b, abstain=True, reason="no co-visible frame")
    i = both[len(both) // 2]
    row = memory.frames[i]
    rgb = image(row)
    views = object_views()
    regions = []
    for oid in (a, b):
        # Regions from any view on this frame index, else skip mask union.
        for v in views.get(str(oid), []):
            if v["i"] == i:
                regions.extend(v["regions"])
                break
    if regions:
        with np.load(mask_path("panoptic", row)) as f:
            ys, xs = np.nonzero(np.isin(f["ids"], regions))
        if len(xs):
            pad = 80
            box = [int(max(xs.min() - pad, 0)), int(max(ys.min() - pad, 0)),
                   int(min(xs.max() + pad, rgb.width)), int(min(ys.max() + pad, rgb.height))]
            rgb = rgb.crop(box)
    t = round(float(row["t"]), 2)
    return (t, _encode_rgb(rgb, long_edge=PLACE_LONG_EDGE)), dict(
        a=a, b=b, frame_t=t, abstain=False, n_co_visible=len(both),
    )


def _followup_images(title: str, items: list[tuple]) -> ToolResult:
    """items: (t, b64) or (t, b64, caption)."""
    if not items:
        return dict(views=[], reason="no frames")
    content = [dict(type="input_text", text=title)]
    times = []
    for item in items:
        t, b = item[0], item[1]
        cap = item[2] if len(item) > 2 else f"t={t}s"
        times.append(t)
        content += [dict(type="input_text", text=str(cap)),
                    dict(type="input_image", image_url=f"data:image/jpeg;base64,{b}")]
    return ToolResult(output=dict(views=times, n_views=len(items)), followup=[dict(role="user", content=content)])


def call(memory, name, args):
    with lock:
        if name == "labels":
            return memory.labels()
        if name == "rooms":
            return memory.rooms()
        if name == "objects":
            return memory.objects(label=args.get("label"), room=args.get("room"), t=args.get("t"))
        if name == "object_by_text":
            return memory.object_by_text(args["text"], t=args.get("t"), k=int(args.get("k", 5)))
        if name == "describe":
            return memory.describe(int(args["id"]), args.get("t"))
        if name == "presence":
            return memory.presence(int(args["id"]), float(args["t"]))
        if name == "related":
            return memory.related(int(args["id"]))
        if name == "relative":
            return memory.relative(int(args["a"]), int(args["b"]))
        if name == "distance":
            return memory.distance(int(args["a"]), int(args["b"]))
        if name == "places_between":
            return memory.places_between(int(args["a"]), int(args["b"]))
        if name == "robot_pose":
            return memory.robot_pose(float(args["t"]))
        if name == "collapse":
            return memory.collapse([int(x) for x in args["ids"]])
    raise KeyError(name)


def answer(memory, case, config):
    agent = harness(agent_name=f"eqa_{config}")
    if config == "blind":
        text, trace = agent.complete(
            BLIND + "\nQuestion: " + case["inputs"], case_id=case["id"],
        )
        return text, trace.as_tool_list(), trace.as_dict()

    # Arm D: identical system copy + pack as graph-pack, but no tool loop.
    if config == PACK_PROMPT_CONFIG:
        system = ONTOLOGY + LOOK_NOTE + PACK_NOTE
        items = [
            dict(role="system", content=system),
            dict(role="user", content=pack_user_content(case["inputs"])),
        ]
        text, trace = agent.complete(items, case_id=case["id"])
        return text, trace.as_tool_list(), trace.as_dict()

    tools = [dict(type="function", **t) for t in TOOLS + LOOK_TOOLS]
    if config == PACK_CONFIG:
        system = ONTOLOGY + LOOK_NOTE + PACK_NOTE
        items = [
            dict(role="system", content=system),
            dict(role="user", content=pack_user_content(case["inputs"])),
        ]
    else:
        items = [
            dict(role="system", content=ONTOLOGY + LOOK_NOTE),
            dict(role="user", content=case["inputs"]),
        ]

    def on_tool(name, args):
        if name == "look":
            got = crops(memory, int(args["id"]))
            if not got:
                return dict(id=args["id"], views=[], reason="no stored views; try look_around or look_place")
            return _followup_images(
                f"look({args['id']}) — confirm identity/appearance/state from these crops:",
                [(t, b, f"object {args['id']} at t={t}s") for t, b in got],
            )
        if name == "look_around":
            got = around_frames(
                memory, int(args["id"]),
                radius_m=float(args.get("radius_m", LOOK_AROUND_RADIUS)),
                k=int(args.get("k", LOOK_AROUND_K)),
            )
            if not got:
                return dict(id=args["id"], views=[], reason="no neighbor views")
            return _followup_images(
                f"look_around({args['id']}) — anchor + neighbors; answer from pixels, not labels alone:",
                got,
            )
        if name == "look_place":
            got, meta = place_frames(
                memory,
                room=args.get("room"),
                near_id=args.get("near_id"),
                t=args.get("t"),
                k=int(args.get("k", LOOK_PLACE_K)),
            )
            if not got:
                return dict(**meta, views=[])
            result = _followup_images(
                "look_place — area frames for open-vocab / abstain follow-up; describe what you see:",
                [(t, b, f"area frame t={t}s") for t, b in got],
            )
            if isinstance(result, ToolResult):
                result.output = dict(result.output, **meta)
            return result
        if name == "look_together":
            got, meta = together_frame(memory, int(args["a"]), int(args["b"]))
            if got is None:
                return meta
            return _followup_images(
                f"look_together({args['a']},{args['b']}) — co-visible pair; use for left/right/behind:",
                [(got[0], got[1], f"together at t={got[0]}s")],
            )
        return call(memory, name, args)

    text, trace = agent.run(
        input=items, tools=tools, on_tool=on_tool, case_id=case["id"],
    )
    return text, trace.as_tool_list(), trace.as_dict()


def grade(case, response):
    ans = case["reference_outputs"]["answer"]
    prompt = JUDGE.format(question=case["inputs"], answer=ans["text"], aliases="; ".join(ans["aliases"]),
                          response=response)
    text, _ = harness(agent_name="eqa_judge").complete(prompt, case_id=case["id"])
    digits = [int(ch) for ch in text if ch in "12345"]
    return digits[0] if digits else 1


def run(config):
    OUT.mkdir(exist_ok=True)
    setup_otel(service_name=f"basic-agent-harness-{config}", trace_dir=OTEL / config)
    path = OUT / f"{config}.json"
    done = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    cases = json.loads(QUESTIONS.read_text(encoding="utf-8"))
    memory = None
    if config != PACK_PROMPT_CONFIG:
        memory = SceneMemory()
        # Build every lazy index before threads share the memory.
        memory.class_embeddings, memory.graph, memory.lift, memory.parent, memory.poses  # noqa: B018
    pack_meta = {}
    if config in PACK_CONFIGS:
        times, images = load_frame_pack()
        pack_meta = dict(frames=len(images), frame_dt=PACK_FRAME_DT, long_edge=PACK_LONG_EDGE)

    def one(case):
        if case["id"] in done:
            return
        response, tool_trace, agent_trace = answer(memory, case, config)
        mark = grade(case, response)
        with lock:
            row = dict(
                category=case["category"], question=case["inputs"],
                reference=case["reference_outputs"]["answer"]["text"],
                response=response, mark=mark, tool_calls=len(tool_trace),
                trace=tool_trace, agent_trace=agent_trace, harness="basic_agent_harness",
                otel_dir=str(otel_trace_dir()), model=MODEL, config=config,
            )
            if pack_meta:
                row.update(pack_meta)
            done[case["id"]] = row
            path.write_text(json.dumps(done, indent=1), encoding="utf-8")
            print(f"{mark}  {case['id']}: {response[:90]!r}", flush=True)

    with ThreadPoolExecutor(WORKERS) as pool:
        list(pool.map(one, cases))
    flush_otel()
    by = defaultdict(list)
    for r in done.values():
        by[r["category"]].append((r["mark"] - 1) / 4 * 100)
    summary = {k: dict(n=len(v), score=round(float(np.mean(v)), 1)) for k, v in sorted(by.items())}
    summary["all"] = dict(
        n=len(done),
        score=round(float(np.mean([(r["mark"] - 1) / 4 * 100 for r in done.values()])), 1),
        tool_calls_mean=round(float(np.mean([r["tool_calls"] for r in done.values()])), 1),
        otel_dir=str(otel_trace_dir()),
        model=MODEL,
        config=config,
        **pack_meta,
    )
    (OUT / f"{config}-summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(json.dumps(summary, indent=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "config",
        choices=["blind", "graph", "look", PACK_CONFIG, PACK_PROMPT_CONFIG],
    )
    run(parser.parse_args().config)


if __name__ == "__main__":
    main()
