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

"""Forced caption-retrieval baseline: pick ≤K pack frames from captions, then answer.

Ablation vs full pack (A/D): agent never sees all 41 images. Tools off.
Flow per question:
  1) Caption table only → model returns up to K times to load.
  2) Those RGB frames + question → short answer (same judge as eqa_run.grade).

Default K=8 → ``<eqa_out>/retrieve8-caption/``. Use ``--max-frames 4`` for retrieve4.
Requires ``framepack-dt4-e512.captions.json`` from ``eqa_frame_captions.py``.
"""

from __future__ import annotations

import argparse
import json
import re
import threading
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from dimos.agents.basic_harness import BasicAgentHarness
from dimos.agents.basic_harness.otel import flush_otel, otel_trace_dir, setup_otel
from dimos.mapping.metric.moshi555 import paths
from dimos.mapping.metric.moshi555.eqa_run import QUESTIONS, grade

OUT = paths.eqa_out()
PACK = OUT / "framepack-dt4-e512.json"
CAPTIONS = OUT / "framepack-dt4-e512.captions.json"
MODEL = paths.DEFAULT_MODEL
WORKERS = 4

SELECT_PROMPT = """You answer questions about an indoor office a robot walked through for about 164 seconds.
You are given ONE-SENTENCE captions of uniform RGB samples (every 4s). Images are NOT attached yet.

Pick up to {max_frames} frame times that are most useful to answer the question by looking at pixels.
Reply with ONLY a JSON array of times in seconds, e.g. [13.01, 37.01, 73.0]. No other text.

Caption table:
{table}

Question: {question}
"""

ANSWER_PROMPT = """These are the RGB frames you requested (labeled by time). Use only what you see here
plus the captions you already used for selection. Answer the question in a few words.

Question: {question}
"""

lock = threading.Lock()


def load_pack() -> tuple[list[float], list[str]]:
    data = json.loads(PACK.read_text(encoding="utf-8"))
    return [float(t) for t in data["times"]], data["images"]


def load_captions() -> dict:
    if not CAPTIONS.exists():
        raise SystemExit(f"missing {CAPTIONS}; run eqa_frame_captions.py first")
    return json.loads(CAPTIONS.read_text(encoding="utf-8"))


def caption_table(cap_data: dict, times: list[float]) -> str:
    frames = cap_data["frames"]
    lines = []
    for i, t in enumerate(times):
        fid = f"i{i:02d}_t{float(t):.2f}"
        row = frames.get(fid) or {}
        # also try key by scanning
        if not row:
            for k, v in frames.items():
                if abs(float(v.get("t", -1)) - float(t)) < 1e-3:
                    row = v
                    break
        cap = (row.get("caption") or "").strip() or "(no caption)"
        lines.append(f"- t={float(t):.2f}s | {fid} | {cap}")
    return "\n".join(lines)


def parse_times(text: str, legal: list[float], k: int) -> list[float]:
    """Parse JSON array or loose numbers; snap to nearest pack times; unique; ≤k."""
    chosen: list[float] = []
    arr = None
    # Prefer first [...] JSON array
    m = re.search(r"\[[^\]]*\]", text or "", flags=re.S)
    if m:
        try:
            arr = json.loads(m.group(0))
        except json.JSONDecodeError:
            arr = None
    if not isinstance(arr, list):
        nums = re.findall(r"\d+(?:\.\d+)?", text or "")
        arr = [float(x) for x in nums]
    for raw in arr:
        try:
            val = float(raw)
        except (TypeError, ValueError):
            continue
        snap = min(legal, key=lambda t: abs(t - val))
        if any(abs(snap - c) < 1e-6 for c in chosen):
            continue
        chosen.append(snap)
        if len(chosen) >= k:
            break
    return chosen


def select_frames(
    table: str, question: str, times: list[float], case_id: str, max_frames: int,
) -> tuple[list[float], str]:
    agent = BasicAgentHarness(
        model=MODEL, api_key=paths.openai_api_key(), agent_name="eqa_retrieve_select",
    )
    prompt = SELECT_PROMPT.format(max_frames=max_frames, table=table, question=question)
    text, _ = agent.complete(prompt, case_id=f"{case_id}__select")
    return parse_times(text, times, max_frames), text


def answer_with_frames(
    question: str,
    chosen: list[float],
    times: list[float],
    images: list[str],
    case_id: str,
) -> tuple[str, dict]:
    by_t = {t: b64 for t, b64 in zip(times, images)}
    content = [dict(type="input_text", text=ANSWER_PROMPT.format(question=question))]
    for t in chosen:
        content += [
            dict(type="input_text", text=f"t={t}s"),
            dict(type="input_image", image_url=f"data:image/jpeg;base64,{by_t[t]}"),
        ]
    content.append(dict(type="input_text", text=f"Question: {question}"))
    agent = BasicAgentHarness(
        model=MODEL, api_key=paths.openai_api_key(), agent_name="eqa_retrieve_answer",
    )
    text, trace = agent.complete([dict(role="user", content=content)], case_id=case_id)
    return text, trace.as_dict()


def run(max_frames: int = 8, name: str | None = None) -> None:
    if not paths.openai_api_key():
        raise SystemExit("OPENAI_API_KEY missing")
    name = name or f"retrieve{max_frames}"
    run_dir = OUT / f"{name}-caption"
    otel = run_dir / "otel"
    run_dir.mkdir(parents=True, exist_ok=True)
    setup_otel(service_name=f"basic-agent-harness-{name}", trace_dir=otel)
    path = run_dir / f"{name}.json"
    done = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    cases = json.loads(QUESTIONS.read_text(encoding="utf-8"))
    times, images = load_pack()
    cap_data = load_captions()
    table = caption_table(cap_data, times)

    def one(case):
        if case["id"] in done:
            return
        chosen, select_raw = select_frames(
            table, case["inputs"], times, case["id"], max_frames,
        )
        if not chosen:
            # Fallback: uniform subsample if parse failed
            step = max(1, len(times) // max_frames)
            chosen = times[::step][:max_frames]
        response, agent_trace = answer_with_frames(
            case["inputs"], chosen, times, images, case["id"],
        )
        mark = grade(case, response)
        with lock:
            done[case["id"]] = dict(
                category=case["category"],
                question=case["inputs"],
                reference=case["reference_outputs"]["answer"]["text"],
                response=response,
                mark=mark,
                tool_calls=0,
                frames_selected=chosen,
                n_frames=len(chosen),
                select_raw=select_raw,
                agent_trace=agent_trace,
                harness="basic_agent_harness",
                model=MODEL,
                config=name,
                max_frames=max_frames,
                otel_dir=str(otel_trace_dir()),
            )
            path.write_text(json.dumps(done, indent=1, ensure_ascii=False), encoding="utf-8")
            print(f"{mark}  {case['id']}: n={len(chosen)} {chosen} | {response[:80]!r}", flush=True)

    with ThreadPoolExecutor(WORKERS) as pool:
        list(pool.map(one, cases))
    flush_otel()

    by = defaultdict(list)
    for r in done.values():
        by[r["category"]].append((r["mark"] - 1) / 4 * 100)
    summary = {k: dict(n=len(v), score=round(float(np.mean(v)), 1)) for k, v in sorted(by.items())}
    n_frames = [r["n_frames"] for r in done.values()]
    summary["all"] = dict(
        n=len(done),
        score=round(float(np.mean([(r["mark"] - 1) / 4 * 100 for r in done.values()])), 1),
        localization=summary.get("object localization", {}).get("score"),
        frames_selected_mean=round(float(np.mean(n_frames)), 2) if n_frames else 0,
        frames_selected_max=max(n_frames) if n_frames else 0,
        max_frames=max_frames,
        model=MODEL,
        config=name,
        captions=str(CAPTIONS),
        otel_dir=str(otel_trace_dir()),
    )
    (run_dir / f"{name}-summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(json.dumps(summary, indent=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cmd", nargs="?", default="run", choices=["run"])
    parser.add_argument("--max-frames", type=int, default=8)
    parser.add_argument("--name", default=None, help="Arm/artifact name (default retrieve{K})")
    args = parser.parse_args()
    run(max_frames=args.max_frames, name=args.name)


if __name__ == "__main__":
    main()
