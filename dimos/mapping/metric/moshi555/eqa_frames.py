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

"""OpenEQA-style frame baseline: an OpenAI vision model answers from fixed RGB samples only.

No scene-graph tools, no file access. Uniform frames every FRAME_DT seconds of the Moshi 555
RealSense color stream are packed once and sent with each question via the basic agent
harness (Responses API). Grading reuses LLM-Match from ``eqa_run.py``.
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

from dimos.agents.basic_harness import BasicAgentHarness
from dimos.agents.basic_harness.otel import flush_otel, otel_trace_dir, setup_otel
from dimos.mapping.metric.moshi555 import paths
from dimos.mapping.metric.moshi555.data import START, STOP, frames, image
from dimos.mapping.metric.moshi555.eqa_run import QUESTIONS, grade

OUT = paths.eqa_out()
OTEL = OUT / "otel"
MODEL = paths.DEFAULT_MODEL
FRAME_DT = 4.
LONG_EDGE = 512
JPEG_Q = 80
WORKERS = 4
NAME = "openai-frames"

PROMPT = """These are frames from a robot's RGB camera as it walked through an indoor office for about
164 seconds. Each image is labeled with its time in seconds. Use only what you see in these frames.
Answer the question in a few words."""


def encode(row):
    rgb = image(row)
    w, h = rgb.size
    scale = LONG_EDGE / max(w, h)
    if scale < 1:
        rgb = rgb.resize((max(1, int(w * scale)), max(1, int(h * scale))))
    buf = io.BytesIO()
    rgb.save(buf, format="JPEG", quality=JPEG_Q)
    return base64.b64encode(buf.getvalue()).decode()


def pack():
    cache = OUT / f"framepack-dt{FRAME_DT:g}-e{LONG_EDGE}.json"
    if cache.exists():
        data = json.loads(cache.read_text())
        return data["times"], data["images"]
    times = np.arange(START, STOP + 1e-6, FRAME_DT)
    rows = [min(frames(), key=lambda row: abs(row["t"] - t)) for t in times]
    stamped = [round(float(row["t"]), 2) for row in rows]
    images = [encode(row) for row in rows]
    OUT.mkdir(exist_ok=True)
    cache.write_text(json.dumps(dict(times=stamped, images=images)))
    print("packed", len(images), "frames", "jpeg_mb",
          round(sum(len(x) for x in images) * 3 / 4 / 1e6, 1), flush=True)
    return stamped, images


def ask(times, images, question, case_id):
    content = [dict(type="input_text", text=PROMPT)]
    for t, b64 in zip(times, images):
        content += [dict(type="input_text", text=f"t={t}s"),
                    dict(type="input_image", image_url=f"data:image/jpeg;base64,{b64}")]
    content.append(dict(type="input_text", text=f"Question: {question}"))
    # Same basic agent harness as memory EQA — vision-only, no tools (still an agent turn).
    agent = BasicAgentHarness(model=MODEL, api_key=paths.openai_api_key(), agent_name="openai_frames")
    text, trace = agent.complete(
        [dict(role="user", content=content)], case_id=case_id,
    )
    return text, trace.as_dict()


def run():
    if not paths.openai_api_key():
        raise SystemExit("OPENAI_API_KEY missing from DimOS/.env")
    OUT.mkdir(exist_ok=True)
    setup_otel(service_name="basic-agent-harness-openai-frames", trace_dir=OTEL / NAME)
    path = OUT / f"{NAME}.json"
    done = json.loads(path.read_text()) if path.exists() else {}
    cases = json.loads(QUESTIONS.read_text())
    times, images = pack()
    lock = threading.Lock()

    def one(case):
        if case["id"] in done:
            return
        try:
            response, agent_trace = ask(times, images, case["inputs"], case["id"])
            mark = grade(case, response)
        except Exception as error:  # noqa: BLE001
            response = f"[error] {type(error).__name__}: {error}"
            agent_trace = {}
            mark = 1
        with lock:
            done[case["id"]] = dict(
                category=case["category"], question=case["inputs"],
                reference=case["reference_outputs"]["answer"]["text"],
                response=response, mark=mark, tool_calls=0,
                frames=len(images), frame_dt=FRAME_DT, model=MODEL,
                agent_trace=agent_trace, harness="basic_agent_harness",
                otel_dir=str(otel_trace_dir()),
            )
            path.write_text(json.dumps(done, indent=1))
            print(f"{mark}  {case['id']}: {response[:90]!r}", flush=True)

    with ThreadPoolExecutor(WORKERS) as pool:
        list(pool.map(one, cases))
    flush_otel()
    by = defaultdict(list)
    for r in done.values():
        by[r["category"]].append((r["mark"] - 1) / 4 * 100)
    summary = {k: dict(n=len(v), score=round(float(np.mean(v)), 1)) for k, v in sorted(by.items())}
    summary["all"] = dict(n=len(done),
                          score=round(float(np.mean([(r["mark"] - 1) / 4 * 100 for r in done.values()])), 1),
                          frames=len(images), frame_dt=FRAME_DT, model=MODEL,
                          otel_dir=str(otel_trace_dir()))
    (OUT / f"{NAME}-summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


def compare():
    configs = ["blind", "graph", "look", NAME]
    rows = {c: json.loads((OUT / f"{c}-summary.json").read_text())
            for c in configs if (OUT / f"{c}-summary.json").exists()}
    cats = sorted({k for s in rows.values() for k in s if k != "all"})
    print(f"{'category':28s}" + "".join(f"{c:>16s}" for c in configs if c in rows))
    for cat in cats + ["all"]:
        line = f"{cat:28s}"
        for c in configs:
            if c not in rows:
                continue
            cell = rows[c].get(cat, {})
            line += f"{cell.get('score', float('nan')):16.1f}" if cell else f"{'—':>16s}"
        print(line)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cmd", nargs="?", default="run", choices=["run", "compare"])
    args = parser.parse_args()
    if args.cmd == "compare":
        compare()
    else:
        run()
        compare()


if __name__ == "__main__":
    main()
