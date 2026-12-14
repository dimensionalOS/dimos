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

"""One-off: caption the openai-frames RGB pack (one spatial sentence per frame).

Resume-safe sidecar next to the pack:
  ``<eqa_out>/framepack-dt4-e512.captions.json``

Uses the same OpenAI vision path as A/D (OPENAI_API_KEY, ``paths.DEFAULT_MODEL``).
"""

from __future__ import annotations

import argparse
import json
import threading
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from dimos.agents.basic_harness import BasicAgentHarness
from dimos.mapping.metric.moshi555 import paths

OUT = paths.eqa_out()
PACK = OUT / "framepack-dt4-e512.json"
SIDECAR = OUT / "framepack-dt4-e512.captions.json"
MODEL = paths.DEFAULT_MODEL
WORKERS = 4
PROMPT = (
    "One short sentence caption of this robot RGB frame from an indoor office walk. "
    "Mention the room/area if clear, salient objects, and simple layout cues "
    "(left/right, foreground/background, walls, desks, doors). No speculation beyond the image."
)

lock = threading.Lock()


def load_pack() -> tuple[list[float], list[str]]:
    data = json.loads(PACK.read_text(encoding="utf-8"))
    return data["times"], data["images"]


def load_sidecar() -> dict:
    if SIDECAR.exists():
        return json.loads(SIDECAR.read_text(encoding="utf-8"))
    return dict(model=MODEL, pack=str(PACK), frames={})


def save_sidecar(data: dict) -> None:
    SIDECAR.parent.mkdir(parents=True, exist_ok=True)
    SIDECAR.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def frame_id(t: float, i: int) -> str:
    return f"i{i:02d}_t{float(t):.2f}"


def caption_one(i: int, t: float, b64: str) -> tuple[str, str]:
    agent = BasicAgentHarness(model=MODEL, api_key=paths.openai_api_key(), agent_name="eqa_frame_caption")
    content = [
        dict(type="input_text", text=PROMPT),
        dict(type="input_text", text=f"Frame {frame_id(t, i)} at t={t}s"),
        dict(type="input_image", image_url=f"data:image/jpeg;base64,{b64}"),
    ]
    text, _ = agent.complete([dict(role="user", content=content)], case_id=frame_id(t, i))
    return frame_id(t, i), (text or "").strip()


def run(workers: int = WORKERS) -> None:
    if not paths.openai_api_key():
        raise SystemExit("OPENAI_API_KEY missing")
    if not PACK.exists():
        raise SystemExit(f"missing pack {PACK}; run eqa_frames.py first")
    times, images = load_pack()
    data = load_sidecar()
    data["model"] = MODEL
    data["pack"] = str(PACK)
    frames = data.setdefault("frames", {})

    todo = []
    for i, (t, b64) in enumerate(zip(times, images)):
        fid = frame_id(t, i)
        if fid in frames and frames[fid].get("caption"):
            continue
        todo.append((i, float(t), b64, fid))
    print(f"pack={len(times)} done={len(times) - len(todo)} todo={len(todo)} model={MODEL}", flush=True)

    def one(item):
        i, t, b64, fid = item
        _, caption = caption_one(i, t, b64)
        with lock:
            frames[fid] = dict(index=i, t=t, caption=caption)
            data["frames"] = frames
            data["n"] = len(frames)
            save_sidecar(data)
        print(f"{fid}: {caption[:100]!r}", flush=True)
        return fid

    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(one, todo))
    # Stable order in sidecar
    ordered = {
        frame_id(t, i): frames[frame_id(t, i)]
        for i, t in enumerate(times)
        if frame_id(t, i) in frames
    }
    data["frames"] = ordered
    data["n"] = len(ordered)
    data["times"] = times
    save_sidecar(data)
    print(f"wrote {SIDECAR} n={data['n']}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=WORKERS)
    run(workers=parser.parse_args().workers)


if __name__ == "__main__":
    main()
