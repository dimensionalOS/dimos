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

"""Interleave cases with fixed shuffled order in isolated warm interpreters."""

import json
import os
from pathlib import Path
import random
from statistics import median
import subprocess
import sys
import time
from typing import Any

R = Path(os.environ["R"])
controls = "--controls" in sys.argv
kitchen_available = (R / "kitchen.mjb").exists()
kinds = ["pfull", "packed", "jall", "jfull", "jdelta"] if controls else ["pfull", "jfull", "jdelta"]
seed = 134973
rng = random.Random(seed)
workers = {}


def launch(k: str) -> subprocess.Popen[str]:
    src = os.environ["P" if k == "p" else "J"]
    env = {**os.environ, "SIDE": k, "PYTHONPATH": src + ":" + str(R / "messages")}
    w = subprocess.Popen(
        [sys.executable, "-B", str(R / "demo_state.py")],
        env=env,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
    )
    workers[k] = w
    return w


def getrow(w: subprocess.Popen[str]) -> Any:
    s = w.stdout.readline()
    if not s:
        raise RuntimeError(f"worker exited {w.poll()}")
    return json.loads(s)


def run(w: subprocess.Popen[str], x: dict[str, Any]) -> dict[str, Any]:
    print(json.dumps(x), file=w.stdin, flush=True)
    return getrow(w)


def main() -> None:
    st = time.monotonic()
    head = {s: getrow(launch(s)) for s in "pj"}
    print(head, flush=True)
    (R / ("control_runtime.json" if controls else "runtime.json")).write_text(
        json.dumps(head, indent=2)
    )
    with (R / ("control.jsonl" if controls else "state.jsonl")).open("w") as fout:
        scenes = (
            ("kitchen", "32", "512", "2048")
            if controls
            else ("kitchen", "0", "32", "128", "512", "2048")
        )
        for case in scenes:
            if case == "kitchen" and not kitchen_available:
                continue
            kitchen = case == "kitchen"
            count, warm = (
                ((240 if controls else 270), 18)
                if kitchen
                else (56, 9)
                if int(case) <= 128
                else (24, 6)
                if case == "512"
                else (12, 4)
                if controls
                else (16, 5)
            )
            fractions = (
                [None] if kitchen else [0.0] if case == "0" else [0.01] if controls else [0.01, 1.0]
            )
            for frac in fractions:
                times = {k: [] for k in kinds}
                sizes = {k: [] for k in kinds}
                for r in range(5):
                    start = [1160, 1740, 2110, 3550, 4520][r] if kitchen else (r * count + 12)
                    order = list(kinds)
                    rng.shuffle(order)
                    hashes = set()
                    for kind in order:
                        x = dict(
                            case=case,
                            kind=kind,
                            start=start,
                            count=count,
                            warm=warm,
                            fraction=frac,
                            repeat=r,
                        )
                        y = run(workers[kind[0]], x)
                        hashes.add(y["hash"])
                        times[kind].append(median(row[3] for row in y["rows"]) / 1e6)
                        sizes[kind].append(median(row[5] for row in y["rows"]))
                        print(json.dumps(y, separators=(",", ":")), file=fout, flush=True)
                    assert len(hashes) == 1
                print(
                    f"{time.monotonic() - st:.1f}s",
                    case,
                    frac,
                    [(k, round(median(times[k]), 3), median(sizes[k])) for k in kinds],
                    flush=True,
                )


if __name__ == "__main__":
    try:
        main()
    finally:
        for p in workers.values():
            p.stdin.close()
            p.wait(timeout=12)
