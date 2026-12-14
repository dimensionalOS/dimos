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

import json
import os
from pathlib import Path
import random
import subprocess
import sys
import time

from demo_sweep import getrow, run
import numpy as np

R = Path(os.environ["R"])
controls = "--controls" in sys.argv
kitchen_available = (R / "kitchen.mjb").exists()
rng = random.Random(851 if controls else 741)
workers = {}
try:
    st = time.monotonic()
    for k in ("p", "j"):
        src = os.environ["P" if k == "p" else "J"]
        env = {**os.environ, "SIDE": k, "PYTHONPATH": src + ":" + str(R / "messages")}
        w = subprocess.Popen(
            [sys.executable, "-B", str(R / "demo_delivery.py")],
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        workers[k] = w
        assert getrow(w) == "ready"
    with (R / ("control_tcp.jsonl" if controls else "delivery.jsonl")).open("w") as fout:
        for case, hz, n, frames in [
            ("kitchen", 200, 1, 160),
            ("kitchen", 500, 1, 400),
            ("kitchen", 200, 4, 160),
            ("512", 200, 1, 100),
            ("2048", 50, 1, 32),
        ]:
            if case == "kitchen" and not kitchen_available:
                continue
            for r in range(3):
                order = ["packed", "jdelta", "pfull"] if controls else ["pfull", "jfull", "jdelta"]
                rng.shuffle(order)
                for k in order:
                    x = run(
                        workers[k[0]],
                        dict(case=case, kind=k, hz=hz, count=frames, repeat=r, readers=n),
                    )
                    print(json.dumps(x, separators=(",", ":")), file=fout, flush=True)
                    samples = np.array([v for rec in x["receivers"] for v in rec["rows"]])
                    print(
                        round(time.monotonic() - st, 2),
                        case,
                        hz,
                        n,
                        k,
                        r,
                        round(frames * 1e9 / x["elapsed"], 2),
                        "Hz",
                        np.round(np.quantile(samples[:, 1] / 1e6, [0.5, 0.95]), 3),
                        "ms",
                        len(samples),
                        flush=True,
                    )
finally:
    for worker in workers.values():
        worker.stdin.close()
    for worker in workers.values():
        worker.wait(timeout=20)
