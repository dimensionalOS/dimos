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

"""Fit robot_calibration.icp_distrust (rotation / translation variance components; config.rs states the rule).

Model: closure i's error is Gaussian at its fit covariance F_i with each block times its icp_distrust (rotation,
translation); two closures' errors correlate by the scans they share, rho_ij (solve::shared_scans: |A ∩ B| /
sqrt(|A||B|), exact for errors that are the mean of independent per-scan contributions). For each pair of committed
closures overlapping in both ends with different targets, d = closure j's residual predicted from closure i through the
odometry; its block b has covariance k_b (1 - rho)(F_i + F_j)_b + O_b (O: the odometry steps between the two sources
and the two targets, diagonal, at the stated odometry error estimate). Each k_b solves median over pairs of
d_b^T C_b(k)^-1 d_b = chi-square(3)'s median (C grows with k: one root, bisection on log k).
Not biased by GNC's selection: every committed closure, before any verdict, and no solve residual (no leverage, no cutoff
truncation); the median holds with up to half the pairs from wrong places. Left: committed closures passed the gates
(yank vs the graph, ICP fitness), which judge each closure against the graph, not against its pass-mates.
Approximations: F_i is summed with F_j without moving it into j's frame; the odometry chains are <= 2 target half ranges.
Production value: the pooled fit over every recording; leave-one-recording-out (each map from the others) shows its spread.

    final_cost_check <run> --pair-estimate > <pairs dir>/<map>.jsonl   (each recording)
    python fit_closure_variance.py <pairs dir>   (*_jetson maps are the same recordings: left out) -> <pairs dir>/icp_distrust.json
"""

import json
from pathlib import Path
import sys

import numpy as np
from scipy.stats import chi2

MEDIAN = chi2.median(3)
BLOCKS = {"rotation": slice(0, 3), "translation": slice(3, 6)}


def load(path):
    rows = [json.loads(l) for l in open(path)]
    return [
        (np.array(r["d"]), np.array(r["fit"]), np.diag(r["odo"]), r["rho"])
        for r in rows
        if r["rho"] < 1.0
    ]


def fit_k(pairs, b):
    s = BLOCKS[b]

    def med(k):
        return np.median(
            [
                d[s] @ np.linalg.solve(k * (1 - rho) * f[s, s] + o[s, s], d[s])
                for d, f, o, rho in pairs
            ]
        )

    lo, hi = -6.0, 12.0
    for _ in range(70):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if med(10**mid) > MEDIAN else (lo, mid)
    return 10 ** ((lo + hi) / 2)


maps = {
    p.stem: load(p)
    for p in sorted(Path(sys.argv[1]).glob("*.jsonl"))
    if not p.stem.endswith("_jetson")
}
maps = {m: v for m, v in maps.items() if v}
pooled = [x for v in maps.values() for x in v]
out = {"all": {b: fit_k(pooled, b) for b in BLOCKS}}
print(
    "robot_calibration.icp_distrust (pooled):",
    {b: round(v, 3) for b, v in out["all"].items()},
    f"from {len(pooled)} pairs",
)
for m, v in maps.items():
    others = [x for o, w in maps.items() if o != m for x in w]
    own = {b: fit_k(v, b) for b in BLOCKS}
    out[m] = {b: fit_k(others, b) for b in BLOCKS}
    print(
        f"{m:22s} n {len(v):4d} own icp_distrust rotation {own['rotation']:9.2f} translation {own['translation']:8.3f}"
        f" | leave-one-out {out[m]['rotation']:.2f} / {out[m]['translation']:.3f}"
    )
json.dump(out, open(Path(sys.argv[1]) / "icp_distrust.json", "w"), indent=1)
