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

"""Aggregate text data saved next to this file. No simulator imports or live publishing."""

from collections import defaultdict
import csv
import json
import os
from pathlib import Path
from typing import Any

import numpy as np

root = Path(__file__).parent
os.chdir(root)


def read(file: str) -> list[dict[str, Any]]:
    return [json.loads(row) for row in Path(file).read_text().splitlines()]


def csvout(file: str, rows: list[dict[str, Any]]) -> None:
    with open(file, "w") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


local = []
for series in ["state", "control"]:
    grouped = defaultdict(list)
    hashes = defaultdict(set)
    trials = read(series + ".jsonl")
    has_kitchen = any(x["case"] == "kitchen" for x in trials)
    assert len(trials) == (
        (150 if has_kitchen else 135) if series == "state" else (100 if has_kitchen else 75)
    )
    for x in trials:
        grouped[x["case"], x["fraction"], x["kind"]].append(x)
        hashes[x["case"], x["fraction"], x["repeat"]].add(x["hash"])
    assert all(len(s) == 1 for s in hashes.values())
    for (scene, moving, variant), xs in grouped.items():
        assert len(xs) == 5
        a = np.vstack([x["rows"] for x in xs])
        med = np.median([np.median(x["rows"], axis=0) for x in xs], axis=0)
        err = np.max([x["max_error"] for x in xs], axis=0)
        local.append(
            dict(
                series=series,
                scene=scene,
                moving=moving,
                variant=variant,
                frames=len(a),
                capture_ms=med[0] / 1e6,
                encode_ms=med[1] / 1e6,
                read_ms=med[2] / 1e6,
                elapsed_ms=med[3] / 1e6,
                cpu_ms=med[4] / 1e6,
                p95_ms=np.percentile(a[:, 3], 95) / 1e6,
                bytes=int(med[5]),
                body_rows=med[6],
                joint_rows=med[7],
                max_pose_err=err[0],
                max_vel_err=err[1],
                max_acc_err=err[2],
                max_joint_err=err[3],
            )
        )
csvout("state-summary.csv", local)
network = []
for series in ["delivery", "control_tcp"]:
    groups = defaultdict(list)
    rowset = read(series + ".jsonl")
    assert len(rowset) == (45 if any(x["case"] == "kitchen" for x in rowset) else 18)
    for x in rowset:
        groups[x["case"], x["hz"], x["readers"], x["kind"]].append(x)
    for (scene, hz, n, variant), xs in groups.items():
        assert len(xs) == 3
        for x in xs:
            assert len(x["receivers"]) == n
            for y in x["receivers"]:
                assert not y["err"]
                assert [z[0] for z in y["rows"]] == list(range(1, x["count"] + 1))
        a = np.array([v for x in xs for y in x["receivers"] for v in y["rows"]])
        q = np.percentile(a[:, 1], [50, 95, 99]) / 1e6
        network.append(
            dict(
                series=series,
                scene=scene,
                target_hz=hz,
                readers=n,
                variant=variant,
                received=len(a),
                missing=0,
                bytes=np.median([r[3] for x in xs for r in x["sent"]]),
                publisher_hz=np.median([x["count"] * 1e9 / x["elapsed"] for x in xs]),
                p50_ms=q[0],
                p95_ms=q[1],
                p99_ms=q[2],
                over_period=int(np.sum(a[:, 1] > 1e9 / hz)),
                max_probe_err=np.max(a[:, 3]),
            )
        )
csvout("delivery-summary.csv", network)
print(
    sum(r["received"] for r in network),
    "in-order latency samples",
    sum(r["frames"] for r in local),
    "local state samples",
)
for r in local:
    if r["scene"] == "kitchen":
        print(r["series"], r["variant"], r["capture_ms"], r["elapsed_ms"], r["bytes"])
for r in network:
    if r["scene"] == "kitchen" and r["readers"] == 4:
        print(r["series"], r["variant"], r["p95_ms"], r["over_period"])
