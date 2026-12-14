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

"""Verify the integrated Sim2 codec and sparse subscriber after deliberate losses.

Use run_integrated.sh. Measure capture, encode, decode and array extraction on
the complete path. Exercise and verify the optional second stream outside the
timer, with a full keyframe every 100 publications and a gap every 157.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from time import perf_counter_ns
from typing import Any

from demo_state import ROOT, BaseCase, WorldState
import mujoco as mj
import numpy as np

from dimos.sim2.state import WorldMirror, body_rows, changes_from


def replay(case: str, count: int, fraction: float | None) -> dict[str, Any]:
    c = BaseCase(case)
    # BaseCase loads a frozen MuJoCo binary in place of importing an editable USD.
    # No mounted CBOR characteristics or contact readers in the original workload.
    c.b._mounted = None
    c.b._selection = None
    prev = None
    snapshot = b""
    mirror = WorldMirror(lambda: WorldState.lcm_decode(snapshot))
    digest = hashlib.sha256()
    rows = dropped = incremental = 0
    sizes: list[tuple[int, int]] = []
    timings: list[tuple[int, int, int, int]] = []
    for i in range(count):
        c.state(i, fraction)
        start = perf_counter_ns()
        sample = c.capture()
        tap = perf_counter_ns()
        snapshot = sample.lcm_encode()
        encoded = perf_counter_ns()
        full = WorldState.lcm_decode(snapshot)
        bodies = body_rows(full)
        j = full.joint_truth
        joints = np.column_stack((j.position, j.velocity, j.effort))
        stop = perf_counter_ns()
        if i >= 10:
            timings.append((tap - start, encoded - tap, stop - encoded, stop - start))
        assert tuple(full.body_ids) == c.b.body_ids
        assert tuple(j.name) == c.b.joint_ids
        if prev is not None:
            assert sample.header.sequence > prev.header.sequence
        digest.update(bodies.tobytes())
        digest.update(joints.tobytes())
        rows += bodies.size + joints.size
        packet = changes_from(prev if i % 100 else None, sample)
        prev = sample
        wire = packet.lcm_encode()
        sizes.append((len(snapshot), len(wire)))
        incremental += int(packet.incremental)
        if i % 157 == 3:
            dropped += 1
            continue
        view = mirror.apply(WorldState.lcm_decode(wire))
        assert view is not None and view.lcm_encode() == snapshot, (case, i)
    if c.kitchen:
        reference = json.loads(Path(__file__).with_name("verified_full.json").read_text())
        assert c.revision == reference["scene"]
        assert rows == reference["replayed_doubles"]
        assert digest.hexdigest() == reference["values_sha256"]
    elif fraction == 0.01:
        assert mirror.recoveries == dropped
    names = ("capture", "encode", "read", "total")
    return dict(
        case=case,
        moving_fraction=fraction,
        frames=count,
        mujoco=mj.__version__,
        bodies=c.nb,
        joints=len(c.ids),
        scene=c.revision,
        values_sha256=digest.hexdigest(),
        replayed_doubles=rows,
        delta_packets=incremental,
        drops=dropped,
        recoveries=mirror.recoveries,
        full_and_optional_median_bytes=np.median(sizes, axis=0).tolist(),
        full_and_optional_total_bytes=np.sum(sizes, axis=0).tolist(),
        local_median_ms=dict(zip(names, (np.median(timings, axis=0) / 1e6).tolist(), strict=True)),
        local_p95_ms=dict(
            zip(names, (np.percentile(timings, 95, axis=0) / 1e6).tolist(), strict=True)
        ),
    )


if __name__ == "__main__":
    if (ROOT / "kitchen.mjb").exists():
        print(json.dumps(replay("kitchen", 5200, None)), flush=True)
    for size in ("128", "2048"):
        for rate in (0.01, 1.0):
            print(json.dumps(replay(size, 200, rate)), flush=True)
