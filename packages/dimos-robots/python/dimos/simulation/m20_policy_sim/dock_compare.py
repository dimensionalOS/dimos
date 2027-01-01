# Copyright 2026-2027 Dimensional Inc.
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

"""The dock detector against charge_manager on a vendor dock recording.

    cargo run --release --example dock_pcap -- CAPTURE.pcap > sweeps.jsonl   (in the controller's rust/)
    python -m dimos.simulation.m20_policy_sim.dock_compare sweeps.jsonl charge_manager.log

charge_manager logs its reflector detector's pose of the robot relative to the docked point every ~100 ms ("get Target
position" while undocking, "mInitYaw" while docking; x out m, y m, yaw rad; China Standard Time). Pairs each with the
sweep nearest it at the best-fitting log lag, fits the one unknown, base_link's distance from the posts when docked
(our x minus theirs), and prints the residuals.
"""

from __future__ import annotations

import argparse
import datetime as dt
import itertools
import json
import re
import statistics as st
import sys

CST = dt.timezone(dt.timedelta(hours=8))
POSE = re.compile(
    r"\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d)\.(\d{3})\.(\d{3})\].*(?:get Target position:|mInitYaw) "
    r"x:(-?[\d.]+), y:(-?[\d.]+), yaw:(-?[\d.]+)"
)


def vendor_poses(path: str) -> list[tuple[float, float, float, float]]:
    out = []
    for line in open(path, encoding="utf-8", errors="replace"):
        m = POSE.search(line)
        if m:
            t = dt.datetime.strptime(m[1], "%Y-%m-%d %H:%M:%S").replace(tzinfo=CST).timestamp()
            out.append(
                (t + int(m[2]) / 1e3 + int(m[3]) / 1e6, float(m[4]), float(m[5]), float(m[6]))
            )
    return out


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("sweeps")
    parser.add_argument("log")
    parser.add_argument(
        "--band-m", type=float, default=0.25, help="report per this distance out (m)"
    )
    parser.add_argument(
        "--glitch-m",
        type=float,
        default=0.1,
        help="a vendor pose this far across from ours is its glitch (m)",
    )
    parser.add_argument(
        "--max-lag-ms", type=int, default=300, help="log lags searched, either way (ms)"
    )
    parser.add_argument("--lag-step-ms", type=int, default=10, help="lag search step (ms)")
    parser.add_argument(
        "--min-pairs", type=int, default=10, help="fewest pairs a lag needs to count"
    )
    args = parser.parse_args()
    ours = [
        (r["t"], r["out"], r["y"], r["yaw"])
        for r in map(json.loads, open(args.sweeps))
        if r["found"]
    ]
    max_lag_s = args.max_lag_ms / 1e3
    vendor = [
        v
        for v in vendor_poses(args.log)
        if ours[0][0] - max_lag_s <= v[0] <= ours[-1][0] + max_lag_s
    ]
    print(f"{len(ours)} sweeps with the dock, {len(vendor)} charge_manager poses in their span")
    # a pose pairs with a sweep less than half the sweep period from it
    pair_s = st.median(b[0] - a[0] for a, b in itertools.pairwise(ours)) / 2

    def nearest(t: float) -> tuple[float, float, float, float] | None:
        best = min(ours, key=lambda o: abs(o[0] - t))
        return best if abs(best[0] - t) < pair_s else None

    best = None
    for lag_ms in range(-args.max_lag_ms, args.max_lag_ms + 1, args.lag_step_ms):
        pairs = [(v, o) for v in vendor if (o := nearest(v[0] - lag_ms / 1e3))]
        if len(pairs) < args.min_pairs:
            continue
        offset = st.median(o[1] - v[1] for v, o in pairs)
        err = st.mean(abs(o[1] - offset - v[1]) for v, o in pairs)
        if best is None or err < best[0]:
            best = (err, lag_ms, offset, pairs)
    if best is None:
        sys.exit(f"fewer than {args.min_pairs} poses pair with a sweep")
    _, lag, offset, pairs = best
    print(f"log lag {lag} ms after the sweep; docked: base_link {offset:.4f} m out from the posts")
    # charge_manager's own detector glitches now and then (a lone pose 0.5 m off): counted, kept out of the stats
    glitch = [abs(o[2] - v[2]) > args.glitch_m for v, o in pairs]
    print(
        f"{sum(glitch)} of {len(pairs)} charge_manager poses > {args.glitch_m} m off ours across (its glitches) left out"
    )
    bands: dict[float, list[tuple[float, float, float]]] = {}
    for (v, o), bad in zip(pairs, glitch, strict=True):
        if not bad:
            bands.setdefault(round(v[1] / args.band_m) * args.band_m, []).append(
                (o[1] - offset - v[1], o[2] - v[2], o[3] - v[3])
            )
    print(
        "out from docked (m): pairs; ours - charge_manager: x, y (mm), yaw (mrad) as median / MAD"
    )
    for band in sorted(bands):
        e = bands[band]
        cells = []
        for k, scale in ((0, 1e3), (1, 1e3), (2, 1e3)):
            values = [a[k] * scale for a in e]
            med = st.median(values)
            cells.append(f"{med:+6.1f} / {st.median(abs(x - med) for x in values):4.1f}")
        print(f"  {band:4.2f}: {len(e):3d}   x {cells[0]}   y {cells[1]}   yaw {cells[2]}")


if __name__ == "__main__":
    main()
