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

"""0.0.6's per-job measured / estimated scans rebuilt from its own logs (it has no job_ratios): fast match and
verification from a.json closure_diagnostics, solves from solve.jsonl, pressure from pressure_calls, each estimate by
0.0.6's own formula on the timing file the run used. Writes <out>/cand/<map>/a.json with job_ratios only, so
fit_timing.py fits 0.0.6's timing file by the same rule.
Approximations (stated): a fast match's seconds = lookup + search less the extension; a verification's = its
extension seconds; a solve's ratio is against its held scans (0.0.6 does not log the raw estimate or the rejected
count); merge and debounce have no per-job record (their coefficients are kept).
    python base_ratios.py <battery>/base <timing file the runs used> <out>
    python fit_timing.py <out> <timing file the runs used> <new timing file>"""

import json
import math
from pathlib import Path
import sys

runs, used, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
c = json.loads(used.read_text())["deterministic_config"]
for a_path in sorted(runs.glob("*/a.json")):
    if a_path.parent.name.endswith("_jetson"):
        continue
    a = json.loads(a_path.read_text())
    rate = a["scans_processed"] / a["data_duration_s"]
    ratios = []

    def fin(v: object) -> bool:
        return isinstance(v, (int, float)) and math.isfinite(v)

    for d in a["closure_diagnostics"]:
        search, ext, lookup = (
            d.get("cost_search_s"),
            d.get("cost_extension_s"),
            d.get("cost_lookup_s"),
        )
        if fin(search) and d.get("dispatch_source_points"):
            src, tgt = (
                max(d["dispatch_source_points"], 1),
                max(d.get("dispatch_target_points") or 0, 2),
            )
            est = (
                c["fast_match_scans_fixed_overhead"]
                + (
                    c["fast_match_scans_per_keyframe"] * (d.get("map_keyframes") or 0)
                    if fin(lookup) and lookup > 0
                    else 0
                )
                + c["fast_match_scans_per_point"] * (src + tgt)
                + c["fast_match_scans_per_source_point"] * src
            )
            seconds = (lookup if fin(lookup) else 0) + search - (ext if fin(ext) else 0)
            if est > 0:
                ratios.append(["fast_match", seconds * rate / est])
        rs, ts = (
            d.get("extension_rounds_source_points") or [],
            d.get("extension_rounds_target_points") or [],
        )
        if fin(ext) and rs:
            est = c["verification_scans_fixed_overhead"] + sum(
                c["verification_scans_per_round"]
                + c["verification_scans_per_round_point"] * (s + t)
                for s, t in zip(rs, ts, strict=False)
            )
            ratios.append(["verification", ext * rate / est])
    solve_log = a_path.parent / "solve.jsonl"
    for line in solve_log.read_text().splitlines() if solve_log.is_file() else []:
        s = json.loads(line) if line.strip() else {}
        if fin(s.get("solve_s")) and s.get("estimate_scans"):
            ratios.append(["solve", s["solve_s"] * rate / s["estimate_scans"]])
    for keyframes, closures, seconds in a.get("pressure_calls", []):
        est = (
            c["pressure_scans_fixed_overhead"]
            + c["pressure_scans_per_keyframe"] * keyframes
            + c["pressure_scans_per_closure"] * closures
        )
        ratios.append(["pressure", seconds * rate / est])
    target = out / "cand" / a_path.parent.name
    target.mkdir(parents=True, exist_ok=True)
    (target / "a.json").write_text(json.dumps({"job_ratios": ratios, "closure_diagnostics": []}))
    print(a_path.parent.name, len(ratios))
