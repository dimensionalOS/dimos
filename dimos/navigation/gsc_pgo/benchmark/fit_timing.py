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

"""Refit a machine's deterministic_config (mac.json / jetson.json) from runs of every recording on it.

Fit runs: deterministic, on the timing file being refit. A fast-mode run's job mix differs (2026-11-30: its solves ran at
a median 0.025 of their estimate, a deterministic run's at 0.37), and each estimate governs deterministic jobs.

The solve's shape (its powers on keyframes, closures, rejected, GNC rounds) is a least-squares fit of every measured solve
on the logs of the estimate's inputs, as the look-alike count's shape is; then the same rule as every LET.
Rule, per LET (fast_match, look_alike_count, verification, solve, merge, pressure): the coefficients the runs used,
times the smallest scale under which the fit runs' jobs together overshoot at most once per run. A job overshoots
when its measured scans exceed scale x its estimate (stricter than the code's test, which allows up to the
rounded-up hold). Distribution-free (jobs exchangeable), that is a per-job overshoot rate of runs / jobs, so a run
expects at most one overshoot per LET. What one overshoot costs: a replay waits for it, so its graph is unchanged;
live, that one job lands late by its excess (as every job does in fast mode), and from then on the live graph can
differ from its replay. What a longer hold costs: its worker idles on every job of every run, so fewer matches are
searched and verified (fast match x2.878 halved small_fastlio's fast matches and kept 15 closures instead of 40). One
per run is a stated choice between the two, not derived; the leave-one-out table shows what it buys on recordings
not fitted. The largest ratio (no overshoot in the fit runs) has no fixed target: its rate is 1 / (jobs + 1), which
depends on how many jobs were measured, and a single slow job sets it.

The look-alike count (the fast match's place count, charged once its work is known) gets its shape first: its
seconds (x the run's scan rate) least-squares fit, non-negative, on its candidates scored and same-place checks
(a.json closure_diagnostics), then the same scale rule on its measured / estimated ratios.

Leave-one-recording-out check: each run's overshoots under the fit from the other runs.

    python fit_timing.py <runs dir with cand/<map>/a.json> <timing file the runs used> <new timing file>
"""

import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import nnls

GROUPS = {
    "fast_match": [
        "fast_match_scans_fixed_overhead",
        "fast_match_scans_per_keyframe",
        "fast_match_scans_per_point",
        "fast_match_scans_per_source_point",
    ],
    "look_alike_count": [
        "look_alike_count_scans_per_candidate",
        "look_alike_count_scans_per_place_check",
    ],
    "verification": [
        "verification_scans_fixed_overhead",
        "verification_scans_per_round",
        "verification_scans_per_round_point",
    ],
    "solve": ["solve_scans_scale", "solve_closure_free_scans_scale"],
    "merge": ["merge_scans_per_keyframe"],
    "pressure": [
        "pressure_scans_fixed_overhead",
        "pressure_scans_per_keyframe",
        "pressure_scans_per_closure",
    ],
}
COUNT = "look_alike_count"


def scale_for(ratios: list[float], allowed: int) -> float:
    """Smallest scale with at most `allowed` ratios above it (the (allowed + 1)-th largest)."""
    ordered = sorted(ratios, reverse=True)
    return ordered[allowed] if allowed < len(ordered) else 0.0


def count_jobs(a: dict) -> list[tuple[float, int, int]]:
    """Each fast match's look-alike count: (measured scans, candidates scored, same-place checks)."""
    if "scans_processed" not in a:
        return []
    rate = a["scans_processed"] / a["data_duration_s"]
    return [
        (d["look_alike_count_s"] * rate, d["look_alike_scored"], d["look_alike_place_checks"])
        for d in a["closure_diagnostics"]
        if d.get("look_alike_count_s", 0.0) > 0.0
    ]


def main() -> None:
    runs, used, new = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    old = dict(json.loads(used.read_text())["deterministic_config"])
    ratios: dict[str, dict[str, list[float]]] = {}
    counts: dict[str, list[tuple[float, int, int]]] = {}
    for a_path in sorted(runs.glob("cand/*/a.json")):
        # a recording's other timings (<map>_jetson/) held its jobs to another file's estimates
        if a_path.parent.name.endswith("_jetson"):
            continue
        a = json.loads(a_path.read_text())
        m = a_path.parent.name
        per = ratios.setdefault(m, {g: [] for g in GROUPS})
        for kind, r in a["job_ratios"]:
            if math.isfinite(r) and kind != COUNT:
                per[kind].append(r)
        counts[m] = count_jobs(a)

    # the count's shape: scans per candidate and per check, non-negative least squares over every count measured
    rows = [job for jobs in counts.values() for job in jobs]
    per_candidate = per_check = 0.0
    if rows:
        (per_candidate, per_check), _ = nnls(
            np.array([[s, c] for _, s, c in rows], float), np.array([t for t, _, _ in rows])
        )
        (
            old["look_alike_count_scans_per_candidate"],
            old["look_alike_count_scans_per_place_check"],
        ) = (
            per_candidate,
            per_check,
        )
    for m, jobs in counts.items():
        ratios[m][COUNT] = [
            t / (per_candidate * s + per_check * c)
            for t, s, c in jobs
            if per_candidate * s + per_check * c > 0
        ]

    # the solve's shape: log of each measured solve (scans) on log keyframes, closures, rejected and GNC rounds (the last
    # two as the estimate takes them at dispatch: the newest adopted solve's), least squares over every solve measured
    shape_rows = []
    for a_path in sorted(runs.glob("cand/*/a.json")):
        m = a_path.parent.name
        if m.endswith("_jetson") or not (a_path.parent / "solve.jsonl").is_file():
            continue
        a = json.loads(a_path.read_text())
        rate = a["scans_processed"] / a["data_duration_s"]
        rejected = rounds = 0.0
        for line in (a_path.parent / "solve.jsonl").read_text().splitlines():
            row = json.loads(line)
            if row.get("closures") and "solve_s" in row:
                shape_rows.append((m, row["solve_s"] * rate, row["dispatch_keyframes"], row["closures"], rejected, rounds))
            if row.get("converged"):
                rejected, rounds = row["closures"] - (row.get("kept") or 0), row.get("gnc_iterations") or 0
    if shape_rows:
        X = np.array([[1.0, math.log(k), math.log1p(c), math.log1p(r), math.log1p(g)] for _, _, k, c, r, g in shape_rows])
        (ln_scale, old["solve_keyframe_power"], old["solve_closure_power"], old["solve_rejected_power"],
         old["solve_rounds_power"]), *_ = np.linalg.lstsq(X, np.log([t for _, t, *_ in shape_rows]), rcond=None)
        old["solve_scans_scale"] = math.exp(ln_scale)
        for m in ratios:
            ratios[m]["solve"] = [
                t / (old["solve_scans_scale"] * k ** old["solve_keyframe_power"] * (1 + c) ** old["solve_closure_power"]
                     * (1 + r) ** old["solve_rejected_power"] * (1 + g) ** old["solve_rounds_power"])
                for mm, t, k, c, r, g in shape_rows if mm == m
            ]

    def fit(maps: list[str], g: str) -> float:
        with_jobs = [m for m in maps if ratios[m][g]]
        # a LET without measured jobs (none ran, or an older rev logs none) keeps its coefficients
        if not with_jobs:
            return 1.0
        return scale_for([r for m in with_jobs for r in ratios[m][g]], len(with_jobs))

    maps = list(ratios)
    scales = {g: fit(maps, g) for g in GROUPS}
    fitted = dict(old)
    for g, fields in GROUPS.items():
        for f in fields:
            if f in old:
                fitted[f] = old[f] * scales[g]
    new.write_text(json.dumps({"deterministic_config": fitted}, indent=2) + "\n")

    if shape_rows:
        print(
            f"solve shape (scans): {old['solve_scans_scale']:.3e} x keyframes^{old['solve_keyframe_power']:.3f}"
            f" x (1+closures)^{old['solve_closure_power']:.3f} x (1+rejected)^{old['solve_rejected_power']:.3f}"
            f" x (1+rounds)^{old['solve_rounds_power']:.3f}, from {len(shape_rows)} solves (before the scale below)"
        )
    print(
        f"look-alike count shape (scans): {per_candidate:.3e} per candidate, {per_check:.3e} per check, from {len(rows)} counts"
    )
    print()
    print("| LET | runs | jobs | median ratio | largest | scale (fit-run overshoots) |")
    print("|---|---|---|---|---|---|")
    for g in GROUPS:
        allr = sorted(r for m in maps for r in ratios[m][g])
        if not allr:
            continue
        over = sum(1 for r in allr if r > scales[g])
        runs_with = sum(1 for m in maps if ratios[m][g])
        print(
            f"| {g} | {runs_with} | {len(allr)} | {allr[len(allr) // 2]:.3f} | {allr[-1]:.3f} | "
            f"x{scales[g]:.3f} ({over}) |"
        )
    print()
    print("Leave-one-recording-out: each run's overshoots / jobs under the fit from the other runs")
    print("| map | " + " | ".join(GROUPS) + " | total |")
    print("|---|" + "---|" * (len(GROUPS) + 1))
    totals = {g: [0, 0] for g in GROUPS}
    for m in maps:
        others = [o for o in maps if o != m]
        cells, total = [], 0
        for g in GROUPS:
            s = fit(others, g)
            over = sum(1 for r in ratios[m][g] if r > s)
            totals[g][0] += over
            totals[g][1] += len(ratios[m][g])
            total += over
            cells.append(f"{over} / {len(ratios[m][g])}")
        print(f"| {m} | " + " | ".join(cells) + f" | {total} |")
    print(
        "| all | "
        + " | ".join(f"{o} / {n}" for o, n in totals.values())
        + f" | {sum(o for o, _ in totals.values())} |"
    )


if __name__ == "__main__":
    main()
