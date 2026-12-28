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
on the logs of the estimate's inputs, as the look-alike count's shape is, and the closure-free solve's (its power on
keyframes) the same way on the solves without closures; then the same rule as every LET.
Rule, per LET (fast_match, look_alike_count, verification, solve, merge, pressure, zip): the coefficients the runs used,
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
seconds (x the run's scan rate) least-squares fit, non-negative, on its same-place checks
(a.json closure_diagnostics), then the same scale rule on its measured / estimated ratios.

Leave-one-recording-out check: each run's overshoots under the fit from the other runs.

Input: every landed job's timing record (kind, measured scans, the estimate it was held to, the inputs that estimate
read), as GSC logs them: pgo-eval's a.json `timing_records`, or a live run's debug_log stream (JSON, kind "timing").
Real-run timing (Jeff's rule: fit under real time, so thread pools and contention are in it): record the module's
debug_log, then pass the recording.

    python fit_timing.py <source> [<source> ...] <timing file the runs used> <new timing file>
      source: a runs dir (cand/<map>/a.json, one run per map), a recording .db (its debug_log stream), or a .jsonl of
      debug_log messages; each source file is one run
"""

from collections.abc import Iterable
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np
from scipy.optimize import nnls

GROUPS = {
    "fast_match": [
        "fast_match_scans_fixed_overhead",
        "fast_match_scans_per_point",
        "fast_match_scans_per_source_point",
    ],
    "look_alike_count": [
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
    "zip": ["zip_scans_fixed_overhead", "zip_scans_per_keyframe", "zip_scans_per_closure"],
}
COUNT = "look_alike_count"
# the solve shape's parameters: its scale and its powers on keyframes, closures, rejected, GNC rounds
SOLVE_SHAPE_PARAMETERS = 5
# the closure-free solve shape's parameters: its scale and its power on keyframes
CLOSURE_FREE_SHAPE_PARAMETERS = 2


def scale_for(ratios: list[float], allowed: int) -> float:
    """Smallest scale with at most `allowed` ratios above it (the (allowed + 1)-th largest)."""
    ordered = sorted(ratios, reverse=True)
    return ordered[allowed] if allowed < len(ordered) else 0.0


def record(
    job: str, measured: float, estimate: float, inputs: dict[str, float] | None = None
) -> dict[str, Any]:
    return {
        "job": job,
        "measured_scans": measured,
        "estimate_scans": estimate,
        "inputs": inputs or {},
    }


def legacy_records(run_output: dict[str, Any], run_dir: Path) -> list[dict[str, Any]]:
    """A run from before timing_records: job_ratios (as measured/1), look-alike counts from closure_diagnostics, solves
    from solve.jsonl (the estimate's inputs as dispatch logged them)."""
    rate = run_output["scans_processed"] / run_output["data_duration_s"]
    has_solves = (run_dir / "solve.jsonl").is_file()
    out = [
        record(kind, ratio, 1.0)
        for kind, ratio in run_output["job_ratios"]
        if math.isfinite(ratio) and kind != COUNT and not (kind == "solve" and has_solves)
    ]
    out += [
        record(
            COUNT,
            diagnostic["look_alike_count_s"] * rate,
            math.nan,
            {"place_checks": diagnostic["look_alike_place_checks"]},
        )
        for diagnostic in run_output["closure_diagnostics"]
        if diagnostic.get("look_alike_count_s", 0.0) > 0.0
    ]
    if has_solves:
        rejected = rounds = 0.0
        for line in (run_dir / "solve.jsonl").read_text().splitlines():
            row = json.loads(line)
            if "solve_s" in row:
                out.append(
                    record(
                        "solve",
                        row["solve_s"] * rate,
                        math.nan,
                        {
                            "keyframes": row["dispatch_keyframes"],
                            "closures": row.get("closures") or 0,
                            "rejected": rejected,
                            "rounds": rounds,
                        },
                    )
                )
            if row.get("converged"):
                rejected, rounds = (
                    (row.get("closures") or 0) - (row.get("kept") or 0),
                    row.get("gnc_iterations") or 0,
                )
    return out


def debug_log_records(lines: Iterable[str]) -> list[dict[str, Any]]:
    """Timing records from debug_log messages (JSON strings, kind "timing")."""
    out: list[dict[str, Any]] = []
    for text in lines:
        try:
            data = json.loads(text)
        except (json.JSONDecodeError, TypeError):
            continue
        if data.get("kind") == "timing":
            out.append(
                record(
                    data["job"], data["measured_scans"], data["estimate_scans"], data.get("inputs")
                )
            )
    return out


def load_runs(sources: list[Path]) -> dict[str, list[dict[str, Any]]]:
    """Run name -> its timing records, from runs dirs, recording .db files and debug_log .jsonl files."""
    runs: dict[str, list[dict[str, Any]]] = {}
    for src in sources:
        if src.is_dir():
            for a_path in sorted(src.glob("cand/*/a.json")):
                # a recording's other timings (<map>_jetson/) held its jobs to another file's estimates
                if a_path.parent.name.endswith("_jetson"):
                    continue
                run_output = json.loads(a_path.read_text())
                runs[a_path.parent.name] = (
                    [
                        record(
                            row["job"],
                            row["measured_scans"],
                            row["estimate_scans"],
                            row.get("inputs"),
                        )
                        for row in run_output["timing_records"]
                    ]
                    if "timing_records" in run_output
                    else legacy_records(run_output, a_path.parent)
                )
        elif src.suffix == ".db":
            from dimos.memory.store.sqlite import SqliteStore
            from dimos.memory.stream import Stream

            with SqliteStore(path=str(src)) as store:
                debug_log: Stream[Any] = store.stream("debug_log")
                runs[src.stem] = debug_log_records(
                    message.data.data for message in debug_log.order_by("ts")
                )
        else:
            runs[src.stem] = debug_log_records(src.read_text().splitlines())
    return {name: recs for name, recs in runs.items() if recs}


def solve_estimate(coefficients: dict[str, float], inputs: dict[str, float]) -> float:
    return float(
        coefficients["solve_scans_scale"]
        * inputs["keyframes"] ** coefficients["solve_keyframe_power"]
        * (1 + inputs["closures"]) ** coefficients["solve_closure_power"]
        * (1 + inputs["rejected"]) ** coefficients["solve_rejected_power"]
        * (1 + inputs["rounds"]) ** coefficients.get("solve_rounds_power", 1.0)
    )


def main() -> None:
    *sources, used, new = [Path(argument) for argument in sys.argv[1:]]
    old = dict(json.loads(used.read_text())["deterministic_config"])
    runs = load_runs(sources)
    every = [entry for recs in runs.values() for entry in recs]

    # the count's shape: scans per same-place check, non-negative least squares over every count measured
    counts = [entry for entry in every if entry["job"] == COUNT]
    per_check = old["look_alike_count_scans_per_place_check"]
    # a shape is refit only where the records determine it (more of them than its parameters, full rank); else the file's
    count_rows = np.array([[entry["inputs"]["place_checks"]] for entry in counts], float).reshape(
        -1, 1
    )
    if len(counts) > 1 and np.linalg.matrix_rank(count_rows) == 1:
        (per_check,), _ = nnls(count_rows, np.array([entry["measured_scans"] for entry in counts]))
        old["look_alike_count_scans_per_place_check"] = per_check
    # the solve's shape: log of each measured solve with closures on log keyframes, closures, rejected, GNC rounds
    solves = [
        entry
        for entry in every
        if entry["job"] == "solve"
        and entry["inputs"].get("closures")
        and entry["measured_scans"] > 0
    ]
    design_matrix = np.array(
        [
            [
                1.0,
                math.log(entry["inputs"]["keyframes"]),
                math.log1p(entry["inputs"]["closures"]),
                math.log1p(entry["inputs"]["rejected"]),
                math.log1p(entry["inputs"]["rounds"]),
            ]
            for entry in solves
        ]
    ).reshape(-1, SOLVE_SHAPE_PARAMETERS)
    shape_fit = (
        len(solves) > SOLVE_SHAPE_PARAMETERS
        and np.linalg.matrix_rank(design_matrix) == SOLVE_SHAPE_PARAMETERS
    )
    if shape_fit:
        (
            (
                ln_scale,
                old["solve_keyframe_power"],
                old["solve_closure_power"],
                old["solve_rejected_power"],
                old["solve_rounds_power"],
            ),
            *_,
        ) = np.linalg.lstsq(
            design_matrix, np.log([entry["measured_scans"] for entry in solves]), rcond=None
        )
        old["solve_scans_scale"] = math.exp(ln_scale)
    # the closure-free solve's shape the same way: log measured scans on log keyframes
    closure_free = [
        entry
        for entry in every
        if entry["job"] == "solve"
        and not entry["inputs"].get("closures")
        and "keyframes" in entry["inputs"]
        and entry["measured_scans"] > 0
    ]
    closure_free_design_matrix = np.array(
        [[1.0, math.log(entry["inputs"]["keyframes"])] for entry in closure_free]
    ).reshape(-1, CLOSURE_FREE_SHAPE_PARAMETERS)
    free_shape_fit = (
        len(closure_free) > CLOSURE_FREE_SHAPE_PARAMETERS
        and np.linalg.matrix_rank(closure_free_design_matrix) == CLOSURE_FREE_SHAPE_PARAMETERS
    )
    if free_shape_fit:
        (ln_free_scale, old["solve_closure_free_keyframe_power"]), *_ = np.linalg.lstsq(
            closure_free_design_matrix,
            np.log([entry["measured_scans"] for entry in closure_free]),
            rcond=None,
        )
        old["solve_closure_free_scans_scale"] = math.exp(ln_free_scale)

    def ratio(entry: dict[str, Any]) -> float:
        job_inputs = entry["inputs"]
        if entry["job"] == COUNT:
            charge = per_check * job_inputs["place_checks"]
        elif entry["job"] == "solve" and job_inputs.get("closures") and "keyframes" in job_inputs:
            charge = solve_estimate(old, job_inputs)
        elif entry["job"] == "solve" and "keyframes" in job_inputs:
            charge = float(
                old["solve_closure_free_scans_scale"]
                * job_inputs["keyframes"] ** old["solve_closure_free_keyframe_power"]
            )
        else:
            charge = entry["estimate_scans"]
        return entry["measured_scans"] / charge if charge > 0 else math.nan

    ratios: dict[str, dict[str, list[float]]] = {
        map_name: {group: [] for group in GROUPS} for map_name in runs
    }
    for map_name, recs in runs.items():
        for entry in recs:
            ratio_value = ratio(entry)
            if entry["job"] in GROUPS and math.isfinite(ratio_value):
                ratios[map_name][entry["job"]].append(ratio_value)

    def fit(maps: list[str], group: str) -> float:
        with_jobs = [map_name for map_name in maps if ratios[map_name][group]]
        # a LET without measured jobs (none ran, or an older rev logs none) keeps its coefficients
        if not with_jobs:
            return 1.0
        return scale_for(
            [ratio_value for map_name in with_jobs for ratio_value in ratios[map_name][group]],
            len(with_jobs),
        )

    maps = list(ratios)
    scales = {group: fit(maps, group) for group in GROUPS}
    fitted = dict(old)
    for group, fields in GROUPS.items():
        for field in fields:
            if field in old:
                fitted[field] = old[field] * scales[group]
    new.write_text(json.dumps({"deterministic_config": fitted}, indent=2) + "\n")

    print(f"{len(runs)} runs, {len(every)} timing records")
    if shape_fit:
        print(
            f"solve shape (scans): {old['solve_scans_scale']:.3e} x keyframes^{old['solve_keyframe_power']:.3f}"
            f" x (1+closures)^{old['solve_closure_power']:.3f} x (1+rejected)^{old['solve_rejected_power']:.3f}"
            f" x (1+rounds)^{old['solve_rounds_power']:.3f}, from {len(solves)} solves (before the scale below)"
        )
    if free_shape_fit:
        print(
            f"closure-free solve shape (scans): {old['solve_closure_free_scans_scale']:.3e} x keyframes^"
            f"{old['solve_closure_free_keyframe_power']:.3f}, from {len(closure_free)} solves (before the scale below)"
        )
    if not shape_fit and solves:
        print(
            f"solve shape kept from {used.name}: {len(solves)} solves cannot determine its {SOLVE_SHAPE_PARAMETERS} parameters"
        )
    print(f"look-alike count shape (scans): {per_check:.3e} per check, from {len(counts)} counts")
    print()
    print("| LET | runs | jobs | median ratio | largest | scale (fit-run overshoots) |")
    print("|---|---|---|---|---|---|")
    for group in GROUPS:
        all_ratios = sorted(
            ratio_value for map_name in maps for ratio_value in ratios[map_name][group]
        )
        if not all_ratios:
            continue
        over = sum(1 for ratio_value in all_ratios if ratio_value > scales[group])
        runs_with = sum(1 for map_name in maps if ratios[map_name][group])
        print(
            f"| {group} | {runs_with} | {len(all_ratios)} | {all_ratios[len(all_ratios) // 2]:.3f} | {all_ratios[-1]:.3f} | x{scales[group]:.3f} ({over}) |"
        )
    print()
    print("Leave-one-recording-out: each run's overshoots / jobs under the fit from the other runs")
    print("| map | " + " | ".join(GROUPS) + " | total |")
    print("|---|" + "---|" * (len(GROUPS) + 1))
    totals = {group: [0, 0] for group in GROUPS}
    for map_name in maps:
        others = [other_map_name for other_map_name in maps if other_map_name != map_name]
        cells, total = [], 0
        for group in GROUPS:
            scale = fit(others, group)
            over = sum(1 for ratio_value in ratios[map_name][group] if ratio_value > scale)
            totals[group][0] += over
            totals[group][1] += len(ratios[map_name][group])
            total += over
            cells.append(f"{over} / {len(ratios[map_name][group])}")
        print(f"| {map_name} | " + " | ".join(cells) + f" | {total} |")
    print(
        "| all | "
        + " | ".join(
            f"{overshoot_count} / {job_count}" for overshoot_count, job_count in totals.values()
        )
        + f" | {sum(overshoot_count for overshoot_count, _ in totals.values())} |"
    )


if __name__ == "__main__":
    main()
