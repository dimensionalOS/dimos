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

"""Per-job timing of two sides of a battery (cand vs base) on the maps both ran: is any operation slower, or does any
scale worse? Per stage, the measured seconds' median / p95 / max, and the scaling exponent on each size input from a
log-log least-squares fit of seconds on all the stage's inputs together, with one intercept per map
(log t = a_map + sum b_i log x_i): maps differ in cloud density and solve mix, and pooled without their own intercepts
the cross-map differences pass for scaling (the 2026-11-30 battery's 0.0.6 solves: 0.49 pooled, 1.3-2.1 within maps).

Per-job records read (every rev since 0.0.6 writes them): fast match and verification from a.json
closure_diagnostics (cost_search_s less cost_extension_s against its source / target points and map keyframes;
cost_extension_s against its rounds, their points and the places each round fits), solves from solve.jsonl (solve_s against keyframes and
closures), pressure from a.json pressure_calls (seconds against keyframes and closures).

Flags, each at a 5% chance of flagging two sides that do not differ (the stated false-flag rate): slower when a
one-sided Mann-Whitney test on the jobs' seconds rejects equal speed; a larger exponent when it exceeds base's by more
than the normal 95% one-sided bound on the difference (1.645 x the two fits' standard errors combined).
Measured on the machine the battery ran on; another machine's timing is only what its timing file assumes."""

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy.stats import mannwhitneyu, norm


def jobs(run_dir: Path) -> dict[str, list[tuple[float, dict[str, float]]]]:
    """Per stage, each job's (seconds, size inputs)."""
    run_output = json.loads((run_dir / "a.json").read_text())
    out: dict[str, list[tuple[float, dict[str, float]]]] = {
        "fast_match": [],
        "verification": [],
        "solve": [],
        "pressure": [],
    }

    def finite(value: object) -> bool:
        return isinstance(value, (int, float)) and math.isfinite(value)

    for diagnostic in run_output.get("closure_diagnostics", []):
        search, extension = diagnostic.get("cost_search_s"), diagnostic.get("cost_extension_s")
        if finite(search) and diagnostic.get("dispatch_source_points"):
            fast = search - (extension if finite(extension) else 0.0)
            out["fast_match"].append(
                (
                    fast,
                    {
                        "source_points": diagnostic["dispatch_source_points"],
                        "target_points": diagnostic.get("dispatch_target_points") or 0,
                        "map_keyframes": diagnostic.get("map_keyframes") or 0,
                    },
                )
            )
        rounds = diagnostic.get("cost_extension_rounds_s") or []
        if finite(extension) and rounds:
            points = sum(diagnostic.get("extension_rounds_source_points") or []) + sum(
                diagnostic.get("extension_rounds_target_points") or []
            )
            # places each round fits: the target and every look-alike still extended (0.0.6 fits only the target)
            places = 1 + max(
                (diagnostic.get("look_alike_fits") or 0)
                - (diagnostic.get("look_alike_skipped") or 0),
                0,
            )
            out["verification"].append(
                (extension, {"rounds": len(rounds), "round_points": points, "places": places})
            )
    solve_log = run_dir / "solve.jsonl"
    if solve_log.is_file():
        for line in solve_log.read_text().splitlines():
            solve_row = json.loads(line) if line.strip() else {}
            if finite(solve_row.get("solve_s")):
                out["solve"].append(
                    (
                        solve_row["solve_s"],
                        {
                            "keyframes": solve_row["dispatch_keyframes"],
                            "closures": solve_row.get("closures", 0),
                        },
                    )
                )
    for keyframes, closures, seconds in run_output.get("pressure_calls", []):
        out["pressure"].append((seconds, {"keyframes": keyframes, "closures": closures}))
    return out


def scaling(
    rows: list[tuple[float, dict[str, float]]], maps: list[str] | None = None
) -> dict[str, tuple[float, float]]:
    """Per input, (exponent, standard error) from the log-log fit with an intercept per map (`maps`, one per row; None =
    one map); inputs that are 0 for some job or constant are left out."""
    maps = maps or ["-"] * len(rows)
    keep = [(row, map_name) for row, map_name in zip(rows, maps, strict=False) if row[0] > 0]
    if len(keep) < 3:
        return {}
    names = [
        input_name
        for input_name in keep[0][0][1]
        if all(row[1][input_name] > 0 for row, _ in keep)
        and len({row[1][input_name] for row, _ in keep}) > 1
    ]
    groups = sorted({map_name for _, map_name in keep})
    if not names or len(keep) <= len(names) + len(groups):
        return {}
    log_seconds = np.log([row[0] for row, _ in keep])
    intercepts = [
        np.array([map_name == group_name for _, map_name in keep], float) for group_name in groups
    ]
    design_matrix = np.column_stack(
        intercepts + [np.log([row[1][input_name] for row, _ in keep]) for input_name in names]
    )
    coef, *_ = np.linalg.lstsq(design_matrix, log_seconds, rcond=None)
    residual = log_seconds - design_matrix @ coef
    dof = len(keep) - design_matrix.shape[1]
    covariance = (residual @ residual / dof) * np.linalg.pinv(design_matrix.T @ design_matrix)
    first = len(groups)
    return {
        input_name: (
            float(coef[first + position]),
            float(math.sqrt(covariance[first + position, first + position])),
        )
        for position, input_name in enumerate(names)
    }


def distribution(seconds: list[float]) -> dict[str, float]:
    seconds_array = np.array(seconds)
    return {
        "jobs": len(seconds_array),
        "median_s": float(np.median(seconds_array)),
        "p95_s": float(np.percentile(seconds_array, 95)),
        "max_s": float(seconds_array.max()),
    }


def compare(battery: Path, false_flag_rate: float) -> dict[str, Any]:
    """Per stage over the maps both sides ran: each side's distribution and exponents, and the flags (each test's
    significance level `false_flag_rate`)."""
    maps = sorted(
        path.name
        for path in (battery / "cand").iterdir()
        if (path / "a.json").is_file() and (battery / "base" / path.name / "a.json").is_file()
    )
    pooled: dict[str, dict[str, list[tuple[float, dict[str, float]]]]] = {
        side: {} for side in ("cand", "base")
    }
    map_of: dict[str, dict[str, list[str]]] = {side: {} for side in ("cand", "base")}
    for side in pooled:
        for map_name in maps:
            for stage, rows in jobs(battery / side / map_name).items():
                pooled[side].setdefault(stage, []).extend(rows)
                map_of[side].setdefault(stage, []).extend([map_name] * len(rows))
    out: dict[str, Any] = {"maps": maps, "stages": {}}
    bound = norm.ppf(1 - false_flag_rate)
    for stage in pooled["cand"]:
        candidate_rows, base_rows = pooled["cand"].get(stage, []), pooled["base"].get(stage, [])
        if not candidate_rows or not base_rows:
            continue
        entry: dict[str, Any] = {
            "cand": distribution([row[0] for row in candidate_rows]),
            "base": distribution([row[0] for row in base_rows]),
            "cand_scaling": scaling(candidate_rows, map_of["cand"][stage]),
            "base_scaling": scaling(base_rows, map_of["base"][stage]),
        }
        entry["slower_p"] = float(
            mannwhitneyu(
                [row[0] for row in candidate_rows],
                [row[0] for row in base_rows],
                alternative="greater",
            ).pvalue
        )
        entry["slower"] = entry["slower_p"] < false_flag_rate
        entry["scales_worse"] = [
            input_name
            for input_name, (exponent, standard_error) in entry["cand_scaling"].items()
            if input_name in entry["base_scaling"]
            and exponent - entry["base_scaling"][input_name][0]
            > bound * math.hypot(standard_error, entry["base_scaling"][input_name][1])
        ]
        out["stages"][stage] = entry
    return out


def implied_by(timing_files: dict[str, Path]) -> dict[str, dict[str, float]]:
    """What each timing file assumes, per field, relative to the first (e.g. jetson.json / mac.json)."""
    configs = {
        name: json.loads(path.read_text())["deterministic_config"]
        for name, path in timing_files.items()
    }
    reference = next(iter(configs.values()))
    return {
        name: {
            field: value / reference[field]
            for field, value in config.items()
            if field in reference and reference[field] and "power" not in field
        }
        for name, config in configs.items()
    }


def print_report(report: dict[str, Any], implied: dict[str, dict[str, float]]) -> None:
    print(
        f"timing, cand vs base, measured on this battery's machine over {len(report['maps'])} maps both ran"
    )
    for stage, entry in report["stages"].items():
        candidate_stats, base_stats = entry["cand"], entry["base"]
        flags = (["SLOWER"] if entry["slower"] else []) + [
            f"SCALES WORSE in {input_name}" for input_name in entry["scales_worse"]
        ]
        print(
            f"  {stage:12} cand median {candidate_stats['median_s'] * 1e3:8.2f} ms p95 {candidate_stats['p95_s'] * 1e3:8.2f} max {candidate_stats['max_s'] * 1e3:9.1f} ({candidate_stats['jobs']} jobs)"
            f" | base median {base_stats['median_s'] * 1e3:8.2f} ms p95 {base_stats['p95_s'] * 1e3:8.2f} max {base_stats['max_s'] * 1e3:9.1f} ({base_stats['jobs']} jobs)"
            f"  {' '.join(flags) or 'ok'}"
        )
        for input_name, (candidate_exponent, candidate_standard_error) in entry[
            "cand_scaling"
        ].items():
            base_scaling = entry["base_scaling"].get(input_name)
            base_text = f"{base_scaling[0]:.2f} +- {base_scaling[1]:.2f}" if base_scaling else "-"
            print(
                f"      exponent on {input_name:16} cand {candidate_exponent:.2f} +- {candidate_standard_error:.2f}  base {base_text}"
            )
    for name, ratios in implied.items():
        if ratios and any(abs(value - 1) > 0 for value in ratios.values()):
            shown = ", ".join(f"{field} x{value:.2f}" for field, value in ratios.items() if value)
            print(f"  {name} assumes (not measured on that machine): {shown}")
