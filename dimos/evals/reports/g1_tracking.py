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

"""Summarize normal eval runs without starting physics or changing their scores."""

import argparse
from collections import defaultdict
from collections.abc import Sequence
import json
from pathlib import Path
from typing import Any

from matplotlib.figure import Figure
import numpy as np


def read_runs(paths: Sequence[Path]) -> list[dict[str, Any]]:
    rows = []
    for path in paths:
        run = json.loads((path / "manifest.json").read_text())
        for line in (path / "results.jsonl").read_text().splitlines():
            result = json.loads(line)
            row = {
                "run": str(path.resolve()),
                "suite": run["source"]["value"],
                "case": result["case_id"],
                "policy": run["agent"]["kwargs"]["policy"],
                "reference_mode": run["agent"]["kwargs"].get("reference_mode", "dense"),
                "passed": result["passed"],
                "error": result["error"],
                "metrics": {},
                "manifest": {},
            }
            if not result["error"]:
                trajectory = json.loads(Path(result["trajectory"]).read_text())
                files = trajectory["steps"][-1]["extra"]
                row["metrics"] = json.loads(Path(files["response"]).read_text())
                row["manifest"] = json.loads(Path(files["request"]).read_text())
                row["artifacts"] = str(Path(files["request"]).parent)
            rows.append(row)
    return rows


def write_report(rows: list[dict[str, Any]], output: Path) -> None:
    output.mkdir(parents=True, exist_ok=True)
    (output / "results.json").write_text(json.dumps(rows, indent=2) + "\n")
    groups = defaultdict(list)
    for row in rows:
        delay = row["manifest"].get("config", {}).get("root_delay_frames", "unknown")
        mode = row.get("reference_mode", "dense")
        groups[(row["suite"], row["policy"], mode, delay)].append(row)
    lines = [
        "# Matched G1 motion-reference comparison",
        "",
        "Offline physics; no live camera, operator, tote-contact or real-time acceptance. "
        "All policies use the same Model15/Dex apartment plant, reference and seeds, "
        "with their own trained gains/history. Both Global models receive simulator-truth "
        "root state; the SuperOdom model name does not mean an estimated localizer ran. "
        "This is not a general stability ranking or a verified held-out motion set.",
        "",
        "Errors below are means of per-trial RMSE; speed is the worst trial peak. "
        "The JSON retains every trial, error, threshold, model/plant hash and artifact path. "
        "Pass/fail is copied from the original evaluator, never recomputed to fit results.",
        "",
        "| Suite / policy / input / root delay | Passed | Joint RMSE (rad) | Root RMSE (m) | "
        "World wrist RMSE (m) | Pelvis-relative wrist RMSE (m) | Peak joint speed (rad/s) |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    labels, roots, wrists, errors = [], [], [], []
    for (suite, policy, mode, delay), cases in sorted(groups.items()):
        label = f"{suite.rsplit('.', 1)[-1]} / {policy} / {mode} / {delay} frames"
        metrics = [case["metrics"] for case in cases if case["metrics"]]
        passed = sum(case["passed"] for case in cases)
        values = []
        for key in ("joint_rmse_rad", "root_rmse_m", "wrist_rmse_m", "relative_wrist_rmse_m"):
            present = [m[key] for m in metrics if key in m]
            values.append(f"{np.mean(present):.4f}" if present else "unavailable")
        peak = max((m["peak_joint_velocity_rad_s"] for m in metrics), default=float("nan"))
        lines.append(f"| {label} | {passed}/{len(cases)} | {' | '.join(values)} | {peak:.3f} |")
        for case in cases:
            if case["error"]:
                errors.append(f"Infrastructure error in `{case['case']}`: {case['error']}")
        labels.append(f"{policy}, {mode}\n{suite.rsplit('.', 1)[-1]}, delay={delay}")
        roots.append(float(np.mean([m["root_rmse_m"] for m in metrics])) if metrics else np.nan)
        wrists.append(float(np.mean([m["wrist_rmse_m"] for m in metrics])) if metrics else np.nan)
    (output / "README.md").write_text("\n".join([*lines, "", *errors]) + "\n")
    figure = Figure(figsize=(max(8, len(labels) * 1.7), 5), layout="constrained")
    axes = figure.subplots(1, 2)
    for ax, chart_values, title in zip(
        axes, (roots, wrists), ("World root position", "World wrist position"), strict=True
    ):
        ax.bar(np.arange(len(labels)), chart_values)
        ax.set_xticks(np.arange(len(labels)), labels, rotation=65, ha="right", fontsize=7)
        ax.set_ylabel("Mean per-trial RMSE (m)")
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.25)
    figure.savefig(output / "position-errors.svg")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    write_report(read_runs(arguments.runs), arguments.output)
