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
import hashlib
import json
from pathlib import Path
from typing import Any

from matplotlib.figure import Figure
import numpy as np


def read_runs(paths: Sequence[Path]) -> list[dict[str, Any]]:
    rows = []
    for path in paths:
        run = json.loads((path / "manifest.json").read_text())
        source = run["source"]
        agent = run.get("agent") or {}
        arguments = agent.get("kwargs", agent) or {}
        for line in (path / "results.jsonl").read_text().splitlines():
            result = json.loads(line)
            row = {
                "run": str(path.resolve()),
                "suite": source.get("value", source.get("path", "unavailable")),
                "source": source,
                "code": run.get("code"),
                "case": result["case_id"],
                "policy": arguments.get("policy", "unavailable"),
                "reference_mode": arguments.get("reference_mode", "dense"),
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
                row["policy"] = row["manifest"].get("policy", row["policy"])
                row["reference_mode"] = row["manifest"].get("reference_mode", row["reference_mode"])
                row["artifacts"] = str(Path(files["request"]).parent)
            rows.append(row)
    return rows


def comparison_conditions(row: dict[str, Any]) -> dict[str, Any]:
    """Keep different motions, plants and protocols out of a pooled seed score."""
    manifest = row["manifest"]
    conditions = {
        key: manifest.get(key)
        for key in (
            "motion_sha256",
            "plant_sha256",
            "scene_sha256",
            "root_measurement_source",
            "physics_dt",
            "policy_dt",
            "limits",
            "versions",
            "native_install",
            "history",
            "reference_velocity",
            "motion_provenance",
            "handover",
            "walk_transition",
            "joint_target_limits",
            "pd_encoding",
            "velocity_command_bounds",
            "root_loss_response",
        )
    }
    conditions["config"] = {
        key: value
        for key, value in manifest.get("config", {}).items()
        if key not in {"seed", "motion", "output_root", "agent_artifacts", "motion_provenance"}
    }
    conditions["model_sha256"] = sorted(manifest.get("models", {}).values())
    conditions["source_sha256"] = row.get("source", {}).get("sha256")
    return conditions


def write_report(rows: list[dict[str, Any]], output: Path) -> None:
    output.mkdir(parents=True, exist_ok=True)
    (output / "results.json").write_text(json.dumps(rows, indent=2) + "\n")
    groups = defaultdict(list)
    conditions = {}
    for row in rows:
        delay = row["manifest"].get("config", {}).get("root_delay_frames", "unknown")
        mode = row.get("reference_mode", "dense")
        protocol = comparison_conditions(row)
        encoded = json.dumps(protocol, sort_keys=True)
        condition_id = hashlib.sha256(encoded.encode()).hexdigest()
        conditions[condition_id] = protocol
        groups[(row["suite"], row["policy"], mode, str(delay), condition_id)].append(row)
    (output / "conditions.json").write_text(json.dumps(conditions, indent=2) + "\n")
    lines = [
        "# Matched G1 motion-reference comparison",
        "",
        "Offline physics; no live camera, operator, tote-contact or real-time acceptance. "
        "Check conditions.json for each row's motion, plant, configuration and model hashes. "
        "Different conditions are not pooled. A checkpoint's name does not establish "
        "the root measurement source; that is recorded in its manifest. "
        "This is not a general stability ranking or a verified held-out motion set.",
        "",
        "Errors below are means of per-trial RMSE; speed is the worst trial peak. "
        "The JSON retains every trial, error, threshold, model/plant hash and artifact path. "
        "Pass/fail is copied from the original evaluator, never recomputed to fit results. "
        "A condition ID includes model/history, so different policies can have different IDs "
        "even with matched physics and reference. Null fields mean unavailable provenance.",
        "",
        "| Conditions | Suite / policy / input / root delay | Passed | Joint RMSE (rad) | Root RMSE (m) | "
        "World wrist RMSE (m) | Pelvis-relative wrist RMSE (m) | Peak joint speed (rad/s) |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    labels, roots, wrists, errors, endpoints = [], [], [], [], []
    for (suite, policy, mode, delay, condition_id), cases in sorted(groups.items()):
        suite_label = Path(suite).stem if "/" in suite else suite.rsplit(".", 1)[-1]
        label = f"{suite_label} / {policy} / {mode} / {delay} frames"
        root_error = conditions[condition_id].get("config", {}).get("root_error")
        if root_error:
            label += f" / root {root_error['kind']}"
        metrics = [case["metrics"] for case in cases if case["metrics"]]
        passed = sum(case["passed"] for case in cases)
        values = []
        for key in ("joint_rmse_rad", "root_rmse_m", "wrist_rmse_m", "relative_wrist_rmse_m"):
            present = [m[key] for m in metrics if key in m]
            values.append(f"{np.mean(present):.4f}" if present else "unavailable")
        peak = max((m["peak_joint_velocity_rad_s"] for m in metrics), default=float("nan"))
        lines.append(
            f"| {condition_id[:12]} | {label} | {passed}/{len(cases)} | "
            f"{' | '.join(values)} | {peak:.3f} |"
        )
        for case in cases:
            if case["error"]:
                errors.append(f"Infrastructure error in `{case['case']}`: {case['error']}")
            measured = case["metrics"]
            if measured.get("arrival_required") or case["manifest"].get("config", {}).get(
                "arrival"
            ):
                arrival = measured.get("arrival") or {}
                sample = measured.get("final_arrival_sample") or {}
                position = sample.get("position_errors", [])
                angle = sample.get("orientation_errors", [])
                position_text = f"{1000 * max(position):.2f}" if position else "unavailable"
                angle_text = f"{np.degrees(max(angle)):.2f}" if angle else "unavailable"
                reason = measured.get("failure") or arrival.get("reason", "missing arrival result")
                reason = str(reason).replace("|", "\\|").replace("\n", " ")
                endpoints.append(
                    f"| {policy} / {mode} / {case['case']} | {arrival.get('state', 'unavailable')} | "
                    f"{position_text} | {angle_text} | {reason} |"
                )
        root_label = f", root={root_error['kind']}" if root_error else ""
        labels.append(
            f"{policy}, {mode}\n{suite_label}, delay={delay}{root_label}\n{condition_id[:12]}"
        )
        roots.append(float(np.mean([m["root_rmse_m"] for m in metrics])) if metrics else np.nan)
        wrists.append(float(np.mean([m["wrist_rmse_m"] for m in metrics])) if metrics else np.nan)
    if endpoints:
        lines.extend(
            [
                "",
                "## Physical endpoint results",
                "",
                "Maximum final error across the declared bodies; arrival also requires the recorded "
                "speed and continuous-settling gates. These are endpoint errors, not trial RMSE. "
                "Missing observations remain unavailable. Per-body values are in results.json.",
                "",
                "| Policy / input / case | Arrival | Final position error (mm) | Final angle error (deg) | Reason |",
                "|---|---|---:|---:|---|",
                *endpoints,
            ]
        )
    walks = [row for row in rows if row["metrics"].get("walk_transition")]
    root_failures = [
        row
        for row in rows
        if row["metrics"].get("root_error", {}).get("kind", "none") != "none" and not row["passed"]
    ]
    if root_failures:
        lines.extend(
            [
                "",
                "## Controlled root-error failures",
                "",
                "These native checkpoint experiments bypass the runtime's root rejection guards. "
                "A failed physical/error gate or rejected motor command remains a failed case. "
                "Passing another condition does not qualify fallback, relocalization recovery or "
                "tote placement. Seed prefixes and phase metrics remain available in the recordings.",
                "",
                "| Policy / input / case | Recorded frames | Reason | Rejected effort |",
                "|---|---:|---|---|",
            ]
        )
        for row in root_failures:
            metric = row["metrics"]
            rejected = metric.get("rejected_command") or {}
            violations = (
                "; ".join(
                    f"{item['joint']}: {item['required_nm']:.2f} Nm outside {item['limits_nm']}"
                    for item in rejected.get("violations", [])
                )
                or "not recorded / not an effort rejection"
            )
            reason = str(metric.get("failure") or "fidelity thresholds exceeded").replace("|", "/")
            lines.append(
                f"| {row['policy']} / {row['reference_mode']} / {row['case']} | {metric['frames']} | {reason} | {violations} |"
            )
    if walks:
        lines.extend(
            [
                "",
                "## HGPT tracking-to-walking results",
                "",
                "The fidelity RMSEs above cover only the pre-walk reference. Walking is scored "
                "from physical speed, height, elapsed frames and forward travel. The abrupt "
                "counterfactual is an offline diagnostic, not a live control option.",
                "",
                "| Case / posture | Passed | Peak joint speed (rad/s) | Forward travel (m) | Reason |",
                "|---|---|---:|---:|---|",
            ]
        )
        for row in walks:
            metric = row["metrics"]
            walk = metric["walk_transition"]
            reason = str(metric.get("failure") or "all declared gates passed").replace("|", "/")
            lines.append(
                f"| {row['case']} / {walk['posture']} | {row['passed']} | "
                f"{metric['peak_joint_velocity_rad_s']:.3f} | {walk['forward_distance_m']:.3f} | {reason} |"
            )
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
