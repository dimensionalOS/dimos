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

"""Deterministic-mode overshoots with where they happened: each run's overshoots.jsonl (pgo-eval writes one record per
job that ran past its hold: stage, keyframe, data time, size inputs, estimate vs measured, the wait it caused)."""

from collections import Counter
import json
from pathlib import Path
from typing import Any


def read(run_dir: Path) -> list[dict[str, Any]] | None:
    """A run's overshoot records, or None for a run from before pgo-eval wrote them."""
    path = run_dir / "overshoots.jsonl"
    if not path.is_file():
        return None
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def summary(records: list[dict[str, Any]], worst: int) -> dict[str, Any]:
    """Per-stage counts, the summed wait, and the `worst` records by wait (then by measured / spanned)."""
    ranked = sorted(
        records,
        key=lambda record: (
            record["wait_s"],
            record["measured_s"] / max(record["spanned_s"], 1e-12),
        ),
        reverse=True,
    )
    return {
        "per_stage": dict(Counter(record["stage"] for record in records)),
        "wait_s": round(sum(record["wait_s"] for record in records), 3),
        "worst": ranked[:worst],
    }


def describe(record: dict[str, Any]) -> str:
    """One line: stage, where, what it was sized by, estimate vs measured, the wait."""
    inputs = ", ".join(
        f"{input_name} {input_value:g}" for input_name, input_value in record["inputs"].items()
    )
    return (
        f"{record['stage']} at keyframe {record['keyframe']} (data t {record['data_time']:.1f}): "
        f"{record['measured_s']:.3f} s vs a hold of {record['hold_scans']} scans ({record['spanned_s']:.3f} s; "
        f"estimate {record['estimate_raw_scans']:.2f}), waited {record['wait_s']:.3f} s; {inputs}"
    )


def print_report(scores: dict[str, Any]) -> None:
    """Per map and side: overshoots per stage, the wait they caused, and the worst few with their locations."""
    for key in sorted(scores, key=lambda score_key: (score_key.split("/", 1)[1], score_key)):
        report = scores[key].get("overshoot_records")
        if report is None:
            continue
        stages = (
            ", ".join(f"{stage} {count}" for stage, count in sorted(report["per_stage"].items()))
            or "none"
        )
        print(f"{key}: overshoots {stages}; waited {report['wait_s']} s")
        for record in report["worst"]:
            print(f"    {describe(record)}")
