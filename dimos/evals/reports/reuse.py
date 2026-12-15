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

"""Compare guidance and executable reuse under a frozen, paired trial plan.

Rows are evidence from a runner, never instructions to restart a trial. The
plan hash covers all task-specific data including the original case inputs.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from hashlib import sha256
import json
from pathlib import Path
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field
from scipy.stats import binomtest

Condition = Literal["baseline", "guidance", "code", "both"]
CONDITIONS: tuple[Condition, ...] = ("baseline", "guidance", "code", "both")


class Case(BaseModel):
    group: Literal["new", "regression"]


class Plan(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    cases: dict[str, Case]
    conditions: tuple[Condition, ...]
    min_gain: float = Field(gt=0, le=1)


class Trial(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False, extra="forbid")
    plan: str
    case: str
    condition: Condition
    slot: int = Field(ge=0, lt=4)
    passed: bool | None = Field(strict=True)
    wall_s: float = Field(ge=0)
    details: dict[str, Any]


def paired_delta(left: Sequence[bool], right: Sequence[bool]) -> dict[str, Any]:
    """Bound paired improvement from marginal win/loss rates, even with zero losses."""
    n = len(left)
    wins = sum(a and not b for a, b in zip(left, right, strict=True))
    losses = sum(b and not a for a, b in zip(left, right, strict=True))
    # Two exact 97.5% intervals give >=95% joint coverage for this contrast.
    # Cases must be independent draws. Multiple contrasts remain exploratory.
    w = binomtest(wins, n).proportion_ci(confidence_level=0.975)
    l = binomtest(losses, n).proportion_ci(confidence_level=0.975)
    return dict(
        pairs=n,
        wins=wins,
        losses=losses,
        delta=(wins - losses) / n,
        ci95=[float(w.low - l.high), float(w.high - l.low)],
    )


def compare(plan_bytes: bytes, trials: Sequence[Trial]) -> dict[str, Any]:
    plan = Plan.model_validate_json(plan_bytes)
    if plan.conditions != CONDITIONS:
        raise ValueError("Expected baseline, guidance, code and both")
    digest = sha256(plan_bytes).hexdigest()
    by_case: dict[str, dict[Condition, Trial]] = {k: {} for k in plan.cases}
    for row in trials:
        if row.plan != digest or row.case not in by_case:
            raise ValueError("Unplanned case or changed plan")
        group = by_case[row.case]
        if row.condition in group or row.slot in {r.slot for r in group.values()}:
            raise ValueError("Repeated condition or execution slot")
        group[row.condition] = row
    missing = [
        (key, c)
        for key, rows in by_case.items()
        for c in CONDITIONS
        if c not in rows or rows[c].passed is None
    ]
    report: dict[str, Any] = dict(
        plan=digest,
        missing=missing,
        wall_s={c: sum(r.wall_s for r in trials if r.condition == c) for c in CONDITIONS},
        decision="inconclusive",
    )
    if missing:
        return report
    for group_name in ("new", "regression"):
        cases = [by_case[key] for key, cfg in plan.cases.items() if cfg.group == group_name]
        if not cases:
            raise ValueError("Include both new and regression cases")
        order = {
            c: [sum(rows[c].slot == i for rows in cases) for i in range(4)] for c in CONDITIONS
        }
        if any(max(counts) - min(counts) > 1 for counts in order.values()):
            raise ValueError("Unbalanced execution order")
        success = {c: [rows[c].passed is True for rows in cases] for c in CONDITIONS}
        deltas = {
            f"{a}-{b}": paired_delta(success[a], success[b])
            for a in CONDITIONS[1:]
            for b in CONDITIONS
            if b == "baseline" or (a == "both" and b in ("guidance", "code"))
        }
        report[group_name] = dict(
            n=len(cases), passes={c: sum(v) for c, v in success.items()}, order=order, paired=deltas
        )
    # Require evidence against each single intervention, without choosing
    # whichever control happens to be weakest in the new cases.
    gains = [report["new"]["paired"][f"both-{b}"]["ci95"] for b in CONDITIONS[:-1]]
    if report["regression"]["paired"]["both-baseline"]["losses"] or any(
        upper < plan.min_gain for _, upper in gains
    ):
        report["decision"] = "reject"
    elif all(lower >= plan.min_gain for lower, _ in gains):
        report["decision"] = "accept"
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("trials", type=Path, nargs="+")
    args = parser.parse_args()
    rows = [Trial.model_validate_json(p.read_bytes()) for p in args.trials]
    print(json.dumps(compare(args.plan.read_bytes(), rows), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
