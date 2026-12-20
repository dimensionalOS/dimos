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

"""Fit an observation-conditioned menu from paired physical continuations."""

from __future__ import annotations

import argparse
from collections import defaultdict
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.autoresearch.regression import Array, fit_advantage


@dataclass(frozen=True)
class Comparison:
    group: str
    stage: str
    bottle: int
    observation: list[float]
    rewards: dict[str, float]


def distill(
    panel: list[Comparison], *, penalty: float, constant: bool = False
) -> tuple[dict[str, Any], dict[str, Any]]:
    """One identical menu per decision point. Each start is one CV group."""
    groups = np.array([p.group for p in panel])
    actions = sorted(panel[0].rewards)
    x = np.array([p.observation for p in panel], dtype=float)
    y = np.array([[p.rewards[a] for a in actions] for p in panel], dtype=float)
    if constant:
        x = np.zeros_like(x)

    def fit(mask: NDArray[np.bool_]) -> Array:
        return fit_advantage(x[mask], y[mask], groups=groups[mask], penalty=penalty)

    estimates = np.empty_like(y)
    by_start = []
    for group in np.unique(groups):
        held = groups == group
        model = fit(~held)
        estimates[held] = x[held] @ model[:-1] + model[-1]
        chosen = estimates[held].argmax(axis=1)
        actual = np.take_along_axis(y[held], chosen[:, None], axis=1)
        by_start.append([actual.mean(), y[held].max(axis=1).mean(), *y[held].mean(axis=0)])
    avg = np.mean(by_start, axis=0)
    weights = fit(np.ones(len(x), dtype=bool))
    return dict(actions=actions, coefficients=weights.tolist()), dict(
        groups=len(by_start),
        comparisons=len(panel),
        held_return=float(avg[0]),
        teacher=float(avg[1]),
        fixed=dict(zip(actions, avg[2:].tolist(), strict=True)),
        decisions=dict(
            zip(
                actions,
                np.bincount(estimates.argmax(1), minlength=len(actions)).tolist(),
                strict=True,
            )
        ),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("examples", type=Path)
    parser.add_argument("policy", type=Path)
    parser.add_argument("--penalty", type=float, required=True)
    parser.add_argument(
        "--constant",
        action="store_true",
        help="Ablate observation-dependent choices, retaining all other feedback.",
    )
    args = parser.parse_args()
    grouping: dict[tuple[str, int], list[Comparison]] = defaultdict(list)
    for line in args.examples.read_text().splitlines():
        p = Comparison(**json.loads(line))
        grouping[p.stage, p.bottle].append(p)
    policy: dict[str, dict[int, Any]] = {"pick": {}, "place": {}}
    report: dict[str, Any] = {}
    for (stage, k), examples in sorted(grouping.items()):
        selected, receipt = distill(examples, penalty=args.penalty, constant=args.constant)
        policy[stage][k] = selected
        report[f"{stage}{k}"] = receipt
    args.policy.write_text(json.dumps(policy, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
