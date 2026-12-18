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

"""Fit action scores and measured residuals from development episodes, outside the WBC."""

from __future__ import annotations

import argparse
from collections import defaultdict
import json
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.autoresearch.regression import fit_affine
from dimos.robot.unitree.g1.reach import ReachActor, approach_features, pocket_index, reach_features

Array = NDArray[np.float64]
Row = dict[str, Any]


def fit_approach(rows: list[Row]) -> Array:
    """Compare direct and stepped reaches using the observed physical lift outcome."""
    scores = []
    for decision in (0, 1):
        chosen = [r for r in rows if r["stepped"] == decision]
        x = np.stack([approach_features(r["distance"], r["transfer"])[:-1] for r in chosen])
        y = np.array([[r["lifted"]] for r in chosen], dtype=float)
        scores.append(fit_affine(x, y, penalty=10.0))
    return np.hstack(scores)


def fit_grasp(rows: list[Row]) -> Array:
    """Predict deviations from a typical successful pinch at a measured pre-grasp."""
    features = []
    achieved = []
    for row in rows:
        side = 2 * row["hand"] - 1
        features.append(
            reach_features(row["forward"], row["lateral"], side, np.asarray(row["tip"]))[:-1]
        )
        achieved.append(np.asarray(row["achieved"]) * [1.0, side, 1.0])
    measured = np.stack(achieved)
    goal = np.median(measured[[bool(row["lifted"]) for row in rows]], axis=0)
    return fit_affine(np.stack(features), goal - measured, penalty=10.0)


def fit_alignment(rows: list[Row]) -> Array:
    """Regress the approach error at the paddle on the lateral error above the bottle."""
    corrections = []
    for hand in (0, 1):
        chosen = [r for r in rows if r["hand"] == hand]
        x = np.array([[r["tip_y"] if "tip_y" in r else r["tip"][1]] for r in chosen])
        y = np.array([[-r["paddle_y"]] for r in chosen])
        corrections.append(fit_affine(x, y, penalty=0.0)[:, 0])
    return np.stack(corrections)


def fit_placement(rows: list[Row]) -> Array:
    """Bias toward the pocket center using the settled base, including poor releases."""
    errors: dict[tuple[int, int], list[Array]] = defaultdict(list)
    for row in rows:
        i, j, side = pocket_index(row["hand"], row["pocket"])
        errors[i, j].append(np.asarray(row["error"]) * [1.0, side])
    return np.array(
        [[-np.median(np.stack(errors[i, j]), axis=0) for j in range(2)] for i in range(2)]
    )


def fit(rows: list[Row], *, reach_gain: float, placement_gain: float) -> ReachActor:
    by_event: dict[str, list[Row]] = defaultdict(list)
    for r in rows:
        by_event[r["event"]].append(r)
    return ReachActor.model_validate(
        dict(
            alignment=fit_alignment([r for r in rows if "paddle_y" in r]).tolist(),
            approach=fit_approach(by_event["approach"]).tolist(),
            reach=(reach_gain * fit_grasp(by_event["grasp"])).tolist(),
            release=(placement_gain * fit_placement(by_event["release"])).tolist(),
        )
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("events", type=Path)
    parser.add_argument("base", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reach-gain", type=float, default=0.4)
    parser.add_argument("--placement-gain", type=float, default=0.5)
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.events.read_text().splitlines()]
    actor = fit(rows, reach_gain=args.reach_gain, placement_gain=args.placement_gain)
    program = json.loads(args.base.read_text())
    program.update(
        name="learned-reach",
        hypothesis="Select an approach from observed lift outcomes. Correct the pinch from pre-grasp tracking and the slot from measured release error.",
        reach_actor=actor.model_dump(),
    )
    args.output.write_text(json.dumps(program, indent=2) + "\n")


if __name__ == "__main__":
    main()
