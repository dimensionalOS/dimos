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

"""Learn a full reopen from failed bottle closes, leaving nominal commands unchanged.

Use complete recorded trials with the same close duration. Select trials where
any cancellation directly out of close was a failed grip, excluding operator
stops and infrastructure failures. These are execution labels. They do not
establish whether a subsequent physical regrasp will work.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
import onnx
from onnx import helper, numpy_helper
from scipy.optimize import minimize
from scipy.special import expit

Array = NDArray[np.float64]


@dataclass(frozen=True)
class Close:
    # Each row has closing progress and the running shaft minimum, as in PickupPolicy.
    observed: Array
    next_phase: str

    @property
    def missed(self) -> bool:
        # The existing policy already handles transitions to "open". Only teach
        # an additional action when a close aborted before the lift or withdrawal.
        return self.next_phase == "cancelled"


def read_closes(directory: Path, duration: float) -> list[Close]:
    """Recover the command-time observations from the stepped evaluation logs."""
    decisions = json.loads((directory / "decisions.json").read_text())
    with np.load(directory / "objective.npz") as tape:
        phase = tape["phase"]
        period = float(tape["dt"]) * len(tape["force"]) / len(phase)
    boundaries = np.flatnonzero(np.diff(np.r_[False, phase == "close", False])).reshape(-1, 2)
    result = []
    for start, end in boundaries:
        rows = [r for r in decisions if r["phase"] == "close" and start <= r["tick"] < end]
        progress = np.minimum(1, (np.array([r["tick"] for r in rows]) - start) * period / duration)
        shaft = np.minimum.accumulate([r["shaft_rad"] for r in rows])
        result.append(Close(np.column_stack((progress, shaft)), str(phase[end])))
    return result


def features(observed: Array) -> Array:
    """A wide opening is normal early in a close. Model its interaction with progress."""
    progress, shaft = observed.T
    return np.column_stack((progress, shaft, progress * shaft))


def fit(closes: list[Close]) -> Array:
    # Only the terminal sample of a cancelled close is a known miss.
    # Every sample of a working close should preserve the existing command.
    segments = [c.observed[-1:] if c.missed else c.observed for c in closes]
    y = np.repeat([c.missed for c in closes], [len(s) for s in segments]).astype(float)
    inputs = features(np.concatenate(segments))
    mean, scale = inputs.mean(axis=0), inputs.std(axis=0)
    x = np.column_stack(((inputs - mean) / scale, np.ones(len(y))))

    def objective(w: Array) -> tuple[float, Array]:
        score = x @ w
        penalty = 0.01 * np.r_[w[:-1], 0.0]
        loss = (np.logaddexp(0, score) - score * y).sum() + 0.5 * penalty @ w
        return float(loss), x.T @ (expit(score) - y) + penalty

    solution = minimize(objective, np.zeros(x.shape[1]), jac=True, method="L-BFGS-B")
    weights = solution.x[:-1] / scale
    return np.asarray([*weights, solution.x[-1] - mean @ weights])


def export(model: onnx.ModelProto, params: Array) -> None:
    """Keep the original XY, descent and aperture outputs unless a closing miss is predicted."""
    graph = model.graph
    producer = next(node for node in graph.node if "command" in node.output)
    producer.output[list(producer.output).index("command")] = "original_command"
    for name, value in (
        ("reopen_weights", params[:3, None].astype("f")),
        ("reopen_bias", params[3:].astype("f")),
        ("aperture_only", np.array([[False, False, False, True]])),
        ("fully_open", np.ones((1, 1), dtype="f")),
        ("zero_score", np.zeros((1, 1), dtype="f")),
    ):
        graph.initializer.append(numpy_helper.from_array(value, name))
    graph.node.extend(
        [
            helper.make_node(
                "Split",
                ["grasp"],
                ["progress", "aperture", "shaft", "effort", "closing"],
                axis=1,
                num_outputs=5,
            ),
            helper.make_node("Mul", ["progress", "shaft"], ["progress_shaft"]),
            helper.make_node(
                "Concat", ["progress", "shaft", "progress_shaft"], ["reopen_input"], axis=1
            ),
            helper.make_node(
                "Gemm", ["reopen_input", "reopen_weights", "reopen_bias"], ["reopen_score"]
            ),
            helper.make_node("Mul", ["reopen_score", "closing"], ["close_score"]),
            helper.make_node("Greater", ["close_score", "zero_score"], ["reopen"]),
            helper.make_node("And", ["reopen", "aperture_only"], ["override_aperture"]),
            helper.make_node(
                "Where", ["override_aperture", "fully_open", "original_command"], ["command"]
            ),
        ]
    )
    onnx.checker.check_model(model)


def report(closes: list[Close], params: Array) -> dict[str, int]:
    counts: dict[str, int] = {}
    for c in closes:
        action = "reopen" if np.any(features(c.observed) @ params[:3] + params[3] > 0) else "keep"
        key = f"{c.next_phase}_{action}"
        counts[key] = counts.get(key, 0) + 1
    return counts


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--train", nargs="+", type=Path, required=True)
    parser.add_argument("--validate", nargs="+", type=Path, required=True)
    parser.add_argument(
        "--duration", type=float, required=True, help="Recorded close duration in seconds"
    )
    args = parser.parse_args()
    train = [c for path in args.train for c in read_closes(path, args.duration)]
    validation = [c for path in args.validate for c in read_closes(path, args.duration)]
    params = fit(train)
    model = onnx.load(args.source)
    export(model, params)
    onnx.save(model, args.destination)
    print(
        json.dumps(
            dict(
                train=report(train, params),
                validation=report(validation, params),
                parameters=params.tolist(),
                arguments=vars(args),
            ),
            default=str,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
