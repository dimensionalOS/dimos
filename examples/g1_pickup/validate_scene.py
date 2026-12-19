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


"""One-to-one localization and category scoring for development exposures."""

import argparse
import json
from pathlib import Path
import time
from typing import Any

from center_train import STEP
import numpy as np
from scipy.optimize import linear_sum_assignment
from train_scene import sample

from dimos.perception.localize.scene_centers import SceneCenters, centers


def run(data: Path, model: Path, pattern: str) -> None:
    predictor = SceneCenters(model)
    g = json.loads((data / "geometry.json").read_text())
    rows = []
    latency = []
    missed = []
    for p in sorted(data.glob(pattern)):
        image, _, xy, packed = sample(p, g, None)
        start = time.monotonic()
        out = predictor.model.run(None, {"surface": image[None]})
        pred = centers(out[0][0], out[1][0], np.zeros(2, dtype="f"), STEP)
        latency.append(time.monotonic() - start)
        row: list[dict[str, Any]] = []
        for label in (1, 2):
            target = xy[packed == (label == 2)] * STEP
            estimated = np.asarray([pt.xy for pt in pred if pt.label == label]).reshape(-1, 2)
            dist = np.linalg.norm(target[:, None] - estimated[None, :], axis=2)
            i, j = linear_sum_assignment(dist)
            errors = dist[i, j]
            ok = errors < 0.025
            row.append(
                dict(
                    teacher=len(target),
                    detected=len(estimated),
                    matches=int(ok.sum()),
                    error_mm=(1000 * errors[ok]).tolist(),
                )
            )
        rows.append(row)
        if any(v["teacher"] != v["detected"] or v["matches"] != v["teacher"] for v in row):
            missed.append((p.name, [(r["teacher"], r["detected"], r["matches"]) for r in row]))
    output: dict[str, Any] = dict(
        frames=len(rows),
        median_ms=round(1000 * np.median(latency), 3),
        fully_matched=len(rows) - len(missed),
    )
    for j, key in enumerate(("free", "contained")):
        all_errors = [e for r in rows for e in r[j]["error_mm"]]
        agg: dict[str, Any] = {
            metric: sum(r[j][metric] for r in rows) for metric in ("matches", "teacher", "detected")
        }
        agg["median_p90_mm"] = (
            np.percentile(all_errors, [50, 90]).round(3).tolist() if all_errors else []
        )
        output[key] = agg
    print(model, output, flush=True)
    model.with_suffix(".json").write_text(json.dumps(dict(output, missed=missed), indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("models", type=Path, nargs="+")
    parser.add_argument("--pattern", required=True, help="Glob for validation exposures only")
    args = parser.parse_args()
    for model in args.models:
        run(args.data, model, args.pattern)
