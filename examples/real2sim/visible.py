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

"""Evaluate the synthetic bench against the Blender geometry.

After reference/raycast.py, provide the completed run and the ray directory. Read only
the public Real2Sim comparison outputs. No DimOS modules or scene code are imported.
"""

from __future__ import annotations

import argparse
import base64
from collections import defaultdict
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np

NAMES = ("Tray", "Bottle", "Spool", "Bench")
Report = dict[str, Any]


def owners(file: Path, paths: list[str], shape: tuple[int, ...]) -> np.ndarray:
    payload = file.read_text().split('"')[3]
    ends, ids = np.frombuffer(base64.b64decode(payload), "<u4").reshape(-1, 2).T
    assert ends[-1] == np.prod(shape)
    lookup = {f"/world/{name}": i for i, name in enumerate(NAMES, 1)}
    groups = np.array([lookup.get(path, 0) for path in paths], np.uint8)
    return np.repeat(groups[ids], np.diff(ends, prepend=0).astype(np.intp)).reshape(shape)


def edge(mask: np.ndarray) -> np.ndarray:
    filled = mask.astype(np.uint8)
    return np.asarray(mask & (cv2.erode(filled, np.ones((3, 3), np.uint8)) == 0))


def distance(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    dist = cv2.distanceTransform((~b).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return np.asarray(dist[a])


def describe(predicted: np.ndarray, reference: np.ndarray, mask: np.ndarray) -> Report:
    observed = (reference > 0) & mask
    paired = observed & (predicted > 0)
    error = (predicted[paired] - reference[paired]) * 1000
    return dict(
        observed=int(observed.sum()),
        paired=int(paired.sum()),
        missing=int((observed & ~paired).sum()),
        median_signed_mm=float(np.median(error)),
        median_abs_mm=float(np.median(np.abs(error))),
        p95_abs_mm=float(np.percentile(np.abs(error), 95)),
        within_20_mm=int((np.abs(error) <= 20).sum()),
    )


def evaluate(run: Path, rays: Path) -> Report:
    folder = run / "review"
    scores = json.loads((folder / "scores.json").read_bytes())
    summary: Report = {}
    results: Report = {}
    errors: dict[str, list[np.ndarray]] = defaultdict(list)
    for name in scores["views"]:
        truth = np.load(rays / f"{name}.npz")
        depth = truth["depth"]
        labels = truth["owners"]
        valid = truth["valid"]
        rendered = np.load(folder / (name + ".depth.npy"))
        measured = np.load(folder / (name + ".reference.npy"))
        ids = owners(folder / (name + ".ids.js"), scores["object_paths"], depth.shape)
        item: Report = {}
        for i, key in enumerate(NAMES, 1):
            a, b = (labels == i) & valid, (ids == i) & valid
            assert a.any() and b.any(), (name, key)
            front, back = edge(a), edge(b)
            discrepancy = np.concatenate([distance(front, back), distance(back, front)])
            errors[key].append(discrepancy)
            item[key] = dict(
                iou=int((a & b).sum()) / int((a | b).sum()),
                reference_pixels=int(a.sum()),
                rendered_pixels=int(b.sum()),
                boundary_mean_px=float(discrepancy.mean()),
                boundary_p95_px=float(np.percentile(discrepancy, 95)),
                depth=describe(rendered, depth, a),
            )
        results[name] = dict(
            objects=item,
            dense=describe(rendered, depth, valid),
            selected_lidar=describe(measured, depth, (measured > 0) & valid),
        )
    for key in NAMES:
        e = np.concatenate(errors[key])
        summary[key] = dict(
            mean_iou=float(np.mean([r["objects"][key]["iou"] for r in results.values()])),
            boundary_mean_px=float(e.mean()),
            boundary_p95_px=float(np.percentile(e, 95)),
        )
    for kind in ["dense", "selected_lidar"]:
        rows = [r[kind] for r in results.values()]
        total = {
            k: sum(r[k] for r in rows) for k in ("observed", "paired", "missing", "within_20_mm")
        }
        summary[kind] = dict(
            **total,
            within_20_mm_per_observation=total["within_20_mm"] / total["observed"],
            median_of_frame_medians_mm=float(np.median([r["median_abs_mm"] for r in rows])),
            median_of_frame_p95_mm=float(np.median([r["p95_abs_mm"] for r in rows])),
        )
    return dict(scene_revision=scores["scene_revision"], summary=summary, views=results)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run", type=Path)
    cli.add_argument("rays", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    measured = evaluate(args.run, args.rays)
    with args.output.open("x") as stream:
        json.dump(measured, stream, indent=2)
        stream.write("\n")
    print(json.dumps(measured["summary"], indent=2))
