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

"""Independent measurements for the synthetic workbench examples.

Run with a completed reconstruction directory, the corresponding Blender
answer key, exercise.py output measured on a separate copy of the USDZ,
and a destination JSON file. Use the complete local run for this script.
"""

from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
from typing import Any
from zipfile import ZipFile

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

Report = dict[str, Any]


def read(file: Path) -> Report:
    report: Report = json.loads(file.read_bytes())
    return report


def digest(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


def summary(values: list[float]) -> dict[str, float]:
    return dict(mean=float(np.mean(values)), p95=float(np.percentile(values, 95)), max=max(values))


def camera_errors(photos: Report, reference: Report, split: str) -> Report:
    records = {}
    for name in photos[split]:
        view = photos["views"][name]
        i = int(Path(name).stem.split("_")[1])
        xyz, blender = reference["poses"][i]
        optical = np.diag([1, -1, -1]) @ np.array(blender)[:3, :3].T
        delta = np.asarray(view["camera_from_world"]) @ optical.T
        records[name] = dict(
            center_mm=float(1000 * np.linalg.norm(np.array(view["center"]) - xyz)),
            angle_deg=float(np.degrees(Rotation.from_matrix(delta).magnitude())),
        )
    return {
        "views": records,
        **{k: summary([item[k] for item in records.values()]) for k in ("center_mm", "angle_deg")},
    }


def pairs(views: Report, key: str) -> Report:
    rows = [v[key] for v in views.values() if key in v]
    paired = sum(item["paired"] for item in rows)
    measurements = paired + sum(item["only_observed"] for item in rows)
    good = paired - sum(item["too_near"] + item["too_far"] for item in rows)
    return dict(
        paired=paired,
        observations=measurements,
        within_m=rows[0]["tolerance_m"],
        inliers=good,
        inliers_per_pair=good / paired,
        inliers_per_observation=good / measurements,
        fraction_of_image=paired / sum(item["pixels"] for item in rows),
        median_frame_p95_mm=float(1000 * np.median([item["p95_absolute_m"] for item in rows])),
    )


def image_errors(folder: Path, scores: Report, photos: Report) -> Report:
    """Recompute means from PNGs. Exclude only the rays outside the original lens."""
    count = 0
    values = []
    for name, row in scores["views"].items():
        view = photos["views"][name]
        w, h = view["width"], view["height"]
        original = cv2.imread(str(folder / (name + ".photo.png")))
        simulation = cv2.imread(str(folder / (name + ".sim.png")))
        assert original is not None and simulation is not None
        assert original.shape == simulation.shape == (h, w, 3)
        f, x, y, k = view["intrinsics"]
        lens = np.array([[f, 0, x - 0.5], [0, f, y - 0.5], [0, 0, 1.0]])
        u, v = cv2.initUndistortRectifyMap(
            lens, np.array([k, 0.0, 0.0, 0.0]), None, lens, (w, h), cv2.CV_32FC1
        )
        valid = (u >= 0) & (v >= 0) & (u <= w - 1) & (v <= h - 1)
        count += int(valid.sum())
        value = float(cv2.absdiff(original, simulation)[valid].mean())
        np.testing.assert_allclose(value, row["rgb_mae"], rtol=1e-10)
        values.append(value)
    objects = {
        o["path"]: dict(
            rgb_mae=o["rgb_mae"],
            support_distance_m=o["physical"].get("support_distance_m"),
            penetration_m=o["physical"].get("penetration_m"),
            views=len(o["views"]),
        )
        for o in scores["objects"]
    }
    return dict(
        frames=len(values),
        valid_pixels=count,
        rgb_mae=summary(values),
        raw=pairs(scores["views"], "raw_projection"),
        visible=pairs(scores["views"], "depth"),
        objects=objects,
        unexplained=len(scores["unexplained"]),
        proposals=[item["center_m"] for item in scores["unexplained"][:8]],
    )


def contacts(proof: Report) -> Report:
    tray = "/world/Tray/base_contact"
    pairs = [["/world/Bench/top", tray], ["/world/Bottle/lower", tray]]
    return dict(
        count=len(proof["releases"]),
        all_supported=all(
            all(p in case[stage] for p in pairs)
            for case in proof["releases"]
            for stage in ("seated", "released")
        ),
        max_drift_mm=max(
            float(1000 * np.linalg.norm(case["drift_xy_m"])) for case in proof["releases"]
        ),
        max_final_speed_m_s=max(case["final_speed_m_s"] for case in proof["releases"]),
        max_replay_difference=proof["max_replay_difference"],
        replay_sha256=proof["replay_sha256"],
        mass_kg=proof["mass_kg"],
        friction=proof["friction"],
    )


def evaluate(run: Path, truth: Path, replay: Path, *, capture: Path | None = None) -> Report:
    basis = capture or run / "survey/capture"
    files = ("fit", "before", "review")
    scores = {name: read(run / name / "scores.json") for name in files}
    candidate = run / "workbench.usdz"
    with ZipFile(candidate) as archive:
        assets = archive.namelist()
        assert assets[0] == "scene.usda"
        assert not any(name.startswith("/") or ".." in Path(name).parts for name in assets)
    reference = read(truth)
    proof = read(replay)
    dimensions = proof["dimensions"]
    measurements = {
        key: float(np.linalg.norm(np.asarray(measured) - reference[key]) * 1000)
        for key, measured in dimensions.items()
        if key not in {"floor", "yaw"}
    }
    measurements["floor"] = 1000 * abs(dimensions["floor"])
    yaw = dimensions["yaw"] - reference["yaw"]
    yaw_error_deg = float(abs(np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw)))))
    survey = read(run / "survey/survey.json")
    photos = read(run / "reserved/photos.json")
    reg = read(run / "reserved/registration.json")
    original = read(run / "survey/photos.json")
    recipe = read(run / "dimensions.json")
    lighting = read(run / "model/fitted.lights.json")
    repaired = read(run / "probe.json")
    negative = read(run / "draft/probe.json")
    first = read(run / "exercise.json")
    second = read(run / "experiment/exercise.json")
    delivery = read(run / "delivery.json")
    identity = delivery["scene_revision"]
    trials = contacts(proof)
    checks = {
        "single_revision": all(
            item["scene_revision"] == identity
            for item in (repaired, first, proof, scores["review"], scores["fit"])
        ),
        "split": all(
            set(photos[split]) == {f"frame_{i:08d}.jpg" for i in indices}
            for split, indices in [("fit", range(18)), ("check", range(18, 30))]
        )
        and reg["registered"] == reg["requested"] == 12,
        "fixed_fit": (
            original["fit"] == photos["fit"]
            and all(photos["views"][v] == original["views"][v] for v in photos["fit"])
            and reg["survey_sha256"] == digest(run / "survey/survey.json")
            and survey["photos_sha256"] == digest(run / "survey/photos.json")
            and reg["photos_sha256"] == digest(run / "reserved/photos.json")
            and survey["points_sha256"] == digest(run / "survey/points.npy")
            and set(photos["fit"]) == set(scores["fit"]["views"])
            and set(photos["check"]) == set(scores["review"]["views"])
            and all(
                digest(basis / name) == required
                for name, required in survey["basis_sha256"].items()
            )
        ),
        "dimensions_10_mm": set(reference) - {"poses", "yaw"} == set(measurements) - {"floor"}
        and max(measurements.values()) <= 10,
        "tray_yaw_3_deg": yaw_error_deg <= 3,
        "hidden_lid_detected": negative["status"] == "failed"
        and "/world/Tray/false_lid" in negative["pair"],
        "insertion": repaired["status"] == "passed"
        and "/world/Tray/base_contact" in repaired["support_contacts"],
        "replay": trials["count"] == 5
        and trials["all_supported"]
        and trials["max_replay_difference"] == 0,
        "same_host_copy": trials["replay_sha256"] == first["replay_sha256"],
        "physics_variant": second["scene_revision"] != identity
        and proof["mass_kg"] != second["mass_kg"]
        and proof["friction"] != second["friction"]
        and first["replay_sha256"] != second["replay_sha256"],
    }
    return dict(
        package_sha256=digest(candidate),
        assets=assets,
        scene_revision=identity,
        checks=checks,
        errors_mm=measurements,
        yaw_error_deg=yaw_error_deg,
        dimensions=dimensions,
        markers=recipe["labels"],
        camera={key: camera_errors(photos, reference, key) for key in ("fit", "check")},
        photos={key: image_errors(run / key, scores[key], photos) for key in files},
        lighting=dict(initial=lighting["trials"][0], selected=lighting["selected"]),
        sensor=survey["recording"],
        alignment=survey["alignment"]["method"],
        negative=negative,
        insertion=repaired,
        replay=trials,
        physics_variant=contacts(second),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("truth", type=Path)
    parser.add_argument("exercise", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--capture", type=Path, help="Check the original registered capture.")
    args = parser.parse_args()
    report = evaluate(args.run, args.truth, args.exercise, capture=args.capture)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(report["checks"], indent=2))
    if not all(report["checks"].values()):
        raise SystemExit(1)
