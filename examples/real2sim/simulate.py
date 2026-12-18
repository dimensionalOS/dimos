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

"""Run the packaged workbench in MuJoCo + Filament. Drop the bottle into the tray and expose footprints."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from time import monotonic
from typing import Any

import cv2
from exercise import _Plant
from PIL import Image as Photo
from preview import review_camera

from dimos.simulation.scenes.filament_camera import BodyPose, FilamentCameraRenderer
from dimos.simulation.scenes.usd_scene import scene_revision, scene_usd


def _poses(plant: _Plant) -> dict[str, list[float]]:
    out: dict[str, list[float]] = {}
    for i, name in enumerate(plant.body_ids, start=1):
        px, py, pz = plant.data.xpos[i]
        qw, qx, qy, qz = plant.data.xquat[i]
        out[name] = [float(px), float(py), float(pz), float(qx), float(qy), float(qz), float(qw)]
    return out


def _filament_poses(plant: _Plant) -> dict[str, BodyPose]:
    out: dict[str, BodyPose] = {}
    for i, name in enumerate(plant.body_ids, start=1):
        px, py, pz = plant.data.xpos[i]
        qw, qx, qy, qz = plant.data.xquat[i]
        out[name] = (
            (float(px), float(py), float(pz)),
            (float(qw), float(qx), float(qy), float(qz)),
        )
    return out


def run(scene: Path, folder: Path, seconds: float, *, fps: float = 15.0) -> dict[str, Any]:
    folder.mkdir(parents=True)
    started = monotonic()
    usd = scene_usd(scene.resolve())
    plant = _Plant(usd)
    pinhole, center, camera_from_world = review_camera(scene.resolve())
    steps_per_frame = max(1, round(1.0 / (fps * float(plant.model.opt.timestep))))
    half_frames = max(1, round((seconds / 2) * fps))

    renderer = FilamentCameraRenderer(frame_timeout=None)
    stamps: list[float] = []
    try:
        renderer.load(usd, pinhole)
        first_rgb, _ = renderer.render(center, camera_from_world, body_poses=_filament_poses(plant))
        first_s = monotonic() - started
        stamps.append(monotonic())
        initial = _poses(plant)
        tx, ty, tz = initial["world/Tray"][:3]

        plant.place("world/Bottle", (tx, ty, tz + 0.21, 0, 0, 0, 1))
        inside_rgb = first_rgb
        for _ in range(half_frames):
            plant.advance(steps_per_frame)
            inside_rgb, _ = renderer.render(
                center, camera_from_world, body_poses=_filament_poses(plant)
            )
            stamps.append(monotonic())
        landed = _poses(plant)

        plant.place("world/Bottle", (-0.57, 0.25, tz + 0.01, 0, 0, 0, 1))
        plant.place("world/Tray", (0.23, 0.12, tz + 0.01, 0, 0, 0, 1))
        clear_rgb = inside_rgb
        for _ in range(half_frames):
            plant.advance(steps_per_frame)
            clear_rgb, _ = renderer.render(
                center, camera_from_world, body_poses=_filament_poses(plant)
            )
            stamps.append(monotonic())
        final = _poses(plant)
    finally:
        renderer.close()

    tags = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    detections = {}
    for name, rgb in (("before", first_rgb), ("inside", inside_rgb), ("after", clear_rgb)):
        Photo.fromarray(rgb).save(folder / f"{name}.png")
        _, ids, _ = tags.detectMarkers(rgb[:, :, ::-1])
        detections[name] = [] if ids is None else sorted(ids.ravel().tolist())
    duration = max(1e-6, stamps[-1] - stamps[0])
    return {
        "scene_revision": scene_revision(usd.with_hashes()),
        "first_frame_s": first_s,
        "duration_s": duration,
        "frames": len(stamps),
        "dimensions_wh": [pinhole.width, pinhole.height],
        "fps": (len(stamps) - 1) / duration if len(stamps) > 1 else 0.0,
        "tags": detections,
        "before": initial,
        "inside": landed,
        "after": final,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=5.0)
    args = parser.parse_args()
    result = run(args.scene, args.output, args.seconds)
    (args.output / "simulation.json").write_text(json.dumps(result, indent=2) + "\n")
    print(f"{result['frames']} RGB frames. See {args.output} for the first and last.")


if __name__ == "__main__":
    main()
