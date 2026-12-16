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

"""Run the packaged workbench in Sim2. Place the flask above the tray and watch it settle."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from queue import Queue
from time import monotonic, time
from typing import Any

import cv2
import numpy as np
from PIL import Image as Photo
from preview import preview

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.sensor_msgs.Image import Image
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.poses import pose_array, poses_by_id
from dimos.sim2.module import SimModule
from dimos.sim2.scene import scene_usd
from dimos.sim2.sensors.camera.module import SimCameraModule


def run(scene: Path, folder: Path, seconds: float) -> dict[str, Any]:
    folder.mkdir(parents=True)
    samples: Queue[Image] = Queue()
    started = monotonic()
    ages = []
    stamps = []

    def receive(image: Image) -> None:
        ages.append((time() - image.ts) * 1000)
        stamps.append(image.ts)
        samples.put(image)

    def observe(seconds: float) -> Image:
        until = monotonic() + seconds
        image = samples.get(timeout=10)
        while monotonic() < until:
            image = samples.get(timeout=10)
        return image

    with ExitStack() as cleanup:
        deployment = ModuleCoordinator.build(preview(scene.resolve()))
        cleanup.callback(deployment.stop)
        sim = deployment.get_instance(SimModule)
        camera = deployment.get_instance(SimCameraModule)
        transport = deployment.transports[("color_image", Image)]
        cleanup.callback(transport.stop)
        cleanup.callback(transport.subscribe(receive))
        first = samples.get(timeout=30)
        first_s = monotonic() - started
        initial = poses_by_id(sim.inspect())
        tray = initial["world/Tray"].position
        # A controlled release, then a different arrangement to expose both
        # footprints. These placements do not represent a robot grasp.
        sim.place("world/Bottle", (tray.x, tray.y, tray.z + 0.21, 0, 0, 0, 1))
        inside = observe(seconds / 2)
        landed = poses_by_id(sim.inspect())
        sim.place("world/Bottle", (-0.57, 0.25, tray.z + 0.01, 0, 0, 0, 1))
        sim.place("world/Tray", (0.23, 0.12, tray.z + 0.01, 0, 0, 0, 1))
        clear = observe(seconds / 2)
        final = poses_by_id(sim.inspect())
        camera_stats = camera.statistics()
        physics_stats = sim.status()
    tags = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    detections = {}
    for name, image in (("before", first), ("inside", inside), ("after", clear)):
        Photo.fromarray(image.to_rgb().data).save(folder / f"{name}.png")
        _, ids, _ = tags.detectMarkers(image.to_opencv())
        detections[name] = [] if ids is None else sorted(ids.ravel().tolist())
    return {
        "scene_revision": scene_revision(scene_usd(scene.resolve()).with_hashes()),
        "first_frame_s": first_s,
        "duration_s": stamps[-1] - stamps[0],
        "frames": len(stamps),
        "dimensions_wh": [first.data.shape[1], first.data.shape[0]],
        "fps": (len(stamps) - 1) / (stamps[-1] - stamps[0]),
        "age_ms_p50_p95_max": np.percentile(ages, [50, 95, 100]).tolist(),
        "max_gap_ms": float(1000 * np.diff(stamps).max()),
        "camera": camera_stats,
        "physics": physics_stats,
        "tags": detections,
        "before": {k: pose_array(v).tolist() for k, v in initial.items()},
        "inside": {k: pose_array(v).tolist() for k, v in landed.items()},
        "after": {k: pose_array(v).tolist() for k, v in final.items()},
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
