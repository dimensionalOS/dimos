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

"""Render a saved tracker trajectory; no inference, physics advance or robot IO."""

import argparse
import hashlib
import json
from pathlib import Path
from typing import TYPE_CHECKING

import mujoco
import numpy as np

from dimos.memory.store.sqlite import SqliteStore
from dimos.sim2.sensors.camera.renderers.mujoco import normalize_legacy_lights

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


def render(trajectory_path: Path, output: Path, *, stream: str | None = None) -> None:
    trajectory = json.loads(trajectory_path.read_text())
    folder = Path(trajectory["steps"][-1]["extra"]["request"]).parent
    manifest = json.loads((folder / "manifest.json").read_text())
    with (folder / "plant.mjb").open("rb") as source:
        if hashlib.file_digest(source, "sha256").hexdigest() != manifest["plant_sha256"]:
            raise ValueError("Recorded plant checksum mismatch")
    model = mujoco.MjModel.from_binary_path(str(folder / "plant.mjb"))
    data = mujoco.MjData(model)
    # Display-only normalization for the classic review renderer. Live cameras
    # use Filament; this does not change the recorded physics or sensor images.
    normalize_legacy_lights(model)
    model.vis.global_.offwidth, model.vis.global_.offheight = 640, 480
    model.vis.headlight.active = 1
    model.vis.headlight.diffuse[:] = 0.6
    if manifest.get("follow_pelvis"):
        # Keep the feet visible against the dark floor in the apartment.
        model.vis.headlight.ambient[:] = 0.55
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = 2.3, 20, -15
    output.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(output), cv2.VideoWriter.fourcc(*"mp4v"), 25, (640, 480))
    if not writer.isOpened():
        writer.release()
        raise RuntimeError(f"Cannot write {output}")
    count = 0
    try:
        with (
            SqliteStore(path=folder / "recording.db", read_only=True) as store,
            mujoco.Renderer(model, height=480, width=640) as renderer,
        ):
            for record in store.streams[stream or manifest.get("recording_stream", "tracking")]:
                row = record.data
                if row["frame"] % 2:
                    continue
                if count == 0:
                    camera.lookat[:] = row["pose"][:3]
                elif manifest.get("follow_pelvis"):
                    # Follow the horizontal route. Keep height fixed so a dip
                    # or fall remains visible in a long crossing.
                    camera.lookat[:2] += 0.1 * (np.asarray(row["pose"][:2]) - camera.lookat[:2])
                data.qpos[:], data.qvel[:], data.time = row["qpos"], row["qvel"], row["sim_time"]
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera=camera)
                # Pink markers are requested wrist positions in the recorded world frame.
                walking = row.get("reference_mode") == "walk"
                reference = None if walking else row.get("reference_keypoints")
                for position in reference[4:6] if reference is not None else ():
                    geom = renderer.scene.geoms[renderer.scene.ngeom]
                    mujoco.mjv_initGeom(
                        geom,
                        mujoco.mjtGeom.mjGEOM_SPHERE,
                        np.full(3, 0.02),
                        np.asarray(position),
                        np.eye(3).ravel(),
                        np.array([1, 0.1, 0.8, 0.8]),
                    )
                    renderer.scene.ngeom += 1
                pixels = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
                if "status" in row:
                    # Keep captions legible as the camera passes the light walls.
                    pixels[:56] = pixels[:56] // 3
                error = manifest.get("config", {}).get("root_error", {}).get("kind", "none")
                if error != "none":
                    cv2.putText(
                        pixels,
                        f"Root {error}: {row.get('root_error_phase', 'unknown')}",
                        (12, 68),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (100, 220, 255),
                        1,
                    )
                cv2.putText(
                    pixels,
                    f"{manifest['policy']} / {row.get('reference_mode', manifest.get('reference_mode', 'dense'))} "
                    f"t={row['sim_time']:.2f}s",
                    (12, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 255),
                    1,
                )
                cv2.putText(
                    pixels,
                    row.get(
                        "status",
                        "Saved-state replay with velocity commands"
                        if walking
                        else "Saved-state replay with wrist targets in pink"
                        if reference is not None
                        else "Saved-state replay",
                    ),
                    (12, 46),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 255),
                    1,
                )
                if "stage" in row:
                    cv2.putText(
                        pixels,
                        f"{row['stage']}: {row['failure'] or (row['arrival_result'] or {}).get('reason', 'preparing')}",
                        (12, 68),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.4,
                        (255, 255, 255),
                        1,
                    )
                writer.write(pixels)
                count += 1
    finally:
        writer.release()
    output.with_suffix(".json").write_text(
        json.dumps(
            {
                "trajectory": str(trajectory_path.resolve()),
                "frames": count,
                "fps": 25,
                "kind": "saved-state review, not live cameras or task success",
                "reference_mode": manifest.get("reference_mode", "dense"),
                "root_error": manifest.get("config", {}).get("root_error"),
                "recording_stream": stream or manifest.get("recording_stream", "tracking"),
                "renderer": "MuJoCo classic with display-only light normalization; some material textures differ from Filament",
            },
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--stream", help="Override the manifest's recorded state stream")
    arguments = parser.parse_args()
    render(arguments.trajectory, arguments.output, stream=arguments.stream)
