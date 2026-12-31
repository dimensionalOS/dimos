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

"""Writes tests/parity.rs's fixtures: pushers.usda's scene cache, its static WorldState, and the Python LidarSweep's cloud for it (run with the repo venv: python tests/fixtures/make_parity.py)."""

from functools import partial
import json
from pathlib import Path

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
import dimos.sim2.description
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.airy import AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.sensors.lidar.raycasters.scene_export import export_scene_cache
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.sim2.state import named_world_state, unix_time

HERE = Path(__file__).parent
# The parity case, mirrored in tests/parity.rs: these values are the case, not tuning.
CASE = json.loads((HERE / "parity_case.json").read_text())


def state_at(template: WorldState, sequence: int) -> WorldState:
    sample = WorldState.lcm_decode(template.lcm_encode())
    sample.sequence = sequence
    sample.timestamp = unix_time(CASE["wall_start_ns"] + sequence * CASE["step_ns"])
    return sample


def main() -> None:
    world = UsdModel.from_file(
        Path(dimos.sim2.description.__file__).parent / "fixtures" / "pushers.usda"
    )
    backend = MujocoBackend()
    backend.load(world, CASE["step_ns"])
    try:
        template = named_world_state(
            WorldState(model_revision=scene_revision(world)),
            list(backend.body_ids),
            backend.read_bodies(),
        )
    finally:
        backend.close()
    frame = CASE["frame_id"]
    export_scene_cache(world, (frame,), output=HERE / "parity_scene.json")
    (HERE / "parity_state.lcm").write_bytes(template.lcm_encode())

    sensor = LidarConfig(
        frame,
        pattern=partial(AiryScan, CASE["keep_every"]),
        scan_hz=CASE["scan_hz"],
        motion_hz=CASE["motion_hz"],
        min_range=CASE["min_range"],
        max_range=CASE["max_range"],
        publish_truth=False,
    )
    caster = RaySceneRaycaster()
    caster.load(world, (frame,))
    sweep = LidarSweep(sensor, lambda key: None)
    sweep.open(caster, CASE["step_ns"])
    for sequence in range(CASE["sequences"]):
        start = sweep.due(state_at(template, sequence))
        if start is not None and (clouds := sweep.cast(start)) is not None:
            (HERE / "parity_python_cloud.lcm").write_bytes(clouds[0].lcm_encode())
            print("sweep start", start, "points", len(clouds[0]))
            return
    raise SystemExit("no sweep cast")


if __name__ == "__main__":
    main()
