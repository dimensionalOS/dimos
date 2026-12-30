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

"""Time an Airy twin's sweep by stage (rays cast, returns, cloud packing, publishing), Rust ray scene against MuJoCo's rays, on a recording's world."""

from __future__ import annotations

import argparse
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.transport_factory import make_transport
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20.sim2.modules.controller import M20ControllerSimConfig
from dimos.robot.deeprobotics.m20.sim2.modules.robot import M20_MOUNTS
from dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop import AicLoop
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.airy import M20AirySimConfig
from dimos.robot.deeprobotics.m20.sim2.video.record import load_recording
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.state import ORIENTATION, POSITION, body_names, body_rows
from dimos.simulation.sensors.airy import pattern as airy
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# One Airy sweep (ns).
SWEEP_NS = round(NS_PER_SECOND / airy.FRAME_RATE)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    airy_frame = M20AirySimConfig.model_validate({}).sensor.frame_id
    parser.add_argument(
        "--frame",
        default=f"{AicLoop.mounts.robot_open.name}/{M20_MOUNTS.front_lidar.name}/{airy_frame}",
        help="the lidar's frame in the recording",
    )
    parser.add_argument("--keep-every", type=int, nargs="+", default=[1, 2, 4])
    parser.add_argument(
        "--batches",
        type=int,
        default=round(M20ControllerSimConfig.model_fields["rate_hz"].default / airy.FRAME_RATE),
        help="pose batches a sweep (the controller's step rate / the sweep rate, as the twin casts)",
    )
    parser.add_argument("--sweeps", type=int, default=10)
    args = parser.parse_args()
    recording = load_recording(Path(args.recording))
    scene = UsdModel.from_layer(recording["usd"])
    state = WorldState.lcm_decode(recording["states"][len(recording["states"]) // 2])
    row = body_rows(state)[body_names(state).index(args.frame)]
    origin, rotation = row[POSITION], Rotation.from_quat(row[ORIENTATION]).as_matrix()
    publisher = make_transport("_lidar_bench", PointCloud2)
    rng = np.random.default_rng(0)
    for name, caster in (("rust", RaySceneRaycaster()), ("mujoco", MujocoRaycaster())):
        started = time.perf_counter()
        caster.load(scene)
        logger.info("loaded", caster=name, seconds=round(time.perf_counter() - started, 2))
        caster.set_poses(state)
        for keep in args.keep_every:
            scan = AiryScan(keep)
            totals = dict(cast=0.0, cast_cpu=0.0, returns=0.0, pack=0.0, publish=0.0)
            rays = 0
            for sweep in range(args.sweeps):
                directions, offsets, lines = scan.rays(sweep * SWEEP_NS, SWEEP_NS)
                world = directions @ rotation.T
                rays += len(world)
                wall, cpu = time.perf_counter(), time.process_time()
                parts = []
                for batch in np.array_split(np.arange(len(world)), args.batches):
                    parts.append(
                        caster.cast(np.broadcast_to(origin, (len(batch), 3)).copy(), world[batch])
                    )
                totals["cast"] += time.perf_counter() - wall
                totals["cast_cpu"] += time.process_time() - cpu
                distance = np.concatenate([p[0] for p in parts])
                normals = np.concatenate([p[1] for p in parts])
                wall = time.perf_counter()
                measured = AiryReturns().measure(
                    distance, np.einsum("ij,ij->i", world, normals), rng
                )
                keep_mask = measured > 0
                totals["returns"] += time.perf_counter() - wall
                wall = time.perf_counter()
                cloud = PointCloud2.from_numpy(
                    (directions[keep_mask] * measured[keep_mask, None]).astype(np.float32),
                    frame_id=args.frame,
                    timestamp=0.0,
                    offset_times=offsets[keep_mask].astype(np.uint32),
                    lines=lines[keep_mask],
                    tags=np.zeros(int(keep_mask.sum()), dtype=np.uint8),
                )
                cloud.lcm_encode()
                totals["pack"] += time.perf_counter() - wall
                wall = time.perf_counter()
                publisher.publish(cloud)
                totals["publish"] += time.perf_counter() - wall
            per = {k: round(v / args.sweeps * 1e3, 1) for k, v in totals.items()}
            logger.info(
                "sweep",
                caster=name,
                keep_every=keep,
                rays_per_sweep=rays // args.sweeps,
                ms_per_sweep=per,
                rays_per_s=float(f"{rays / totals['cast']:.3g}"),
                cores=round(totals["cast_cpu"] / totals["cast"], 2),
            )
        caster.close()
    publisher.stop()


if __name__ == "__main__":
    main()
