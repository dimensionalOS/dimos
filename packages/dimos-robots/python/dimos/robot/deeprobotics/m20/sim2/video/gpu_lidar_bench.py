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
"""An Airy twin's sweep on a recording's world, Embree against the GPU: parity (the same rays' hits and normals at several of the recording's poses) and the whole stage's cost per sweep (cast, returns, PointCloud2 packing, publishing), with the process's CPU time over the wall time as the cores used."""

from __future__ import annotations

import argparse
from functools import partial
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

import numpy as np
from pydantic import BaseModel
from scipy.spatial.transform import Rotation

from dimos.core.global_config import global_config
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
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarConfig,
    GpuRaySceneRaycaster,
    PackedPointCloud2,
    _returns,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.state import ORIENTATION, POSITION, body_names, body_rows
from dimos.simulation.sensors.airy import pattern as airy
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

SWEEP_NS = round(NS_PER_SECOND / airy.FRAME_RATE)


class GpuLidarBenchConfig(BaseModel):
    """The bench's defaults, each a command-line option."""

    # The lidar the sweeps are cast from (its tf frame in the recording).
    frame: str = (
        f"{AicLoop.mounts.robot_open.name}/{M20_MOUNTS.front_lidar.name}/"
        f"{M20AirySimConfig.model_validate({}).sensor.frame_id}"
    )
    # The robot's bodies (this tf prefix) cast no return, as the module leaves its own body out.
    robot: str = f"{AicLoop.mounts.robot_open.name}/"
    # The AiryScan thinnings timed: every step, then every other.
    keep_every: list[int] = [1, 2]
    # Pose batches a sweep: the controller's step rate over the sweep rate, as the twin casts.
    batches: int = round(M20ControllerSimConfig.model_fields["rate_hz"].default / airy.FRAME_RATE)
    # Sweeps timed per case: enough that one slow sweep moves the mean little.
    sweeps: int = 20
    # Recording states the parity casts from, spread over the recording.
    parity_states: int = 5
    # How far apart Embree's and the GPU's distances may be and still agree (float32 triangles on both).
    tolerance_m: float = 1e-3
    # How far apart a normal's components may be and still agree.
    normal_tolerance: float = 1e-3


def sensor_pose(state: WorldState, frame: str) -> tuple[np.ndarray, np.ndarray]:
    row = body_rows(state)[body_names(state).index(frame)]
    return row[POSITION], Rotation.from_quat(row[ORIENTATION]).as_matrix()


def parity(
    embree: RaySceneRaycaster,
    gpu: GpuRaySceneRaycaster,
    states: list[WorldState],
    frame: str,
    tolerance_m: float,
    normal_tolerance: float,
) -> dict[str, Any]:
    """Every ray of a whole Airy turn cast by both from each state's sensor pose."""
    turn = AiryScan(1).turn()
    rays = agree = both = 0
    worst = normal_worst = 0.0
    normals_off = 0
    for state in states:
        origin, rotation = sensor_pose(state, frame)
        world = turn @ rotation.T
        origins = np.broadcast_to(origin, world.shape).copy()
        embree.set_poses(state)
        gpu.set_poses(state)
        e_dist, e_normal = embree.cast(origins, world)
        g_dist, g_normal = gpu.cast(origins, world)
        e_hit, g_hit = e_dist >= 0, g_dist >= 0
        hit = e_hit & g_hit
        close = hit & (np.abs(e_dist - g_dist) <= tolerance_m)
        rays += len(world)
        agree += int(np.sum((~e_hit & ~g_hit) | close))
        both += int(hit.sum())
        worst = max(worst, float(np.abs(e_dist[close] - g_dist[close]).max(initial=0)))
        normal_error = np.abs(e_normal[close] - g_normal[close]).max(axis=1, initial=0)
        normal_worst = max(normal_worst, float(normal_error.max(initial=0)))
        normals_off += int(np.sum(normal_error > normal_tolerance))
    return {
        "rays": rays,
        "agree_fraction": agree / rays,
        "hit_fraction": both / rays,
        "max_range_error_m_of_agreeing": worst,
        "max_normal_error_of_agreeing": normal_worst,
        # Coincident triangles (one surface modelled twice) give one distance and either's normal.
        "normals_off_fraction": normals_off / rays,
    }


class Stages:
    """Wall and process CPU time per stage, summed over sweeps."""

    def __init__(self) -> None:
        self.wall: dict[str, float] = {}
        self.cpu: dict[str, float] = {}
        self._stage = ""

    def __call__(self, stage: str) -> Stages:
        self._stage = stage
        return self

    def __enter__(self) -> None:
        self._wall, self._cpu = time.perf_counter(), time.process_time()

    def __exit__(self, *_: object) -> None:
        stage = self._stage
        self.wall[stage] = self.wall.get(stage, 0.0) + time.perf_counter() - self._wall
        self.cpu[stage] = self.cpu.get(stage, 0.0) + time.process_time() - self._cpu


class Encoded:
    """Bytes already encoded: what a transport sends when it encodes the message it is given."""

    def __init__(self, data: bytes) -> None:
        self.data = data

    def lcm_encode(self) -> bytes:
        return self.data


def embree_stage(
    caster: RaySceneRaycaster,
    scan: AiryScan,
    origin: np.ndarray,
    rotation: np.ndarray,
    frame: str,
    sweep: int,
    batches: int,
    publisher: Any,
    rng: np.random.Generator,
    stages: Stages,
) -> tuple[int, int, int]:
    """One sweep as sim2's lidar module makes it: cast per pose batch, returns, PointCloud2, publish. Rays, points, bytes."""
    with stages("cast"):
        directions, offsets, lines = scan.rays(sweep * SWEEP_NS, SWEEP_NS)
        world = directions @ rotation.T
        parts = []
        for batch in np.array_split(np.arange(len(world)), batches):
            parts.append(caster.cast(np.broadcast_to(origin, (len(batch), 3)).copy(), world[batch]))
    with stages("returns"):
        distance = np.concatenate([p[0] for p in parts])
        normals = np.concatenate([p[1] for p in parts])
        measured = AiryReturns().measure(distance, np.einsum("ij,ij->i", world, normals), rng)
        keep = measured > 0
    with stages("pack"):
        cloud = PointCloud2.from_numpy(
            (directions[keep] * measured[keep, None]).astype(np.float32),
            frame_id=frame,
            timestamp=0.0,
            offset_times=offsets[keep].astype(np.uint32),
            lines=lines[keep],
            tags=np.zeros(int(keep.sum()), dtype=np.uint8),
        )
        data = cloud.lcm_encode()
    with stages("publish"):
        publisher.publish(Encoded(data))
    return len(world), int(keep.sum()), len(data)


def gpu_stage(
    lidar: Any,
    scan: AiryScan,
    poses: Any,
    origin: np.ndarray,
    rotation: np.ndarray,
    frame: str,
    sweep: int,
    batches: int,
    publisher: Any,
    step: int,
    stages: Stages,
) -> tuple[int, int, int]:
    """One sweep as GpuLidarSweep makes it: one GPU submission (cast, returns and packing), its bytes published."""
    with stages("cast"):
        steps, offsets = scan.steps(sweep * SWEEP_NS, SWEEP_NS)
        buckets = np.minimum(offsets * batches // SWEEP_NS, batches - 1).astype(np.uint32)
        packed = lidar.sweep(
            {
                "steps": steps.astype(np.uint64),
                "offsets_ns": offsets.astype(np.uint32),
                "buckets": buckets,
                "sensor_pos": np.tile(origin, (batches, 1)),
                "sensor_mat": np.tile(rotation.ravel(), (batches, 1)),
                "poses": [poses] * batches,
                "seed": (0, sweep),
                "range_std": 0.0,
                "min_range": 0.0,
                "max_range": math.inf,
            }
        )
    with stages("pack"):
        data = PackedPointCloud2(packed, step, frame, 0.0).lcm_encode()
    with stages("publish"):
        publisher.publish(Encoded(data))
    return len(steps) * scan.beams, len(packed) // step, len(data)


def timed(run: Any, sweeps: int) -> dict[str, Any]:
    rays = points = size = 0
    stages = Stages()
    wall, cpu = time.perf_counter(), time.process_time()
    for sweep in range(sweeps):
        sweep_rays, sweep_points, sweep_bytes = run(sweep=sweep, stages=stages)
        rays, points, size = rays + sweep_rays, points + sweep_points, size + sweep_bytes
    wall, cpu = time.perf_counter() - wall, time.process_time() - cpu
    return {
        "ms_per_sweep": round(wall / sweeps * 1e3, 2),
        "cpu_ms_per_sweep": round(cpu / sweeps * 1e3, 2),
        "cores": round(cpu / wall, 2),
        "cast_rays_per_s": round(rays / stages.wall["cast"]),
        "rays_per_sweep": rays // sweeps,
        "points_per_sweep": points // sweeps,
        "message_bytes": size // sweeps,
        "stage_ms": {k: round(v / sweeps * 1e3, 2) for k, v in stages.wall.items()},
        "stage_cpu_ms": {k: round(v / sweeps * 1e3, 2) for k, v in stages.cpu.items()},
    }


TOPIC = "_gpu_lidar_bench"


def listen() -> None:
    """A subscriber that decodes every cloud, so publishing pays for a real delivery; prints its count when stdin closes."""
    transport = make_transport(TOPIC, PointCloud2)
    received = [0]
    transport.subscribe(lambda cloud: received.__setitem__(0, received[0] + 1))
    print("listening", flush=True)
    sys.stdin.read()
    print("received", received[0], flush=True)
    transport.stop()


def main() -> None:
    if sys.argv[1:] == ["--listen"]:
        listen()
        return
    defaults = GpuLidarBenchConfig()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--subscriber", action="store_true", help="publish to a subscriber in another process"
    )
    parser.add_argument(
        "recording", help="a record.py recording (the scene's USD layer and its LCM WorldStates)"
    )
    for name, value in defaults:
        if isinstance(value, list):
            parser.add_argument(f"--{name.replace('_', '-')}", type=int, nargs="+", default=value)
        else:
            parser.add_argument(f"--{name.replace('_', '-')}", type=type(value), default=value)
    parser.add_argument("--json", help="write the results here too")
    args = parser.parse_args()
    recording = load_recording(Path(args.recording))
    scene = UsdModel.from_layer(recording["usd"])
    states = [WorldState.lcm_decode(s) for s in recording["states"]]
    picks = [states[i] for i in np.linspace(0, len(states) - 1, args.parity_states).astype(int)]
    config = GpuLidarConfig()
    results: dict[str, Any] = {
        "adapter": gpu_ray_scene_native().adapter(
            workgroup_size=config.workgroup_size, high_performance=config.high_performance
        )
    }
    results["transport"] = global_config.transport
    logger.info("bench", gpu=results["adapter"], transport=results["transport"])
    embree, gpu = RaySceneRaycaster(), GpuRaySceneRaycaster(config)
    robot = tuple(body for body in body_names(states[0]) if body.startswith(args.robot))
    for name, caster in (("embree", embree), ("gpu", gpu)):
        started = time.perf_counter()
        caster.load(scene, robot)
        results[f"{name}_load_s"] = round(time.perf_counter() - started, 2)
    results["parity"] = parity(
        embree, gpu, picks, args.frame, args.tolerance_m, args.normal_tolerance
    )
    logger.info("parity", **results["parity"])
    state = states[len(states) // 2]
    origin, rotation = sensor_pose(state, args.frame)
    embree.set_poses(state)
    poses = gpu.scene_poses(state)
    publisher = make_transport(TOPIC, PointCloud2)
    listener = None
    if args.subscriber:
        listener = subprocess.Popen(
            [sys.executable, "-m", __spec__.name, "--listen"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        assert listener.stdout is not None and listener.stdout.readline().strip() == "listening"
    step = gpu_ray_scene_native().POINT_STEP
    rng = np.random.default_rng(0)
    lidar = gpu.lidar(AiryScan(1).turn(), airy.BEAMS, _returns(AiryReturns().model))
    for keep in args.keep_every:
        scan = AiryScan(keep)
        for name, run in (
            (
                "embree",
                partial(
                    embree_stage,
                    embree,
                    scan,
                    origin,
                    rotation,
                    args.frame,
                    batches=args.batches,
                    publisher=publisher,
                    rng=rng,
                ),
            ),
            (
                "gpu",
                partial(
                    gpu_stage,
                    lidar,
                    scan,
                    poses,
                    origin,
                    rotation,
                    args.frame,
                    batches=args.batches,
                    publisher=publisher,
                    step=step,
                ),
            ),
        ):
            run(sweep=0, stages=Stages())
            results[f"{name}_keep{keep}"] = timed(run, args.sweeps)
            logger.info(f"{name} keep_every={keep}", **results[f"{name}_keep{keep}"])
    publisher.stop()
    if listener is not None:
        # Closing its stdin stops it; it answers once its transport has stopped.
        out, _ = listener.communicate()
        results["subscriber"] = out.strip()
        logger.info("subscriber", received=results["subscriber"])
    if args.json:
        with open(args.json, "w") as results_file:
            json.dump(results, results_file, indent=1)


if __name__ == "__main__":
    main()
