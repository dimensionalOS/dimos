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

"""Drive a Sim2 rover on streamed city collision using an isolated in-memory LCM bus."""

import argparse
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.transport import LCMTransport
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.module import SimModule
from dimos.sim2.projection import JointTargets, interfaces
from dimos.sim2.state import ANGULAR_VELOCITY, ORIENTATION, body_rows
from dimos.sim2.streaming.backend import StreamConfig
from dimos.sim2.streaming.geometry import Vertices
from examples.valdrada import rover
from examples.valdrada.replay import RecordingPlant
from examples.valdrada.valdrada_tiles import City, harlem_route


class Driver:
    """Follow a surveyed route with wheel encoders and integrated yaw rate."""

    def __init__(self, path: Vertices, speed: float, slow_zone: tuple[float, float] | None) -> None:
        self.slow_zone = slow_zone
        self.speed = speed
        self.path = path
        self.arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        self.xy = np.zeros(2)
        self.yaw = math.atan2(path[1, 1], path[1, 0])
        self.finished: float | None = None
        self.last = 0.0
        self.encoders = 0.0
        self.previous_yaw_rate = 0.0
        self.progress = 0.0

    def observe(self, t: float, encoders: float, gyro: float) -> None:
        """Integrate the gyro at the sensor rate, including between commands."""
        dt = t - self.last
        self.last = t
        angle = dt * (gyro + self.previous_yaw_rate) * 0.5
        self.previous_yaw_rate = gyro
        direction = self.yaw + angle * 0.5
        self.xy += (
            rover.RADIUS
            * (encoders - self.encoders)
            * np.array([math.cos(direction), math.sin(direction)])
        )
        self.encoders = encoders
        self.yaw += angle

    def control(self, t: float) -> tuple[float, ...]:
        if t < 0.6 or self.finished is not None:
            return (0.0,) * 4
        # The route is a local reference polyline. Project odometry to it.
        segments = np.diff(self.path, axis=0)
        frac = np.clip(
            ((self.xy - self.path[:-1]) * segments).sum(1) / np.diff(self.arc) ** 2, 0, 1
        )
        nearest = self.path[:-1] + frac[:, None] * segments
        i = int(np.argmin(np.sum((nearest - self.xy) ** 2, axis=1)))
        self.progress = float(self.arc[i] + frac[i] * (self.arc[i + 1] - self.arc[i]))
        remaining = self.arc[-1] - self.progress
        if remaining < 0.15:
            self.finished = t
            return (0.0,) * 4
        # Ease into a surveyed zone of tightly spaced vendor stalls.
        limit = self.speed
        if self.slow_zone is not None:
            begin, end = self.slow_zone
            limit = 0.65 + max(0.0, begin - self.progress, self.progress - end) * 0.35
        speed = min(
            self.speed,
            1.3 * (t - 0.6),
            max(0.15, 0.82 * remaining),
            limit,
        )
        lookahead = 1.5 if speed < 1.0 else 2.3
        target = np.array(
            [np.interp(self.progress + lookahead, self.arc, axis) for axis in self.path.T]
        )
        vector = target - self.xy
        delta = math.atan2(vector[1], vector[0]) - self.yaw
        rate = 2 * speed * math.sin(delta) / max(1.3, float(np.linalg.norm(vector)))
        steer = float(np.clip(15.0 * rate, -4.0, 4.0))
        return tuple(speed / rover.RADIUS + steer * sign for sign in (-1, 1, -1, 1))


def run(
    world: Path,
    points: Vertices,
    out: Path,
    speed: float,
    realtime: bool,
    slow_zone: tuple[float, float] | None = None,
    live: bool = False,
) -> None:
    if (
        points.ndim != 2
        or len(points) < 2
        or points.shape[1] != 3
        or not np.isfinite(points).all()
        or not 0 < speed <= 3
        or np.any(np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1) < 0.01)
    ):
        raise ValueError("Provide a finite ENU route and a speed in (0, 3] m/s")
    out.mkdir(parents=True, exist_ok=False)
    path = points[:, :2] - points[0, :2]
    pilot = Driver(path, speed, slow_zone)
    plant = RecordingPlant(
        City(world),
        StreamConfig(origin=tuple(points[0]), half_extent=9, stride=5),
        route=tuple((x, y) for x, y in path),
    )
    sim = SimModule(
        scene=rover.scene((0.0, 0.0, rover.RADIUS + 0.005), pilot.yaw),
        backend=lambda: plant,
        dt_ns=2_000_000,
        observation_hz=250.0,
        pace_to_wall_time=realtime,
    )
    commands = LCMTransport[ActionCommand]("actions", ActionCommand, url="memq://")
    samples = LCMTransport[WorldState]("observations", WorldState, url="memq://")
    sim.actions.transport = commands
    sim.observations.transport = samples
    finished = threading.Event()
    errors: list[Exception] = []
    rng = np.random.default_rng(42)

    next_action_ns = 0

    def sample(state: WorldState) -> None:
        nonlocal next_action_ns
        try:
            h = state.header
            t = h.time_ns * 1e-9
            joints = state.joint_truth
            # Sensor projection only. Neither XYZ, surface labels nor forces
            # enter control. A known initial heading seeds the gyro integral.
            base = body_rows(state)[state.body_ids.index("world/chassis")]
            gyro = Rotation.from_quat(base[ORIENTATION]).inv().apply(base[ANGULAR_VELOCITY])
            encoder = float(np.mean(joints.position))
            pilot.observe(t, encoder, float(gyro[2] + rng.normal(0, 0.0001)))
            if h.time_ns < next_action_ns:
                return
            next_action_ns = h.time_ns + 20_000_000
            names = tuple("world/" + wheel for wheel in rover.WHEELS)
            velocity = pilot.control(t)
            zero = (0.0,) * 4
            rows = interfaces(
                JointTargets(
                    "world",
                    rover.WHEELS,
                    position=zero,
                    velocity=velocity,
                    kp=zero,
                    kd=(rover.KD,) * 4,
                    effort=zero,
                ),
                list(names),
            )
            commands.publish(
                ActionCommand(
                    header=SampleHeader(
                        clock_id=h.clock_id,
                        epoch=h.epoch,
                        time_ns=h.time_ns,
                        source_id="courier",
                        sequence=h.sequence,
                    ),
                    based_on_time_ns=h.time_ns,
                    apply_at_ns=h.time_ns + 6_000_000,
                    valid_until_ns=h.time_ns + 300_000_000,
                    joint_commands_length=len(rows),
                    joint_commands=rows,
                )
            )
            if pilot.finished is not None and t > pilot.finished + 1.5:
                finished.set()
            if t > pilot.arc[-1] / speed * 1.65 + 14:
                raise TimeoutError("Route took too long")
        except Exception as exc:
            errors.append(exc)
            finished.set()

    unsubscribe = samples.subscribe(sample)
    start = time.monotonic()
    try:
        sim.start()
        published = 0
        while not finished.wait(0.02):
            if live and plant.tick and len(plant.timeline) > published:
                # The caller thread serializes completed samples. Physics never
                # waits for a viewer, file write or network request.
                published = plant.publish_latest(out)
            if sim.status()["status"] == "fault":
                raise RuntimeError(sim.status())
            if time.monotonic() - start > pilot.arc[-1] / speed * 2 + 60:
                raise TimeoutError("SimModule stopped advancing")
        if errors:
            raise errors[0]
    finally:
        elapsed = time.monotonic() - start
        sim.stop()
        unsubscribe()
        commands.stop()
        samples.stop()
        status = sim.status()
        status.update(elapsed_wall_s=elapsed, paced=realtime, speed_m_s=speed, slow_zone=slow_zone)
        if plant.tick:
            if live:
                plant.publish_latest(out)
            status.update(target_error_m=float(np.linalg.norm(plant.data.qpos[:2] - path[-1])))
        plant.save(out, status)
    print(status)
    print(
        "distance",
        plant.distance,
        "target error",
        np.linalg.norm(plant.data.qpos[:2] - path[-1]),
        "swaps",
        plant.swaps,
        "waits",
        plant.waits,
        "rejections",
        plant.rejected,
    )
    if (
        status["status"] == "fault"
        or not status["accepted_commands"]
        or np.linalg.norm(plant.data.qpos[:2] - path[-1]) > 1.0
    ):
        raise RuntimeError("Did not reach the destination")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("world", type=Path)
    cli.add_argument("route", help="harlem, times-square or path to JSON ENU waypoints")
    cli.add_argument("out", type=Path)
    cli.add_argument("--speed", type=float, default=1.5)
    cli.add_argument("--fast", action="store_true")
    cli.add_argument("--live", action="store_true", help="Publish local snapshots for watch.mjs")
    args = cli.parse_args()
    zone = None
    if args.route == "harlem":
        points = harlem_route(City(args.world))
        zone = (72.0, 114.0)
    elif args.route == "times-square":
        points = City(args.world).route(
            (-1253.95803192, -2939.84344761), (-1211.81952718, -2802.05026879), 144
        )
    else:
        points = np.asarray(json.loads(Path(args.route).read_text()), dtype=float)
    run(args.world, points, args.out, args.speed, not args.fast, slow_zone=zone, live=args.live)
