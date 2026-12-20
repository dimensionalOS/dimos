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

"""A scene's traffic in a simulated world: the people and cars its traffic map asks for (dimos.packages.sim2.traffic), moved by the engine-agnostic runtime and followed by bodies on velocity servos, so robots' lidars and cameras see them; the runtime keeps them clear of each other, the street furniture and every robot."""

import asyncio
from collections.abc import AsyncIterator
from functools import cached_property
import hashlib
import math
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.packages.sim2.modules.traffic.agents_usd import (
    AgentBody,
    agents_usd,
    dress,
    gains,
    servo_names,
    walk_joint,
)
from dimos.packages.sim2.protocols.sim import (
    ROBOT,
    SET_JOINT_STATE,
    CborKeyValueCommand,
    JointCommand,
    SimSensor,
    SimSensorConfig,
    SimulatedRobot,
    world_action,
)
from dimos.packages.sim2.protocols.world_msgs.WorldAction import WorldAction
from dimos.packages.sim2.traffic.agents import Traffic
from dimos.packages.sim2.traffic.map import TrafficMap, Walk
from dimos.robot.assets.model import UsdModel

# Where generated agent USDs are kept, one per (scene, counts, seed).
_CACHE = Path.home() / ".cache" / "dimos" / "sim2_traffic"


class TrafficSimConfig(SimSensorConfig):
    # The scene (or its traffic layer) whose traffic map it runs: lanes, walkways, parking spots, flow.
    scene: str = ""
    # How many people and cars; None: as many as the map's flow asks for.
    people: int | None = None
    cars: int | None = None
    # Only agents placed within `near` m of `center` (x, y in the scene's frame); None: everywhere.
    center: tuple[float, float] | None = None
    near: float | None = None
    seed: int = 0
    # The mount's position in the scene's frame (the scene's `traffic` spawn point is its origin).
    mount_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # How often the runtime steps and the servos are commanded.
    rate_hz: float = 20.0
    # The agents' bodies: generated from the above when not given.
    usd: UsdModel | None = Field(default=None)  # type: ignore[assignment]

    @model_validator(mode="before")
    @classmethod
    def _agents_usd(cls, values: Any) -> Any:
        if not isinstance(values, dict) or values.get("usd") is not None:
            return values
        if not values.get("scene"):
            raise ValueError("TrafficSim needs a scene (or traffic layer) with a traffic map")
        traffic = _traffic(values)
        mount = np.array(values.get("mount_xyz", (0.0, 0.0, 0.0)), dtype=float)
        bodies = [
            AgentBody(a.name, a.kind, tuple(float(v) for v in np.array([*a.xy, a.z]) - mount))
            for a in traffic.agents
        ]  # type: ignore[arg-type]
        looks, walks = _looks(traffic)
        text = agents_usd(bodies, int(values.get("seed", 0)), looks, walks)
        path = _CACHE / f"agents_{hashlib.sha256(text.encode()).hexdigest()[:16]}.usda"
        path.parent.mkdir(parents=True, exist_ok=True)
        if not path.exists():
            path.write_text(text)
        return {**values, "usd": UsdModel.from_file(path)}

    def traffic(self) -> Traffic:
        """The runtime this config asks for: the same agents every time it is made."""
        return _traffic(
            self.model_dump(include={"scene", "seed", "people", "cars", "center", "near"})
        )


def _looks(traffic: Traffic) -> tuple[dict[str, list[str]], dict[str, Walk]]:
    """The scene's look paths per agent kind (traffic map look classes: vehicle -> car, pedestrian -> pedestrian) and the walk cycle of each look that has one."""
    kinds = {"vehicle": "car", "pedestrian": "pedestrian"}
    looks: dict[str, list[str]] = {}
    for look in traffic.map.looks:
        looks.setdefault(kinds.get(look.kind, look.kind), []).append(look.path)
    return looks, {look.path: look.walk for look in traffic.map.looks if look.walk is not None}


def _traffic(values: dict[str, Any]) -> Traffic:
    center = values.get("center")
    return Traffic(
        TrafficMap.from_usd(values["scene"]),
        int(values.get("seed", 0)),
        values.get("people"),
        values.get("cars"),
        tuple(center) if center is not None else None,
        values.get("near"),
    )


class TrafficSim(SimSensor):
    """The traffic of ``scene`` on the mount (its origin the scene's): each tick it reads its bodies and the robots from the world, steps the runtime with the robots as bodies to keep clear of, and drives each body's x, y and yaw velocity servos toward where the runtime has it (z held to the ground under it); the bodies touch nothing."""

    config: TrafficSimConfig
    world_actions: Out[WorldAction]

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        assert self.config.usd is not None
        return SimulatedRobot(self.namespace, self.config.usd, free=False)

    @rpc
    def agent_states(self) -> list[list[float]]:
        """Every agent's x, y, z, heading, vx, vy in the scene's frame, as the runtime has it."""
        return self._traffic.states().tolist()

    async def main(self) -> AsyncIterator[None]:
        self._world = self.mirror_world()
        moving = asyncio.create_task(self._run())
        yield
        moving.cancel()

    @cached_property
    def _traffic(self) -> Traffic:
        return self.config.traffic()

    def _robots(self) -> np.ndarray:
        """Every other robot in the world as (x, y, vx, vy, radius)."""
        rows = []
        with self._world.lock:
            for entity in self._world.entities.values():
                if (
                    ROBOT not in entity.cbor
                    or entity.pose is None
                    or entity.path.startswith(self.namespace)
                ):
                    continue
                velocity = entity.velocity if entity.velocity is not None else np.zeros(6)
                rows.append([entity.pose[0], entity.pose[1], velocity[0], velocity[1], 0.6])
        return np.array(rows).reshape(-1, 5)

    async def _run(self) -> None:
        robot, traffic, config = self.namespace, self._traffic, self.config
        period = 1.0 / config.rate_hz
        mount = np.array(config.mount_xyz)
        starts = {a.name: np.array([*a.xy, a.z]) - mount for a in traffic.agents}
        last_heading = {a.name: a.heading for a in traffic.agents}
        # walkers whose look has a walk cycle: their limbs swing through it at a phase their speed advances
        looks, walks = _looks(traffic)
        walking = {
            a.name: walks[look]
            for a, (look, _) in zip(
                traffic.agents, dress(traffic.agents, config.seed, looks), strict=True
            )  # type: ignore[arg-type]
            if a.kind == "pedestrian" and look in walks
        }
        phase = {name: 0.0 for name in walking}
        last = None
        async for _ in self._world.ticks(config.rate_hz):
            with self._world.lock:
                names, rows = self._world.joints(robot)
                now = self._world.time
            # all the world time since the last tick, in steps of at most a period (clamped, bodies snapped back each tick)
            dt = period if last is None else max(now - last, 1e-3)
            last = now
            robots, steps = self._robots(), max(1, math.ceil(dt / period - 1e-9))
            jumped = set()
            for _ in range(steps):
                traffic.step(dt / steps, robots)
                jumped |= {a.name for a in traffic.agents if a.jumped}
            q = {name: float(row[0]) for name, row in zip(names, rows, strict=True)}
            commands: list[JointCommand | CborKeyValueCommand] = []
            for agent in traffic.agents:
                x, y, z, yaw = servo_names(agent.name)
                start = starts[agent.name]
                want = agent.xy - mount[:2]
                spin = agent.heading - last_heading[agent.name]
                yaw_rate = math.atan2(math.sin(spin), math.cos(spin)) / dt
                last_heading[agent.name] = agent.heading
                # the body is put where its agent is (a jump lands at once) and carried at its velocity till the next tick
                vx, vy = (float(v) for v in agent.velocity)
                if agent.name in jumped:
                    yaw_rate = 0.0  # it lands facing its new way, without spinning there
                # carried at its velocity turned half a tick on, so its way and its facing stay within half a tick's turn
                half = yaw_rate * dt / 2
                vx, vy = (
                    vx * math.cos(half) - vy * math.sin(half),
                    vx * math.sin(half) + vy * math.cos(half),
                )
                heading = q.get(yaw, 0.0) + math.atan2(
                    math.sin(agent.heading - q.get(yaw, 0.0)),
                    math.cos(agent.heading - q.get(yaw, 0.0)),
                )
                # its place is moved on for the command's latency, not its facing (that slid turning cars sideways)
                for joint, state in (
                    (x, [want[0] - start[0], vx, now]),
                    (y, [want[1] - start[1], vy, now]),
                    (yaw, [heading, yaw_rate]),
                ):
                    commands.append(
                        CborKeyValueCommand(
                            f"{robot}/{joint}", SET_JOINT_STATE, [float(v) for v in state]
                        )
                    )
                damping, stiffness, yaw_damping = gains(agent.kind)
                commands.append(
                    JointCommand(
                        robot, (x, y), velocity=(vx, vy), kp=(0.0, 0.0), kd=(damping, damping)
                    )
                )
                commands.append(
                    JointCommand(robot, (yaw,), velocity=(yaw_rate,), kp=(0.0,), kd=(yaw_damping,))
                )
                commands.append(
                    JointCommand(
                        robot,
                        (z,),
                        position=(float(agent.z - mount[2] - start[2]),),
                        velocity=(0.0,),
                        kp=(stiffness,),
                        kd=(damping,),
                    )
                )
                if agent.name in walking:
                    commands += _walk_commands(
                        robot,
                        agent.name,
                        walking[agent.name],
                        phase,
                        float(np.hypot(vx, vy)),
                        dt,
                        now,
                    )
            self.world_actions.publish(world_action(self._world, *commands))
            self.tfbuffer.publish(*self.moving_transforms(q, now))


def _walk_commands(
    robot: str, name: str, walk: Walk, phase: dict[str, float], speed: float, dt: float, now: float
) -> list[CborKeyValueCommand]:
    """A walker's limb hinges set where its walk cycle has them now, carried at the cycle's rate until the next tick.
    Slower than the cycle's own pace, its stride and its cadence both shrink with the square root of the speed (so the
    feet keep pace with the ground and a walker stopping comes to stand); faster, it takes the cycle's strides quicker."""
    swing = min(1.0, math.sqrt(speed * walk.seconds / walk.stride))
    rate = speed / (walk.stride * swing) if swing > 0 else 0.0
    here, ahead = walk.at(phase[name]), walk.at(phase[name] + rate * dt)
    phase[name] = (phase[name] + rate * dt) % 1.0
    return [
        CborKeyValueCommand(
            f"{robot}/{walk_joint(name, part)}",
            SET_JOINT_STATE,
            [float(swing * a), float(swing * (b - a) / dt), float(now)],
        )
        for part, a, b in zip(walk.parts, here, ahead, strict=True)
    ]
