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
    gains,
    servo_names,
    xy_max_acceleration,
    yaw_gains,
)
from dimos.packages.sim2.protocols.sim import (
    ROBOT,
    JointCommand,
    SimSensor,
    SimSensorConfig,
    SimulatedRobot,
    world_action,
)
from dimos.packages.sim2.protocols.world_msgs.WorldAction import WorldAction
from dimos.packages.sim2.traffic.agents import Traffic
from dimos.packages.sim2.traffic.map import TrafficMap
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
        # the scene's looks per kind (traffic map look classes: vehicle -> cars, pedestrian -> people)
        kinds = {"vehicle": "car", "pedestrian": "pedestrian"}
        looks: dict[str, list[str]] = {}
        for look in traffic.map.looks:
            looks.setdefault(kinds.get(look.kind, look.kind), []).append(look.path)
        text = agents_usd(bodies, int(values.get("seed", 0)), looks)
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
        start_heading = {a.name: 0.0 for a in traffic.agents}
        last_heading = {a.name: a.heading for a in traffic.agents}
        last_xy = {a.name: np.array(a.xy) for a in traffic.agents}
        # agents the runtime put somewhere new (a car re-entering at a street's start): their bodies go there at once
        jumping: set[str] = set()
        last = None
        async for _ in self._world.ticks(config.rate_hz):
            with self._world.lock:
                names, rows = self._world.joints(robot)
                now = self._world.time
            dt = period if last is None else min(max(now - last, 1e-3), 0.25)
            last = now
            traffic.step(dt, self._robots())
            q = {name: float(row[0]) for name, row in zip(names, rows, strict=True)}
            commands = []
            for agent in traffic.agents:
                x, y, z, yaw = servo_names(agent.name)
                start = starts[agent.name]
                here = np.array([start[0] + q.get(x, 0.0), start[1] + q.get(y, 0.0)])
                want = agent.xy - mount[:2]
                # dead-beat over the world time the runtime just advanced (dt), which the next tick will see too at a
                # steady pace (not the nominal period: a sim slower or faster than real time left the bodies behind or
                # overshooting), no faster than a little over its own pace
                velocity = (want - here) / dt
                cap = 1.5 * float(np.linalg.norm(agent.velocity)) + 1.0
                # a runtime move farther than the cap allows is a jump (capped, the body slid backward to it for seconds)
                jumped = float(np.linalg.norm(agent.xy - last_xy[agent.name])) > cap * dt
                last_xy[agent.name] = np.array(agent.xy)
                if jumped:
                    jumping.add(agent.name)
                speed = float(np.linalg.norm(velocity))
                if speed <= cap:
                    jumping.discard(agent.name)
                elif agent.name not in jumping:
                    velocity *= cap / speed
                yaw_now = start_heading[agent.name] + q.get(yaw, 0.0)
                turn = agent.heading - yaw_now
                turn = math.atan2(math.sin(turn), math.cos(turn))
                damping, stiffness, yaw_damping = gains(agent.kind)
                if agent.name in jumping:
                    # braking to arrive at half the servo's hardest deceleration, the other half covering its lag
                    stopping = math.sqrt(xy_max_acceleration(agent.kind) * speed * dt)
                    if speed > stopping:
                        velocity *= stopping / speed
                commands.append(
                    JointCommand(
                        robot,
                        (x, y),
                        velocity=(float(velocity[0]), float(velocity[1])),
                        kp=(0.0, 0.0),
                        kd=(damping, damping),
                    )
                )
                # yaw holds the agent's heading by position (a velocity chase overshot each tick and swung the body)
                yaw_kp, yaw_kd = yaw_gains(agent.kind, config.rate_hz)
                # the agent's own turn rate over the tick, fed forward so the body turns with it instead of behind it
                spin = agent.heading - last_heading[agent.name]
                yaw_rate = 0.0 if jumped else math.atan2(math.sin(spin), math.cos(spin)) / dt
                last_heading[agent.name] = agent.heading
                commands.append(
                    JointCommand(
                        robot,
                        (yaw,),
                        position=(float(q.get(yaw, 0.0) + turn),),
                        velocity=(float(yaw_rate),),
                        kp=(yaw_kp,),
                        kd=(yaw_kd,),
                    )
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
            self.world_actions.publish(world_action(self._world, *commands))
            self.tfbuffer.publish(*self.moving_transforms(q, now))
