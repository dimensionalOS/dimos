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
from typing import Any, ClassVar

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
    # Cars leave and come back only farther than this (m) from every robot, so no robot sensor sees one vanish or appear (an M20: its lidars' range); None: anywhere within reach.
    unseen_beyond: float | None = None
    # People spread evenly over the sidewalk (placed by area, no crowding at benches and doors) rather than as the traffic map's flow gathers them.
    even: bool = False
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
        bodies = []
        for a in traffic.agents:
            x, y, z = (float(v) for v in np.array([*a.xy, a.z]) - mount)
            bodies.append(AgentBody(a.name, a.kind, (x, y, z)))
        looks, walks = _looks(traffic)
        rate_hz = values.get("rate_hz", cls.model_fields["rate_hz"].default)
        text = agents_usd(bodies, float(rate_hz), int(values.get("seed", 0)), looks, walks)
        path = _CACHE / f"agents_{hashlib.sha256(text.encode()).hexdigest()[:16]}.usda"
        path.parent.mkdir(parents=True, exist_ok=True)
        if not path.exists():
            path.write_text(text)
        return {**values, "usd": UsdModel.from_file(path)}

    def traffic(self) -> Traffic:
        """The runtime this config asks for: the same agents every time it is made, and the ones its bodies were built from (every setting the validator read, so none can be left out: a dropped `even` placed the runtime's people elsewhere than their bodies, which then walked up to 2 m above or below the sidewalk)."""
        return _traffic(self.model_dump(exclude={"usd"}))


def _looks(traffic: Traffic) -> tuple[dict[str, list[str]], dict[str, Walk]]:
    """The scene's look paths per agent kind (traffic map look classes: vehicle -> car, pedestrian -> pedestrian) and the walk cycle of each look that has one."""
    kinds = {"vehicle": "car", "pedestrian": "pedestrian"}
    looks: dict[str, list[str]] = {}
    for look in traffic.map.looks:
        looks.setdefault(kinds.get(look.kind, look.kind), []).append(look.path)
    return looks, {look.path: look.walk for look in traffic.map.looks if look.walk is not None}


def _traffic(values: dict[str, Any]) -> Traffic:
    from dimos.utils.usd_utils.pxr import load_pxr

    center = values.get("center")
    # The scene's layer held open while both reads open it: released between them, a reopen found it half torn down (USD's fatal "member lookup on NULL TfRefPtr<SdfAbstractData>", once at startup).
    held = load_pxr().Sdf.Layer.FindOrOpen(values["scene"])
    traffic = Traffic(
        TrafficMap.from_usd(values["scene"]),
        int(values.get("seed", 0)),
        values.get("people"),
        values.get("cars"),
        tuple(center) if center is not None else None,
        values.get("near"),
        keep_clear=_spawn_circles(values["scene"], values.get("attached_to")),
        unseen_beyond=values.get("unseen_beyond"),
        even=bool(values.get("even", False)),
    )
    del held
    return traffic


def _spawn_circles(scene: str, own: str | None) -> np.ndarray:
    """Each of the scene's spawn points but the traffic's own (``own``, its mount's name) as (x, y, radius) in its world frame: the circle around its volume, where a robot lands at start."""
    from dimos.packages.sim2.protocols.scene import spawn_frames_in_file, spawn_points
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    # Only the spawn points composed (no ground, walls or meshes), as the traffic map opens only its own prims.
    mask = pxr.Usd.StagePopulationMask(
        [pxr.Sdf.Path(f"/{frame}") for frame in spawn_frames_in_file(Path(scene))]
    )
    stage = pxr.Usd.Stage.OpenMasked(pxr.Sdf.Layer.FindOrOpen(scene), mask)
    cache = pxr.UsdGeom.XformCache()
    rows = []
    for point in spawn_points(stage):
        if own in (point.name, point.frame):
            continue
        world = np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(f"/{point.frame}"))).T
        corners = (
            np.array(
                [
                    [x, y, z, 1.0]
                    for x in (point.low[0], point.high[0])
                    for y in (point.low[1], point.high[1])
                    for z in (point.low[2], point.high[2])
                ]
            )
            @ world.T
        )
        middle = corners[:, :2].mean(0)
        rows.append([*middle, float(np.linalg.norm(corners[:, :2] - middle, axis=1).max())])
    return np.array(rows).reshape(-1, 3)


class TrafficSim(SimSensor):
    """The traffic of ``scene`` on the mount (its origin the scene's): each tick it reads its bodies and the robots from the world, steps the runtime with the robots as bodies to keep clear of, and drives each body's x, y and yaw velocity servos toward where the runtime has it (z held to the ground under it); the bodies touch nothing."""

    # Crowd planning must not share the GIL with relocalization or sensor decoding:
    # under load those callbacks starved a 120-person crowd for seconds at a time.
    dedicated_worker: ClassVar[bool] = True

    config: TrafficSimConfig
    world_actions: Out[WorldAction]

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        assert self.config.usd is not None
        return SimulatedRobot(self.namespace, self.config.usd, free=False)

    @rpc
    def agent_states(self) -> list[list[float]]:
        """Every agent's x, y, z, heading, vx, vy in the scene's frame, as the runtime has it."""
        return [[float(v) for v in row] for row in self._traffic.states()]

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
            )
            if a.kind == "pedestrian" and look in walks
        }
        phase = {name: 0.0 for name in walking}
        last = None
        async for _ in self._world.ticks(config.rate_hz):
            with self._world.lock:
                names, rows = self._world.joints(robot)
                now = self._world.time
            q = {name: float(row[0]) for name, row in zip(names, rows, strict=True)}
            elapsed = period if last is None else max(now - last, 1e-3)
            dt = min(elapsed, period)
            last = now
            # Drop missed work, then plan one step from the newest physical poses.
            # Merely clamping dt would pull bodies back to the old runtime positions.
            if elapsed > period + 1e-9:
                observed = traffic.states()
                velocities = {name: float(row[1]) for name, row in zip(names, rows, strict=True)}
                for i, agent in enumerate(traffic.agents):
                    x, y, z, yaw = servo_names(agent.name)
                    if x not in q or y not in q:
                        continue
                    observed[i, :3] = starts[agent.name] + mount + [q[x], q[y], q.get(z, 0.0)]
                    observed[i, 3:] = [q.get(yaw, agent.heading), velocities[x], velocities[y]]
                traffic.observe(observed)
                last_heading = {a.name: a.heading for a in traffic.agents}
            traffic.time += elapsed - dt
            traffic.step(dt, self._robots())
            jumped = {a.name for a in traffic.agents if a.jumped}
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
                damping, stiffness, yaw_damping = gains(agent.kind, config.rate_hz)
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
            action = world_action(self._world, *commands)
            # Computing or building commands can lose a race with the world. Do not send an
            # obsolete velocity command: the next tick reads the newest observation.
            if self._world.time - now > period:
                continue
            self.world_actions.publish(action)
            self.publish_tf(*self.moving_transforms(q, now))


def _walk_commands(
    robot: str, name: str, walk: Walk, phase: dict[str, float], speed: float, dt: float, now: float
) -> list[CborKeyValueCommand]:
    """A walker's limb hinges where its walk cycle has them now; away from the cycle's own pace, stride (the limbs' swing) and cadence both scale with sqrt(speed), so a faster walker takes longer steps rather than spinning its legs."""
    swing = math.sqrt(speed * walk.seconds / walk.stride)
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
