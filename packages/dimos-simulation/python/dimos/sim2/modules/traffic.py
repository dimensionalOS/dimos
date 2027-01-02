# Copyright 2026-2027 Dimensional Inc.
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

"""A scene's traffic in a simulated world: the people and cars its traffic map asks for (dimos.sim2.traffic), moved by the engine-agnostic runtime and followed by bodies on position servos, so robots' lidars and cameras see them; the runtime keeps them clear of each other, the street furniture and every robot."""

from __future__ import annotations

from dataclasses import dataclass
from functools import cache
import math
import threading
import time
from typing import TYPE_CHECKING, Any, ClassVar

import cbor2
import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import LAYOUT, LINEAR_VELOCITY, NS_PER_SECOND, POSITION, WORLD_ID
from dimos.sim2.devices import SimulatedRobot, on_mount
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.state import (
    body_rows,
    hashed_id,
    joint_ids,
    joint_names,
    joint_rows,
    measured_ns,
    unix_time,
)
from dimos.sim2.traffic.agents import Traffic
from dimos.sim2.traffic.agents_usd import (
    AgentBody,
    agents_usd,
    carried_mass,
    dress,
    servo_gains,
    servo_names,
    walk_joint,
)
from dimos.sim2.traffic.constants import (
    BODY_COLUMNS,
    CIRCLE_COLUMNS,
    INERTIA,
    LIMB_INERTIA,
    XYZ,
)
from dimos.sim2.traffic.map import TrafficMap, Walk
from dimos.sim2.traffic.tuning import TrafficTuning
from dimos.utils.data import resolve_named_path
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint

logger = setup_logger()


class TrafficSimConfig(SimHardwareConfig):
    # The scene (or its traffic layer) whose traffic map it runs (lanes, walkways, parking spots, flow, looks): a path, or a dataset reference (<hash>/<name>/scene.usda) downloaded when first read.
    scene: str = ""
    # The spawn point it is mounted on (its prim path without the leading "/", set by TrafficSim.attach); the traffic map is in the scene's frame, moved into this one.
    mount_frame: str = ""
    # How many people and cars; None: as many as the map's flow asks for.
    people: int | None = Field(default=None, ge=0)
    cars: int | None = Field(default=None, ge=0)
    # Only agents placed within `near` m of `center` (x, y in the scene's frame); None: everywhere.
    center: tuple[float, float] | None = None
    near: float | None = Field(default=None, gt=0)
    # Cars leave and come back only farther than this (m) from every robot, so no robot sensor sees one vanish or appear (an M20: its lidars' range); None: anywhere within reach.
    unseen_beyond: float | None = Field(default=None, gt=0)
    # People spread evenly over the sidewalk (placed by area, no crowding at benches and doors) rather than as the traffic map's flow gathers them.
    even: bool = False
    seed: int = 0
    # How often the runtime steps and the servos are commanded; the servos' bandwidth too.
    rate_hz: float = Field(default=20.0, gt=0)
    # How long a tick's targets stay valid in the world unless a newer tick replaces them; past it the bodies hold still.
    command_ttl_s: float = Field(default=0.5, gt=0)
    # How far (m) the runtime keeps agents from the centre of every other robot in the world.
    robot_radius_m: float = Field(default=0.6, gt=0)
    # How the runtime's people and cars behave where the traffic map's flow says nothing (body sizes, avoiding, following, parking).
    tuning: TrafficTuning = TrafficTuning()
    # Its hundreds of links are nobody's frames: their poses are the world's, so none go on tf.
    publish_dynamic_tf: list[str] = []
    static_tf_rate_hz: float = 0.0

    @model_validator(mode="before")
    @classmethod
    def _agents_usd(cls, values: Any) -> Any:
        """The agents' bodies (the usd field), generated from the other settings when not given."""
        if not isinstance(values, dict) or values.get("usd") is not None:
            return values
        if not values.get("scene"):
            raise ValueError("TrafficSim needs a scene (or traffic layer) with a traffic map")
        defaults = {name: field.default for name, field in cls.model_fields.items()}
        settings = _settings({**defaults, **values})
        runtime = _cached(settings)
        mount = runtime.mount
        bodies = []
        for agent in runtime.traffic.agents:
            x, y, z = (float(v) for v in np.array([*agent.xy, agent.z]) - mount)
            bodies.append(AgentBody(agent.name, agent.kind, (x, y, z)))
        looks, walks = _looks(runtime.traffic)
        text = agents_usd(bodies, float(settings.rate_hz), settings.seed, looks, walks)
        return {**values, "usd": UsdModel.from_layer(text)}


@dataclass(frozen=True)
class _Settings:
    """Every setting the runtime is made from, hashable, so a module's config and its bodies share one."""

    scene: str
    mount_frame: str
    people: int | None
    cars: int | None
    center: tuple[float, float] | None
    near: float | None
    unseen_beyond: float | None
    even: bool
    seed: int
    rate_hz: float
    tuning: TrafficTuning


def _settings(values: dict[str, Any]) -> _Settings:
    """The runtime's settings in a config's values (a config's fields, or what a config is made from)."""
    center, tuning = values.get("center"), values.get("tuning")
    return _Settings(
        str(values["scene"]),
        str(values.get("mount_frame") or ""),
        values.get("people"),
        values.get("cars"),
        tuple(center) if center is not None else None,
        values.get("near"),
        values.get("unseen_beyond"),
        bool(values.get("even")),
        int(values.get("seed") or 0),
        float(values["rate_hz"]),
        TrafficTuning.model_validate(tuning) if tuning is not None else TrafficTuning(),
    )


@dataclass
class Placed:
    """A traffic runtime and its mount's position in the scene's frame."""

    traffic: Traffic
    mount: NDArray[np.float64]


def placed(settings: _Settings) -> Placed:
    """The runtime ``settings`` ask for, fresh: the same agents every time, so it starts as its bodies (built from another) do."""
    scene = str(resolve_named_path(settings.scene))
    circles, mount = _spawns(scene, settings.mount_frame)
    traffic = Traffic(
        _traffic_map(scene),
        settings.seed,
        settings.people,
        settings.cars,
        settings.center,
        settings.near,
        keep_clear=circles,
        unseen_beyond=settings.unseen_beyond,
        even=settings.even,
        tuning=settings.tuning,
    )
    return Placed(traffic, mount)


# A config is validated many times while a blueprint is built: each reuses one runtime, and each scene's map is read once.
_cached = cache(placed)
_traffic_map = cache(TrafficMap.from_usd)


@cache
def _spawns(scene: str, own: str) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Each of the scene's spawn points but the traffic's own (``own``, its frame) as (x, y, radius) in its world frame (the circle round its volume, where a robot lands at start), and where ``own`` is (the world origin for none)."""
    from dimos.sim2.scene import spawn_points
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    # Payloads unloaded: the spawn points compose (wherever a referenced layer puts them), the meshes never load.
    stage = pxr.Usd.Stage.Open(scene, pxr.Usd.Stage.LoadNone)
    cache_ = pxr.UsdGeom.XformCache()
    rows = []
    mount = np.zeros(XYZ)
    for point in spawn_points(stage):
        world = np.array(cache_.GetLocalToWorldTransform(stage.GetPrimAtPath(f"/{point.frame}"))).T
        if point.frame == own:
            if not np.allclose(world[:XYZ, :XYZ], np.eye(XYZ)):
                raise ValueError(f"the traffic's spawn point {own} may only be moved, not turned")
            mount = world[:XYZ, XYZ].copy()
            continue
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
    return np.array(rows).reshape(-1, CIRCLE_COLUMNS), mount


def _looks(traffic: Traffic) -> tuple[dict[str, list[str]], dict[str, Walk]]:
    """The scene's look paths per agent kind (traffic map look classes: vehicle -> car, pedestrian -> pedestrian) and the walk cycle of each look that has one."""
    kinds = {"vehicle": "car", "pedestrian": "pedestrian"}
    looks: dict[str, list[str]] = {}
    for look in traffic.map.looks:
        looks.setdefault(kinds.get(look.kind, look.kind), []).append(look.path)
    return looks, {look.path: look.walk for look in traffic.map.looks if look.walk is not None}


class TrafficSim(SimHardwareModule):
    """The traffic of ``scene`` on a spawn point: each tick it reads its bodies and the robots from the newest observation, steps the runtime with the robots as bodies to keep clear of, and servos each body's x, y and yaw to where the runtime has it (z to the ground under it); the bodies touch nothing."""

    # Crowd planning must not share the GIL with relocalization or sensor decoding: under load those callbacks starved a 120-person crowd for seconds at a time.
    dedicated_worker: ClassVar[bool] = True

    config: TrafficSimConfig
    actions: Out[SimActions]

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> Blueprint:
        """The traffic on ``mount`` (the scene's traffic spawn point), reaching the one simulated world."""
        return on_mount(
            cls.blueprint(**kwargs, attached_to=mount.name, mount_frame=mount.frame), mount
        )

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._sample: WorldState | None = None
        self._placed: Placed | None = None
        self._stopping = threading.Event()
        # Set when an observation is a tick's period of sim time past the last tick's.
        self._due = threading.Event()
        self._due_ns = 0
        self._mover: threading.Thread | None = None
        self.ticks = 0

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(self.namespace, self.config.usd)

    @rpc
    def start(self) -> None:
        super().start()
        self._placed = placed(_settings(self.config.model_dump(exclude={"usd"})))
        self._mover = threading.Thread(target=self._move, name="traffic", daemon=True)
        self._mover.start()

    @rpc
    def stop(self) -> None:
        self._stopping.set()
        self._due.set()
        if self._mover is not None and self._mover.ident is not None:
            self._mover.join(DEFAULT_THREAD_JOIN_TIMEOUT)
        super().stop()

    async def handle_observations(self, sample: WorldState) -> None:
        # Kept for the mover, woken once a tick's period of sim time has passed; no agent frame goes on tf.
        now_ns = measured_ns(sample)
        with self._lock:
            self._sample = sample
            if now_ns < self._due_ns:
                return
            self._due_ns = now_ns + round(NS_PER_SECOND / self.config.rate_hz)
        self._due.set()

    def _move(self) -> None:
        """A tick on the newest observation each time one is due; a tick slower than the world skips the ones it missed."""
        mover = _Mover(self)
        while True:
            self._due.wait()
            self._due.clear()
            if self._stopping.is_set():
                return
            with self._lock:
                sample = self._sample
            if sample is None:
                continue
            try:
                action = mover.tick(sample)
            except Exception:
                # Thread boundary: a failed tick stops the traffic, logged once.
                logger.exception("TrafficSim: a tick failed; the traffic stops")
                return
            with self._lock:
                newest = self._sample
            # A tick that lost a race with the world sends no stale velocity: the next starts from the newest observation.
            stale = measured_ns(newest) - measured_ns(sample) > NS_PER_SECOND / self.config.rate_hz
            if action is not None and not stale:
                self.actions.publish(action)

    @rpc
    def status(self) -> dict[str, Any]:
        with self._lock:
            agents = 0 if self._placed is None else len(self._placed.traffic.agents)
        return {"ticks": self.ticks, "agents": agents}


class _Mover:
    """A TrafficSim's tick: the runtime stepped from the newest observation, its targets as the world's servo action."""

    def __init__(self, owner: TrafficSim) -> None:
        self.owner = owner
        config = owner.config
        assert owner._placed is not None
        self.traffic, self.mount = owner._placed.traffic, owner._placed.mount
        self.period = 1.0 / config.rate_hz
        self.starts = {a.name: np.array([*a.xy, a.z]) - self.mount for a in self.traffic.agents}
        self.last_heading = {a.name: a.heading for a in self.traffic.agents}
        # walkers whose look has a walk cycle: their limbs swing through it at a phase their speed advances
        looks, walks = _looks(self.traffic)
        self.walking = {
            a.name: walks[look]
            for a, (look, _) in zip(
                self.traffic.agents, dress(self.traffic.agents, config.seed, looks), strict=True
            )
            if a.kind == "pedestrian" and look in walks
        }
        self.phase = {name: 0.0 for name in self.walking}
        self.slide = {kind: servo_gains(carried_mass(kind), config.rate_hz) for kind in INERTIA}
        self.turn = {kind: servo_gains(INERTIA[kind][-1], config.rate_hz) for kind in INERTIA}
        self.limb = servo_gains(LIMB_INERTIA, config.rate_hz)
        self.source = hashed_id(config.instance_name or "traffic")
        self.ids: dict[str, int] | None = None
        self.last_ns: int | None = None
        self.last_sent_ns = 0

    def _joints(self, sample: WorldState) -> tuple[dict[str, float], dict[str, float]]:
        """Its joints' positions and velocities by short name; their ids, the first time."""
        prefix = f"{self.owner.namespace}/"
        paths, rows, ids = joint_names(sample), joint_rows(sample), joint_ids(sample)
        mine = [i for i, path in enumerate(paths) if path.startswith(prefix)]
        short = [paths[i].rpartition("/")[2] for i in mine]
        self.ids = {name: ids[i] for name, i in zip(short, mine, strict=True)}
        return (
            {name: float(rows[i, 0]) for name, i in zip(short, mine, strict=True)},
            {name: float(rows[i, 1]) for name, i in zip(short, mine, strict=True)},
        )

    def _robots(self, sample: WorldState) -> NDArray[np.float64]:
        """Every other robot in the world as (x, y, vx, vy, radius)."""
        props = {(it.entity_id, it.key): bytes(it.value) for it in sample.cbor_observations}
        layout = props.get((WORLD_ID, LAYOUT))
        if layout is None:
            return np.zeros((0, BODY_COLUMNS))
        bodies = body_rows(sample)
        radius = self.owner.config.robot_radius_m
        rows = [
            [*bodies[row][POSITION][:2], *bodies[row][LINEAR_VELOCITY][:2], radius]
            for name, row, robot in cbor2.loads(layout)
            if robot and name != self.owner.namespace
        ]
        return np.array(rows, dtype=float).reshape(-1, BODY_COLUMNS)

    def tick(self, sample: WorldState) -> SimActions | None:
        owner, traffic, mount, period = self.owner, self.traffic, self.mount, self.period
        now_ns = measured_ns(sample)
        if self.last_ns is not None and now_ns <= self.last_ns:
            return None
        elapsed = period if self.last_ns is None else (now_ns - self.last_ns) / NS_PER_SECOND
        dt = min(elapsed, period)
        self.last_ns = now_ns
        q, qd = self._joints(sample)
        # Missed work is dropped: plan one step from the newest physical poses, as clamping dt alone would pull bodies back to stale runtime positions.
        if elapsed > period:
            observed = traffic.states()
            for i, agent in enumerate(traffic.agents):
                x, y, z, yaw = servo_names(agent.name)
                if x not in q or y not in q:
                    continue
                observed[i, :3] = self.starts[agent.name] + mount + [q[x], q[y], q.get(z, 0.0)]
                observed[i, 3:] = [q.get(yaw, agent.heading), qd[x], qd[y]]
            traffic.observe(observed)
            self.last_heading = {a.name: a.heading for a in traffic.agents}
        traffic.time += elapsed - dt
        traffic.step(dt, self._robots(sample))
        assert self.ids is not None
        targets: dict[str, tuple[float, float, float, float]] = {}
        for agent in traffic.agents:
            x, y, z, yaw = servo_names(agent.name)
            start = self.starts[agent.name]
            want = agent.xy - mount[:2]
            spin = agent.heading - self.last_heading[agent.name]
            # a jump lands facing its new way, without spinning there
            yaw_rate = 0.0 if agent.jumped else math.atan2(math.sin(spin), math.cos(spin)) / dt
            self.last_heading[agent.name] = agent.heading
            # carried at its velocity turned half a tick on, so its way and its facing stay within half a tick's turn
            half = yaw_rate * dt / 2
            vx, vy = (float(v) for v in agent.velocity)
            vx, vy = (
                vx * math.cos(half) - vy * math.sin(half),
                vx * math.sin(half) + vy * math.cos(half),
            )
            # the nearest turn of the wanted heading to where the yaw joint is, so it never unwinds
            here = q.get(yaw, 0.0)
            heading = here + math.atan2(
                math.sin(agent.heading - here), math.cos(agent.heading - here)
            )
            kp, kd = self.slide[agent.kind]
            turn_kp, turn_kd = self.turn[agent.kind]
            targets[x] = (float(want[0] - start[0]), vx, kp, kd)
            targets[y] = (float(want[1] - start[1]), vy, kp, kd)
            targets[z] = (float(agent.z - mount[2] - start[2]), 0.0, kp, kd)
            targets[yaw] = (heading, yaw_rate, turn_kp, turn_kd)
            if agent.name in self.walking:
                targets.update(self._walk(agent.name, float(np.hypot(vx, vy)), dt))
        missing = sorted(set(targets) - self.ids.keys())
        if missing:
            raise ValueError(
                f"the world has no traffic joints {missing[:3]} under {owner.namespace!r}"
            )
        owner.ticks += 1
        sent_ns = max(time.time_ns(), self.last_sent_ns + 1)
        self.last_sent_ns = sent_ns
        ttl_ns = round(owner.config.command_ttl_s * NS_PER_SECOND)
        return SimActions(
            timestamp=unix_time(sent_ns),
            source_id=self.source,
            apply_at_ns=now_ns,
            duration_ns=max(sent_ns, now_ns) + ttl_ns - now_ns,
            joint_commands_length=len(targets),
            joint_commands=[
                JointCommand(
                    joint_id=self.ids[name], position=p, velocity=v, effort=0.0, kp=kp, kd=kd
                )
                for name, (p, v, kp, kd) in targets.items()
            ],
        )

    def _walk(
        self, name: str, speed: float, dt: float
    ) -> dict[str, tuple[float, float, float, float]]:
        """A walker's limb hinges where its walk cycle has them now; away from the cycle's own pace, stride (the limbs' swing) and cadence both scale with sqrt(speed), so a faster walker takes longer steps rather than spinning its legs."""
        walk = self.walking[name]
        swing = math.sqrt(speed * walk.seconds / walk.stride)
        rate = speed / (walk.stride * swing) if swing > 0 else 0.0
        here, ahead = walk.at(self.phase[name]), walk.at(self.phase[name] + rate * dt)
        self.phase[name] = (self.phase[name] + rate * dt) % 1.0
        kp, kd = self.limb
        return {
            walk_joint(name, part): (float(swing * a), float(swing * (b - a) / dt), kp, kd)
            for part, a, b in zip(walk.parts, here, ahead, strict=True)
        }
