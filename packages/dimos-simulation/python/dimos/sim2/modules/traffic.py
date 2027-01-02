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

"""A scene's traffic in a simulated world: the people and cars its traffic map asks for (dimos.sim2.traffic), moved by the engine-agnostic runtime and posed as kinematic bodies (no physics of their own), so robots' lidars and cameras see them; the runtime keeps them clear of each other, the street furniture and every robot."""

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
from scipy.spatial.transform import Rotation

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import (
    LAYOUT,
    LINEAR_VELOCITY,
    MOCAP_POSES,
    NS_PER_SECOND,
    ORIENTATION,
    POSITION,
    WORLD_ID,
)
from dimos.sim2.devices import SimulatedRobot, on_mount
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.state import (
    body_names,
    body_rows,
    hashed_id,
    measured_ns,
    unix_time,
)
from dimos.sim2.traffic.agents import Traffic
from dimos.sim2.traffic.agents_usd import (
    AgentBody,
    agents_usd,
    dress,
    limb_body,
)
from dimos.sim2.traffic.constants import (
    BODY_COLUMNS,
    CIRCLE_COLUMNS,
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
    # How often the runtime steps and poses its bodies (they carry on at their velocities between).
    rate_hz: float = Field(default=20.0, gt=0)
    # How long the bodies carry on at a tick's velocities unless a newer tick poses them; past it they stand still.
    command_ttl_s: float = Field(default=0.5, gt=0)
    # How far (m) the runtime keeps agents from the centre of every other robot in the world.
    robot_radius_m: float = Field(default=0.6, gt=0)
    # Walkers swing their limbs through their look's walk cycle, each limb a body of its own (eight a walker): the world then steps and publishes about seven times as many bodies, which kept an M20 sim with the default crowd from real time; off, a walker glides in its look's standing pose.
    walk_limbs: bool = False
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
        looks, walks = _looks(runtime.traffic, bool(values.get("walk_limbs")))
        text = agents_usd(bodies, settings.seed, looks, walks)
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


def _looks(traffic: Traffic, walk_limbs: bool) -> tuple[dict[str, list[str]], dict[str, Walk]]:
    """The scene's look paths per agent kind (traffic map look classes: vehicle -> car, pedestrian -> pedestrian) and, with ``walk_limbs``, the walk cycle of each look that has one."""
    kinds = {"vehicle": "car", "pedestrian": "pedestrian"}
    looks: dict[str, list[str]] = {}
    for look in traffic.map.looks:
        looks.setdefault(kinds.get(look.kind, look.kind), []).append(look.path)
    walks = {look.path: look.walk for look in traffic.map.looks if look.walk is not None}
    return looks, walks if walk_limbs else {}


class TrafficSim(SimHardwareModule):
    """The traffic of ``scene`` on a spawn point: each tick it reads its bodies and the robots from the newest observation, steps the runtime with the robots as bodies to keep clear of, and poses each agent's body (and a walker's limbs) where the runtime has it, carrying on at its velocity till the next tick; the bodies touch nothing."""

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
        return SimulatedRobot(self.namespace, self.config.usd, kinematic=True)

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
    """A TrafficSim's tick: the runtime stepped from the newest observation, its agents' bodies (and walkers' limbs) posed where it has them."""

    def __init__(self, owner: TrafficSim) -> None:
        self.owner = owner
        config = owner.config
        assert owner._placed is not None
        self.traffic = owner._placed.traffic
        self.period = 1.0 / config.rate_hz
        # walkers whose look has a walk cycle: their limbs swing through it at a phase their speed advances
        looks, walks = _looks(self.traffic, config.walk_limbs)
        self.walking = {
            a.name: walks[look]
            for a, (look, _) in zip(
                self.traffic.agents, dress(self.traffic.agents, config.seed, looks), strict=True
            )
            if a.kind == "pedestrian" and look in walks
        }
        self.phase = {name: 0.0 for name in self.walking}
        self.source = hashed_id(config.instance_name or "traffic")
        # Each of its bodies' path in the world, by its own name, and each agent's row in a sample's bodies.
        self.paths: dict[str, str] = {}
        self.rows: list[int] = []
        self.last_ns: int | None = None
        self.last_sent_ns = 0

    def _index(self, sample: WorldState) -> None:
        """Its bodies' paths in the world and its agents' rows, from the first sample."""
        prefix = f"{self.owner.namespace}/"
        names = body_names(sample)
        self.paths = {name.rpartition("/")[2]: name for name in names if name.startswith(prefix)}
        missing = [a.name for a in self.traffic.agents if a.name not in self.paths]
        if missing:
            raise ValueError(f"the world has no traffic bodies {missing[:3]} under {prefix!r}")
        row = {name: i for i, name in enumerate(names)}
        self.rows = [row[self.paths[a.name]] for a in self.traffic.agents]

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
        owner, traffic, period = self.owner, self.traffic, self.period
        now_ns = measured_ns(sample)
        if self.last_ns is not None and now_ns <= self.last_ns:
            return None
        elapsed = period if self.last_ns is None else (now_ns - self.last_ns) / NS_PER_SECOND
        dt = min(elapsed, period)
        self.last_ns = now_ns
        if not self.paths:
            self._index(sample)
        # Missed work is dropped: plan one step from where the bodies are (carried on at their velocities), not replay the steps missed.
        if elapsed > period:
            rows = body_rows(sample)[self.rows]
            observed = traffic.states()
            observed[:, :XYZ] = rows[:, POSITION]
            observed[:, XYZ] = _yaw(rows[:, ORIENTATION])
            observed[:, XYZ + 1 :] = rows[:, LINEAR_VELOCITY][:, :2]
            traffic.observe(observed)
        traffic.time += elapsed - dt
        traffic.step(dt, self._robots(sample))
        names: list[str] = []
        poses: list[NDArray[np.float64]] = []
        velocities: list[NDArray[np.float64]] = []
        for agent in traffic.agents:
            place = np.array([*agent.xy, agent.z])
            turn = Rotation.from_rotvec([0.0, 0.0, agent.heading])
            velocity = np.array([*agent.velocity, 0.0])
            names.append(self.paths[agent.name])
            poses.append(np.r_[place, turn.as_quat()])
            velocities.append(velocity)
            if agent.name in self.walking:
                speed = float(np.hypot(*agent.velocity))
                for path, pose in self._limbs(agent.name, place, turn, speed, dt):
                    names.append(path)
                    poses.append(pose)
                    velocities.append(velocity)
        owner.ticks += 1
        sent_ns = max(time.time_ns(), self.last_sent_ns + 1)
        self.last_sent_ns = sent_ns
        ttl_ns = round(owner.config.command_ttl_s * NS_PER_SECOND)
        value = cbor2.dumps(
            {
                "bodies": names,
                "poses": np.asarray(poses, dtype=np.float64).tobytes(),
                "velocities": np.asarray(velocities, dtype=np.float64).tobytes(),
                "for_s": owner.config.command_ttl_s,
            }
        )
        return SimActions(
            timestamp=unix_time(sent_ns),
            source_id=self.source,
            apply_at_ns=now_ns,
            duration_ns=max(sent_ns, now_ns) + ttl_ns - now_ns,
            cbor_commands_length=1,
            cbor_commands=[
                CborCommand(
                    entity_id=WORLD_ID, key=MOCAP_POSES, value_length=len(value), value=value
                )
            ],
        )

    def _limbs(
        self, name: str, place: NDArray[np.float64], turn: Rotation, speed: float, dt: float
    ) -> list[tuple[str, NDArray[np.float64]]]:
        """A walker's limbs posed where its walk cycle swings them now, each hinged about its parent's y axis at its pivot; away from the cycle's own pace, stride (the limbs' swing) and cadence both scale with sqrt(speed), so a faster walker takes longer steps rather than spinning its legs."""
        walk = self.walking[name]
        swing = math.sqrt(speed * walk.seconds / walk.stride)
        rate = speed / (walk.stride * swing) if swing > 0 else 0.0
        self.phase[name] = (self.phase[name] + rate * dt) % 1.0
        angles = swing * walk.at(self.phase[name])
        pivots = dict(zip(walk.parts, walk.pivots, strict=True))
        # each part's frame (its pivot, its turn) in the world; the torso's is the body's
        frames: dict[str, tuple[NDArray[np.float64], Rotation]] = {"torso": (place, turn)}
        origin = {"torso": np.zeros(XYZ), **pivots}
        out = []
        for part, parent, angle in zip(walk.parts, walk.parents, angles, strict=True):
            at, rotation = frames[parent]
            here = at + rotation.apply(pivots[part] - origin[parent])
            swung = rotation * Rotation.from_rotvec([0.0, float(angle), 0.0])
            frames[part] = (here, swung)
            out.append((self.paths[limb_body(name, part)], np.r_[here, swung.as_quat()]))
        return out


def _yaw(quaternions: NDArray[np.float64]) -> NDArray[np.float64]:
    """Each (x, y, z, w) quaternion's heading about +z."""
    yaw: NDArray[np.float64] = Rotation.from_quat(quaternions).as_euler("zyx")[:, 0]
    return yaw
