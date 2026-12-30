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


"""Named hardware views over complete acquisitions from SimModule.

Only WorldMirror handles packet ordering, keyframes and recovery. The layout
names a robot's root row and its scalar joint rows in the complete packet.
Those row indices stay local to the observation; actions use the corresponding wire IDs.
"""

import asyncio
from collections.abc import AsyncIterator, Callable
from copy import copy
from dataclasses import dataclass, field
import math
from threading import RLock
from typing import Any, TypeVar
import uuid

import cbor2
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    WORLD,
    WorldMirror,
    body_rows,
    entity_id,
    entity_paths,
    source_id,
    wall_time_ns,
)
from dimos.types.timestamped import Timestamped

ROBOT = "robot"
ODOM_FRAME = "odom_frame"
LAYOUT = "hardware_layout"


def property_row(entity: int, key: str, value: Any) -> CborObservation:
    raw = cbor2.dumps(value)
    return CborObservation(entity_id=entity, key=key, value=raw, value_length=len(raw))


T = TypeVar("T", bound=Timestamped)


def sample_time_ns(sample: WorldState, use_sim_time: bool) -> int:
    """Select the stamp at acquisition, even if a worker processes the frame later."""
    return int(sample.header.time_ns if use_sim_time else wall_time_ns(sample))


def public_measurement(sample: WorldState, measurement: T, *, use_sim_time: bool = False) -> T:
    """Relabel a reading without changing the cached control sample or redrawing noise."""
    public = copy(measurement)
    public.ts = sample_time_ns(sample, use_sim_time) / 1e9
    return public


@dataclass
class Entity:
    path: str
    cbor: dict[str, Any] = field(default_factory=dict)
    pose: NDArray[np.float64] | None = None
    velocity: NDArray[np.float64] | None = None
    acceleration: NDArray[np.float64] | None = None
    ts: int = 0
    joint: NDArray[np.float64] | None = None


def _resolve(future: asyncio.Future[None]) -> None:
    if not future.done():
        future.set_result(None)


class DeviceState:
    """A read-only projection of body, IMU, joint and contact samples for mounted sensors."""

    def __init__(self, *, use_sim_time: bool = False) -> None:
        self._use_sim_time = use_sim_time
        self.lock = RLock()
        self.frame = 0
        self.time = 0.0
        self.ts = 0
        self.entities: dict[int, Entity] = {}
        self.ids: dict[str, int] = {}
        self.received: list[tuple[int, str, Any]] = []
        self._mirrored = WorldMirror()
        self._waiters: dict[asyncio.Future[None], Acquisition | None] = {}
        self._listeners: list[Callable[[DeviceState], None]] = []
        self._body_indices: dict[int, int] = {}
        self._joint_indices: dict[int, int] = {}
        self._members: dict[str, list[int]] = {}
        self._paths: dict[str, str] = {}
        self._owners: dict[int, int] = {}
        self._layout: bytes | None = None
        self._last: dict[tuple[int, str], bytes] = {}
        self._sequence = 0
        self._source = uuid.uuid4().hex

    def subscribe(self, stream: Any, snapshot: Callable[[], WorldState]) -> Callable[[], None]:
        self._mirrored = WorldMirror(snapshot)
        unsubscribe: Callable[[], None] = stream.subscribe(self.apply)
        return unsubscribe

    def on_frame(self, listener: Callable[["DeviceState"], None]) -> None:
        self._listeners.append(listener)

    def _index(self, packet: WorldState, layout: bytes) -> None:
        self.entities = {WORLD: Entity("world")}
        self.ids = {"world": WORLD}
        self._body_indices.clear()
        self._joint_indices.clear()
        self._members.clear()
        self._owners = {WORLD: WORLD}
        paths = entity_paths(packet)
        self._paths.clear()
        self._last.clear()
        for name, body, joint_ids, robot, odom in cbor2.loads(layout):
            i = len(self.entities)
            entry = Entity(name)
            if robot:
                entry.cbor[ROBOT] = True
            if odom is not None:
                entry.cbor[ODOM_FRAME] = odom
            self.entities[i] = entry
            self.ids[name] = self._owners[packet.bodies[body].entity_id] = i
            self._body_indices[i] = body
            self._members[name] = []
            for joint in joint_ids:
                canonical = paths[packet.joints[joint].entity_id]
                path = (
                    canonical
                    if robot and canonical.startswith(f"{name}/")
                    else f"{name}/{canonical}"
                )
                if path in self.ids:
                    self._members[name].append(self.ids[path])
                    continue
                j = len(self.entities)
                self.entities[j] = Entity(path)
                self.ids[path] = j
                self._paths[path] = canonical
                self._joint_indices[j] = joint
                self._members[name].append(j)
        self._layout = layout

    def apply(self, message: WorldState) -> None:
        with self.lock:
            previous = self._mirrored.current
            packet = self._mirrored.apply(message)
            if packet is None:
                return
            props = {
                (it.entity_id, it.key): bytes(it.value)
                for it in packet.cbor_observations
                if it.key != "path"
            }
            layout = props.pop((WORLD, LAYOUT))
            if (
                previous is None
                or layout != self._layout
                or previous.model_revision != packet.model_revision
                or [b.entity_id for b in previous.bodies] != [b.entity_id for b in packet.bodies]
                or [j.entity_id for j in previous.joints] != [j.entity_id for j in packet.joints]
            ):
                self._index(packet, layout)
            stamp = sample_time_ns(packet, self._use_sim_time)
            self.time = stamp / 1e9
            self.ts = stamp
            self.frame = packet.header.sequence + 1
            rows = body_rows(packet)
            for i, index in self._body_indices.items():
                entry = self.entities[i]
                row = rows[index]
                entry.pose, entry.velocity, entry.acceleration, entry.ts = (
                    row[:7],
                    row[7:13],
                    row[13:],
                    stamp,
                )
            for i, index in self._joint_indices.items():
                joint = packet.joints[index]
                self.entities[i].joint = np.array((joint.position, joint.velocity, joint.effort))
            self.received = []
            for owner, key in self._last.keys() - props.keys():
                if owner in self._owners:
                    self.entities[self._owners[owner]].cbor.pop(key, None)
            for (owner, key), raw in props.items():
                if self._last.get((owner, key)) == raw or owner not in self._owners:
                    continue
                value = cbor2.loads(raw)
                idx = self._owners[owner]
                self.entities[idx].cbor[key] = value
                self.received.append((idx, key, value))
            self._last = props
            h = packet.header
            waiters = [
                future
                for future, timer in self._waiters.items()
                if timer is None
                or timer.is_rewind(h)
                or h.source_id != timer.source_id
                or h.time_ns >= timer.next_ns
            ]
            for future in waiters:
                del self._waiters[future]
        for future in waiters:
            loop = future.get_loop()
            if not loop.is_closed():
                loop.call_soon_threadsafe(_resolve, future)
        for listener in self._listeners:
            listener(self)

    def due(self, timer: Acquisition) -> bool:
        """Gate a frame listener on the same simulation header as asynchronous ticks."""
        with self.lock:
            sample = self._mirrored.current
            return sample is not None and timer.due(sample.header)

    def entity(self, path: str) -> Entity | None:
        with self.lock:
            return self.entities.get(self.ids.get(path, -1))

    def joints(self, robot: str) -> tuple[list[str], NDArray[np.float64]]:
        with self.lock:
            members = [self.entities[i] for i in self._members.get(robot, ())]
            return [item.path.removeprefix(f"{robot}/") for item in members], np.asarray(
                [item.joint for item in members], dtype=np.float64
            ).reshape(-1, 3)

    async def _next(self, timer: Acquisition | None) -> float:
        loop = asyncio.get_running_loop()
        while True:
            with self.lock:
                sample = self._mirrored.current
                if sample is not None and (timer is None or timer.due(sample.header)):
                    return self.time
                future: asyncio.Future[None] = loop.create_future()
                self._waiters[future] = timer
            try:
                await future
            finally:
                with self.lock:
                    self._waiters.pop(future, None)

    async def ready(self) -> None:
        """Wait for the first full sample. Snapshot RPCs are only needed after a gap."""
        await self._next(None)

    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        """Sample on the simulation clock. Slow readers skip periods without delaying other sensors."""
        timer = Acquisition(rate_hz)
        while True:
            yield await self._next(timer)

    def action(self, target: "JointTargets", *, duration_ns: int = 100_000_000) -> SimActions:
        """Schedule measured-device control on the current simulation clock."""
        with self.lock:
            state = self._mirrored.current
            if state is None:
                raise RuntimeError("joint commands need a complete acquisition")
            h = state.header
            self._sequence += 1
            names = [self._paths[f"{target.entity}/{name}"] for name in target.names]
            rows = interfaces(target, names)
            return SimActions(
                header=SampleHeader(
                    time_ns=h.time_ns,
                    source_id=source_id(f"{target.entity}/{self._source}"),
                    sequence=self._sequence,
                ),
                apply_at_ns=h.time_ns,
                duration_ns=duration_ns,
                joint_commands_length=len(rows),
                joint_commands=rows,
            )


@dataclass(frozen=True)
class JointTargets:
    """Device-local, before resolving a mount's named joints into command IDs."""

    entity: str
    names: tuple[str, ...]
    position: tuple[float, ...] | None = None
    velocity: tuple[float, ...] | None = None
    effort: tuple[float, ...] | None = None
    kp: tuple[float, ...] | None = None
    kd: tuple[float, ...] | None = None


def interfaces(target: JointTargets, names: list[str]) -> list[JointCommand]:
    fields = ("position", "velocity", "effort", "kp", "kd")
    values = {}
    for field_name in fields:
        data = getattr(target, field_name)
        if data is not None:
            if len(data) != len(names) or not np.isfinite(data).all():
                raise ValueError(f"{field_name} requires one finite value per joint")
            values[field_name] = data
    return [
        JointCommand(
            joint_id=entity_id(name),
            **{
                field_name: values[field_name][i] if field_name in values else math.nan
                for field_name in fields
            },
        )
        for i, name in enumerate(names)
    ]
