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
Those row indices stay local to the observation; actions address the packet's joint ids.
"""

import asyncio
from collections.abc import AsyncIterator, Callable
from copy import copy
from dataclasses import dataclass, field
from threading import RLock
from typing import Any, TypeVar
import uuid

import cbor2
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand as NamedJointCommand
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    JOINT_WIDTH,
    PATH,
    WORLD_ID,
    WORLD_PATH,
    WorldMirror,
    body_rows,
    entity_paths,
    hashed_id,
    joint_rows,
)
from dimos.types.timestamped import Timestamped

WORLD = 0
ROBOT = "robot"
ODOM_FRAME = "odom_frame"
LAYOUT = "hardware_layout"
# A command outlives its measurement by one 10 Hz control period unless the caller says otherwise.
COMMAND_VALIDITY_NS = 100_000_000


def property_row(entity: str, key: str, value: Any) -> NamedCbor:
    """A backend's property of the entity at path ``entity`` ("world" for the world)."""
    return NamedCbor(entity, key, cbor2.dumps(value))


T = TypeVar("T", bound=Timestamped)


def public_measurement(sample: WorldState, measurement: T) -> T:
    """Relabel a reading without changing the cached control sample or redrawing noise."""
    public = copy(measurement)
    public.ts = sample.acquired_at_wall_ns / 1e9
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

    def __init__(self) -> None:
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
        self._joint_ids: dict[str, int] = {}
        self._owners: dict[int, int] = {}
        self._layout: bytes | None = None
        self._names: dict[tuple[int, str], bytes] = {}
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
        self.entities = {WORLD: Entity(WORLD_PATH)}
        self.ids = {WORLD_PATH: WORLD}
        self._body_indices.clear()
        self._joint_indices.clear()
        self._members.clear()
        self._owners = {WORLD_ID: WORLD}
        self._joint_ids.clear()
        self._last.clear()
        paths = entity_paths(packet)
        for name, body, joint_ids, robot, odom in cbor2.loads(layout):
            body_entity = len(self.entities)
            entry = Entity(name)
            if robot:
                entry.cbor[ROBOT] = True
            if odom is not None:
                entry.cbor[ODOM_FRAME] = odom
            self.entities[body_entity] = entry
            self.ids[name] = self._owners[packet.body_ids[body]] = body_entity
            self._body_indices[body_entity] = body
            self._members[name] = []
            for joint in joint_ids:
                canonical = paths[packet.joint_ids[joint]]
                path = (
                    canonical
                    if robot and canonical.startswith(f"{name}/")
                    else f"{name}/{canonical}"
                )
                if path not in self.ids:
                    joint_entity = len(self.entities)
                    self.entities[joint_entity] = Entity(path)
                    self.ids[path] = joint_entity
                    self._joint_ids[path] = packet.joint_ids[joint]
                    self._joint_indices[joint_entity] = joint
                # A joint owns its own properties, as validate_state accepts.
                self._owners[packet.joint_ids[joint]] = self.ids[path]
                self._members[name].append(self.ids[path])
        self._layout = layout

    def apply(self, message: WorldState) -> None:
        with self.lock:
            previous = self._mirrored.current
            packet = self._mirrored.apply(message)
            if packet is None:
                return
            props = {(it.entity_id, it.key): bytes(it.value) for it in packet.cbor_observations}
            layout = props.pop((WORLD_ID, LAYOUT), None)
            if layout is None:
                # A world with no mounted hardware sends no layout: each body is its own entity.
                paths = entity_paths(packet)
                layout = cbor2.dumps(
                    [
                        [paths[body], row, [], False, None]
                        for row, body in enumerate(packet.body_ids)
                    ]
                )
            names = {key: props.pop(key) for key in [key for key in props if key[1] == PATH]}
            if (
                previous is None
                or layout != self._layout
                or names != self._names
                or previous.model_revision != packet.model_revision
                or list(previous.body_ids) != list(packet.body_ids)
                or list(previous.joint_ids) != list(packet.joint_ids)
            ):
                self._index(packet, layout)
                self._names = names
            stamp = packet.acquired_at_wall_ns
            self.time = stamp / 1e9
            self.ts = stamp
            self.frame = packet.header.sequence + 1
            rows = body_rows(packet)
            for entity, index in self._body_indices.items():
                entry = self.entities[entity]
                row = rows[index]
                entry.pose, entry.velocity, entry.acceleration, entry.ts = (
                    row[:7],
                    row[7:13],
                    row[13:],
                    stamp,
                )
            values = joint_rows(packet)
            for entity, index in self._joint_indices.items():
                self.entities[entity].joint = values[index]
            self.received = []
            for owner, key in self._last.keys() - props.keys():
                if owner in self._owners:
                    self.entities[self._owners[owner]].cbor.pop(key, None)
            for (owner, key), raw in props.items():
                if self._last.get((owner, key)) == raw or owner not in self._owners:
                    continue
                value = cbor2.loads(raw)
                entity = self._owners[owner]
                self.entities[entity].cbor[key] = value
                self.received.append((entity, key, value))
            self._last = props
            header = packet.header
            waiters = [
                future
                for future, timer in self._waiters.items()
                if timer is None
                or header.clock_id != timer.clock_id
                or header.epoch != timer.epoch
                or header.time_ns >= timer.next_ns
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
            members = [self.entities[entity] for entity in self._members.get(robot, ())]
            return [item.path.removeprefix(f"{robot}/") for item in members], np.asarray(
                [item.joint for item in members], dtype=np.float64
            ).reshape(-1, JOINT_WIDTH)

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

    def action(
        self, target: "JointTargets", *, valid_for_ns: int = COMMAND_VALIDITY_NS
    ) -> ActionCommand:
        """Schedule measured-device control on the current simulation clock."""
        with self.lock:
            state = self._mirrored.current
            if state is None:
                raise RuntimeError("joint commands need a complete acquisition")
            header = state.header
            self._sequence += 1
            joints = [self._joint_ids[f"{target.entity}/{name}"] for name in target.names]
            rows = [
                JointCommand(
                    interface_name=name,
                    joint_ids_length=len(joints),
                    joint_ids=joints,
                    values_length=len(values),
                    values=values,
                )
                for name, values in _interface_values(target, len(joints))
            ]
            return ActionCommand(
                header=SampleHeader(
                    clock_id=header.clock_id,
                    epoch=header.epoch,
                    time_ns=header.time_ns,
                    source_id=hashed_id(f"{target.entity}/{self._source}"),
                    sequence=self._sequence,
                    frame_id=target.entity,
                ),
                based_on_time_ns=header.time_ns,
                apply_at_ns=header.time_ns,
                valid_until_ns=header.time_ns + valid_for_ns,
                joint_commands_length=len(rows),
                joint_commands=rows,
            )


@dataclass(frozen=True)
class JointTargets:
    """Device-local, before resolving a mount's named joints into ROS interfaces."""

    entity: str
    names: tuple[str, ...]
    position: tuple[float, ...] | None = None
    velocity: tuple[float, ...] | None = None
    effort: tuple[float, ...] | None = None
    kp: tuple[float, ...] | None = None
    kd: tuple[float, ...] | None = None


def _interface_values(target: JointTargets, count: int) -> list[tuple[str, list[float]]]:
    rows = []
    for field_name in ("position", "velocity", "effort", "kp", "kd"):
        values = getattr(target, field_name)
        if values is not None:
            if len(values) != count or not np.isfinite(values).all():
                raise ValueError(f"{field_name} requires one finite value per joint")
            rows.append((field_name, list(values)))
    return rows


def named_interfaces(target: JointTargets, names: list[str]) -> list[NamedJointCommand]:
    """One backend JointCommand per interface ``target`` sets, addressed to the joints at ``names``."""
    return [
        NamedJointCommand(
            interface_name=name,
            joint_names_length=len(names),
            joint_names=list(names),
            values_length=len(values),
            values=values,
        )
        for name, values in _interface_values(target, len(names))
    ]
