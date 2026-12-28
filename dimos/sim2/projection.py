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
Those row indices stay local to the observation; actions use canonical names.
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
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import WorldMirror, body_rows
from dimos.types.timestamped import Timestamped

WORLD = 0
ROBOT = "robot"
ODOM_FRAME = "odom_frame"
LAYOUT = "hardware_layout"
ACQUIRED = "acquired_at_ns"


def property_row(entity: str, key: str, value: Any) -> CborObservation:
    raw = cbor2.dumps(value)
    return CborObservation(entity_id=entity, key=key, value=raw, value_length=len(raw))


def wall_stamp_ns(sample: WorldState) -> int | None:
    """Return the host timestamp recorded by the physics owner, if present."""
    for prop in sample.cbor_observations:
        if prop.entity_id == "world" and prop.key == ACQUIRED:
            return int(cbor2.loads(bytes(prop.value)))
    return None


def wall_stamp(sample: WorldState) -> float | None:
    ns = wall_stamp_ns(sample)
    return None if ns is None else ns / 1e9


def acquisition_stamp(sample: WorldState) -> float:
    """Public sensor and TF time. Legacy recordings only have simulation time."""
    stamp = wall_stamp(sample)
    return sample.header.time_ns / 1e9 if stamp is None else stamp


T = TypeVar("T", bound=Timestamped)


def public_measurement(sample: WorldState, measurement: T) -> T:
    """Relabel a reading without changing the cached control sample or redrawing noise."""
    public = copy(measurement)
    public.ts = acquisition_stamp(sample)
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
        self._paths: dict[str, str] = {}
        self._owners: dict[str, int] = {}
        self._layout: bytes | None = None
        self._last: dict[tuple[str, str], bytes] = {}
        self._sequence = 0
        self._source = uuid.uuid4().hex

    def subscribe(self, stream: Any, snapshot: Callable[[], WorldState]) -> None:
        self._mirrored = WorldMirror(snapshot)
        stream.subscribe(self.apply)

    def on_frame(self, listener: Callable[["DeviceState"], None]) -> None:
        self._listeners.append(listener)

    def _index(self, packet: WorldState, layout: bytes) -> None:
        self.entities = {WORLD: Entity("world")}
        self.ids = {"world": WORLD}
        self._body_indices.clear()
        self._joint_indices.clear()
        self._members.clear()
        self._owners = {"world": WORLD}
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
            self.ids[name] = self._owners[packet.body_ids[body]] = i
            self._body_indices[i] = body
            self._members[name] = []
            for joint in joint_ids:
                canonical = packet.joint_truth.name[joint]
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
            props = {(it.entity_id, it.key): bytes(it.value) for it in packet.cbor_observations}
            layout = props.pop(("world", LAYOUT))
            if (
                previous is None
                or layout != self._layout
                or previous.model_revision != packet.model_revision
                or previous.body_ids != packet.body_ids
                or previous.joint_truth.name != packet.joint_truth.name
            ):
                self._index(packet, layout)
            stamp = int(cbor2.loads(props.pop(("world", ACQUIRED))))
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
            joints = packet.joint_truth
            values = np.column_stack((joints.position, joints.velocity, joints.effort))
            for i, index in self._joint_indices.items():
                self.entities[i].joint = values[index]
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
                if timer is None or h.epoch != timer.epoch or h.time_ns >= timer.next_ns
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

    def action(self, target: "JointTargets", *, valid_for_ns: int = 100_000_000) -> ActionCommand:
        """Schedule measured-device control on the current simulation clock."""
        with self.lock:
            state = self._mirrored.current
            if state is None:
                raise RuntimeError("joint commands need a complete acquisition")
            h = state.header
            self._sequence += 1
            names = [self._paths[f"{target.entity}/{name}"] for name in target.names]
            rows = interfaces(target, names)
            return ActionCommand(
                header=SampleHeader(
                    clock_id=h.clock_id,
                    epoch=h.epoch,
                    time_ns=h.time_ns,
                    source_id=f"{target.entity}/{self._source}",
                    sequence=self._sequence,
                    frame_id=target.entity,
                ),
                based_on_time_ns=h.time_ns,
                apply_at_ns=h.time_ns,
                valid_until_ns=h.time_ns + valid_for_ns,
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


def interfaces(target: JointTargets, names: list[str]) -> list[JointCommand]:
    rows = []
    for field_name in ("position", "velocity", "effort", "kp", "kd"):
        values = getattr(target, field_name)
        if values is not None:
            if len(values) != len(names) or not np.isfinite(values).all():
                raise ValueError(f"{field_name} requires one finite value per joint")
            rows.append(
                JointCommand(
                    interface_name=field_name,
                    joint_names_length=len(names),
                    joint_names=names,
                    values_length=len(names),
                    values=list(values),
                )
            )
    return rows
