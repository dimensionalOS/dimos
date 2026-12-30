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
Those row indices stay local to the observation.
"""

from collections.abc import Callable
from dataclasses import dataclass, field
from threading import RLock
from typing import Any

import cbor2
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    PATH,
    WORLD_ID,
    WORLD_PATH,
    WorldMirror,
    body_ids,
    body_rows,
    entity_paths,
    joint_ids,
    joint_rows,
    measured_ns,
)

WORLD = 0
ROBOT = "robot"
ODOM_FRAME = "odom_frame"
LAYOUT = "hardware_layout"


def property_row(entity: str, key: str, value: Any) -> NamedCbor:
    """A backend's property of the entity at path ``entity`` ("world" for the world)."""
    return NamedCbor(entity, key, cbor2.dumps(value))


@dataclass
class Entity:
    path: str
    cbor: dict[str, Any] = field(default_factory=dict)
    pose: NDArray[np.float64] | None = None
    velocity: NDArray[np.float64] | None = None
    acceleration: NDArray[np.float64] | None = None
    ts: int = 0
    joint: NDArray[np.float64] | None = None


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
        self._listeners: list[Callable[[DeviceState], None]] = []
        self._body_indices: dict[int, int] = {}
        self._joint_indices: dict[int, int] = {}
        self._owners: dict[int, int] = {}
        self._layout: bytes | None = None
        self._names: dict[tuple[int, str], bytes] = {}
        self._last: dict[tuple[int, str], bytes] = {}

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
        self._owners = {WORLD_ID: WORLD}
        self._last.clear()
        paths = entity_paths(packet)
        bodies, joints = body_ids(packet), joint_ids(packet)
        for name, body, joint_rows_of_body, robot, odom in cbor2.loads(layout):
            body_entity = len(self.entities)
            entry = Entity(name)
            if robot:
                entry.cbor[ROBOT] = True
            if odom is not None:
                entry.cbor[ODOM_FRAME] = odom
            self.entities[body_entity] = entry
            self.ids[name] = self._owners[bodies[body]] = body_entity
            self._body_indices[body_entity] = body
            for joint in joint_rows_of_body:
                canonical = paths[joints[joint]]
                path = (
                    canonical
                    if robot and canonical.startswith(f"{name}/")
                    else f"{name}/{canonical}"
                )
                if path not in self.ids:
                    joint_entity = len(self.entities)
                    self.entities[joint_entity] = Entity(path)
                    self.ids[path] = joint_entity
                    self._joint_indices[joint_entity] = joint
                # A joint owns its own properties, as validate_state accepts.
                self._owners[joints[joint]] = self.ids[path]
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
                        for row, body in enumerate(body_ids(packet))
                    ]
                )
            names = {key: props.pop(key) for key in [key for key in props if key[1] == PATH]}
            if (
                previous is None
                or layout != self._layout
                or names != self._names
                or previous.model_revision != packet.model_revision
                or body_ids(previous) != body_ids(packet)
                or joint_ids(previous) != joint_ids(packet)
            ):
                self._index(packet, layout)
                self._names = names
            stamp = measured_ns(packet)
            self.time = stamp / NS_PER_SECOND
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
        for listener in self._listeners:
            listener(self)

    def due(self, timer: Acquisition) -> bool:
        """Whether the current sample is due for ``timer``, on its simulation header."""
        with self.lock:
            sample = self._mirrored.current
            return sample is not None and timer.due(sample.header)

    def restart(self) -> None:
        """Start over with the simulator's next run, which numbers its packets again."""
        with self.lock:
            self._mirrored.restart()
