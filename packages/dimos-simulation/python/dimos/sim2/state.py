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

"""One state format for independent acquisitions and bandwidth-limited readers.

Sensors subscribe to the complete observations stream. A reader of the optional
changes stream keeps a WorldMirror and supplies SimModule.snapshot for recovery.
The base is the *published* sequence, independent of the physics/acquisition rates.
"""

from collections.abc import Callable, Sequence
from functools import lru_cache
from hashlib import sha256
from typing import TypeAlias, TypeVar

import cbor2
import numpy as np
from numpy.typing import ArrayLike, NDArray

from dimos.msgs.raw.geometry_msgs.Accel import Accel
from dimos.msgs.raw.geometry_msgs.Point import Point
from dimos.msgs.raw.geometry_msgs.Pose import Pose
from dimos.msgs.raw.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.raw.geometry_msgs.Twist import Twist
from dimos.msgs.raw.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.cbor import validate_cbor_entries

Rows: TypeAlias = NDArray[np.float64]
BODY_WIDTH = 19
POSITION = slice(0, 3)
ORIENTATION = slice(3, 7)
LINEAR_VELOCITY = slice(7, 10)
ANGULAR_VELOCITY = slice(10, 13)
LINEAR_ACCELERATION = slice(13, 16)
ANGULAR_ACCELERATION = slice(16, 19)


WORLD = 0


def _digest_id(text: str) -> int:
    return int.from_bytes(sha256(text.encode()).digest()[:8], "big", signed=True)


@lru_cache
def source_id(name: str) -> int:
    return _digest_id(name)


def model_revision(scene: str) -> int:
    return _digest_id(scene)


@lru_cache
def entity_id(path: str) -> int:
    """Assign a row ID in our physics backends. Readers use the published path table."""
    return WORLD if path == "world" else _digest_id(path)


@lru_cache
def path_observations(paths: tuple[str, ...]) -> list[CborObservation]:
    """Encode the static part of a complete observation once per layout."""
    result = []
    for path in paths:
        raw = cbor2.dumps(path)
        result.append(
            CborObservation(entity_id=entity_id(path), key="path", value_length=len(raw), value=raw)
        )
    return result


def entity_paths(sample: WorldState) -> dict[int, str]:
    return {p.entity_id: cbor2.loads(p.value) for p in sample.cbor_observations if p.key == "path"}


def timestamp(ns: int) -> Time:
    sec, nsec = divmod(ns, 1_000_000_000)
    return Time(sec=sec, nsec=nsec)


def wall_time_ns(sample: WorldState) -> int:
    return int(sample.timestamp.sec) * 1_000_000_000 + int(sample.timestamp.nsec)


def body_state(path: str, row: ArrayLike) -> BodyState:
    """Convert one backend row in world axes to the typed wire representation."""
    values = np.asarray(row, dtype=np.float64)
    return BodyState(
        entity_id=entity_id(path),
        pose=Pose(position=Point(*values[POSITION]), orientation=Quaternion(*values[ORIENTATION])),
        velocity=Twist(
            linear=Vector3(*values[LINEAR_VELOCITY]), angular=Vector3(*values[ANGULAR_VELOCITY])
        ),
        acceleration=Accel(
            linear=Vector3(*values[LINEAR_ACCELERATION]),
            angular=Vector3(*values[ANGULAR_ACCELERATION]),
        ),
    )


def body_values(bodies: Sequence[BodyState]) -> Rows:
    """Numeric view for vectorized geometry and backend operations."""
    rows = np.empty((len(bodies), BODY_WIDTH), dtype=np.float64)
    for row, body in zip(rows, bodies, strict=True):
        p, q = body.pose.position, body.pose.orientation
        v, w = body.velocity.linear, body.velocity.angular
        a, alpha = body.acceleration.linear, body.acceleration.angular
        row[:] = (
            p.x,
            p.y,
            p.z,
            q.x,
            q.y,
            q.z,
            q.w,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            a.x,
            a.y,
            a.z,
            alpha.x,
            alpha.y,
            alpha.z,
        )
    return rows


def body_rows(state: WorldState) -> Rows:
    return body_values(state.bodies)


def _identity(state: WorldState) -> tuple[int, int]:
    return state.header.source_id, state.model_revision


class EntityIds:
    """The current producer's path table, shared by a reader's acquisitions."""

    def __init__(self) -> None:
        self._identity: tuple[int, int] | None = None
        self.by_id: dict[int, str] = {}
        self.by_path: dict[str, int] = {}

    def learn(self, sample: WorldState) -> None:
        identity = _identity(sample)
        if not sample.incremental and identity != self._identity:
            self.by_id = entity_paths(sample)
            self.by_path = {path: entity for entity, path in self.by_id.items()}
            self._identity = identity


def validate_state(state: WorldState) -> None:
    h = state.header
    if min(h.sequence, h.time_ns, wall_time_ns(state)) < 0:
        raise ValueError("invalid acquisition time or sequence")
    if state.incremental and not 0 <= state.base_sequence < h.sequence:
        raise ValueError("invalid base sequence")
    if len(state.bodies) != state.bodies_length or len(state.joints) != state.joints_length:
        raise ValueError("invalid row count")
    ids = {b.entity_id for b in state.bodies} | {j.entity_id for j in state.joints}
    if len(ids) != len(state.bodies) + len(state.joints):
        raise ValueError("duplicate entity ID")
    if state.cbor_observations_length != len(state.cbor_observations):
        raise ValueError("invalid property count")
    if not state.incremental:
        validate_cbor_entries(state.cbor_observations, {WORLD, *ids})
    bodies = body_rows(state)
    joints = [(j.position, j.velocity, j.effort) for j in state.joints]
    if not np.isfinite(bodies).all() or not np.isfinite(joints).all():
        raise ValueError("nonfinite world state")
    if not np.allclose(np.linalg.norm(bodies[:, ORIENTATION], axis=1), 1, atol=1e-6, rtol=0):
        raise ValueError("invalid body quaternion")


def _packet(
    latest: WorldState,
    bodies: list[BodyState],
    joints: list[JointState],
    properties: list[CborObservation],
    *,
    base: int | None = None,
) -> WorldState:
    return WorldState(
        timestamp=latest.timestamp,
        header=latest.header,
        model_revision=latest.model_revision,
        incremental=base is not None,
        base_sequence=base if base is not None else 0,
        bodies_length=len(bodies),
        bodies=bodies,
        joints_length=len(joints),
        joints=joints,
        cbor_observations_length=len(properties),
        cbor_observations=properties,
    )


def _property_id(prop: CborObservation) -> tuple[int, str]:
    return prop.entity_id, prop.key


def changes_from(previous: WorldState | None, current: WorldState) -> WorldState:
    """Diff complete samples exactly, including acceleration-only and effort-only changes."""
    if current.incremental or (previous is not None and previous.incremental):
        raise ValueError("changes require complete inputs")
    if (
        previous is None
        or _identity(previous) != _identity(current)
        or previous.header.sequence >= current.header.sequence
        or previous.header.time_ns > current.header.time_ns
        or [b.entity_id for b in previous.bodies] != [b.entity_id for b in current.bodies]
        or [j.entity_id for j in previous.joints] != [j.entity_id for j in current.joints]
        or list(map(_property_id, previous.cbor_observations))
        != list(map(_property_id, current.cbor_observations))
    ):
        return current
    changed = np.any(body_rows(previous) != body_rows(current), axis=1)
    bodies = [current.bodies[i] for i in np.flatnonzero(changed)]
    joints = [
        new
        for old, new in zip(previous.joints, current.joints, strict=True)
        if (old.position, old.velocity, old.effort) != (new.position, new.velocity, new.effort)
    ]
    properties = [
        new
        for old, new in zip(previous.cbor_observations, current.cbor_observations, strict=True)
        if old.value != new.value
    ]
    if (len(bodies), len(joints), len(properties)) == (
        current.bodies_length,
        current.joints_length,
        current.cbor_observations_length,
    ):
        return current
    return _packet(current, bodies, joints, properties, base=previous.header.sequence)


_Row = TypeVar("_Row", BodyState, JointState)


def _replace(rows: Sequence[_Row], changes: Sequence[_Row]) -> list[_Row]:
    updates = {row.entity_id: row for row in changes}
    result = [updates.pop(row.entity_id, row) for row in rows]
    if updates:
        raise ValueError(f"unknown row: {next(iter(updates))}")
    return result


class WorldMirror:
    """Fold one ordered changes subscription. Only complete current state is exposed.

    A gap invalidates the baseline even when all row names are known. With no
    snapshot RPC, or on a failed recovery, wait for a compatible full packet.
    Duplicates and messages overtaken by a snapshot produce no acquisition.
    """

    def __init__(self, snapshot: Callable[[], WorldState] | None = None) -> None:
        self._snapshot = snapshot
        self.current: WorldState | None = None
        self.recoveries = 0
        self._latest: SampleHeader | None = None

    def apply(self, packet: WorldState) -> WorldState | None:
        current = self.current
        h = packet.header
        last = self._latest
        # The producer's sequence advances even when simulation time resets.
        # Across a handoff, only the simulation timestamps are comparable.
        if last is not None:
            if h.source_id != last.source_id:
                if h.time_ns <= last.time_ns:
                    return None
            elif h.sequence < last.sequence or (
                h.sequence == last.sequence and current is not None
            ):
                return None
        validate_state(packet)
        self._latest = h
        if not packet.incremental:
            self.current = packet
            return packet
        if (
            current is None
            or _identity(current) != _identity(packet)
            or current.header.sequence != packet.base_sequence
        ):
            self.current = None
            if self._snapshot is None:
                return None
            current = self._snapshot()
            validate_state(current)
            if current.incremental or _identity(current) != _identity(packet):
                return None
            if current.header.sequence >= h.sequence:
                self.current = current
                self._latest = current.header
                self.recoveries += 1
                return current
            if current.header.sequence != packet.base_sequence:
                return None
            self.recoveries += 1
        self.current = None
        bodies = _replace(current.bodies, packet.bodies)
        joints = _replace(current.joints, packet.joints)
        updates = {_property_id(prop): prop for prop in packet.cbor_observations}
        if len(updates) != len(packet.cbor_observations):
            raise ValueError("duplicate property update")
        properties = [updates.pop(_property_id(old), old) for old in current.cbor_observations]
        if updates:
            raise ValueError("unknown property update")
        result = _packet(packet, bodies, joints, properties)
        validate_state(result)
        self.current = result
        return result
