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
Entities are int64 ids the producer assigns (0 is the world); every complete packet names
each one with a "path" CborObservation, which a mirror keeps across change packets.
"""

from collections.abc import Callable, Iterable, Sequence
from functools import lru_cache
from hashlib import sha256
from typing import Any, TypeAlias

import cbor2
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.world_msgs.WorldState import (
    BODY_DTYPE,
    JOINT_DTYPE,
    Records,
    WorldState,
    records,
)
from dimos.sim2.cbor import NamedCbor, validate_cbor_entries

# The row slices are re-exported here, beside the rows they index.
from dimos.sim2.constants import (
    ANGULAR_ACCELERATION as ANGULAR_ACCELERATION,
    ANGULAR_VELOCITY as ANGULAR_VELOCITY,
    ENTITY_PATH_CACHE,
    ID_BYTES,
    LINEAR_ACCELERATION as LINEAR_ACCELERATION,
    LINEAR_VELOCITY as LINEAR_VELOCITY,
    NAMING_CACHE,
    NS_PER_SECOND,
    ORIENTATION as ORIENTATION,
    POSITION as POSITION,
    UNIT_QUATERNION_TOLERANCE,
)

Rows: TypeAlias = NDArray[np.float64]
BODY_WIDTH = ANGULAR_ACCELERATION.stop
# A joint row's values, in order.
JOINT_FIELDS = ("position", "velocity", "effort")
JOINT_WIDTH = len(JOINT_FIELDS)
# The entity id of the world itself.
WORLD_ID = 0
# The CborObservation key that names an entity (a CBOR text string), in every complete packet.
PATH = "path"
# The path a producer gives the world itself (its id is WORLD_ID).
WORLD_PATH = "world"


def hashed_id(text: str) -> int:
    """A name as a header id: the first 8 bytes of its UTF-8 sha256, as a big-endian signed int64."""
    return int.from_bytes(sha256(text.encode()).digest()[:ID_BYTES], "big", signed=True)


def measured_ns(state: WorldState) -> int:
    """The Unix time ``state`` was measured, in nanoseconds."""
    return int(state.timestamp.sec) * NS_PER_SECOND + int(state.timestamp.nsec)


def unix_time(ns: int) -> Time:
    """``ns`` Unix nanoseconds as a std_msgs.Time."""
    sec, nsec = divmod(ns, NS_PER_SECOND)
    return Time(sec=sec, nsec=nsec)


def _wire(rows: Sequence[Any], dtype: np.dtype) -> np.ndarray:
    if isinstance(rows, Records):
        return rows.records
    return records(dtype, [row.entity_id for row in rows], _row_values(rows, dtype))


def _body_values(row: BodyState) -> list[float]:
    pose, twist, accel = row.pose, row.velocity, row.acceleration
    position, orientation = pose.position, pose.orientation
    values = [
        position.x,
        position.y,
        position.z,
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    ]
    for vector in (twist.linear, twist.angular, accel.linear, accel.angular):
        values += [vector.x, vector.y, vector.z]
    return values


def _row_values(rows: Sequence[Any], dtype: np.dtype) -> Rows:
    if dtype == JOINT_DTYPE:
        values = [(row.position, row.velocity, row.effort) for row in rows]
        return np.asarray(values, dtype=np.float64).reshape(-1, JOINT_WIDTH)
    return np.asarray([_body_values(row) for row in rows], dtype=np.float64).reshape(-1, BODY_WIDTH)


def _values(rows: Sequence[Any], dtype: np.dtype, count: int) -> Rows:
    if count != len(rows):
        raise ValueError("invalid row count")
    wire = _wire(rows, dtype)
    return np.asarray(
        wire.view(">f8").reshape(len(wire), dtype.itemsize // 8)[:, 1:], dtype=np.float64
    )


def body_ids(state: WorldState) -> list[int]:
    """Each body row's entity id, in order."""
    return [int(entity) for entity in _wire(state.bodies, BODY_DTYPE)["entity_id"]]


def joint_ids(state: WorldState) -> list[int]:
    """Each joint row's entity id, in order."""
    return [int(entity) for entity in _wire(state.joints, JOINT_DTYPE)["entity_id"]]


def body_rows(state: WorldState) -> Rows:
    """Pose, twist and acceleration without gravity in body order, in world axes."""
    return _values(state.bodies, BODY_DTYPE, state.bodies_length)


def joint_rows(state: WorldState) -> Rows:
    """Position, velocity and effort in joint order."""
    return _values(state.joints, JOINT_DTYPE, state.joints_length)


@lru_cache(maxsize=ENTITY_PATH_CACHE)
def _path(raw: bytes) -> str:
    path = cbor2.loads(raw)
    if not isinstance(path, str) or not path:
        raise ValueError("an entity path is a nonempty CBOR text string")
    return path


def entity_paths(state: WorldState) -> dict[int, str]:
    """Each named entity's id -> its path, from the packet's "path" observations."""
    return {
        prop.entity_id: _path(bytes(prop.value))
        for prop in state.cbor_observations
        if prop.key == PATH
    }


def entity_ids(state: WorldState) -> dict[str, int]:
    """Each named entity's path -> its id."""
    return {path: entity for entity, path in entity_paths(state).items()}


def _named(ids: Iterable[int], paths: dict[int, str]) -> list[str]:
    try:
        return [paths[entity] for entity in ids]
    except KeyError as exc:
        raise ValueError(f"entity {exc.args[0]} has no path") from exc


def body_names(state: WorldState) -> list[str]:
    """The path of each body row, in order."""
    return _named(body_ids(state), entity_paths(state))


def joint_names(state: WorldState) -> list[str]:
    """The path of each joint row, in order."""
    return _named(joint_ids(state), entity_paths(state))


@lru_cache(maxsize=NAMING_CACHE)
def naming(paths: tuple[str, ...]) -> tuple[dict[str, int], tuple[CborObservation, ...]]:
    """A producer's ids for ``paths`` (1, 2, ... in order) and the "path" observations naming them."""
    ids = {path: entity for entity, path in enumerate(paths, start=WORLD_ID + 1)}
    if len(ids) != len(paths):
        raise ValueError("duplicate entity path")
    return ids, tuple(_path_row(entity, path) for path, entity in ids.items())


def _path_row(entity: int, path: str) -> CborObservation:
    raw = cbor2.dumps(path)
    return CborObservation(entity_id=entity, key=PATH, value=raw, value_length=len(raw))


def _identity(state: WorldState) -> tuple[int, int]:
    return state.header.source_id, state.model_revision


def validate_state(state: WorldState) -> None:
    """Validate detached numeric data before it can become a reader's baseline."""
    header = state.header
    if (
        not header.source_id
        or not state.model_revision
        or min(header.sequence, header.time_ns, measured_ns(state)) < 0
    ):
        raise ValueError("invalid acquisition identity")
    if state.incremental and not 0 <= state.base_sequence < header.sequence:
        raise ValueError("invalid base sequence")
    rows = (*body_ids(state), *joint_ids(state))
    if WORLD_ID in rows or len(set(rows)) != len(rows):
        raise ValueError("world, duplicate or shared row id")
    if state.cbor_observations_length != len(state.cbor_observations):
        raise ValueError("invalid property count")
    if not state.incremental:
        paths = entity_paths(state)
        if len(set(paths.values())) != len(paths):
            raise ValueError("duplicate entity path")
        if not set(rows) <= paths.keys():
            raise ValueError("every body and joint of a complete packet needs its path")
        validate_cbor_entries(state.cbor_observations, {WORLD_ID, *rows, *paths})
    bodies, joints = body_rows(state), joint_rows(state)
    if not np.isfinite(bodies).all() or not np.isfinite(joints).all():
        raise ValueError("nonfinite world state")
    if not np.allclose(
        np.linalg.norm(bodies[:, ORIENTATION], axis=1), 1, atol=UNIT_QUATERNION_TOLERANCE, rtol=0
    ):
        raise ValueError("invalid body quaternion")


def world_state(
    latest: WorldState,
    body_entities: Sequence[int],
    bodies: Rows,
    joint_entities: Sequence[int],
    joints: Rows,
    properties: list[CborObservation],
    *,
    base: int | None = None,
) -> WorldState:
    """A packet stamped as ``latest`` holding these rows; a change packet when ``base`` is given."""
    return WorldState(
        timestamp=latest.timestamp,
        header=latest.header,
        model_revision=latest.model_revision,
        incremental=base is not None,
        base_sequence=base if base is not None else 0,
        bodies_length=len(body_entities),
        bodies=Records[BodyState](records(BODY_DTYPE, body_entities, bodies), BodyState),
        joints_length=len(joint_entities),
        joints=Records[JointState](records(JOINT_DTYPE, joint_entities, joints), JointState),
        cbor_observations_length=len(properties),
        cbor_observations=properties,
    )


def named_world_state(
    latest: WorldState,
    bodies: Sequence[str],
    body_values: Rows,
    joints: Sequence[str] = (),
    joint_values: Rows | None = None,
    properties: Iterable[NamedCbor] = (),
    *,
    entities: Sequence[str] | None = None,
) -> WorldState:
    """A complete packet stamped as ``latest``, its rows and properties given by path ("world" for the world); the ids are a producer's for ``entities`` (default: the bodies, then the joints)."""
    ids, paths = naming(tuple((*bodies, *joints) if entities is None else entities))
    ids = {WORLD_PATH: WORLD_ID, **ids}
    try:
        rows = [
            CborObservation(
                entity_id=ids[prop.entity_id],
                key=prop.key,
                value_length=prop.value_length,
                value=prop.value,
            )
            for prop in properties
        ]
        return world_state(
            latest,
            [ids[body] for body in bodies],
            body_values,
            [ids[joint] for joint in joints],
            np.zeros((0, JOINT_WIDTH)) if joint_values is None else joint_values,
            [*paths, *rows],
        )
    except KeyError as exc:
        raise ValueError(f"not one of the producer's entities: {exc.args[0]}") from exc


def _property_id(prop: CborObservation) -> tuple[int, str]:
    return prop.entity_id, prop.key


def changes_from(previous: WorldState | None, current: WorldState) -> WorldState:
    """Diff complete samples exactly, including acceleration-only and effort-only changes."""
    if current.incremental or (previous is not None and previous.incremental):
        raise ValueError("changes require complete inputs")
    if (
        previous is None
        or _identity(previous) != _identity(current)
        or body_ids(previous) != body_ids(current)
        or joint_ids(previous) != joint_ids(current)
        or list(map(_property_id, previous.cbor_observations))
        != list(map(_property_id, current.cbor_observations))
        or previous.header.sequence >= current.header.sequence
    ):
        return current
    bodies = body_rows(current)
    joints = joint_rows(current)
    changed_bodies = np.flatnonzero(np.any(body_rows(previous) != bodies, axis=1))
    changed_joints = np.flatnonzero(np.any(joint_rows(previous) != joints, axis=1))
    # By encoded bytes, as a contact reading repeats over physics steps: no decoding, no precision lost.
    properties = [
        new
        for old, new in zip(previous.cbor_observations, current.cbor_observations, strict=True)
        if old.value != new.value
    ]
    if (
        changed_bodies.size == len(bodies)
        and changed_joints.size == len(joints)
        and len(properties) == len(current.cbor_observations)
    ):
        return current
    bodies_now, joints_now = body_ids(current), joint_ids(current)
    return world_state(
        current,
        [bodies_now[row] for row in changed_bodies],
        bodies[changed_bodies],
        [joints_now[row] for row in changed_joints],
        joints[changed_joints],
        properties,
        base=previous.header.sequence,
    )


def _replace(rows: Rows, ids: list[int], updates: Rows, changed: list[int]) -> Rows:
    result = rows.copy()
    indices = {entity: index for index, entity in enumerate(ids)}
    try:
        result[[indices[entity] for entity in changed]] = updates
    except KeyError as exc:
        raise ValueError(f"unknown row: {exc.args[0]}") from exc
    return result


class WorldMirror:
    """Fold one ordered changes subscription. Only complete current state is exposed.

    A gap invalidates the baseline even when all row ids are known. With no
    snapshot RPC, or on a failed recovery, wait for a compatible full packet.
    Duplicates and messages overtaken by a snapshot produce no acquisition.
    A restarted simulator numbers its packets again: call restart() when its run starts.
    """

    def __init__(self, snapshot: Callable[[], WorldState] | None = None) -> None:
        self._snapshot = snapshot
        self.current: WorldState | None = None
        self.recoveries = 0
        self._latest: tuple[int, int] | None = None
        self._latest_time_ns = -1

    def restart(self) -> None:
        """Forget the baseline and the newest sequence seen, as the simulator started over."""
        self.current = None
        self._latest = None
        self._latest_time_ns = -1

    def apply(self, packet: WorldState) -> WorldState | None:
        current = self.current
        header = packet.header
        # The newest sequence is kept even through a gap, so a late keyframe cannot bring back state from before it.
        stamp = header.source_id, header.sequence
        if self._latest is not None:
            # A handoff restarts sequence numbers, but simulation time stays ordered across sources.
            if header.source_id != self._latest[0] and header.time_ns <= self._latest_time_ns:
                return None
            if header.source_id == self._latest[0] and (
                header.sequence < self._latest[1] or (stamp == self._latest and current is not None)
            ):
                return None
        validate_state(packet)
        self._latest = stamp
        self._latest_time_ns = header.time_ns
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
            if current.header.sequence >= header.sequence:
                self.current = current
                self._latest = header.source_id, current.header.sequence
                self._latest_time_ns = current.header.time_ns
                self.recoveries += 1
                return current
            if current.header.sequence != packet.base_sequence:
                return None
            self.recoveries += 1
        self.current = None
        bodies = _replace(
            body_rows(current), body_ids(current), body_rows(packet), body_ids(packet)
        )
        joints = _replace(
            joint_rows(current), joint_ids(current), joint_rows(packet), joint_ids(packet)
        )
        updates = {_property_id(prop): prop for prop in packet.cbor_observations}
        if len(updates) != len(packet.cbor_observations):
            raise ValueError("duplicate property update")
        properties = [updates.pop(_property_id(old), old) for old in current.cbor_observations]
        if updates:
            raise ValueError("unknown property update")
        result = world_state(
            packet, body_ids(current), bodies, joint_ids(current), joints, properties
        )
        validate_state(result)
        self.current = result
        return result
