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
from pydantic import BaseModel, Field

from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import (
    BODY_DTYPE,
    JOINT_DTYPE,
    Records,
    WorldState,
)
from dimos.sim2.cbor import NamedCbor, RememberedObservations, validate_cbor_entries

# The row slices are re-exported here, beside the rows they index.
from dimos.sim2.constants import (
    ANGULAR_ACCELERATION as ANGULAR_ACCELERATION,
    ANGULAR_VELOCITY as ANGULAR_VELOCITY,
    ID_BYTES,
    LINEAR_ACCELERATION as LINEAR_ACCELERATION,
    LINEAR_VELOCITY as LINEAR_VELOCITY,
    NS_PER_SECOND,
    ORIENTATION as ORIENTATION,
    PATH,
    POSITION as POSITION,
    UNIT_QUATERNION_TOLERANCE,
    WORLD_ID,
    WORLD_PATH,
)

Rows: TypeAlias = NDArray[np.float64]
BODY_WIDTH = ANGULAR_ACCELERATION.stop
# A joint row's values, in order.
JOINT_FIELDS = ("position", "velocity", "effort")
JOINT_WIDTH = len(JOINT_FIELDS)


def hashed_id(text: str) -> int:
    """A name as a numeric id: the first 8 bytes of its UTF-8 sha256, as a big-endian signed int64."""
    return int.from_bytes(sha256(text.encode()).digest()[:ID_BYTES], "big", signed=True)


def measured_ns(state: WorldState | SimActions) -> int:
    """The Unix time ``state`` was measured or sent, in nanoseconds."""
    return int(state.timestamp.sec) * NS_PER_SECOND + int(state.timestamp.nsec)


def unix_time(ns: int) -> Time:
    """``ns`` Unix nanoseconds as a std_msgs.Time."""
    sec, nsec = divmod(ns, NS_PER_SECOND)
    return Time(sec=sec, nsec=nsec)


def records(dtype: np.dtype, ids: Sequence[int], values: np.ndarray) -> np.ndarray:
    """Wire rows of ``dtype`` (BODY_DTYPE or JOINT_DTYPE): each id followed by its row of ``values``."""
    rows = np.empty(len(ids), dtype)
    rows.view(">f8").reshape(len(ids), dtype.itemsize // 8)[:, 1:] = values
    rows["entity_id"] = ids
    return rows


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


class StateCacheConfig(BaseModel):
    """How much a WorldState producer or reader remembers between packets, so a steady stream decodes and checks each thing once."""

    # Entity paths remembered decoded: raise it above the entity count of the largest scene read, or paths are decoded again every packet.
    entity_paths: int = Field(default=65536, ge=0)
    # Producers whose path naming is remembered: a world has one physics producer, plus a few on a handoff; raise it if more share a topic.
    namings: int = Field(default=8, ge=0)
    # Valid CBOR observations remembered: raise it if a world sends more distinct small observations a packet than this.
    observations: int = Field(default=32, ge=0)
    # CBOR observations larger than this many bytes are checked every time; with observations, it bounds the memory (2 MiB by default).
    observation_bytes: int = Field(default=64 * 1024, ge=0)


class StateCaches:
    """The memo of one producer or reader, sized by its StateCacheConfig."""

    def __init__(self, config: StateCacheConfig | None = None) -> None:
        sizes = config or StateCacheConfig()
        self.path = lru_cache(maxsize=sizes.entity_paths)(_path)
        self.naming = lru_cache(maxsize=sizes.namings)(_naming)
        self.observations = RememberedObservations(sizes.observations, sizes.observation_bytes)


def _path(raw: bytes) -> str:
    path = cbor2.loads(raw)
    if not isinstance(path, str) or not path:
        raise ValueError("an entity path is a nonempty CBOR text string")
    return path


def entity_paths(state: WorldState, caches: StateCaches | None = None) -> dict[int, str]:
    """Each named entity's id -> its path, from the packet's "path" observations."""
    decode = _path if caches is None else caches.path
    return {
        prop.entity_id: decode(bytes(prop.value))
        for prop in state.cbor_observations
        if prop.key == PATH
    }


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


def naming(
    paths: tuple[str, ...], caches: StateCaches | None = None
) -> tuple[dict[str, int], tuple[CborObservation, ...]]:
    """A producer's ids for ``paths`` (1, 2, ... in order) and the "path" observations naming them."""
    return _naming(paths) if caches is None else caches.naming(paths)


def _naming(paths: tuple[str, ...]) -> tuple[dict[str, int], tuple[CborObservation, ...]]:
    ids = {path: entity for entity, path in enumerate(paths, start=WORLD_ID + 1)}
    if len(ids) != len(paths):
        raise ValueError("duplicate entity path")
    return ids, tuple(_path_row(entity, path) for path, entity in ids.items())


def _path_row(entity: int, path: str) -> CborObservation:
    raw = cbor2.dumps(path)
    return CborObservation(entity_id=entity, key=PATH, value=raw, value_length=len(raw))


def validate_state(state: WorldState, caches: StateCaches | None = None) -> None:
    """Validate detached numeric data before it can become a reader's baseline."""
    if not state.model_revision or min(state.sequence, measured_ns(state)) < 0:
        raise ValueError("invalid acquisition identity")
    if state.incremental and not 0 <= state.base_sequence < state.sequence:
        raise ValueError("invalid base sequence")
    rows = (*body_ids(state), *joint_ids(state))
    if WORLD_ID in rows or len(set(rows)) != len(rows):
        raise ValueError("world, duplicate or shared row id")
    if state.cbor_observations_length != len(state.cbor_observations):
        raise ValueError("invalid property count")
    if not state.incremental:
        paths = entity_paths(state, caches)
        if len(set(paths.values())) != len(paths):
            raise ValueError("duplicate entity path")
        if not set(rows) <= paths.keys():
            raise ValueError("every body and joint of a complete packet needs its path")
        # "path" observations were decoded (and so checked) just above, one per entity; checking each again cost a scene with hundreds of bodies a millisecond a packet.
        named = [prop for prop in state.cbor_observations if prop.key == PATH]
        if len(named) != len(paths):
            raise ValueError("duplicate entity/key in CBOR entries")
        if any(prop.value_length != len(prop.value) for prop in named):
            raise ValueError("CBOR byte count mismatch")
        validate_cbor_entries(
            [prop for prop in state.cbor_observations if prop.key != PATH],
            {WORLD_ID, *rows, *paths},
            None if caches is None else caches.observations,
        )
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
        sequence=latest.sequence,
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
    caches: StateCaches | None = None,
) -> WorldState:
    """A complete packet stamped as ``latest``, its rows and properties given by path ("world" for the world); the ids are a producer's for ``entities`` (default: the bodies, then the joints)."""
    ids, paths = naming(tuple((*bodies, *joints) if entities is None else entities), caches)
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


def changes_from(previous: WorldState | None, current: WorldState) -> WorldState:
    """Diff complete samples exactly, including acceleration-only and effort-only changes."""
    if current.incremental or (previous is not None and previous.incremental):
        raise ValueError("changes require complete inputs")
    bodies_now, joints_now = body_ids(current), joint_ids(current)
    if (
        previous is None
        # Sims are namespaced by topic, so two sims never share one model_revision.
        or previous.model_revision != current.model_revision
        or body_ids(previous) != bodies_now
        or joint_ids(previous) != joints_now
        or [(prop.entity_id, prop.key) for prop in previous.cbor_observations]
        != [(prop.entity_id, prop.key) for prop in current.cbor_observations]
        or previous.sequence >= current.sequence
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
    return world_state(
        current,
        [bodies_now[row] for row in changed_bodies],
        bodies[changed_bodies],
        [joints_now[row] for row in changed_joints],
        joints[changed_joints],
        properties,
        base=previous.sequence,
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

    def __init__(
        self, snapshot: Callable[[], WorldState] | None = None, caches: StateCaches | None = None
    ) -> None:
        self._snapshot = snapshot
        self._caches = caches or StateCaches()
        self.current: WorldState | None = None
        self._latest: int | None = None

    def restart(self) -> None:
        """Forget the baseline and the newest sequence seen, as the simulator started over."""
        self.current = None
        self._latest = None

    def apply(self, packet: WorldState) -> WorldState | None:
        current = self.current
        # One producer per topic, so only its sequence can duplicate or reorder a packet.
        if self._latest is not None and (
            packet.sequence < self._latest
            or (packet.sequence == self._latest and current is not None)
        ):
            return None
        validate_state(packet, self._caches)
        self._latest = packet.sequence
        if not packet.incremental:
            self.current = packet
            return packet
        if (
            current is None
            or current.model_revision != packet.model_revision
            or current.sequence != packet.base_sequence
        ):
            self.current = None
            if self._snapshot is None:
                return None
            current = self._snapshot()
            validate_state(current, self._caches)
            if current.incremental or current.model_revision != packet.model_revision:
                return None
            if current.sequence >= packet.sequence:
                self.current = current
                self._latest = current.sequence
                return current
            if current.sequence != packet.base_sequence:
                return None
        self.current = None
        current_bodies, current_joints = body_ids(current), joint_ids(current)
        bodies = _replace(body_rows(current), current_bodies, body_rows(packet), body_ids(packet))
        joints = _replace(
            joint_rows(current), current_joints, joint_rows(packet), joint_ids(packet)
        )
        updates = {(prop.entity_id, prop.key): prop for prop in packet.cbor_observations}
        if len(updates) != len(packet.cbor_observations):
            raise ValueError("duplicate property update")
        properties = [
            updates.pop((old.entity_id, old.key), old) for old in current.cbor_observations
        ]
        if updates:
            raise ValueError("unknown property update")
        result = world_state(packet, current_bodies, bodies, current_joints, joints, properties)
        validate_state(result, self._caches)
        self.current = result
        return result
