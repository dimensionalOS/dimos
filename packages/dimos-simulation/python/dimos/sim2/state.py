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
import secrets
from typing import TypeAlias

import cbor2
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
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


def random_clock_id() -> int:
    """A new clock's SampleHeader.clock_id: a random int64."""
    return int.from_bytes(secrets.token_bytes(ID_BYTES), "big", signed=True)


def body_rows(state: WorldState) -> Rows:
    """Pose, twist and acceleration without gravity in body_ids order, in world axes."""
    count = len(state.body_ids)
    if state.body_ids_length != count or state.body_values_length != count * BODY_WIDTH:
        raise ValueError("invalid body row count")
    return np.asarray(state.body_values, dtype=np.float64).reshape(count, BODY_WIDTH)


def joint_rows(state: WorldState) -> Rows:
    """Position, velocity and effort in joint_ids order."""
    count = len(state.joint_ids)
    if state.joint_ids_length != count or state.joint_values_length != count * JOINT_WIDTH:
        raise ValueError("invalid joint row count")
    return np.asarray(state.joint_values, dtype=np.float64).reshape(count, JOINT_WIDTH)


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
    """The path of each body row, in body_ids order."""
    return _named(state.body_ids, entity_paths(state))


def joint_names(state: WorldState) -> list[str]:
    """The path of each joint row, in joint_ids order."""
    return _named(state.joint_ids, entity_paths(state))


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


class EntityIds:
    """A command producer's path -> id map, learned from the complete packets of the world it commands."""

    def __init__(self) -> None:
        self.ids: dict[str, int] = {}
        self._identity: tuple[int, int, int, int] | None = None

    def learn(self, state: WorldState) -> None:
        """Take the ids of ``state``'s producer, once per (clock, epoch, source, model revision)."""
        if not state.incremental and _identity(state) != self._identity:
            self.ids = entity_ids(state)
            self._identity = _identity(state)

    def resolve(self, paths: Iterable[str]) -> list[int] | None:
        """The ids of ``paths``, or None before a packet naming all of them."""
        try:
            return [self.ids[path] for path in paths]
        except KeyError:
            return None


def _identity(state: WorldState) -> tuple[int, int, int, int]:
    header = state.header
    return header.clock_id, header.epoch, header.source_id, state.model_revision


def validate_state(state: WorldState) -> None:
    """Validate detached numeric data before it can become a reader's baseline."""
    header = state.header
    if (
        not header.clock_id
        or not header.source_id
        or not state.model_revision
        or min(header.epoch, header.sequence, header.time_ns, state.acquired_at_wall_ns) < 0
    ):
        raise ValueError("invalid acquisition identity")
    if state.incremental and not 0 <= state.base_sequence < header.sequence:
        raise ValueError("invalid base sequence")
    rows = (*state.body_ids, *state.joint_ids)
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
    body_ids: Sequence[int],
    bodies: Rows,
    joint_ids: Sequence[int],
    joints: Rows,
    properties: list[CborObservation],
    *,
    base: int | None = None,
) -> WorldState:
    """A packet stamped as ``latest`` holding these rows; a change packet when ``base`` is given."""
    return WorldState(
        header=latest.header,
        acquired_at_wall_ns=latest.acquired_at_wall_ns,
        model_revision=latest.model_revision,
        incremental=base is not None,
        base_sequence=base if base is not None else 0,
        body_ids_length=len(body_ids),
        body_ids=list(body_ids),
        body_values_length=bodies.size,
        body_values=bodies.ravel().tolist(),
        joint_ids_length=len(joint_ids),
        joint_ids=list(joint_ids),
        joint_values_length=joints.size,
        joint_values=joints.ravel().tolist(),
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
        # Decoded id arrays are tuples, constructed ones lists: compare the ids, not the containers.
        or list(previous.body_ids) != list(current.body_ids)
        or list(previous.joint_ids) != list(current.joint_ids)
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
    return world_state(
        current,
        [current.body_ids[row] for row in changed_bodies],
        bodies[changed_bodies],
        [current.joint_ids[row] for row in changed_joints],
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
    """

    def __init__(self, snapshot: Callable[[], WorldState] | None = None) -> None:
        self._snapshot = snapshot
        self.current: WorldState | None = None
        self.recoveries = 0
        self._latest: tuple[int, int, int, int] | None = None
        self._latest_time_ns = -1

    def apply(self, packet: WorldState) -> WorldState | None:
        current = self.current
        header = packet.header
        # The newest sequence is kept even through a gap, so a late keyframe cannot bring back state from before it.
        stamp = header.clock_id, header.epoch, header.source_id, header.sequence
        if self._latest is not None and header.clock_id == self._latest[0]:
            # Epoch orders the run. Sequence numbers belong to their own producer.
            if header.epoch < self._latest[1]:
                return None
            # A handoff restarts sequence numbers, but simulation time stays ordered across sources in an epoch.
            if (
                header.epoch == self._latest[1]
                and header.source_id != self._latest[2]
                and header.time_ns <= self._latest_time_ns
            ):
                return None
            if stamp[:3] == self._latest[:3] and (
                header.sequence < self._latest[3] or (stamp == self._latest and current is not None)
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
                self._latest = (
                    header.clock_id,
                    header.epoch,
                    header.source_id,
                    current.header.sequence,
                )
                self._latest_time_ns = current.header.time_ns
                self.recoveries += 1
                return current
            if current.header.sequence != packet.base_sequence:
                return None
            self.recoveries += 1
        self.current = None
        bodies = _replace(body_rows(current), current.body_ids, body_rows(packet), packet.body_ids)
        joints = _replace(
            joint_rows(current), current.joint_ids, joint_rows(packet), packet.joint_ids
        )
        updates = {_property_id(prop): prop for prop in packet.cbor_observations}
        if len(updates) != len(packet.cbor_observations):
            raise ValueError("duplicate property update")
        properties = [updates.pop(_property_id(old), old) for old in current.cbor_observations]
        if updates:
            raise ValueError("unknown property update")
        result = world_state(
            packet, current.body_ids, bodies, current.joint_ids, joints, properties
        )
        validate_state(result)
        self.current = result
        return result
