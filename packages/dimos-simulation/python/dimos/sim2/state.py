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

from collections.abc import Callable
from typing import TypeAlias

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.cbor import validate_cbor_entries
from dimos.sim2.constants import UNIT_QUATERNION_TOLERANCE

Rows: TypeAlias = NDArray[np.float64]
BODY_WIDTH = 19
POSITION = slice(0, 3)
ORIENTATION = slice(3, 7)
LINEAR_VELOCITY = slice(7, 10)
ANGULAR_VELOCITY = slice(10, 13)
LINEAR_ACCELERATION = slice(13, 16)
ANGULAR_ACCELERATION = slice(16, 19)


def body_rows(state: WorldState) -> Rows:
    """Pose, twist and physical acceleration in body_ids order, in world axes."""
    count = len(state.body_ids)
    if state.body_ids_length != count or state.body_values_length != count * BODY_WIDTH:
        raise ValueError("invalid body row count")
    return np.asarray(state.body_values, dtype=np.float64).reshape(count, BODY_WIDTH)


def _joint_rows(joints: JointState) -> Rows:
    return np.column_stack((joints.position, joints.velocity, joints.effort))


def _joints(template: JointState, names: list[str], rows: Rows) -> JointState:
    count = len(names)
    return JointState(
        header=template.header,
        name_length=count,
        position_length=count,
        velocity_length=count,
        effort_length=count,
        name=names,
        position=rows[:, 0].tolist(),
        velocity=rows[:, 1].tolist(),
        effort=rows[:, 2].tolist(),
    )


def _identity(state: WorldState) -> tuple[str, int, str, str]:
    h = state.header
    return h.clock_id, h.epoch, h.source_id, state.model_revision


def validate_state(state: WorldState) -> None:
    """Validate detached numeric data before it can become a reader's baseline."""
    h, j = state.header, state.joint_truth
    if (
        not h.clock_id
        or not h.source_id
        or not state.model_revision
        or min(h.epoch, h.sequence, h.time_ns, state.acquired_at_wall_ns) < 0
    ):
        raise ValueError("invalid acquisition identity")
    if state.incremental and not 0 <= state.base_sequence < h.sequence:
        raise ValueError("invalid base sequence")
    for names in (state.body_ids, j.name):
        if not all(names) or len(set(names)) != len(names):
            raise ValueError("empty or duplicate row name")
    if (
        len(
            {
                len(j.name),
                j.name_length,
                j.position_length,
                j.velocity_length,
                j.effort_length,
                len(j.position),
                len(j.velocity),
                len(j.effort),
            }
        )
        != 1
    ):
        raise ValueError("invalid joint row count")
    if state.cbor_observations_length != len(state.cbor_observations):
        raise ValueError("invalid property count")
    if not state.incremental and state.cbor_observations:
        validate_cbor_entries(state.cbor_observations, {"world", *state.body_ids, *j.name})
    bodies = body_rows(state)
    if not np.isfinite(bodies).all() or not np.isfinite(_joint_rows(j)).all():
        raise ValueError("nonfinite world state")
    if not np.allclose(
        np.linalg.norm(bodies[:, ORIENTATION], axis=1), 1, atol=UNIT_QUATERNION_TOLERANCE, rtol=0
    ):
        raise ValueError("invalid body quaternion")


def _packet(
    latest: WorldState,
    ids: list[str],
    rows: Rows,
    joints: JointState,
    properties: list[CborObservation],
    *,
    base: int | None = None,
) -> WorldState:
    return WorldState(
        header=latest.header,
        acquired_at_wall_ns=latest.acquired_at_wall_ns,
        model_revision=latest.model_revision,
        incremental=base is not None,
        base_sequence=base if base is not None else 0,
        body_ids_length=len(ids),
        body_ids=ids,
        body_values_length=rows.size,
        body_values=rows.ravel().tolist(),
        joint_truth=joints,
        cbor_observations_length=len(properties),
        cbor_observations=properties,
    )


def _property_id(prop: CborObservation) -> tuple[str, str]:
    return prop.entity_id, prop.key


def changes_from(previous: WorldState | None, current: WorldState) -> WorldState:
    """Diff complete samples exactly, including acceleration-only and effort-only changes."""
    if current.incremental or (previous is not None and previous.incremental):
        raise ValueError("changes require complete inputs")
    if (
        previous is None
        or _identity(previous) != _identity(current)
        or previous.body_ids != current.body_ids
        or previous.joint_truth.name != current.joint_truth.name
        or list(map(_property_id, previous.cbor_observations))
        != list(map(_property_id, current.cbor_observations))
        or previous.header.sequence >= current.header.sequence
    ):
        return current
    bodies = body_rows(current)
    joints = _joint_rows(current.joint_truth)
    bi = np.flatnonzero(np.any(body_rows(previous) != bodies, axis=1))
    ji = np.flatnonzero(np.any(_joint_rows(previous.joint_truth) != joints, axis=1))
    # Sensors often repeat one contact acquisition for several physics
    # steps. Compare the encoded bytes without decoding or losing precision.
    properties = [
        new
        for old, new in zip(previous.cbor_observations, current.cbor_observations, strict=True)
        if old.value != new.value
    ]
    if (
        bi.size == len(bodies)
        and ji.size == len(joints)
        and len(properties) == len(current.cbor_observations)
    ):
        return current
    names = [current.joint_truth.name[i] for i in ji]
    return _packet(
        current,
        [current.body_ids[i] for i in bi],
        bodies[bi],
        _joints(current.joint_truth, names, joints[ji]),
        properties,
        base=previous.header.sequence,
    )


def _replace(rows: Rows, ids: list[str], updates: Rows, names: list[str]) -> Rows:
    result = rows.copy()
    indices = {name: index for index, name in enumerate(ids)}
    try:
        result[[indices[name] for name in names]] = updates
    except KeyError as exc:
        raise ValueError(f"unknown row: {exc.args[0]}") from exc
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
        self._latest: tuple[str, int, str, int] | None = None
        self._latest_time_ns = -1

    def apply(self, packet: WorldState) -> WorldState | None:
        current = self.current
        h = packet.header
        # Keep the newest sequence even while a gap has invalidated the rows.
        # A late keyframe must not resurrect state from before the gap.
        stamp = h.clock_id, h.epoch, h.source_id, h.sequence
        if self._latest is not None and h.clock_id == self._latest[0]:
            # Epoch orders the run. Sequence numbers belong to their own producer.
            if h.epoch < self._latest[1]:
                return None
            # Sequence numbers restart on a handoff. Simulation time remains
            # ordered across sources on this clock within the same epoch.
            if (
                h.epoch == self._latest[1]
                and h.source_id != self._latest[2]
                and h.time_ns <= self._latest_time_ns
            ):
                return None
            if stamp[:3] == self._latest[:3] and (
                h.sequence < self._latest[3] or (stamp == self._latest and current is not None)
            ):
                return None
        validate_state(packet)
        self._latest = stamp
        self._latest_time_ns = h.time_ns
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
                self._latest = h.clock_id, h.epoch, h.source_id, current.header.sequence
                self._latest_time_ns = current.header.time_ns
                self.recoveries += 1
                return current
            if current.header.sequence != packet.base_sequence:
                return None
            self.recoveries += 1
        self.current = None
        bodies = _replace(body_rows(current), current.body_ids, body_rows(packet), packet.body_ids)
        before, after = current.joint_truth, packet.joint_truth
        joints = _replace(_joint_rows(before), before.name, _joint_rows(after), after.name)
        updates = {_property_id(prop): prop for prop in packet.cbor_observations}
        if len(updates) != len(packet.cbor_observations):
            raise ValueError("duplicate property update")
        properties = [updates.pop(_property_id(old), old) for old in current.cbor_observations]
        if updates:
            raise ValueError("unknown property update")
        result = _packet(
            packet, current.body_ids, bodies, _joints(after, before.name, joints), properties
        )
        validate_state(result)
        self.current = result
        return result
