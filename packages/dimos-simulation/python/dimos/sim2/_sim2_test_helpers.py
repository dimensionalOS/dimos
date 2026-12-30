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

"""Test-only reads of a DeviceState and joint commands built from it."""

from dataclasses import dataclass
import itertools
import math
import uuid

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.projection import DeviceState, Entity
from dimos.sim2.state import JOINT_WIDTH, entity_paths, hashed_id

_SOURCE = uuid.uuid4().hex
_SEQUENCE = itertools.count(1)


@dataclass(frozen=True)
class JointTargets:
    """Device-local, before resolving a mount's named joints into their entity ids."""

    entity: str
    names: tuple[str, ...]
    position: tuple[float, ...] | None = None
    velocity: tuple[float, ...] | None = None
    effort: tuple[float, ...] | None = None
    kp: tuple[float, ...] | None = None
    kd: tuple[float, ...] | None = None


def entity_ids(state: WorldState) -> dict[str, int]:
    """Each named entity's path -> its id."""
    return {path: entity for entity, path in entity_paths(state).items()}


def device_entity(world: DeviceState, path: str) -> Entity | None:
    with world.lock:
        return world.entities.get(world.ids.get(path, -1))


def device_joints(world: DeviceState, robot: str) -> tuple[list[str], NDArray[np.float64]]:
    """The names and rows of ``robot``'s joints, in layout order."""
    with world.lock:
        members = [
            item
            for item in world.entities.values()
            if item.joint is not None and item.path.startswith(f"{robot}/")
        ]
        return [item.path.removeprefix(f"{robot}/") for item in members], np.asarray(
            [item.joint for item in members], dtype=np.float64
        ).reshape(-1, JOINT_WIDTH)


def joint_commands(joint_entity_ids: list[int], target: JointTargets) -> list[JointCommand]:
    """One JointCommand per joint of ``joint_entity_ids`` (``target.names`` resolved), NaN where ``target`` sets nothing."""
    columns = {}
    for field_name in ("position", "velocity", "effort", "kp", "kd"):
        values = getattr(target, field_name)
        if values is None:
            values = [math.nan] * len(joint_entity_ids)
        elif len(values) != len(joint_entity_ids) or not np.isfinite(values).all():
            raise ValueError(f"{field_name} requires one finite value per joint")
        columns[field_name] = values
    return [
        JointCommand(
            joint_id=joint, **{name: float(values[row]) for name, values in columns.items()}
        )
        for row, joint in enumerate(joint_entity_ids)
    ]


def device_action(world: DeviceState, target: JointTargets, *, valid_for_ns: int) -> SimActions:
    """Schedule ``target`` on ``world``'s current simulation clock, applied for ``valid_for_ns``."""
    with world.lock:
        # Tests read the mirror's packet; production code never commands through DeviceState.
        state = world._mirrored.current
        if state is None:
            raise RuntimeError("joint commands need a complete acquisition")
        ids = entity_ids(state)
        resolved = []
        for name in target.names:
            path = f"{target.entity}/{name}"
            if path not in world.ids:
                raise KeyError(path)
            # A robot's joints keep their packet path; other bodies' joints are prefixed by the body.
            resolved.append(ids[path] if path in ids else ids[name])
        rows = joint_commands(resolved, target)
        return SimActions(
            header=SampleHeader(
                time_ns=state.header.time_ns,
                source_id=hashed_id(f"{target.entity}/{_SOURCE}"),
                sequence=next(_SEQUENCE),
            ),
            apply_at_ns=state.header.time_ns,
            duration_ns=valid_for_ns,
            joint_commands_length=len(rows),
            joint_commands=rows,
        )
