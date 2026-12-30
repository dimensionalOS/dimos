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

"""Engine-independent dynamics. Reads return detached records for one acquisition.

SimModule calls every operation on its physics thread, between native steps.
A backend names bodies and joints by path; capture gives them the ids a WorldState carries.
"""

from collections.abc import Mapping
import math
from typing import Protocol, runtime_checkable

import numpy as np

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.projection import LAYOUT, property_row
from dimos.sim2.state import (
    JOINT_WIDTH,
    WORLD_PATH,
    Rows,
    named_world_state,
    unix_time,
    validate_state,
)


class PhysicsBackend(Protocol):
    body_ids: tuple[str, ...]
    joint_ids: tuple[str, ...]

    def load(self, scene: UsdModel, dt_ns: int) -> None:
        """Build the world of ``scene``, its gravity from the scene's UsdPhysics Scene prim."""
        ...

    def read_bodies(self) -> Rows:
        """Detached (len(body_ids), 19) rows in WorldState order."""
        ...

    def read_joints(self, joint_ids: tuple[str, ...]) -> JointState: ...
    def read_cbor_observations(self, wall_ns: int) -> list[NamedCbor]: ...
    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[NamedCbor]
    ) -> None:
        """Validate the whole action (joints and entities by path), then apply it; raise ValueError without mutation on rejection."""
        ...

    def hold(self, joint_ids: tuple[str, ...]) -> None: ...
    def step(self) -> None: ...
    def place(self, body_id: str, pose: tuple[float, ...]) -> None: ...
    def close(self) -> None: ...
    def interrupt(self) -> None:
        """Unblock a call stuck in the engine; any thread may call it, and the owner then closes."""
        ...


@runtime_checkable
class MountedBackend(Protocol):
    """Backends with mounted, independently controlled articulated bodies."""

    def configure_mounts(
        self, devices: list[SimulatedRobot], object_contact_rates: Mapping[str, float]
    ) -> None: ...


# One entity of the layout row: its name, body index, joints by name, whether it is a robot, and its odom frame.
LayoutEntity = tuple[str, int, list[str], bool, str | None]


class JointLayout:
    """The world's layout row for each joint selection a backend publishes, each entity's joints given by their index in that selection."""

    def __init__(self, entities: list[LayoutEntity]) -> None:
        self._entities = entities
        self._rows: dict[tuple[str, ...], NamedCbor] = {}

    def row(self, joint_ids: tuple[str, ...]) -> NamedCbor:
        if joint_ids not in self._rows:
            index = {joint: position for position, joint in enumerate(joint_ids)}
            self._rows[joint_ids] = property_row(
                WORLD_PATH,
                LAYOUT,
                [
                    [name, body, [index[joint] for joint in joints if joint in index], robot, odom]
                    for name, body, joints, robot, odom in self._entities
                ],
            )
        return self._rows[joint_ids]


def capture(
    backend: PhysicsBackend,
    header: SampleHeader,
    revision: int,
    joint_ids: tuple[str, ...] = (),
) -> WorldState:
    """One detached full acquisition of ``backend``, stamped with its header's wall-clock time."""
    joint_names = joint_ids or backend.joint_ids
    bodies = backend.read_bodies()
    joints = backend.read_joints(joint_names)
    sample = named_world_state(
        WorldState(timestamp=unix_time(header.time_ns), header=header, model_revision=revision),
        backend.body_ids,
        bodies,
        joint_names,
        np.column_stack((joints.position, joints.velocity, joints.effort)).reshape(-1, JOINT_WIDTH),
        backend.read_cbor_observations(header.time_ns),
        entities=(*backend.body_ids, *backend.joint_ids),
    )
    validate_state(sample)
    return sample


# The JointCommand targets and gains, in the order a backend's motor interfaces take them.
JOINT_TARGETS = ("position", "velocity", "effort", "kp", "kd")


def named_action(
    command: SimActions, paths: Mapping[int, str], joint_paths: Mapping[int, str] | None = None
) -> tuple[list[JointCommand], list[NamedCbor]]:
    """``command``'s joint targets as one backend interface command per target that some joint sets (NaN = not set), and its CBOR operations, ids resolved to the paths a backend takes; ``joint_paths`` (default ``paths``) are the ids a joint target may address."""
    joints = paths if joint_paths is None else joint_paths
    if len({row.joint_id for row in command.joint_commands}) != len(command.joint_commands):
        raise ValueError("duplicate joint target")
    interfaces: dict[str, tuple[list[str], list[float]]] = {}
    for row in command.joint_commands:
        try:
            name = joints[row.joint_id]
        except KeyError as exc:
            raise ValueError(f"not a joint id: {exc.args[0]}") from exc
        for target in JOINT_TARGETS:
            value = float(getattr(row, target))
            if math.isnan(value):
                continue
            names, values = interfaces.setdefault(target, ([], []))
            names.append(name)
            values.append(value)
    joint_commands = [
        JointCommand(
            interface_name=target,
            joint_names_length=len(names),
            joint_names=names,
            values_length=len(values),
            values=values,
        )
        for target, (names, values) in interfaces.items()
    ]
    try:
        cbor_commands = [
            NamedCbor(paths[row.entity_id], row.key, bytes(row.value))
            for row in command.cbor_commands
        ]
    except KeyError as exc:
        raise ValueError(f"not an entity id: {exc.args[0]}") from exc
    return joint_commands, cbor_commands
