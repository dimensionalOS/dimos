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
import time
from typing import Protocol, runtime_checkable

import numpy as np

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.constants import STANDARD_GRAVITY
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.state import JOINT_WIDTH, Rows, named_world_state, validate_state


class PhysicsBackend(Protocol):
    body_ids: tuple[str, ...]
    joint_ids: tuple[str, ...]
    driven_joint_ids: tuple[str, ...]
    root_ids: tuple[str, ...]

    def load(
        self,
        scene: UsdModel,
        dt_ns: int,
        gravity_world: tuple[float, float, float] = STANDARD_GRAVITY,
    ) -> None: ...
    def read_bodies(self) -> Rows:
        """Detached (len(body_ids), 19) rows in WorldState order."""
        ...

    def read_joints(self, joint_ids: tuple[str, ...]) -> JointState: ...
    def read_cbor_observations(self, acquired_at_wall_ns: int) -> list[NamedCbor]: ...
    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[NamedCbor]
    ) -> None:
        """Validate the whole action (joints and entities by path), then apply it; raise ValueError without mutation on rejection."""
        ...

    def hold(self, joint_ids: tuple[str, ...]) -> None: ...
    def step(self) -> None: ...
    def reset(self) -> None: ...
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


def capture(
    backend: PhysicsBackend,
    header: SampleHeader,
    revision: int,
    joint_ids: tuple[str, ...] = (),
    *,
    acquired_at_wall_ns: int | None = None,
) -> WorldState:
    """Live and stepped evaluators sample the same detached full state."""
    # Take one stamp for the state and any contacts measured on this step.
    if acquired_at_wall_ns is None:
        acquired_at_wall_ns = time.time_ns()
    joint_names = joint_ids or backend.joint_ids
    bodies = backend.read_bodies()
    joints = backend.read_joints(joint_names)
    sample = named_world_state(
        WorldState(header=header, acquired_at_wall_ns=acquired_at_wall_ns, model_revision=revision),
        backend.body_ids,
        bodies,
        joint_names,
        np.column_stack((joints.position, joints.velocity, joints.effort)).reshape(-1, JOINT_WIDTH),
        backend.read_cbor_observations(acquired_at_wall_ns),
        entities=(*backend.body_ids, *backend.joint_ids),
    )
    validate_state(sample)
    return sample


def named_action(
    command: ActionCommand, paths: Mapping[int, str], joint_paths: Mapping[int, str] | None = None
) -> tuple[list[JointCommand], list[NamedCbor]]:
    """``command``'s joint targets and CBOR operations with their ids resolved to the paths a backend takes; ``joint_paths`` (default ``paths``) are the ids a joint target may address."""
    joints = paths if joint_paths is None else joint_paths
    joint_commands = []
    for row in command.joint_commands:
        if row.joint_ids_length != len(row.joint_ids) or row.values_length != len(row.values):
            raise ValueError("invalid joint target count")
        try:
            names = [joints[joint] for joint in row.joint_ids]
        except KeyError as exc:
            raise ValueError(f"not a joint id: {exc.args[0]}") from exc
        joint_commands.append(
            JointCommand(
                interface_name=row.interface_name,
                joint_names_length=len(names),
                joint_names=names,
                values_length=len(row.values),
                values=list(row.values),
            )
        )
    try:
        cbor_commands = [
            NamedCbor(paths[row.entity_id], row.key, bytes(row.value))
            for row in command.cbor_commands
        ]
    except KeyError as exc:
        raise ValueError(f"not an entity id: {exc.args[0]}") from exc
    return joint_commands, cbor_commands
