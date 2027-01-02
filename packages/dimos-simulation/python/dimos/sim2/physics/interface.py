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

from typing import Protocol

import numpy as np

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.state import (
    JOINT_WIDTH,
    Rows,
    StateCaches,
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


def capture(
    backend: PhysicsBackend,
    wall_ns: int,
    sequence: int,
    revision: int,
    joint_ids: tuple[str, ...] = (),
    caches: StateCaches | None = None,
) -> WorldState:
    """One detached full acquisition of ``backend``, stamped with the wall-clock time it was read; ``caches`` is the producer's memo."""
    joint_names = joint_ids or backend.joint_ids
    bodies = backend.read_bodies()
    joints = backend.read_joints(joint_names)
    sample = named_world_state(
        WorldState(timestamp=unix_time(wall_ns), sequence=sequence, model_revision=revision),
        backend.body_ids,
        bodies,
        joint_names,
        np.column_stack((joints.position, joints.velocity, joints.effort)).reshape(-1, JOINT_WIDTH),
        backend.read_cbor_observations(wall_ns),
        entities=(*backend.body_ids, *backend.joint_ids),
        caches=caches,
    )
    validate_state(sample, caches)
    return sample
