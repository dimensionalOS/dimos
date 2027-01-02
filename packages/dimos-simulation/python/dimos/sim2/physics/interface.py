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

"""Engine-independent dynamics. Reads return detached records for one acquisition.

SimModule calls every operation on its physics thread, between native steps.
"""

from collections.abc import Mapping
import time
from typing import Protocol, runtime_checkable

from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.state import path_observations, timestamp, validate_state
from dimos.sim2.utils.devices import SimulatedRobot


class PhysicsBackend(Protocol):
    """SimModule owns the clock, action schedule and publication for one backend.

    A step advances exactly dt_ns. Body poses, velocities and physical
    accelerations are expressed in world coordinates at the body origin.
    Body and joint IDs stay stable across changes to resident geometry.
    """

    body_ids: tuple[str, ...]
    joint_ids: tuple[str, ...]
    driven_joint_ids: tuple[str, ...]
    root_ids: tuple[str, ...]

    def load(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float] = (0, 0, -9.81)
    ) -> None: ...
    def read_bodies(self) -> list[BodyState]:
        """Detached body states in body_ids order."""
        ...

    def read_joints(self, joint_ids: tuple[str, ...]) -> list[JointState]: ...
    def read_cbor_observations(self, acquired_at_wall_ns: int) -> list[CborObservation]: ...
    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[CborCommand]
    ) -> None:
        """Validate the whole action, then apply it; raise ValueError without mutation on rejection."""
        ...

    def hold(self, joint_ids: tuple[str, ...]) -> None: ...
    def step(self) -> None: ...
    def reset(self) -> None: ...
    def place(self, body_id: str, pose: tuple[float, ...]) -> None: ...
    def close(self) -> None: ...


@runtime_checkable
class MountedBackend(Protocol):
    """Backends with mounted, independently controlled articulated bodies."""

    def configure_mounts(
        self, devices: list[SimulatedRobot], object_contact_rates: Mapping[str, float]
    ) -> None: ...


def capture(
    backend: PhysicsBackend,
    sequence: int,
    revision: int,
    joint_ids: tuple[str, ...] = (),
    *,
    acquired_at_wall_ns: int | None = None,
) -> WorldState:
    """Live and stepped evaluators sample the same detached full state."""
    # Take one stamp for the state and any contacts measured on this step.
    if acquired_at_wall_ns is None:
        acquired_at_wall_ns = time.time_ns()
    bodies = backend.read_bodies()
    selected = joint_ids or backend.joint_ids
    joints = backend.read_joints(selected)
    observations = path_observations(backend.body_ids + selected) + backend.read_cbor_observations(
        acquired_at_wall_ns
    )
    sample = WorldState(
        timestamp=timestamp(acquired_at_wall_ns),
        sequence=sequence,
        model_revision=revision,
        bodies_length=len(bodies),
        bodies=bodies,
        joints_length=len(joints),
        joints=joints,
        cbor_observations_length=len(observations),
        cbor_observations=observations,
    )
    validate_state(sample)
    return sample
