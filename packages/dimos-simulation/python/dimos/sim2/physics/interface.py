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
"""

from collections.abc import Mapping
import time
from typing import Protocol, runtime_checkable

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.CborCommand import CborCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.state import Rows, validate_state


class PhysicsBackend(Protocol):
    body_ids: tuple[str, ...]
    joint_ids: tuple[str, ...]
    driven_joint_ids: tuple[str, ...]
    root_ids: tuple[str, ...]

    def load(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float] = (0, 0, -9.81)
    ) -> None: ...
    def read_bodies(self) -> Rows:
        """Detached (len(body_ids), 19) rows in WorldState order."""
        ...

    def read_joints(self, joint_ids: tuple[str, ...]) -> JointState: ...
    def read_cbor_observations(self, stamp_ns: int) -> list[CborObservation]: ...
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
    header: SampleHeader,
    revision: str,
    joint_ids: tuple[str, ...] = (),
    *,
    acquired_at_wall_ns: int | None = None,
    use_sim_time: bool = False,
) -> WorldState:
    """Live and stepped evaluators sample the same detached full state."""
    # Take one stamp for the state and any contacts measured on this step.
    if acquired_at_wall_ns is None:
        acquired_at_wall_ns = time.time_ns()
    bodies = backend.read_bodies()
    joints = backend.read_joints(joint_ids or backend.joint_ids)
    cbor_observations = backend.read_cbor_observations(
        header.time_ns if use_sim_time else acquired_at_wall_ns
    )
    sec, nsec = divmod(header.time_ns, 1_000_000_000)
    joints.header = Header(stamp=Time(sec=sec, nsec=nsec))
    sample = WorldState(
        header=header,
        acquired_at_wall_ns=acquired_at_wall_ns,
        model_revision=revision,
        body_ids_length=len(bodies),
        body_ids=list(backend.body_ids),
        body_values_length=bodies.size,
        body_values=bodies.ravel().tolist(),
        joint_truth=joints,
        cbor_observations_length=len(cbor_observations),
        cbor_observations=cbor_observations,
    )

    validate_state(sample)
    return sample
