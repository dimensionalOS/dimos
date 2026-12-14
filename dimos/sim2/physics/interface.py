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

from typing import Protocol

from dimos.msgs.raw.control_msgs.CborCommand import CborCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.robot.assets.model import UsdModel
from dimos.sim2.state import Rows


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
    def read_cbor_observations(self) -> list[CborObservation]: ...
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
