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

from collections.abc import Mapping
from typing import Any, Protocol

from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.spec.utils import Spec


class JointMotionSpec(Spec, Protocol):
    """Moves planning groups to joint positions, as ManipulationModule of dimos-manipulation does.

    Teleop does not require that package, so the results are untyped here.
    """

    def list_planning_groups(self) -> Any:
        """The groups, each with an `id` and its `joint_names`."""
        ...

    def plan_to_joints(self, targets: Mapping[str, JointState]) -> Any:
        """Plan for the groups by id. The result has a `plan` with a `plan_id`, or None."""
        ...

    def execute(self, blocking: bool = True, *, plan_id: str | None = None) -> Any:
        """Run a plan."""
        ...
