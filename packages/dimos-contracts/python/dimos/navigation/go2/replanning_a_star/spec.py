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

from typing import Protocol

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.navigation.base import NavigationState
from dimos.spec.utils import Spec


class NavigationInterfaceSpec(Spec, Protocol):
    def set_goal(self, goal: PoseStamped, goal_id: str | None = None) -> bool: ...
    def replace_goal(self, goal: PoseStamped, goal_id: str, old_goal_id: str) -> GoalStatus: ...
    def get_goal_status(self, goal_id: str) -> GoalStatus: ...
    def get_state(self) -> NavigationState: ...
    def is_goal_reached(self) -> bool: ...
    def is_goal_cancelled(self) -> bool: ...
    def get_goal_cancel_reason(self) -> str | None: ...
    def cancel_goal(
        self, reason: str = "cancel_goal RPC: cancellation requested", goal_id: str | None = None
    ) -> bool: ...
