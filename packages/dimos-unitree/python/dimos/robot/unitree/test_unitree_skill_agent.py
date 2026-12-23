# Copyright 2025-2026 Dimensional Inc.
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

"""The agent calls a skill of the Unitree container."""

from pathlib import Path
from typing import Any

from langchain_core.messages import HumanMessage, ToolMessage
import pytest

pytest.importorskip("dimos.registry.agents", reason="dimos-agents is not installed")

from dimos.agents._agent_test_helpers import agent_runner
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.navigation.base import NavigationState
from dimos.robot.unitree.unitree_skill_container import UnitreeSkillContainer


class StubNavigation(Module):
    @rpc
    def set_goal(self, goal: PoseStamped, goal_id: str | None = None) -> bool:
        return True

    @rpc
    def replace_goal(self, goal: PoseStamped, goal_id: str, old_goal_id: str) -> GoalStatus:
        return GoalStatus(status=GoalStatus.LOST)

    @rpc
    def get_goal_status(self, goal_id: str) -> GoalStatus:
        return GoalStatus(status=GoalStatus.LOST)

    @rpc
    def get_state(self) -> NavigationState:
        return NavigationState.IDLE

    @rpc
    def is_goal_reached(self) -> bool:
        return False

    @rpc
    def get_goal_cancel_reason(self) -> str | None:
        return None

    @rpc
    def is_goal_cancelled(self) -> bool:
        return False

    @rpc
    def cancel_goal(
        self, reason: str = "cancel_goal RPC: cancellation requested", goal_id: str | None = None
    ) -> bool:
        return True


class StubGO2Connection(Module):
    @rpc
    def publish_request(self, topic: str, data: dict[str, Any]) -> dict[Any, Any]:
        return {}


class MockedUnitreeSkill(UnitreeSkillContainer):
    pass


def test_pounce(mcp_port: int, lcm_url: str) -> None:
    fixtures = Path(__file__).parent / "fixtures"
    with agent_runner(fixtures, "test_pounce", mcp_port, lcm_url) as run:
        history = run(
            blueprints=[
                MockedUnitreeSkill.blueprint(),
                StubNavigation.blueprint(),
                StubGO2Connection.blueprint(),
            ],
            messages=[HumanMessage("Pounce! Use the execute_sport_command tool.")],
        )

    # The recorded answer claims success whatever the tool returns.
    [result] = [message for message in history if isinstance(message, ToolMessage)]
    assert result.name == "execute_sport_command"
    assert "'FrontPounce' command executed successfully." in result.text
