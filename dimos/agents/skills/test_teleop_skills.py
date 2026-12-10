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

"""TeleopSkills: what request_operator asks the coordinator for."""

from __future__ import annotations

from collections.abc import Iterator
from typing import Any

import pytest

from dimos.agents.skill_result import SkillResult
from dimos.agents.skills.teleop_skills import TeleopSkills
from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.operator_hold_task.operator_hold_spec import OperatorHoldSpec
from dimos.control.tasks.operator_hold_task.operator_hold_task import OperatorHoldStatus
from dimos.spec.utils import spec_annotation_compliance


class FakeCoordinator:
    """Records every task_invoke call and answers a hold request like the real task."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, str, dict[str, Any] | None]] = []
        self.has_hold_task = True

    def task_invoke(self, task_name: str, method: str, kwargs: dict[str, Any] | None = None) -> Any:
        self.calls.append((task_name, method, kwargs))
        if not self.has_hold_task:
            return None  # what the coordinator returns for an unknown task
        return OperatorHoldStatus(on=True, route="agent", reason=(kwargs or {}).get("reason", ""))


@pytest.fixture
def coordinator() -> FakeCoordinator:
    return FakeCoordinator()


@pytest.fixture
def teleop(coordinator: FakeCoordinator) -> Iterator[TeleopSkills]:
    skills = TeleopSkills()
    skills._coordinator = coordinator
    yield skills
    skills.stop()


def test_the_spec_matches_the_coordinator() -> None:
    assert spec_annotation_compliance(ControlCoordinator, OperatorHoldSpec)


def test_request_operator_asks_for_the_hold_with_the_agent_route(
    teleop: TeleopSkills, coordinator: FakeCoordinator
) -> None:
    result = teleop.request_operator("box slipped")

    assert coordinator.calls == [
        ("operator_hold", "request", {"route": "agent", "reason": "box slipped"})
    ]
    assert isinstance(result, SkillResult)
    assert "hold is on" in result.message
    assert "box slipped" in result.message


def test_request_operator_raises_when_the_robot_has_no_hold_task(
    teleop: TeleopSkills, coordinator: FakeCoordinator
) -> None:
    coordinator.has_hold_task = False

    with pytest.raises(RuntimeError, match="no operator hold task"):
        teleop.request_operator("box slipped")


def test_request_operator_is_the_only_skill_and_waits_on_nothing(teleop: TeleopSkills) -> None:
    # No acknowledge or release skill: only the operator ends a hold. No
    # capability either, so a running move cannot make the request wait.
    assert [(s.func_name, s.uses) for s in teleop.get_skills()] == [("request_operator", ())]
