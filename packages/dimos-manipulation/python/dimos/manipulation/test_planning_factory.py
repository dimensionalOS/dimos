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

"""Focused tests for manipulation planning wiring."""

from __future__ import annotations

import sys
from types import ModuleType
from typing import Any

from pydantic import ValidationError
import pytest
from pytest_mock import MockerFixture

from dimos.manipulation.manipulation_module import ManipulationModuleConfig
from dimos.manipulation.planning.factory import (
    create_kinematics,
    create_planner,
    create_world,
)
from dimos.manipulation.planning.kinematics.jacobian_ik import JacobianIK
from dimos.manipulation.planning.planners.config import RRTConnectPlannerConfig
from dimos.manipulation.planning.planners.roboplan_config import RoboPlanPlannerConfig
from dimos.manipulation.planning.planners.rrt_planner import RRTConnectPlanner


def test_create_world_unknown_backend() -> None:
    with pytest.raises(
        ValueError, match=r"Unknown backend: fake\. Available: \['drake', 'roboplan'\]"
    ):
        create_world(backend="fake")


def test_factory_selects_expected_implementations() -> None:
    assert isinstance(create_planner(config=RRTConnectPlannerConfig()), RRTConnectPlanner)
    assert isinstance(create_kinematics(name="jacobian"), JacobianIK)


def test_rrt_planner_backend_does_not_import_roboplan(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    for module_name in list(sys.modules):
        if module_name == "roboplan" or module_name.startswith("roboplan."):
            monkeypatch.delitem(sys.modules, module_name, raising=False)

    create_planner(config=RRTConnectPlannerConfig())

    assert "roboplan.core" not in sys.modules
    assert "roboplan.rrt" not in sys.modules


def test_create_planner_binds_distinct_roboplan_planner_to_world(
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    world = mocker.MagicMock()
    planner = mocker.MagicMock()
    planner_type = mocker.MagicMock(return_value=planner)
    roboplan_planner_module = ModuleType("dimos.manipulation.planning.planners.roboplan_planner")
    roboplan_planner_module.RoboPlanPlanner = planner_type  # type: ignore[attr-defined]
    monkeypatch.setitem(
        sys.modules,
        "dimos.manipulation.planning.planners.roboplan_planner",
        roboplan_planner_module,
    )
    config = RoboPlanPlannerConfig()

    result = create_planner(
        config=config,
        world=world,
        world_backend="roboplan",
    )

    assert result is planner
    assert result is not world
    planner_type.assert_called_once_with(world, config)


def test_create_planner_rejects_non_roboplan_world(
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class RejectingRoboPlanPlanner:
        def __init__(self, world: Any, config: RoboPlanPlannerConfig) -> None:
            raise TypeError("RoboPlanPlanner requires a RoboPlanWorld")

    roboplan_planner_module = ModuleType("dimos.manipulation.planning.planners.roboplan_planner")
    roboplan_planner_module.RoboPlanPlanner = RejectingRoboPlanPlanner  # type: ignore[attr-defined]
    monkeypatch.setitem(
        sys.modules,
        "dimos.manipulation.planning.planners.roboplan_planner",
        roboplan_planner_module,
    )

    with pytest.raises(TypeError, match="requires a RoboPlanWorld"):
        create_planner(
            config=RoboPlanPlannerConfig(),
            world=mocker.MagicMock(),
            world_backend="roboplan",
        )


def test_create_planner_rejects_roboplan_without_importing_optional_backend(
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.delitem(
        sys.modules,
        "dimos.manipulation.planning.world.roboplan_world",
        raising=False,
    )
    monkeypatch.setitem(sys.modules, "roboplan", None)

    with pytest.raises(
        ValueError, match='planner.backend="roboplan" requires world_backend="roboplan"'
    ):
        create_planner(
            config=RoboPlanPlannerConfig(),
            world=mocker.MagicMock(),
            world_backend="drake",
        )


def test_configuration_requires_one_model() -> None:
    with pytest.raises(ValidationError, match="model"):
        ManipulationModuleConfig()
