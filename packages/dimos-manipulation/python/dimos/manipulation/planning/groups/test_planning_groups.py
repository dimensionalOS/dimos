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

"""Tests for canonical, single-model planning groups."""

from pathlib import Path

import pytest

from dimos.manipulation.planning.groups.models import PlanningGroup, PlanningGroupDefinition
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.groups.utils import (
    filter_joint_state_to_selected_joints,
    joint_state_to_ordered_positions,
    normalize_joint_target,
)
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel


def _config(groups: list[PlanningGroupDefinition] | None = None) -> RobotModelConfig:
    return RobotModelConfig(
        model=RobotModel.from_file(Path("/tmp/model.urdf")),
        joint_names=["left/j1", "left/j2", "right/j1"],
        planning_groups=groups
        or [
            PlanningGroupDefinition("left_arm", ("left/j1", "left/j2"), "base", "left/tool"),
            PlanningGroupDefinition("right_arm", ("right/j1",), "base", "right/tool"),
        ],
    )


def test_registry_uses_stable_unprefixed_ids_and_canonical_joints() -> None:
    registry = PlanningGroupRegistry(_config().planning_groups)
    assert [group.id for group in registry.list()] == ["left_arm", "right_arm"]
    assert registry.get("left_arm").joint_names == ("left/j1", "left/j2")
    assert registry.default_group_id() is None
    with pytest.raises(ValueError, match="explicit planning group ID"):
        registry.primary_pose_group_id()


def test_registry_default_requires_exactly_one_compatible_group() -> None:
    registry = PlanningGroupRegistry(
        _config([PlanningGroupDefinition("arm", ("left/j1",), "base", "tool")]).planning_groups
    )
    assert registry.default_group_id() == "arm"
    assert registry.primary_pose_group_id() == "arm"


def test_selection_preserves_order_and_rejects_overlap() -> None:
    registry = PlanningGroupRegistry(_config().planning_groups)
    selection = registry.select(("right_arm", "left_arm"))
    assert selection.group_ids == ("right_arm", "left_arm")
    assert selection.joint_names == ("right/j1", "left/j1", "left/j2")

    overlap = _config(
        [
            PlanningGroupDefinition("one", ("left/j1",), "base"),
            PlanningGroupDefinition("two", ("left/j1",), "base"),
        ]
    )
    with pytest.raises(ValueError, match="overlap"):
        PlanningGroupRegistry(overlap.planning_groups).select(("one", "two"))


def test_normalize_joint_target_accepts_exact_or_unnamed_target() -> None:
    group = PlanningGroup("left_arm", ("left/j1", "left/j2"), "base", "tool")
    named = normalize_joint_target(
        group,
        JointState(name=["left/j1", "left/j2"], position=[1.0, 2.0]),
    )
    unnamed = normalize_joint_target(group, JointState(position=[3.0, 4.0]))
    assert named.name == ["left/j1", "left/j2"]
    assert unnamed.name == ["left/j1", "left/j2"]
    with pytest.raises(ValueError, match="missing joints"):
        normalize_joint_target(
            group,
            JointState(name=["j1", "j2"], position=[1.0, 2.0]),
        )


def test_state_projection_requires_exact_canonical_names() -> None:
    state = JointState(name=["right/j1", "left/j2", "left/j1"], position=[3.0, 2.0, 1.0])
    projected = filter_joint_state_to_selected_joints(state, ("left/j1", "right/j1"))
    assert projected.name == ["left/j1", "right/j1"]
    assert projected.position == [1.0, 3.0]
    assert joint_state_to_ordered_positions(
        state, joint_names=("left/j1", "left/j2", "right/j1")
    ).tolist() == [1.0, 2.0, 3.0]
    with pytest.raises(ValueError, match="missing"):
        filter_joint_state_to_selected_joints(state, ("missing",))
