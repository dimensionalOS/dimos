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

"""Started manipulation modules with a mocked coordinator, and a plain seven-joint arm for the
tests that plan or solve IK for real.

The arms that exist belong to dimos-arms, which builds on this package.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import TYPE_CHECKING, Any, Protocol, cast
from unittest.mock import DEFAULT, MagicMock

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryState, TrajectoryStatus
from dimos.robot.assets.model import RobotModel

if TYPE_CHECKING:
    from pytest_mock import MockerFixture

TEST_ARM_JOINTS = [f"joint{joint_index}" for joint_index in range(1, 8)]
# Every joint turns this far to either side, in radians.
TEST_ARM_LIMIT = 2.8

# Each joint's place on the link before it, in metres, and the axis it turns about. At zero
# the upper arm stands up, the forearm points along x and the flange points down.
_JOINTS = [
    ("0 0 0.25", "0 0 1"),
    ("0 0 0.05", "0 1 0"),
    ("0 0 0.2", "0 0 1"),
    ("0 0 0.1", "0 1 0"),
    ("0.2 0 0", "1 0 0"),
    ("0.1 0 0", "0 1 0"),
    ("0 0 -0.08", "0 0 1"),
]
# The size and the centre of each link's collision box, from the base to the flange.
_BOXES = [
    ("0.12 0.12 0.2", "0 0 0.1"),
    ("0.06 0.06 0.06", "0 0 0"),
    ("0.06 0.06 0.12", "0 0 0.1"),
    ("0.06 0.06 0.04", "0 0 0.05"),
    ("0.12 0.06 0.06", "0.1 0 0"),
    ("0.04 0.05 0.05", "0.05 0 0"),
    ("0.04 0.05 0.04", "0 0 -0.03"),
    ("0.06 0.06 0.02", "0 0 -0.03"),
]
# A tool point and two sliding fingers on the flange.
_GRIPPER = (
    '<link name="link_tcp"/><link name="left_finger"/><link name="right_finger"/>'
    '<joint name="tcp_mount" type="fixed"><parent link="link7"/><child link="link_tcp"/>'
    '<origin xyz="0 0 -0.15"/></joint>'
) + "".join(
    f'<joint name="{side}_finger_joint" type="prismatic"><parent link="link7"/>'
    f'<child link="{side}_finger"/><axis xyz="0 {direction} 0"/>'
    '<limit lower="0" upper="0.04" effort="10" velocity="0.1"/></joint>'
    for side, direction in (("left", 1), ("right", -1))
)


def _urdf(gripper: bool) -> str:
    links = "".join(
        f'<link name="link{link_index}"><collision><origin xyz="{centre}"/>'
        f'<geometry><box size="{size}"/></geometry></collision></link>'
        for link_index, (size, centre) in enumerate(_BOXES)
    )
    joints = "".join(
        f'<joint name="joint{joint_index}" type="revolute"><parent link="link{joint_index - 1}"/>'
        f'<child link="link{joint_index}"/><origin xyz="{place}"/><axis xyz="{axis}"/>'
        f'<limit lower="-{TEST_ARM_LIMIT}" upper="{TEST_ARM_LIMIT}" effort="50" velocity="3"/>'
        "</joint>"
        for joint_index, (place, axis) in enumerate(_JOINTS, start=1)
    )
    return f'<robot name="test_arm">{links}{joints}{_GRIPPER if gripper else ""}</robot>'


def plain_arm_config(*, gripper: bool = False) -> RobotModelConfig:
    """The arm with one planning group, "manipulator", from its base to its flange, or to
    ``link_tcp`` with a gripper."""
    tip = "link_tcp" if gripper else "link7"
    return RobotModelConfig(
        model=RobotModel.from_urdf_string(_urdf(gripper)).with_default_joint_acceleration_limit(
            2.0
        ),
        joint_names=TEST_ARM_JOINTS,
        base_link="link0",
        planning_groups=[
            PlanningGroupDefinition("manipulator", tuple(TEST_ARM_JOINTS), "link0", tip)
        ],
        home_joints=[0.0] * len(TEST_ARM_JOINTS),
    )


class ModuleFactory(Protocol):
    """Creates a started module, with a mocked coordinator unless it gets one."""

    def __call__(self, coordinator: ControlCoordinator | None = None) -> ManipulationModule: ...


def _mock_control_coordinator() -> MagicMock:
    """Create a coordinator reference with safe default execution results."""
    coordinator = MagicMock(spec=ControlCoordinator)
    coordinator.get_joint_positions.return_value = {}

    def invoke(task: str, method: str, args: dict[str, Any] | None = None) -> Any:
        """Tasks are dispatched, polled and cancelled through task_invoke."""
        if method == "execute":
            return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)
        if method == "cancel":
            return TrajectoryCancellationResult(TrajectoryCancellationStatus.ALREADY_STOPPED)
        return DEFAULT

    coordinator.task_invoke.return_value = TrajectoryStatus(state=TrajectoryState.IDLE)
    coordinator.task_invoke.side_effect = invoke
    return coordinator


def _test_model() -> RobotModelConfig:
    return RobotModelConfig(
        model=RobotModel.from_file(Path("/test/model.urdf")),
        joint_names=["arm/j0"],
        base_link="base",
        planning_groups=[PlanningGroupDefinition("manipulator", ("arm/j0",), "base", "tool")],
    )


@contextmanager
def started_modules(mocker: MockerFixture) -> Iterator[ModuleFactory]:
    """A factory of started modules that plan nothing. Every one is stopped at the end."""
    modules: list[ManipulationModule] = []

    def create(coordinator: ControlCoordinator | None = None) -> ManipulationModule:
        module = ManipulationModule(model=_test_model())
        modules.append(module)
        module._control_coordinator = (
            coordinator if coordinator is not None else _mock_control_coordinator()
        )
        cast("Any", module).coordinator_joint_state = None
        # Nulling a port drops it from Module.inputs, so start() does not bind
        # handle_voxel_map and no transport is needed. Same reason as above.
        cast("Any", module).voxel_map = None
        cast("Any", module).objects = None
        mocker.patch.object(module, "_initialize_planning")
        module.start()
        return module

    try:
        yield create
    finally:
        for module in reversed(modules):
            module.stop()
