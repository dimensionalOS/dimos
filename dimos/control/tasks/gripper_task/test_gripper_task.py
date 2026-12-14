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

from pathlib import Path

import pytest

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import TaskConfig
from dimos.control.task import ControlMode, CoordinatorState, JointStateSnapshot
from dimos.control.tasks.gripper_task.gripper_task import (
    GripperControlTask,
    GripperControlTaskConfig,
    create_task,
)
from dimos.control.tasks.gripper_task.settle import SettleState
from dimos.control.tasks.registry import control_task_registry
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.assets.model import RobotModel


def _task() -> GripperControlTask:
    return GripperControlTask(
        "tool",
        GripperControlTaskConfig(joint_names=["arm/tool_joint"]),
        limits=[(0.0, 850.0)],
    )


def _state(**positions: float) -> CoordinatorState:
    return CoordinatorState(
        joints=JointStateSnapshot(joint_positions=positions),
        t_now=0.0,
    )


def test_normalized_and_native_commands_share_the_joint_path() -> None:
    task = _task()
    assert task.set_normalized([0.5])
    output = task.compute(_state())
    assert output is not None
    assert output.positions == [425.0]
    assert output.mode is ControlMode.SERVO_POSITION

    assert task.set_position([612.0])
    output = task.compute(_state())
    assert output is not None
    assert output.positions == [612.0]


@pytest.mark.parametrize("bad", [[9999.0], [float("nan")], []])
def test_invalid_command_does_not_replace_the_latched_target(bad: list[float]) -> None:
    task = _task()
    assert task.set_position([100.0])
    assert task.set_position(bad) is False
    output = task.compute(_state())
    assert output is not None
    assert output.positions == [100.0]


def test_measured_normalized_value_is_not_clamped() -> None:
    task = _task()
    task.compute(_state(**{"arm/tool_joint": 1275.0}))
    assert task.get_normalized() == [1.5]


@pytest.mark.parametrize(("opening", "expected"), [(0.0, 0.0), (0.5, 425.0), (1.0, 850.0)])
def test_stream_input_routes_through_normalized_command(opening: float, expected: float) -> None:
    task = _task()
    assert task.on_gripper_command(Float32(data=opening), 0.0)
    output = task.compute(_state())
    assert output is not None
    assert output.positions == [expected]


@pytest.mark.parametrize("opening", [-0.1, 1.1, float("nan")])
def test_stream_input_rejects_invalid_normalized_opening(opening: float) -> None:
    task = _task()

    assert task.on_gripper_command(Float32(data=opening), 0.0) is False
    assert task.compute(_state()) is None


def _cfg(joints: list[str]) -> TaskConfig:
    return TaskConfig(name="tool", type="gripper", joint_names=joints, priority=20)


@pytest.mark.parametrize("limits", [[(0.0, 0.0)], [(float("-inf"), 1.0)]])
def test_task_requires_finite_ordered_limits(limits: list[tuple[float, float]]) -> None:
    with pytest.raises(ValueError, match="finite ordered limits"):
        GripperControlTask(
            "tool",
            GripperControlTaskConfig(joint_names=["arm/tool_joint"]),
            limits=limits,
        )


@pytest.fixture
def source(tmp_path: Path):
    def build(robot: str, *, position: bool = True, continuous: bool = False) -> ConnectionSource:
        path = tmp_path / f"{robot}.urdf"
        bounds = "" if continuous else 'lower="0" upper="0.08"'
        kind = "continuous" if continuous else "prismatic"
        path.write_text(
            f'<robot name="{robot}"><link name="base"/><link name="tip"/>'
            f'<joint name="jaw" type="{kind}"><parent link="base"/><child link="tip"/>'
            f'<limit {bounds} velocity="1" effort="10"/></joint></robot>'
        )
        interface = Interface.POSITION if position else Interface.VELOCITY
        return ConnectionSource(
            ConnectionConfig(
                source=robot,
                model=RobotModel.from_file(path),
                joint_commands={"jaw": (interface,)},
            ),
            commands=["position_command" if position else "velocity_command"],
            readings=["joint_state"],
            reading_timeout_s=1.0,
        )

    return build


def test_registry_resolves_each_gripper_joint_from_its_own_source(source) -> None:
    left, right = source("left"), source("right")
    task = control_task_registry.create(
        "gripper", _cfg(["right/jaw", "left/jaw"]), connections={"left": left, "right": right}
    )
    assert isinstance(task, GripperControlTask)
    assert task.set_normalized([0.25, 0.75])
    output = task.compute(_state())
    assert output is not None
    assert output.joint_names == ["right/jaw", "left/jaw"]
    assert output.positions == pytest.approx([0.02, 0.06])
    assert left.position_limit("left/jaw").hi == 0.08
    assert not left.ready_for_control()  # Limit discovery never relies on feedback.


@pytest.mark.parametrize(
    "names,expected",
    [
        ([], "requires at least one joint"),
        (["arm/jaw", "arm/jaw"], "duplicates"),
        (["missing/jaw"], "no connection source"),
        (["arm/unknown"], "no declared position command"),
    ],
)
def test_connection_gripper_rejects_invalid_joint_selection(source, names, expected) -> None:
    with pytest.raises(ValueError, match=expected):
        create_task(_cfg(names), connections={"arm": source("arm")})


@pytest.mark.parametrize("position,continuous", [(False, False), (True, True)])
def test_connection_gripper_requires_a_bounded_position_command(
    source, position, continuous
) -> None:
    connection = source("arm", position=position, continuous=continuous)
    with pytest.raises(ValueError, match="position command|bounded position range"):
        create_task(_cfg(["arm/jaw"]), connections={"arm": connection})


def test_settling_task_stops_commanding_once_the_jaws_stop() -> None:
    """In lockstep a gripper command steps the robot: stop once three readings agree."""
    task = GripperControlTask(
        "jaw",
        GripperControlTaskConfig(
            joint_names=["arm/jaw"],
            travel=[(-0.01, 0.044)],
            settle_ticks=3,
            settle_tolerance=0.005,
        ),
        limits=[(-0.011, 0.045)],
    )
    assert task.settled() == SettleState(settled=False, moved=False)
    assert task.get_travel() == {"arm/jaw": (-0.01, 0.044)}
    assert task.set_normalized([0.0])
    # The jaws close from open and stop on an object at 0.4 of travel.
    readings = [0.044, 0.03, 0.02, 0.0116, 0.0116, 0.0116, 0.0116]
    sent = 0
    for reading in readings:
        output = task.compute(_state(**{"arm/jaw": reading}))
        if output is None:
            break
        assert output.positions == [-0.01]
        sent += 1
    assert sent == 5
    assert task.settled() == SettleState(settled=True, moved=True)
    assert task.get_normalized() == pytest.approx([0.4])
    assert task.compute(_state(**{"arm/jaw": 0.0116})) is None


def test_jaws_that_never_move_settle_only_at_the_target() -> None:
    """A reading before the jaws react is not a settle: still jaws must be at the target."""
    task = GripperControlTask(
        "jaw",
        GripperControlTaskConfig(joint_names=["arm/jaw"], settle_ticks=2),
        limits=[(0.0, 1.0)],
    )
    assert task.set_normalized([1.0])
    for _ in range(5):
        assert task.compute(_state(**{"arm/jaw": 0.5})) is not None
    assert task.settled() == SettleState(settled=False, moved=False)

    assert task.set_normalized([0.5])
    outputs = [task.compute(_state(**{"arm/jaw": 0.5})) for _ in range(3)]
    assert [output is not None for output in outputs] == [True, True, False]
    assert task.settled() == SettleState(settled=True, moved=False)


def test_travel_must_lie_within_the_limits() -> None:
    with pytest.raises(ValueError, match="travel"):
        GripperControlTask(
            "jaw",
            GripperControlTaskConfig(joint_names=["j"], travel=[(-0.02, 0.044)]),
            limits=[(-0.011, 0.045)],
        )


def test_tasks_without_settling_do_not_report_it() -> None:
    assert _task().settled() is None
