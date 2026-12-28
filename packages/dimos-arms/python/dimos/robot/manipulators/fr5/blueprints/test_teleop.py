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

from collections.abc import Iterator
import importlib
import math
from pathlib import Path
import sys
from typing import Any
from unittest.mock import Mock, call

import pytest
from pytest_mock import MockerFixture

pytest.importorskip("dimos.registry.teleop", reason="dimos-teleop is not installed")

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.limits import movable_joints
from dimos.control.coordinator import TaskConfig
from dimos.control.task import CoordinatorState, JointStateSnapshot
from dimos.control.tasks.registry import control_task_registry
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.stream import Out
from dimos.manipulation.grippers.description import PGI_140_80_URDF
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.msgs.geometry_msgs.TwistStamped import TwistStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.protocol.rpc.spec import RPCSpec
from dimos.robot.manipulators.fr5.blueprints.teleop import (
    FR5ManipulationConfig,
    FR5ManipulationModule,
    FR5TwistCoordinator,
    _keyboard_teleop,
    fr5_remaps,
    keyboard_teleop_fr5,
)
from dimos.robot.manipulators.fr5.config import (
    FR5_HOME_DEG,
    FR5_JOINT_NAMES,
    FR5_MAX_JOINT_VELOCITY_RAD_S,
    FR5_SOFT_LIMITS_DEG,
    fr5_coordinator_connection,
    make_fr5_model_config,
)
from dimos.robot.manipulators.fr5.connection import FR5Connection
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule


def _modules(blueprint: MetaBlueprint) -> tuple[Blueprint, dict[type, dict[str, Any]]]:
    solid = blueprint.solidify()
    return solid, {atom.module: atom.kwargs for atom in solid.blueprints}


def _tasks(modules: dict[type, dict[str, Any]]) -> dict[str, TaskConfig]:
    return {task.type: task for task in modules[FR5TwistCoordinator]["tasks"]}


def test_keyboard_jogs_the_wrist_through_the_connection() -> None:
    blueprint, modules = _modules(keyboard_teleop_fr5)
    tasks = _tasks(modules)

    assert set(modules) == {
        KeyboardTeleopModule,
        FR5TwistCoordinator,
        FR5Connection,
        FR5ManipulationModule,
    }
    assert modules[FR5Connection]["gripper"]
    assert "gripper_urdf" not in modules[FR5ManipulationModule]
    assert list(modules[FR5TwistCoordinator]["connections"][0].joint_commands) == list(
        FR5_JOINT_NAMES
    )
    assert tasks["eef_twist"].joint_names == list(FR5_JOINT_NAMES)
    assert tasks["trajectory"].joint_names == list(FR5_JOINT_NAMES)
    # A jog takes over from a planned trajectory.
    assert tasks["eef_twist"].priority > tasks["trajectory"].priority
    assert tasks["eef_twist"].params["target_frame"] == "wrist3_link"
    assert modules[FR5TwistCoordinator]["tick_rate"] == 125.0
    assert blueprint.remapping_map == {
        ("fr5connection", "position_command"): "arm_position_command",
        ("ControlCoordinator", "arm_joint_state"): "joint_state",
    }


def test_replacement_gripper_can_be_selected_from_the_cli() -> None:
    parser = BlueprintConfigParser(keyboard_teleop_fr5.solidify())
    config = parser.parse(
        ["--fr5connection.gripper-index", "2", "--fr5connection.gripper-type", "1"], environ={}
    ).module_configs["fr5connection"]
    assert (config["gripper_index"], config["gripper_type"]) == (2, 1)


def test_planner_gripper_urdf_can_be_replaced_from_the_cli(tmp_path: Path) -> None:
    urdf = tmp_path / "jaw.urdf"
    urdf.write_text(PGI_140_80_URDF.read_text())
    parser = BlueprintConfigParser(keyboard_teleop_fr5.solidify())
    kwargs = parser.parse(["--gripper-urdf", str(urdf)], environ={}).module_configs[
        "fr5manipulationmodule"
    ]
    assert kwargs["gripper_urdf"] == urdf
    assert FR5ManipulationConfig(model=make_fr5_model_config()).gripper_urdf == PGI_140_80_URDF


def test_hardware_teleop_is_ready_with_just_the_six_arm_readings() -> None:
    _, modules = _modules(keyboard_teleop_fr5)
    [declaration] = modules[FR5TwistCoordinator]["connections"]
    source = ConnectionSource(declaration, ["position_command"], ["joint_state"], 0.1)
    home = [math.radians(angle) for angle in FR5_HOME_DEG]

    source.on_message("joint_state", JointState(name=list(FR5_JOINT_NAMES), position=home))

    assert source.ready_for_control()
    assert source.command({}) == {
        f"{joint}/position": angle for joint, angle in zip(FR5_JOINT_NAMES, home, strict=True)
    }
    assert set(_tasks(modules)) == {"eef_twist", "trajectory"}
    assert "gripper_tasks" not in modules[FR5ManipulationModule]


@pytest.mark.self_hosted
def test_jogs_sliders_and_plans_all_keep_to_one_speed_below_what_the_connection_refuses() -> None:
    model = fr5_coordinator_connection().model
    assert model is not None
    _, modules = _modules(keyboard_teleop_fr5)
    tasks = _tasks(modules)
    slow = dict.fromkeys(FR5_JOINT_NAMES, FR5_MAX_JOINT_VELOCITY_RAD_S)

    assert tasks["eef_twist"].params["max_joint_velocity_rad_s"] == FR5_MAX_JOINT_VELOCITY_RAD_S
    # The Viser joint sliders and planned trajectories both run on this task.
    assert tasks["trajectory"].params["velocity_limits"] == slow
    assert {
        joint.name: joint.velocity for joint in movable_joints(make_fr5_model_config().model)
    } == slow
    assert all(
        joint.velocity is not None and FR5_MAX_JOINT_VELOCITY_RAD_S < joint.velocity
        for joint in movable_joints(model)
    )


def test_clear_errors_reaches_the_coordinator_to_drop_its_tasks() -> None:
    blueprint, _ = _modules(keyboard_teleop_fr5)
    [connection] = [atom for atom in blueprint.blueprints if atom.module is FR5Connection]

    assert resolve_module_refs(blueprint)[connection.name, "_commander"] == "ControlCoordinator"


def _state(positions: list[float], t_now: float) -> CoordinatorState:
    still = dict.fromkeys(FR5_JOINT_NAMES, 0.0)
    joints = JointStateSnapshot(
        joint_positions=dict(zip(FR5_JOINT_NAMES, positions, strict=True)),
        joint_velocities=still,
        joint_efforts=still,
        timestamp=t_now,
    )
    return CoordinatorState(joints=joints, t_now=t_now, dt=0.008)


@pytest.mark.self_hosted
@pytest.mark.parametrize("task_type", ["trajectory", "eef_twist"])
def test_a_target_from_before_clear_errors_is_not_followed_after_it(task_type: str) -> None:
    _, modules = _modules(keyboard_teleop_fr5)
    config = _tasks(modules)[task_type]
    task = control_task_registry.create(config.type, config, connections={})
    home = [math.radians(angle) for angle in FR5_HOME_DEG]
    # The arm was dragged 10 degrees from where it was told to go.
    dragged = [angle - math.radians(10.0) for angle in home]
    if task_type == "trajectory":
        # As the Viser joint sliders command it.
        assert task.on_joint_command(JointState(name=list(FR5_JOINT_NAMES), position=home), 1.0)
    else:
        twist = TwistStamped()
        twist.linear.x = 0.05
        assert task.on_ee_twist_command(twist, 1.0)
    moving = task.compute(_state(dragged, 1.008))
    assert moving is not None and moving.positions != pytest.approx(dragged)

    # What clear_errors() does to the coordinator's tasks.
    task.set_estop(True)
    task.set_estop(False)

    # Nothing is commanded, or the arm is held where it is.
    after = task.compute(_state(dragged, 1.016)) if task.is_active() else None
    assert after is None or after.positions == pytest.approx(dragged)


@pytest.mark.self_hosted
def test_no_command_reaches_a_soft_limit_where_the_controller_faults() -> None:
    model = fr5_coordinator_connection().model
    assert model is not None

    for joint, (lower, upper) in zip(movable_joints(model), FR5_SOFT_LIMITS_DEG, strict=True):
        assert joint.lower is not None and joint.upper is not None
        assert math.degrees(joint.lower) == pytest.approx(lower + 2.0)
        assert math.degrees(joint.upper) == pytest.approx(upper - 2.0)


class _LocalRPC(Mock, RPCSpec):
    """Keep module lifecycle calls in process."""


# The modules that bind the roboplan library, and each other, as they are imported.
_ROBOPLAN_MODULES = (
    "dimos.manipulation.planning.world.roboplan_world",
    "dimos.manipulation.planning.planners.roboplan_planner",
    "dimos.manipulation.planning.trajectory_generator.roboplan_toppra_parametrizer",
    "dimos.manipulation.planning.backends.roboplan",
)


@pytest.fixture
def roboplan_world(monkeypatch: pytest.MonkeyPatch) -> type[Any]:
    """RoboPlanWorld from copies of the roboplan modules that only this test sees.

    Other tests in the process reload those modules, some against a fake
    roboplan: their namespaces may hold the fake, or a RoboPlanWorld that is
    no longer the class the parametrizer checks for. The planning factory
    imports them as it builds a planner, so with their entries taken out of
    sys.modules it imports new ones, bound to the real library and to each
    other. The entries, and the packages' attributes for them, are put back
    after the test.
    """
    for name in _ROBOPLAN_MODULES:
        package, _, module = name.rpartition(".")
        parent = importlib.import_module(package)
        if hasattr(parent, module):
            monkeypatch.setattr(parent, module, getattr(parent, module))
        monkeypatch.delitem(sys.modules, name, raising=False)
    world: type[Any] = importlib.import_module(_ROBOPLAN_MODULES[0]).RoboPlanWorld
    return world


@pytest.mark.self_hosted
@pytest.mark.parametrize("gripper_urdf", [None, PGI_140_80_URDF])
def test_home_is_the_folded_pose_and_the_planner_accepts_it(
    gripper_urdf: Path | None, roboplan_world: type[Any]
) -> None:
    config = make_fr5_model_config(gripper_urdf)
    assert config.home_joints is not None
    assert config.home_joints == pytest.approx([math.radians(angle) for angle in FR5_HOME_DEG])
    world = roboplan_world()
    world.load_model(prepare_robot_model(config))
    world.finalize()

    assert world.check_config_collision_free(
        JointState(name=list(FR5_JOINT_NAMES), position=list(config.home_joints))
    )


def test_keyboard_gripper_commands_are_forwarded_unless_estopped() -> None:
    coordinator = FR5TwistCoordinator(
        connections=[fr5_coordinator_connection()], rpc_transport=_LocalRPC
    )
    keys = Out(Float32, "gripper_command")
    coordinator.set_transport("arm_joint_state", Mock())
    coordinator.set_transport("gripper_command", Mock(subscribe=lambda cb, _: keys.subscribe(cb)))
    forwarded: list[Float32] = []
    coordinator.tool_opening.subscribe(forwarded.append)
    coordinator._gripper = Mock()
    try:
        coordinator.start()
        keys.publish(Float32(data=1))
        coordinator.set_estop(True)
        keys.publish(Float32(data=0.5))
        coordinator.set_estop(False)
        keys.publish(Float32(data=0))
    finally:
        coordinator.stop()

    assert [msg.data for msg in forwarded] == [1, 0]
    assert coordinator._gripper.mock_calls == [
        call.set_gripper_estop(True),
        call.set_gripper_estop(False),
    ]


@pytest.fixture
def stopped_coordinator(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> Iterator[FR5TwistCoordinator]:
    """An emergency-stopped coordinator in a run, which keeps the stop in the run's folder."""
    monkeypatch.setenv("DIMOS_RUN_LOG_DIR", str(tmp_path))
    coordinator = FR5TwistCoordinator(
        connections=[fr5_coordinator_connection()], rpc_transport=_LocalRPC
    )
    coordinator.set_estop(True)
    yield coordinator
    coordinator.stop()


@pytest.mark.parametrize("estopped", [True, False], ids=["stop", "clear"])
def test_the_gripper_stays_stopped_when_the_coordinators_estop_file_fails(
    estopped: bool, stopped_coordinator: FR5TwistCoordinator, mocker: MockerFixture
) -> None:
    stopped_coordinator._gripper = Mock()
    for change in ("touch", "unlink"):
        mocker.patch.object(Path, change, side_effect=PermissionError)

    with pytest.raises(OSError):
        stopped_coordinator.set_estop(estopped)

    assert stopped_coordinator._gripper.mock_calls == [call.set_gripper_estop(True)]


def test_without_a_gripper_the_arm_alone_is_driven_and_planned() -> None:
    _, modules = _modules(_keyboard_teleop(gripper=False).remappings(fr5_remaps()))
    declaration = modules[FR5TwistCoordinator]["connections"][0]

    assert FR5Connection in modules
    assert list(declaration.joint_commands) == list(FR5_JOINT_NAMES)
    assert set(_tasks(modules)) == {"eef_twist", "trajectory"}
    assert "gripper_tasks" not in modules[FR5ManipulationModule]
    assert modules[FR5ManipulationModule]["gripper_urdf"] is None


def test_the_coordinator_asks_the_planner_for_the_gripper() -> None:
    blueprint, _ = _modules(keyboard_teleop_fr5)
    [coordinator] = [atom for atom in blueprint.blueprints if atom.module is FR5TwistCoordinator]

    assert resolve_module_refs(blueprint)[coordinator.name, "_planner"] == "fr5manipulationmodule"
    assert resolve_module_refs(blueprint)[coordinator.name, "_gripper"] == "fr5connection"


@pytest.mark.self_hosted
def test_a_jog_turns_about_the_gripper_tip() -> None:
    _, modules = _modules(keyboard_teleop_fr5)
    coordinator = FR5TwistCoordinator(**modules[FR5TwistCoordinator], rpc_transport=_LocalRPC)
    coordinator._planner = Mock(gripper_mount=lambda: (str(PGI_140_80_URDF), 0.007))
    coordinator.set_transport("arm_joint_state", Mock())
    coordinator.set_transport("gripper_command", Mock())
    try:
        coordinator.start()
        [config] = [task for task in coordinator.config.tasks if task.type == "eef_twist"]
    finally:
        coordinator.stop()
    assert config.params["target_frame"] == "gripper_tcp"

    task = control_task_registry.create(config.type, config, connections={})
    frames = ("gripper_tcp", "wrist3_link")
    # Mid-range, and slow enough for the joints to keep up with the target.
    positions = [math.radians(angle) for angle in (0.0, -90.0, 90.0, -90.0, 90.0, 0.0)]
    start = task.current_frame_poses(_state(positions, 1.0), frames)
    for tick in range(1, 501):
        twist = TwistStamped()
        twist.angular.y = 0.05
        assert task.on_ee_twist_command(twist, 1.0 + tick * 0.008)
        command = task.compute(_state(positions, 1.0 + tick * 0.008))
        assert command is not None
        positions = list(command.positions)
    end = task.current_frame_poses(_state(positions, 6.0), frames)

    def moved(frame: str) -> float:
        return math.dist(
            (start[frame].x, start[frame].y, start[frame].z),
            (end[frame].x, end[frame].y, end[frame].z),
        )

    # The wrist is 0.243 m behind the tip, and swings 0.2 rad around it.
    assert moved("gripper_tcp") < 0.001
    assert moved("wrist3_link") == pytest.approx(0.048, abs=0.002)


@pytest.mark.self_hosted
@pytest.mark.usefixtures("roboplan_world")
def test_the_planner_holds_the_fingers_where_the_controller_measures_them() -> None:
    planner = FR5ManipulationModule(model=make_fr5_model_config(), rpc_transport=_LocalRPC)
    home = [math.radians(angle) for angle in FR5_HOME_DEG]
    arm = JointState(ts=1.0, name=list(FR5_JOINT_NAMES), position=home)
    try:
        planner._initialize_planning()
        assert planner.gripper_mount() == (str(PGI_140_80_URDF), 0.007)
        assert planner._world_monitor is not None

        def jaw() -> float:
            state = planner._world_monitor.get_current_joint_state()
            assert state.name == [*FR5_JOINT_NAMES, "arm/gripper_finger1_joint"]
            assert state.position[:6] == pytest.approx(home)
            return state.position[6]

        # Open until the controller reports.
        planner._on_joint_state(arm)
        assert jaw() == pytest.approx(0.04)
        planner._on_opening(Float32(data=0.25))
        planner._on_joint_state(arm)
        assert jaw() == pytest.approx(0.01)

        planner._started = True
        goal = [angle - math.radians(5.0) for angle in home]
        result = planner.plan_to_joints(
            {"manipulator": JointState(name=list(FR5_JOINT_NAMES), position=goal)}
        )
        assert result.plan is not None, result.message
    finally:
        planner.stop()
