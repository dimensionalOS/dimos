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

"""RoboPlan plans for the arms: their models, their blueprints and a held object."""

import importlib
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Literal

import numpy as np
import pytest

pytest.importorskip("roboplan.cartesian_planning")
roboplan_world_module = importlib.import_module("dimos.manipulation.planning.world.roboplan_world")
roboplan_planner_module = importlib.import_module(
    "dimos.manipulation.planning.planners.roboplan_planner"
)


pytest.importorskip("dimos.registry.teleop", reason="dimos-teleop is not installed")

from dimos.core.coordination.blueprints import MetaBlueprint
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.planners.roboplan_config import (
    RoboPlanCartesianPathConfig,
    RoboPlanPlannerConfig,
)
from dimos.manipulation.planning.spec.enums import ObstacleType, PlanningStatus
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.manipulation.planning.trajectory_generator.config import (
    SimpleTrapezoidParametrizationConfig,
)
from dimos.manipulation.planning.trajectory_generator.simple_parametrizer import (
    SimpleTrapezoidParametrizer,
)
from dimos.manipulation.planning.utils.kinematics_utils import compute_pose_error
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.openyam.blueprints.basic import openyam_planner_coordinator
from dimos.robot.manipulators.openyam.blueprints.teleop import keyboard_teleop_openyam_planner
from dimos.robot.manipulators.seeed_b601_dm.blueprints.basic import (
    seeed_b601_dm_planner_coordinator,
)
from dimos.robot.manipulators.xarm.config import (
    make_dual_xarm6_model_config,
    make_xarm6_model_config,
    make_xarm7_model_config,
)
from dimos.utils.transform_utils import pose_to_matrix

pytestmark = pytest.mark.self_hosted


@pytest.fixture
def roboplan_types() -> tuple[type[Any], type[Any]]:
    return roboplan_world_module.RoboPlanWorld, roboplan_planner_module.RoboPlanPlanner


def _sync_zero_state(
    world: Any,
    joint_names: list[str],
) -> None:
    world.sync_from_joint_state(
        JointState(name=joint_names, position=[0.0] * len(joint_names)),
    )


def test_real_roboplan_plans_fixed_orientation_cartesian_path(
    roboplan_types: tuple[type[Any], type[Any]],
) -> None:
    config = make_xarm6_model_config()
    model_path = Path(config.model.source_path)
    if not model_path.exists():
        pytest.skip(f"xArm model is unavailable: {model_path}")

    world_type, planner_type = roboplan_types
    world = world_type()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    planner = planner_type(world, RoboPlanPlannerConfig())
    _sync_zero_state(world, config.joint_names)
    group_id = "manipulator"
    selection = world._planning_groups.select((group_id,))
    start = JointState(
        name=list(selection.joint_names), position=[0.0] * len(selection.joint_names)
    )
    with world.scratch_context() as ctx:
        planner._apply_selected_state(ctx, start)
        start_pose = world.get_group_ee_pose(ctx, group_id)

    result = planner.plan_cartesian_path(
        world,
        selection,
        start,
        {
            group_id: (
                Transform.identity(),
                Transform(translation=Vector3(0.005, 0.0, 0.0)),
            )
        },
        RoboPlanCartesianPathConfig(
            speed_mode="time_optimal",
            toppra_blend_deviation=0.0,
        ),
    )

    assert result.status == PlanningStatus.SUCCESS, result.message
    assert len(result.path) >= 2
    assert result.timestamps is not None
    assert len(result.timestamps) == len(result.path)
    with world.scratch_context() as ctx:
        planner._apply_selected_state(ctx, result.path[-1])
        final_pose = world.get_group_ee_pose(ctx, group_id)
    expected = pose_to_matrix(start_pose)
    expected[0, 3] += 0.005
    position_error, orientation_error = compute_pose_error(pose_to_matrix(final_pose), expected)
    assert position_error <= 0.005
    assert orientation_error <= 0.01


def test_real_roboplan_synchronizes_different_length_dual_arm_targets(
    roboplan_types: tuple[type[Any], type[Any]],
) -> None:
    config = make_dual_xarm6_model_config()
    model_path = Path(config.model.source_path)
    if not model_path.exists():
        pytest.skip(f"xArm model is unavailable: {model_path}")

    world_type, planner_type = roboplan_types
    world = world_type()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    planner = planner_type(world, RoboPlanPlannerConfig())
    _sync_zero_state(world, config.joint_names)
    left_group_id = "left_arm"
    right_group_id = "right_arm"
    selection = world._planning_groups.select((left_group_id, right_group_id))
    start = JointState(
        name=list(selection.joint_names), position=[0.0] * len(selection.joint_names)
    )

    result = planner.plan_cartesian_path(
        world,
        selection,
        start,
        {
            left_group_id: (
                Transform.identity(),
                Transform(translation=Vector3(0.0015, 0.001, 0.0)),
                Transform(translation=Vector3(0.003, 0.0, 0.0)),
            ),
            right_group_id: (
                Transform.identity(),
                Transform(translation=Vector3(0.005, 0.0, 0.0)),
            ),
        },
        RoboPlanCartesianPathConfig(),
    )

    assert result.status == PlanningStatus.SUCCESS, result.message
    assert result.timestamps is not None
    assert len(result.timestamps) == len(result.path)
    assert all(state.name == list(selection.joint_names) for state in result.path)


@pytest.mark.parametrize(
    "blueprint",
    [openyam_planner_coordinator, keyboard_teleop_openyam_planner],
    ids=["openyam-planner-coordinator", "keyboard-teleop-openyam-planner"],
)
def test_openyam_blueprints_plan_from_mock_home(
    roboplan_types: tuple[type[Any], type[Any]], blueprint: MetaBlueprint
) -> None:
    atom = next(
        a
        for a in blueprint.solidify().active_blueprints
        if issubclass(a.module, ManipulationModule)
    )
    config = atom.kwargs["model"]
    world = roboplan_types[0]()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    start = JointState(name=config.joint_names, position=config.home_joints)
    goal_positions = list(config.home_joints)
    goal_positions[0] += 0.3
    goal = JointState(name=config.joint_names, position=goal_positions)
    world.sync_from_joint_state(start)
    planner = roboplan_types[1](world, RoboPlanPlannerConfig())

    assert world.check_config_collision_free(start)
    result = planner.plan_joint_path(world, start, goal, timeout=1.0)

    assert result.is_success(), result.message
    np.testing.assert_allclose(result.path[0].position, start.position)
    np.testing.assert_allclose(result.path[-1].position, goal.position)
    assert world.check_edge_collision_free(start, goal)
    # Internal gripper exclusions must preserve collisions with the environment.
    with world.scratch_context() as ctx:
        world.set_joint_state(ctx, start)
        hand_pose = world.get_link_pose(ctx, "hand")
    world.add_obstacle(
        Obstacle(
            name="hand_obstacle",
            obstacle_type=ObstacleType.BOX,
            dimensions=(0.1, 0.1, 0.1),
            pose=PoseStamped(frame_id="world", position=hand_pose[:3, 3].tolist()),
        )
    )
    assert not world.check_config_collision_free(start)


@pytest.mark.parametrize("speed_mode", ["bounded", "time_optimal"])
def test_materialized_cartesian_plan_respects_reduced_joint_speeds(
    roboplan_types: tuple[type[Any], type[Any]],
    speed_mode: Literal["bounded", "time_optimal"],
) -> None:
    atom = next(
        a
        for a in seeed_b601_dm_planner_coordinator.solidify().active_blueprints
        if issubclass(a.module, ManipulationModule)
    )
    config = atom.kwargs["model"]
    world_type, planner_type = roboplan_types
    world = world_type()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    planner = planner_type(world, RoboPlanPlannerConfig())
    selection = PlanningGroupRegistry(config.planning_groups).select(("manipulator",))
    start = JointState(name=list(selection.joint_names), position=[0.0] * 6)
    world.sync_from_joint_state(start)
    result = planner.plan_cartesian_path(
        world,
        selection,
        start,
        {"manipulator": (Transform.identity(), Transform(translation=Vector3(0.05, 0.0, 0.0)))},
        RoboPlanCartesianPathConfig(speed_mode=speed_mode, toppra_blend_deviation=0.0),
    )
    assert result.is_success(), result.message
    parametrizer = SimpleTrapezoidParametrizer(
        SimpleTrapezoidParametrizationConfig(**atom.kwargs["trajectory_parametrization"])
    )
    plan = parametrizer.materialize_plan(world, selection, result)
    velocities = np.asarray([point.velocities for point in plan.trajectory.points])
    times = np.asarray([point.time_from_start for point in plan.trajectory.points])
    positions = np.asarray([point.positions for point in plan.trajectory.points])
    joint_space = world.get_prepared_model().joint_space
    limits = np.asarray(
        [joint_space.coordinate(name).max_velocity for name in selection.joint_names]
    )
    assert np.max(np.abs(velocities) / limits) <= 1.01
    assert np.max(np.abs(np.diff(positions, axis=0) / np.diff(times)[:, None]) / limits) <= 1.01
    assert np.linalg.norm(positions[-1] - positions[0]) > 0.01


def test_real_xarm7_carries_a_held_box_clear_of_the_table(roboplan_types):
    config = make_xarm7_model_config(add_gripper=True)
    prepared = prepare_robot_model(config)
    world = roboplan_types[0]()
    world.load_model(prepared)
    world.finalize()
    names = list(config.joint_names)

    def at(joint4: float) -> JointState:
        return JointState(name=names, position=[0.0, 0.2, 0.0, joint4, 0.0, 1.0, 0.0])

    def box(name: str, position: list[float], size: tuple[float, float, float]) -> Obstacle:
        return Obstacle(
            name=name,
            obstacle_type=ObstacleType.BOX,
            dimensions=size,
            pose=PoseStamped(frame_id="world", position=position),
        )

    world.sync_from_joint_state(at(1.2))
    with world.scratch_context() as ctx:
        x, y, z = (float(v) for v in world.get_link_pose(ctx, "link_tcp")[:3, 3])
    table_top = z - 0.05
    world.add_obstacle(box("table", [x, y, table_top - 0.015], (0.6, 0.6, 0.03)))
    world.add_obstacle(box("held", [x, y, table_top + 0.03], (0.04, 0.04, 0.04)))
    monitor = SimpleNamespace(
        get_prepared_model=lambda: prepared,
        planning_groups=PlanningGroupRegistry(config.planning_groups),
    )
    hand = ManipulationModule._hand_links(SimpleNamespace(_world_monitor=monitor), "link_tcp")  # type: ignore[arg-type]
    assert world.attach_obstacle("held", "link_tcp", hand)

    assert world.check_config_collision_free(at(1.2))
    assert not world.check_config_collision_free(at(1.14))
    assert world.remove_obstacle("held")
    assert world.check_config_collision_free(at(1.14))
