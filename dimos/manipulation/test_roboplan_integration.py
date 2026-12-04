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

"""Self-hosted integration tests for official RoboPlan Cartesian planning."""

import importlib
from pathlib import Path
from typing import Any, Literal

import numpy as np
import pytest

pytest.importorskip("roboplan.cartesian_planning")
roboplan_world_module = importlib.import_module("dimos.manipulation.planning.world.roboplan_world")
roboplan_planner_module = importlib.import_module(
    "dimos.manipulation.planning.planners.roboplan_planner"
)

from dimos.core.coordination.blueprints import MetaBlueprint
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.planners.roboplan_config import (
    RoboPlanCartesianPathConfig,
    RoboPlanPlannerConfig,
)
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import ObstacleType, PlanningStatus
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.manipulation.planning.trajectory_generator.config import (
    RoboPlanTOPPRAParametrizationConfig,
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
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.manipulators.openyam.blueprints.basic import openyam_planner_coordinator
from dimos.robot.manipulators.openyam.blueprints.teleop import keyboard_teleop_openyam_planner
from dimos.robot.manipulators.seeed_b601_dm.blueprints.basic import (
    seeed_b601_dm_planner_coordinator,
)
from dimos.robot.manipulators.xarm.config import (
    make_dual_xarm6_model_config,
    make_xarm6_model_config,
)
from dimos.utils.transform_utils import pose_to_matrix

pytestmark = pytest.mark.self_hosted


@pytest.fixture
def roboplan_types() -> tuple[type[Any], type[Any]]:
    """Reload real bindings after any fake-binding tests in the same pytest process."""
    world_type = importlib.reload(roboplan_world_module).RoboPlanWorld
    planner_type = importlib.reload(roboplan_planner_module).RoboPlanPlanner
    return world_type, planner_type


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


@pytest.fixture
def scalar_world(tmp_path, roboplan_types):
    model_path = tmp_path / "scalar.urdf"
    model_path.write_text("""
        <robot name="scalar">
          <link name="base"/>
          <link name="arm"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
          <joint name="slide" type="prismatic">
            <parent link="base"/><child link="arm"/><axis xyz="1 0 0"/>
            <limit lower="-2" upper="2" effort="1" velocity="0.2" acceleration="0.4"/>
          </joint>
        </robot>
    """)
    config = RobotModelConfig(
        model=RobotModel.from_file(model_path),
        joint_names=["slide"],
        base_link="base",
        base_pose=PoseStamped(frame_id="world", position=[1, 0, 0]),
        planning_groups=[
            PlanningGroupDefinition(
                name="arm", joint_names=("slide",), base_link="base", tip_link="arm"
            )
        ],
    )
    world = roboplan_types[0]()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    world.sync_from_joint_state(JointState(name=["slide"], position=[0.0]))
    return world


@pytest.mark.parametrize("selected", [False, True], ids=["full", "selected"])
def test_real_rrt_tolerates_only_bounded_measured_start_overshoot(
    tmp_path, roboplan_types, selected
):
    model_path = tmp_path / "stop.urdf"
    model_path.write_text("""
        <robot name="stop">
          <link name="base"/><link name="arm"/>
          <joint name="joint2" type="revolute">
            <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
            <limit lower="0" upper="2" effort="1" velocity="1" acceleration="2"/>
          </joint>
        </robot>
    """)
    config = RobotModelConfig(
        model=RobotModel.from_file(model_path),
        joint_names=["joint2"],
        base_link="base",
        planning_groups=[
            PlanningGroupDefinition(
                name="arm", joint_names=("joint2",), base_link="base", tip_link="arm"
            )
        ],
    )
    world = roboplan_types[0]()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    planner = roboplan_types[1](world, RoboPlanPlannerConfig())
    selection = world._planning_groups.select(("arm",))

    def state(q: float) -> JointState:
        return JointState(name=["joint2"], position=[q])

    def plan(start: JointState, goal: JointState):
        if selected:
            return planner.plan_selected_joint_path(world, selection, start, goal, timeout=1.0)
        return planner.plan_joint_path(world, start, goal, timeout=1.0)

    measured = state(-0.05)
    world.sync_from_joint_state(measured)
    result = plan(measured, state(0.1))
    assert result.status == PlanningStatus.SUCCESS, result.message
    assert result.path[0].position == [0.0]
    assert measured.position == [-0.05]
    assert plan(state(-0.2), state(0.1)).status == PlanningStatus.INVALID_START
    assert plan(state(0.1), state(-0.00019)).status == PlanningStatus.INVALID_GOAL


def test_real_contexts_keep_independent_state_and_refresh_geometry(scalar_world):
    world = scalar_world
    with world.scratch_context() as first, world.scratch_context() as second:
        world.set_joint_state(first, JointState(name=["slide"], position=[0.0]))
        world.set_joint_state(second, JointState(name=["slide"], position=[0.4]))
        np.testing.assert_allclose(world.get_link_pose(first, "arm")[:3, 3], [1, 0, 0])
        np.testing.assert_allclose(world.get_link_pose(second, "arm")[:3, 3], [1.4, 0, 0])
        with world.parametrization_model() as model:
            np.testing.assert_allclose(model.scene.getCurrentJointPositions(), [0.0])
        world.add_obstacle(
            Obstacle(
                name="block",
                obstacle_type=ObstacleType.BOX,
                dimensions=(0.1, 0.1, 0.1),
                pose=PoseStamped(frame_id="world", position=[1.4, 0, 0]),
            )
        )
        assert not world.is_collision_free(second)
        assert world.is_collision_free(first)
        assert world.update_obstacle_pose(
            "block", PoseStamped(frame_id="world", position=[1.8, 0, 0])
        )
        assert world.is_collision_free(second)
        assert world.remove_obstacle("block")
        assert world.is_collision_free(second)


def test_real_touch_links_and_overlapping_obstacles(scalar_world):
    world = scalar_world
    at_rest = JointState(name=["slide"], position=[0.0])

    def cube(name: str, x: float, **fields: Any) -> Obstacle:
        return Obstacle(
            name=name,
            obstacle_type=ObstacleType.BOX,
            dimensions=(0.1, 0.1, 0.1),
            pose=PoseStamped(frame_id="world", position=[x, 0, 0]),
            **fields,
        )

    # Two obstacles overlapping each other, clear of the arm's cube at x = 1.
    world.add_obstacle(cube("wall", 1.5))
    world.add_obstacle(cube("shelf", 1.55))
    assert world.check_config_collision_free(at_rest)
    world.add_obstacle(cube("part", 1.05))
    assert not world.check_config_collision_free(at_rest)
    assert world.update_obstacle(cube("part", 1.05, touch_links=("arm",)))
    assert world.check_config_collision_free(at_rest)
    with pytest.raises(ValueError, match="hand"):
        world.add_obstacle(cube("held", 1.05, touch_links=("hand",)))


def test_real_attach_uses_the_live_state_not_the_last_checked_one(scalar_world):
    world = scalar_world

    def at(x: float) -> JointState:
        return JointState(name=["slide"], position=[x])

    def cube(name: str, x: float) -> Obstacle:
        return Obstacle(
            name=name,
            obstacle_type=ObstacleType.BOX,
            dimensions=(0.1, 0.1, 0.1),
            pose=PoseStamped(frame_id="world", position=[x, 0, 0]),
        )

    def scene_q() -> np.ndarray:
        with world.parametrization_model() as model:
            return np.asarray(model.scene.getCurrentJointPositions())

    world.add_obstacle(cube("held", 1.2))
    world.check_edge_collision_free(at(0.5), at(0.6))
    np.testing.assert_allclose(scene_q(), [0.5])
    with pytest.raises(ValueError, match="no_such_link"):
        world.attach_obstacle("held", "no_such_link")
    assert world.attach_obstacle("held", "arm")

    world.add_obstacle(cube("probe", 1.6))
    assert world.check_config_collision_free(at(0.0))
    assert not world.check_config_collision_free(at(0.4))
    assert world.remove_obstacle("probe")

    world.sync_from_joint_state(at(0.3))
    world.check_edge_collision_free(at(-0.5), at(-0.4))
    np.testing.assert_allclose(scene_q(), [-0.5])
    assert world.get_obstacle_pose("held").position.x == pytest.approx(1.5)
    world.add_obstacle(cube("probe", 1.9))
    assert not world.check_config_collision_free(at(0.7))
    assert world.remove_obstacle("held")
    assert world.check_config_collision_free(at(0.7))


def test_real_rrt_and_toppra_use_finite_prepared_limits(scalar_world, roboplan_types, monkeypatch):
    world = scalar_world
    group = world.all_planning_group()
    with world.parametrization_model() as model:
        np.testing.assert_allclose(model.scene.getVelocityLimitVectors(group.name), [[-0.2], [0.2]])
        np.testing.assert_allclose(
            model.scene.getAccelerationLimitVectors(group.name), [[-0.4], [0.4]]
        )
    assert world.get_prepared_model().joint_space.acceleration_limits == (0.4,)

    planner = roboplan_types[1](world, RoboPlanPlannerConfig())
    start = JointState(name=["slide"], position=[0.0])
    goal = JointState(name=["slide"], position=[0.5])
    result = planner.plan_joint_path(world, start, goal, timeout=1.0)
    assert result.status == PlanningStatus.SUCCESS, result.message
    selection = world._planning_groups.select(("arm",))
    # The integration fixture reloads World after fake bindings. Restore the
    # parametrizer's type binding after this test so earlier imports stay valid.
    parameterizer_module = importlib.import_module(
        "dimos.manipulation.planning.trajectory_generator.roboplan_toppra_parametrizer"
    )
    monkeypatch.setattr(parameterizer_module, "RoboPlanWorld", type(world))
    parameterizer_type = parameterizer_module.RoboPlanTOPPRAParametrizer
    plan = parameterizer_type(RoboPlanTOPPRAParametrizationConfig()).materialize_plan(
        world, selection, result
    )
    np.testing.assert_allclose(plan.trajectory.points[0].positions, [0.0])
    np.testing.assert_allclose(plan.trajectory.points[-1].positions, [0.5])
    velocities = np.asarray([point.velocities for point in plan.trajectory.points])
    times = np.asarray([point.time_from_start for point in plan.trajectory.points])
    accelerations = np.diff(velocities, axis=0) / np.diff(times)[:, None]
    assert np.max(np.abs(velocities)) <= 0.2 * 1.05
    assert np.max(np.abs(accelerations)) <= 0.4 * 1.05
    assert world.check_edge_collision_free(start, goal)


@pytest.mark.parametrize("lower, upper, expected", [(0.01, 0.06, 0.01), (-0.06, -0.01, -0.01)])
def test_real_rrt_initializes_unplanned_joints_within_limits(
    scalar_world: Any,
    roboplan_types: tuple[type[Any], type[Any]],
    lower: float,
    upper: float,
    expected: float,
) -> None:
    config = scalar_world.get_prepared_model().config
    config = config.model_copy(
        update={
            "model": config.model.with_added_joints(
                JointDescription(
                    name="finger",
                    type="prismatic",
                    parent_link="arm",
                    child_link="finger_link",
                    lower=lower,
                    upper=upper,
                    velocity=1.0,
                    effort=1.0,
                )
            )
        }
    )
    world = roboplan_types[0]()
    world.load_model(prepare_robot_model(config))
    world.finalize()
    start = JointState(name=["slide"], position=[0.0])
    goal = JointState(name=["slide"], position=[0.5])
    world.sync_from_joint_state(start)
    planner = roboplan_types[1](world, RoboPlanPlannerConfig())

    result = planner.plan_joint_path(world, start, goal, timeout=1.0)

    assert result.is_success(), result.message
    np.testing.assert_allclose(result.path[0].position, start.position)
    np.testing.assert_allclose(result.path[-1].position, goal.position)
    with world.parametrization_model() as model:
        np.testing.assert_allclose(model.scene.getCurrentJointPositions(), [0.0, expected])
    # Initialization must not clamp an invalid measured planning joint.
    invalid = planner.plan_joint_path(world, JointState(name=["slide"], position=[3.0]), goal)
    assert invalid.status == PlanningStatus.INVALID_START, invalid.message
    assert not invalid.path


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
    from dimos.robot.manipulators.xarm.config import make_xarm7_model_config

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

    # The gripper points down, its tip 5 cm over a table.
    world.sync_from_joint_state(at(1.2))
    with world.scratch_context() as ctx:
        x, y, z = (float(v) for v in world.get_link_pose(ctx, "link_tcp")[:3, 3])
    table_top = z - 0.05
    world.add_obstacle(box("table", [x, y, table_top - 0.015], (0.6, 0.6, 0.03)))
    # A 4 cm block in the fingers, as hold_object adds it: 1 cm off the table,
    # attached to the tip, the hand allowed to touch it.
    world.add_obstacle(box("held", [x, y, table_top + 0.03], (0.04, 0.04, 0.04)))
    hand = [
        "link_eef",
        "xarm_gripper_base_link",
        "left_outer_knuckle",
        "left_inner_knuckle",
        "right_outer_knuckle",
        "right_inner_knuckle",
        "link_tcp",
        "left_finger",
        "right_finger",
    ]
    assert world.attach_obstacle("held", "link_tcp", hand)

    # The grasp pose is free, so plans can start from it.
    assert world.check_config_collision_free(at(1.2))
    # 2 cm lower the block is in the table; the arm alone is not.
    assert not world.check_config_collision_free(at(1.14))
    assert world.remove_obstacle("held")
    assert world.check_config_collision_free(at(1.14))
