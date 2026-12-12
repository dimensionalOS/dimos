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

"""RoboPlanBackend plans what the RoboPlan pieces plan when called one by one."""

from pathlib import Path

import pytest

pytest.importorskip("roboplan.toppra")
pytest.importorskip("roboplan.rrt")

from dimos.manipulation.planning.backends.roboplan import RoboPlanBackend
from dimos.manipulation.planning.factory import (
    create_kinematics,
    create_planner,
    create_trajectory_parametrizer,
    create_world,
)
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.groups.utils import filter_joint_state_to_selected_joints
from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.manipulation.planning.planners.roboplan_config import RoboPlanPlannerConfig
from dimos.manipulation.planning.spec.enums import PlanningStatus
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.manipulation.planning.trajectory_generator.config import (
    RoboPlanTOPPRAParametrizationConfig,
)
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.xarm.config import make_xarm6_model_config

pytestmark = pytest.mark.self_hosted


def test_pose_plan_matches_the_pieces_called_in_turn() -> None:
    config = make_xarm6_model_config()
    if not Path(config.model.source_path).exists():
        pytest.skip(f"xArm model is unavailable: {config.model.source_path}")
    joints = list(config.joint_names)
    home = JointState(name=joints, position=[0.0] * len(joints))
    reach = JointState(name=joints, position=[0.3, -0.2, -0.5, 0.0, 0.7, 0.0])
    backend = RoboPlanBackend("world")
    backend.load_model(prepare_robot_model(config))
    backend.set_joint_state(home)
    world = create_world("roboplan")
    world.load_model(prepare_robot_model(config))
    world.finalize()
    world.sync_from_joint_state(home)
    kinematics = create_kinematics(config=PinkKinematicsConfig())
    planner = create_planner(RoboPlanPlannerConfig(), world=world, world_backend="roboplan")
    parametrizer = create_trajectory_parametrizer(
        RoboPlanTOPPRAParametrizationConfig(), world_backend="roboplan"
    )
    selection = PlanningGroupRegistry(config.planning_groups).select(("manipulator",))
    group = selection.groups[0]
    assert group.tip_link is not None
    target = backend.get_link_pose(group.tip_link, reach)

    plan = backend.plan_to_poses(selection, home, {group.id: target}, speed_scale=0.5)

    # IK, then a joint path, then timing, from the same seed.
    start = filter_joint_state_to_selected_joints(home, selection.joint_names)
    ik = kinematics.solve_pose_targets(world=world, pose_targets={group: target}, seed=start)
    assert ik.joint_state is not None
    path = planner.plan_selected_joint_path(
        world=world, selection=selection, start=start, goal=ik.joint_state, timeout=10.0
    )
    expected = parametrizer.materialize_plan(
        world=world, selection=selection, result=path, speed_scale=0.5
    )

    # The RRT is randomised, so compare the ends, which IK fixes from the same seed.
    assert plan.status is expected.status is PlanningStatus.SUCCESS
    assert plan.trajectory.joint_names == expected.trajectory.joint_names == joints
    assert plan.path[-1].position == pytest.approx(expected.path[-1].position, abs=1e-9)
    end = expected.trajectory.points[-1].positions
    assert plan.trajectory.points[-1].positions == pytest.approx(end, abs=1e-9)
