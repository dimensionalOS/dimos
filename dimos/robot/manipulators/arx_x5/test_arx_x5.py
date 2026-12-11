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

import numpy as np
import pytest

from dimos.control.contract.limits import limits
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.manipulation.planning.world import roboplan_world as roboplan_world_module
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.arx_x5.config import (
    DUAL_X5_ARM_JOINTS,
    DUAL_X5_HOME_JOINTS,
    DUAL_X5_MOUNTS,
    X5_GRASP_FRAME_OFFSET_M,
    dual_x5_coordinator_connection,
    dual_x5_model_config,
)

pytestmark = pytest.mark.self_hosted


@pytest.fixture(scope="module")
def world() -> roboplan_world_module.RoboPlanWorld:
    world = roboplan_world_module.RoboPlanWorld()
    world.load_model(prepare_robot_model(dual_x5_model_config()))
    world.finalize()
    return world


def _link_poses(
    world: roboplan_world_module.RoboPlanWorld, joints: list[float], links: list[str]
) -> list[np.ndarray]:
    with world.scratch_context() as ctx:
        world.set_joint_state(ctx, JointState(name=list(DUAL_X5_ARM_JOINTS), position=joints))
        return [world.get_link_pose(ctx, link) for link in links]


@pytest.mark.parametrize("side", ["left", "right"])
def test_each_arm_stands_at_robodojos_mount_facing_the_table(
    world: roboplan_world_module.RoboPlanWorld, side: str
) -> None:
    base, link6, grasp = _link_poses(
        world, DUAL_X5_HOME_JOINTS, [f"{side}_base_link", f"{side}_link6", f"{side}_grasp_frame"]
    )

    assert base[:3, 3] == pytest.approx(DUAL_X5_MOUNTS[side])
    # RoboDojo turns each arm a quarter turn about z: the arm's x is the world's y.
    assert base[:3, 0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-6)
    # The grasp frame is out along the gripper: z along the approach, y the closing direction.
    assert grasp[:3, 3] - link6[:3, 3] == pytest.approx(
        [0.0, X5_GRASP_FRAME_OFFSET_M, 0.0], abs=1e-6
    )
    assert grasp[:3, 2] == pytest.approx(link6[:3, 0], abs=1e-6)
    assert grasp[:3, 1] == pytest.approx(link6[:3, 1], abs=1e-6)


def test_home_pose_is_collision_free(world: roboplan_world_module.RoboPlanWorld) -> None:
    home = JointState(name=list(DUAL_X5_ARM_JOINTS), position=DUAL_X5_HOME_JOINTS)

    assert world.check_config_collision_free(home)


def test_coordinator_drives_both_arms_and_grippers_by_position() -> None:
    table = limits(dual_x5_coordinator_connection())

    assert list(table) == [
        *(f"arm/{joint}/position" for joint in DUAL_X5_ARM_JOINTS),
        "arm/left_gripper/position",
        "arm/right_gripper/position",
    ]
    # A gripper is 0 closed, 1 open, as RoboDojo takes it.
    gripper = table["arm/right_gripper/position"]
    assert (gripper.lo, gripper.hi) == pytest.approx((0.0, 1.0))
    # RoboDojo's URDF allows +-10 rad; the planner keeps each joint within one turn.
    assert table["arm/left_joint1/position"].hi == pytest.approx(np.pi)


def test_each_arm_is_its_own_planning_group() -> None:
    config = dual_x5_model_config(robot="arm")

    assert config.joint_names == [f"arm/{joint}" for joint in DUAL_X5_ARM_JOINTS]
    groups = {group.name: group for group in config.planning_groups}
    assert list(groups) == ["left_manipulator", "right_manipulator"]
    assert groups["left_manipulator"].joint_names == tuple(config.joint_names[:6])
    assert groups["right_manipulator"].tip_link == "right_grasp_frame"
