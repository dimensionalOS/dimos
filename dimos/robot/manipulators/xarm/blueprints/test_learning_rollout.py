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

from typing import Any

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import JOINT_TRAJECTORY_TASK_NAME
from dimos.core.coordination.blueprints import Blueprint
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.policy.lerobot.guard import outside_workspace, tool_positions
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule
from dimos.robot.manipulators.xarm.blueprints.learning_rollout import (
    XARM6_PICK_LOOK_POSE,
    XARM6_ROLLOUT_ARM_SPEED,
    build_xarm6_rollout,
)

JOINTS = [*[f"arm/joint{i}" for i in range(1, 7)], "arm/drive_joint"]


def _module_kwargs(blueprint: Blueprint, module_type: type) -> dict[str, Any]:
    return next(
        atom.kwargs for atom in blueprint.blueprints if issubclass(atom.module, module_type)
    )


def test_policy_reads_the_wrist_camera_and_drives_arm_and_gripper() -> None:
    blueprint = build_xarm6_rollout(checkpoint="checkpoint", device="cuda").solidify()
    policy = _module_kwargs(blueprint, LeRobotPolicyModule)
    camera = _module_kwargs(blueprint, RealSenseCamera)

    assert policy["policy_path"] == "checkpoint"
    assert policy["device"] == "cuda"
    assert policy["joint_names"] == JOINTS
    assert (policy["image_width"], policy["image_height"]) == (848, 480)
    assert policy["fps"] == 7.5
    assert (camera["width"], camera["height"], camera["fps"]) == (848, 480, 15)


def test_coordinator_has_only_the_capped_trajectory_task() -> None:
    blueprint = build_xarm6_rollout(checkpoint="checkpoint").solidify()
    coordinator = _module_kwargs(blueprint, ControlCoordinator)
    (task,) = coordinator["tasks"]

    assert task.name == JOINT_TRAJECTORY_TASK_NAME
    assert task.joint_names == JOINTS
    limits = task.params["velocity_limits"]
    assert all(limits[name] == XARM6_ROLLOUT_ARM_SPEED for name in JOINTS[:6])
    assert limits["arm/drive_joint"] == 1.0


def test_simulated_rollout_uses_the_mujoco_wrist_camera_at_the_look_pose() -> None:
    blueprint = build_xarm6_rollout(checkpoint="checkpoint", simulated=True).solidify()
    modules = [atom.module for atom in blueprint.active_blueprints]
    from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule

    sim = _module_kwargs(blueprint, MujocoSimModule)
    assert RealSenseCamera not in modules
    assert (sim["width"], sim["height"]) == (848, 480)
    assert sim["camera_name"] == "wrist_camera"
    assert sim["reset_joint_positions"] == XARM6_PICK_LOOK_POSE


def test_policy_runs_under_the_pick_guard_starting_inside_its_box() -> None:
    blueprint = build_xarm6_rollout(checkpoint="checkpoint").solidify()
    guard = _module_kwargs(blueprint, LeRobotPolicyModule)["guard"]

    assert guard.joints == JOINTS[:6]
    assert (guard.max_start_jump_m, guard.max_step_m) == (0.04, 0.03)
    assert (guard.max_tracking_error_m, guard.tracking_lag_s) == (0.02, 0.3)
    look = tool_positions(guard.chain, XARM6_PICK_LOOK_POSE)
    assert not outside_workspace(guard, look)
    # at the zero pose the gripper points down to 6 cm below the table
    assert outside_workspace(guard, tool_positions(guard.chain, [0.0] * 6))
