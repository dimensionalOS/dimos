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

import pytest

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import JOINT_TRAJECTORY_TASK_NAME
from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.policy.lerobot.module import POLICY_IMAGE_STREAMS, LeRobotPolicyModule
from dimos.robot.manipulators.dual_openyam.blueprints.learning_rollout import (
    build_dual_openyam_rollout,
    dual_openyam_lerobot_rollout,
)
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.urdf_manager import UrdfManager
from dimos.teleop.webxr.extensions import ArmTeleopModule

JOINTS = [
    *[f"arm/left_joint{i}" for i in range(1, 7)],
    *[f"arm/right_joint{i}" for i in range(1, 7)],
    "arm/left_gripper",
    "arm/right_gripper",
]
LAUNCH = [
    "--policy.policy-path",
    "/checkpoints/act/pretrained_model",
    "--policy.task",
    "open the shoebox",
    "--left-can-port",
    "follower_l",
    "--right-can-port",
    "follower_r",
    "--dualopenyamconnection.calibration",
    "off",
    "--overhead-camera.serial-number",
    "230322272156",
    "--left-wrist-camera.serial-number",
    "260322272983",
    "--right-wrist-camera.serial-number",
    "260322276650",
]


def test_rollout_runs_the_policy_cameras_and_one_trajectory_task_only() -> None:
    blueprint = build_dual_openyam_rollout(checkpoint="checkpoint", task="t").solidify()
    modules = [atom.module for atom in blueprint.active_blueprints]
    [coordinator] = [
        atom.kwargs
        for atom in blueprint.active_blueprints
        if issubclass(atom.module, ControlCoordinator)
    ]
    [trajectory] = coordinator["tasks"]

    assert sorted(module.__name__ for module in modules) == sorted(
        [
            LeRobotPolicyModule.__name__,
            "DamiaoCoordinator",
            DualOpenYamConnection.__name__,
            UrdfManager.__name__,
            *[RealSenseCamera.__name__] * 3,
        ]
    )
    assert ArmTeleopModule not in modules
    assert trajectory.name == JOINT_TRAJECTORY_TASK_NAME
    assert trajectory.type == "trajectory"
    assert trajectory.joint_names == JOINTS
    assert trajectory.params["start_position_tolerance"] == 0.05


def test_each_d405_reaches_the_policy_feature_it_was_recorded_as() -> None:
    blueprint = dual_openyam_lerobot_rollout.solidify()
    remaps = blueprint.remapping_map
    [policy] = [atom for atom in blueprint.active_blueprints if atom.module is LeRobotPolicyModule]
    policy_inputs = {
        remaps.get((policy.name, port.name), port.name): POLICY_IMAGE_STREAMS[port.name]
        for port in policy.streams
        if port.direction == "in" and port.name in POLICY_IMAGE_STREAMS
    }
    camera_outputs = {
        atom.name.removesuffix("_camera"): remaps[(atom.name, "color_image")]
        for atom in blueprint.active_blueprints
        if atom.module is RealSenseCamera
    }

    assert {camera: policy_inputs[stream] for camera, stream in camera_outputs.items()} == {
        "overhead": "observation.images.overhead",
        "left_wrist": "observation.images.left_wrist",
        "right_wrist": "observation.images.right_wrist",
    }
    assert "color_image" not in camera_outputs.values()


def test_beta_app_launch_fields_configure_the_rollout() -> None:
    parsed = BlueprintConfigParser(dual_openyam_lerobot_rollout.solidify()).parse(
        LAUNCH, environ={}
    )
    policy = parsed.module_kwargs("policy")
    connection = parsed.module_kwargs("dualopenyamconnection")

    assert policy["policy_path"] == "/checkpoints/act/pretrained_model"
    assert policy["joint_names"] == JOINTS
    assert (policy["fps"], policy["robot_type"]) == (30.0, "dual_openyam")
    assert (policy["image_width"], policy["image_height"]) == (640, 480)
    assert policy["action_horizon"] == 25
    assert connection["left_can_port"] == "follower_l"
    assert connection["right_can_port"] == "follower_r"
    assert connection["calibration"] == "off"
    assert parsed.module_configs["overhead_camera"]["serial_number"] == "230322272156"
    assert parsed.module_configs["left_wrist_camera"]["serial_number"] == "260322272983"
    assert parsed.module_configs["right_wrist_camera"]["serial_number"] == "260322276650"
    assert (
        BlueprintConfigParser(dual_openyam_lerobot_rollout.solidify())
        .parse([*LAUNCH, "--policy.action-horizon", "50"], environ={})
        .module_kwargs("policy")["action_horizon"]
        == 50
    )


def test_rollout_refuses_to_launch_without_a_checkpoint() -> None:
    parser = BlueprintConfigParser(dual_openyam_lerobot_rollout.solidify())

    with pytest.raises(BlueprintConfigError, match="policy.policy_path"):
        parser.parse(LAUNCH[2:], environ={})
