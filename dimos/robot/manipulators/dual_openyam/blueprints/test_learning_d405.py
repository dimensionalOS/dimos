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
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.manipulation.arm_home import ArmHomeModule
from dimos.robot.manipulators.dual_openyam.blueprints.learning_d405_collection import (
    dual_openyam_quest_d405_collection,
)
from dimos.robot.manipulators.dual_openyam.blueprints.learning_home import (
    DUAL_OPENYAM_HOME_STATE,
)
from dimos.robot.manipulators.dual_openyam.blueprints.learning_rollout import (
    dual_openyam_lerobot_rollout,
)
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.manipulators.dual_openyam.joints import DUAL_OPENYAM_JOINTS
from dimos.robot.manipulators.dual_openyam.policy import (
    DUAL_OPENYAM_POLICY_CAMERAS,
    DualOpenYamLeRobotPolicyModule,
)
from dimos.teleop.console.module import OperatorConsoleModule
from dimos.teleop.webxr.extensions import ArmTeleopModule

JOINTS = [f"arm/{name}" for name in DUAL_OPENYAM_JOINTS]
CAMERAS = DUAL_OPENYAM_POLICY_CAMERAS
CAN_PORTS = ["--left-can-port", "follower_l", "--right-can-port", "follower_r"]


def _kwargs(blueprint: Blueprint, module_type: type) -> dict[str, Any]:
    return next(
        atom.kwargs for atom in blueprint.active_blueprints if issubclass(atom.module, module_type)
    )


def _kwargs_by_name(blueprint: Blueprint, name: str) -> dict[str, Any]:
    return next(atom.kwargs for atom in blueprint.active_blueprints if atom.name == name)


def _camera_topics(blueprint: Blueprint) -> dict[str, str]:
    return {
        atom.name: str(blueprint.remapping_map[(atom.name, "color_image")])
        for atom in blueprint.active_blueprints
        if atom.module is RealSenseCamera
    }


def test_d405_collection_records_three_cameras_and_all_14_joints() -> None:
    blueprint = dual_openyam_quest_d405_collection.solidify()
    schema = _kwargs_by_name(blueprint, "recorder")["recording_schema"]

    assert {
        key: feature.stream
        for key, feature in schema.observation.items()
        if feature.dtype == "video"
    } == {f"observation.images.{camera}": f"{camera}_color_image" for camera in CAMERAS}
    assert schema.observation["observation.state"].names == JOINTS
    assert schema.action["action"].names == JOINTS
    assert schema.action["action"].stream == "arm_position_command"
    assert schema.action["action"].source_kind == "joint_position_updates"
    assert _camera_topics(blueprint) == {
        f"{camera}_camera": f"{camera}_color_image" for camera in CAMERAS
    }


def test_d405_collection_keeps_b_for_episodes_only() -> None:
    blueprint = dual_openyam_quest_d405_collection.solidify()

    assert _kwargs(blueprint, ArmTeleopModule)["zero_button"] is None
    assert "button_map" not in _kwargs(blueprint, EpisodeMonitorModule)
    assert _kwargs(blueprint, EpisodeMonitorModule)["confirm_save"] is True
    parsed = BlueprintConfigParser(blueprint).parse(
        ["--recorder.recording", "/tmp/unused", "--episodes.task", "fold towel", *CAN_PORTS],
        environ={},
    )
    assert parsed.module_kwargs("dualopenyamconnection")["left_can_port"] == "follower_l"


def test_d405_collection_takes_camera_serials_from_the_command_line() -> None:
    parsed = BlueprintConfigParser(dual_openyam_quest_d405_collection.solidify()).parse(
        [
            "--recorder.recording",
            "/tmp/unused",
            "--episodes.task",
            "fold towel",
            *CAN_PORTS,
            "--overhead-camera.serial-number",
            "111",
            "--left-wrist-camera.serial-number",
            "222",
            "--right-wrist-camera.serial-number",
            "333",
        ],
        environ={},
    )

    assert [parsed.module_kwargs(f"{camera}_camera")["serial_number"] for camera in CAMERAS] == [
        "111",
        "222",
        "333",
    ]


def test_rollout_drives_all_14_joints_from_the_three_cameras() -> None:
    blueprint = dual_openyam_lerobot_rollout.solidify()
    policy = _kwargs(blueprint, DualOpenYamLeRobotPolicyModule)
    [task] = _kwargs(blueprint, ControlCoordinator)["tasks"]
    policy_atom = next(atom for atom in blueprint.active_blueprints if atom.name == "policy")

    assert policy["joint_names"] == JOINTS
    assert policy["fps"] == 30.0
    assert (task.name, task.type, task.joint_names) == (
        JOINT_TRAJECTORY_TASK_NAME,
        "trajectory",
        JOINTS,
    )
    assert set(_camera_topics(blueprint).values()) <= {
        port.name for port in policy_atom.streams if port.direction == "in"
    }
    assert ArmTeleopModule not in [atom.module for atom in blueprint.active_blueprints]


def test_rollout_takes_checkpoint_task_and_buses_from_the_command_line() -> None:
    parsed = BlueprintConfigParser(dual_openyam_lerobot_rollout.solidify()).parse(
        [
            "--policy.policy-path",
            "checkpoint",
            "--policy.task",
            "fold towel",
            "--policy.device",
            "cuda",
            *CAN_PORTS,
        ],
        environ={},
    )

    assert parsed.module_kwargs("policy")["task"] == "fold towel"
    assert parsed.module_kwargs("policy")["device"] == "cuda"
    assert parsed.module_kwargs("dualopenyamconnection")["right_can_port"] == "follower_r"


def _modules(blueprint: Blueprint) -> list[type]:
    return [atom.module for atom in blueprint.active_blueprints]


def test_collection_and_rollout_share_connection_and_saved_homes() -> None:
    collection = dual_openyam_quest_d405_collection.solidify()
    rollout = dual_openyam_lerobot_rollout.solidify()

    for blueprint in (collection, rollout):
        assert DualOpenYamConnection in _modules(blueprint)
        assert OperatorConsoleModule in _modules(blueprint)
        assert _kwargs(blueprint, ArmHomeModule)["robot"] == DUAL_OPENYAM_HOME_STATE
    recorded, rolled = (
        _kwargs(blueprint, ArmHomeModule)["arms"] for blueprint in (collection, rollout)
    )
    assert {arm: pose["home"] for arm, pose in recorded.items()} == {
        arm: pose["home"] for arm, pose in rolled.items()
    }


def test_home_buttons_exist_only_where_a_headset_drives_the_arms() -> None:
    collection = _kwargs(dual_openyam_quest_d405_collection.solidify(), ArmHomeModule)["arms"]
    rollout = _kwargs(dual_openyam_lerobot_rollout.solidify(), ArmHomeModule)["arms"]

    assert {arm: pose["button"] for arm, pose in collection.items()} == {
        "left_manipulator": "X",
        "right_manipulator": "A",
    }
    assert all("button" not in pose for pose in rollout.values())
