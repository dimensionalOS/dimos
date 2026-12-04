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

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule, LeRobotPolicyModuleConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.manipulators.dual_openyam.blueprints.learning_rollout import (
    dual_openyam_lerobot_quest_rollout,
    dual_openyam_lerobot_rollout,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import DualOpenYamTeleopCoordinator
from dimos.robot.manipulators.dual_openyam.connection import (
    DualOpenYamConnection,
    DualOpenYamConnectionConfig,
)
from dimos.teleop.webxr.controller_types import BUTTON_ALIASES, Buttons
from dimos.teleop.webxr.extensions import ArmTeleopModule


@pytest.mark.parametrize("quest", [False, True])
@pytest.mark.parametrize("coeff", [None, 0.0, 0.01])
def test_dual_rollout_cli_and_training_abi(quest: bool, coeff: float | None) -> None:
    blueprint = (
        dual_openyam_lerobot_quest_rollout if quest else dual_openyam_lerobot_rollout
    ).solidify()
    parsed = BlueprintConfigParser(blueprint).parse(
        [
            "--left-can-port",
            "follower_l",
            "--right-can-port",
            "follower_r",
            "--policy.policy-path",
            "checkpoint-10000/pretrained_model",
            "--policy.task",
            "fold towel",
            "--policy.device",
            "cpu",
            *(["--policy.temporal-ensemble-coeff", str(coeff)] if coeff is not None else []),
            "--left-wrist.hardware.camera-index",
            "/dev/video16",
            "--right-wrist.hardware.camera-index",
            "/dev/video10",
            "--overhead.hardware.camera-index",
            "/dev/video4",
        ],
        environ={},
    )
    policy = LeRobotPolicyModuleConfig.model_validate(parsed.module_kwargs("policy"))
    assert policy.device == "cpu"
    assert policy.temporal_ensemble_coeff == coeff
    assert policy.rollout_button == ("X" if quest else "A")
    assert policy.stop_buttons == (["Y"] if quest else [])
    if quest:
        toggle = BUTTON_ALIASES[policy.rollout_button]
        assert toggle not in {BUTTON_ALIASES[name] for name in ("A", "B", "Y")}
    assert policy.auto_preflight_on_button is quest
    assert policy.robot_type == "dual_openyam"
    assert policy.fps == 30.0
    assert policy.joint_names == [
        *(f"arm/{side}_joint{i}" for side in ("left", "right") for i in range(1, 7)),
        "arm/left_gripper",
        "arm/right_gripper",
    ]
    assert policy.image_features == {
        f"{role}_image": f"observation.images.{role}"
        for role in ("left_wrist", "right_wrist", "overhead")
    }
    for role, index in (("left_wrist", 16), ("right_wrist", 10), ("overhead", 4)):
        assert (
            next(a for a in blueprint.active_blueprints if a.name == role)
            .kwargs["hardware"]
            .camera_index
            == index
        )
        hardware = parsed.module_configs[role]["hardware"]
        assert (hardware["width"], hardware["height"], hardware["fps"]) == (640, 480, 30)
        assert hardware["camera_index"] == f"/dev/video{index}"
        assert {
            (a.name, p.direction)
            for a in blueprint.active_blueprints
            for p in a.streams
            if p.type is Image
            and blueprint.remapping_map.get((a.name, p.name), p.name) == f"{role}_image"
        } == {(role, "out"), ("policy", "in")}
    tasks = parsed.module_kwargs("ControlCoordinator")["tasks"]
    (trajectory,) = [t for t in tasks if t["type"] == "trajectory"]
    assert trajectory["joint_names"] == policy.joint_names
    assert any(a.module is ArmTeleopModule for a in blueprint.active_blueprints) is quest
    if quest:
        (coordinator,) = [a for a in blueprint.active_blueprints if a.name == "ControlCoordinator"]
        assert coordinator.module is DualOpenYamTeleopCoordinator
        (connection,) = [
            a for a in blueprint.active_blueprints if a.module is DualOpenYamConnection
        ]
        connection_config = DualOpenYamConnectionConfig.model_validate(
            parsed.module_kwargs(connection.name)
        )
        assert connection_config.use_rl_policy and connection_config.require_pose_policy
        (hold,) = [t for t in tasks if t["name"] == "operator_hold"]
        assert hold["priority"] == 100
        assert trajectory["priority"] == 10
        arm_tasks = [t for t in tasks if t["type"] == "teleop_ik"]
        jaw_tasks = [t for t in tasks if t["type"] == "gripper"]
        assert len(arm_tasks) == len(jaw_tasks) == 2
        assert all(t["priority"] == 20 for t in arm_tasks + jaw_tasks)
        assert all(t["params"]["output_mode"] == "pose" for t in arm_tasks)

        def endpoints(topic, message_type):
            return {
                (a.module, p.direction)
                for a in blueprint.active_blueprints
                for p in a.streams
                if p.type is message_type
                and blueprint.remapping_map.get((a.name, p.name), p.name) == topic
            }

        assert endpoints("button_pressed", Buttons) == {
            (ArmTeleopModule, "out"),
            (LeRobotPolicyModule, "in"),
        }
        assert {
            (ArmTeleopModule, "out"),
            (LeRobotPolicyModule, "in"),
        } <= endpoints("teleop_buttons", Buttons)
        for side in ("left", "right"):
            assert endpoints(f"{side}_ee_pose_command", PoseStamped) == {
                (DualOpenYamTeleopCoordinator, "out"),
                (DualOpenYamConnection, "in"),
            }
    else:
        assert len(tasks) == 1
