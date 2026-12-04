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

"""Three-camera Dual OpenYAM policy rollout, optionally with Quest takeover."""

from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.webcam import WebcamConfig
from dimos.imitation.policy.lerobot.module import ImagePort, LeRobotPolicyModule
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoCoordinator,
    arm_connection,
    arm_declaration,
    arm_remaps,
)
from dimos.robot.manipulators.dual_openyam.blueprints.learning_collection import (
    DUAL_OPENYAM_COLLECTION_JOINTS,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import build_dual_openyam_webxr
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection

_WIDTH = 640
_HEIGHT = 480
_FPS = 30.0
_IMAGE_FEATURES: dict[ImagePort, str] = {
    "left_wrist_image": "observation.images.left_wrist",
    "right_wrist_image": "observation.images.right_wrist",
    "overhead_image": "observation.images.overhead",
}


def build_dual_openyam_rollout(
    *,
    checkpoint: str | None = None,
    task: str | None = None,
    left_wrist_device: int | str = 16,
    right_wrist_device: int | str = 10,
    overhead_device: int | str = 4,
    device: str | None = None,
    temporal_ensemble_coeff: float | None = None,
    quest_control: bool = False,
) -> MetaBlueprint:
    """Use the collection ABI: left arm, right arm, then both jaws.

    Quest leaves B (start/save episode) and A (discard) reserved for collection.
    X toggles rollout, Y requests Home and stops rollout, and either grip takes over.
    """
    joints = list(DUAL_OPENYAM_COLLECTION_JOINTS)
    policy = LeRobotPolicyModule.blueprint(
        instance_name="policy",
        **({"policy_path": checkpoint} if checkpoint is not None else {}),
        **({"task": task} if task is not None else {}),
        device=device,
        **(
            {"temporal_ensemble_coeff": temporal_ensemble_coeff}
            if temporal_ensemble_coeff is not None
            else {}
        ),
        joint_names=joints,
        image_features=dict(_IMAGE_FEATURES),
        fps=_FPS,
        robot_type="dual_openyam",
        image_width=_WIDTH,
        image_height=_HEIGHT,
        auto_preflight_on_button=quest_control,
        **({"rollout_button": "X", "stop_buttons": ["Y"]} if quest_control else {}),
    )
    if quest_control:
        control = build_dual_openyam_webxr(
            visualization=ViserVisualizationConfig(host="0.0.0.0"),
            direct_pose=True,
            trajectory_joint_names=joints,
        )
    else:
        control = autoconnect(
            DamiaoCoordinator.blueprint(
                instance_name="ControlCoordinator",
                connections=[arm_declaration(DualOpenYamConnection)],
                tasks=[joint_trajectory_task(joints)],
                zero_stiffness_joints=[],
            ),
            arm_connection(DualOpenYamConnection),
        ).remappings(arm_remaps(DualOpenYamConnection, DamiaoCoordinator))

    cameras = []
    remaps = []
    for role, camera_device in (
        ("left_wrist", left_wrist_device),
        ("right_wrist", right_wrist_device),
        ("overhead", overhead_device),
    ):
        cameras.append(
            WebcamModule.blueprint(
                instance_name=role,
                hardware=WebcamConfig(
                    camera_index=camera_device,
                    width=_WIDTH,
                    height=_HEIGHT,
                    fps=_FPS,
                    frame_id_prefix=f"{role}_image",
                ),
                frame_id=f"{role}_camera_link",
            )
        )
        remaps.extend((role, port, f"{role}_{port}") for port in ("camera_info", "tf"))
        remaps.append((role, "color_image", f"{role}_image"))
    return autoconnect(policy, control, *cameras).remappings(remaps)


dual_openyam_lerobot_rollout = autoconnect(build_dual_openyam_rollout())
dual_openyam_lerobot_quest_rollout = autoconnect(build_dual_openyam_rollout(quest_control=True))
