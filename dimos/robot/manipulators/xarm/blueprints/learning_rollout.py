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

"""xArm6 policy rollout: a LeRobot checkpoint drives the arm and its gripper.

The policy reads the wrist RealSense (848x480 RGB at 15 Hz) and the measured
joints, and sends chunks of absolute joint targets, gripper included, to the
coordinator's joint trajectory task. Start it from the pose the training
episodes start in; nothing moves until the rollout is started from
``dimos imitation control``.

    dimos run xarm6-lerobot-rollout --xarmconnection.ip 192.168.1.210 \\
        --policy.policy-path /path/to/checkpoint/rollout
    dimos --simulation run xarm6-lerobot-rollout --policy.policy-path ...

A checkpoint fine-tuned from a pretrained base needs a rollout copy first:
``python -m dimos.imitation.policy.lerobot.rollout_checkpoint``.

Chunks play at half the 15 Hz training rate (``--policy.fps 15`` for full
speed), and the trajectory task holds every arm joint under
``XARM6_ROLLOUT_ARM_SPEED``. Each chunk must also pass the pick guard
(``xarm6_pick_guard``): the first target near the gripper, no big step, and
every target inside the box the pick demos stayed in. The first chunk that
fails stops the rollout, as does starting with the gripper outside that box.
"""

from __future__ import annotations

from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.imitation.policy.lerobot.guard import ChunkGuardConfig, serial_chain
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule
from dimos.robot.manipulators._modeling import joint_names
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_coordinator
from dimos.robot.manipulators.xarm.config import XARM6_SIM_PATH, xarm_model

_ARM_JOINTS = joint_names(6, prefix="arm/joint")
XARM6_ROLLOUT_JOINTS = [*_ARM_JOINTS, "arm/drive_joint"]
XARM6_ROLLOUT_TASK = "pick up the easiest bar from the pile"
# The wrist RealSense as recorded for the bar-sort datasets.
_WRIST_WIDTH = 848
_WRIST_HEIGHT = 480
_TRAINING_FPS = 15.0
# First runs go at half the recorded speed.
XARM6_ROLLOUT_FPS = _TRAINING_FPS / 2
# rad/s. The bar-sort demos peak near 0.7 rad/s at full speed.
XARM6_ROLLOUT_ARM_SPEED = 0.6
XARM6_ROLLOUT_GRIPPER_SPEED = 1.0
# Where the bar-sort pick episodes start: looking down at the pile.
XARM6_PICK_LOOK_POSE = [-0.567, 0.085, -2.009, 0.0, 1.924, -0.567]

# The pick guard, for the gripper's link_tcp in the arm's base frame (m). The
# bar-sort pick demos keep it within x 0.20..0.54, y -0.34..0.005 and
# z -0.003..0.47: the box adds 3 cm to each side, 5 cm on top, and 5 mm below
# the lowest grasp. Demos move it at most 2.2 cm per 15 Hz step; the trained
# policy's first target lands within 3.3 cm of the gripper on held-out episodes.
XARM6_PICK_WORKSPACE_MIN = (0.17, -0.37, -0.008)
XARM6_PICK_WORKSPACE_MAX = (0.57, 0.035, 0.52)
XARM6_PICK_MAX_START_JUMP_M = 0.04
XARM6_PICK_MAX_STEP_M = 0.03
# While a chunk runs, the gripper may fall 2 cm off its path, after allowing
# 0.3 s of lag, before the rollout stops: the arm pressing on a bar or faulted.
XARM6_PICK_MAX_TRACKING_ERROR_M = 0.02


def xarm6_pick_guard() -> ChunkGuardConfig:
    """The chunk guard for bar-sort picks, on the xArm6 with the xArm Gripper."""
    urdf = xarm_model("xarm6", "xarm", robot="arm").load().xml
    return ChunkGuardConfig(
        chain=serial_chain(urdf, _ARM_JOINTS, "link_tcp"),
        max_start_jump_m=XARM6_PICK_MAX_START_JUMP_M,
        max_step_m=XARM6_PICK_MAX_STEP_M,
        workspace_min=XARM6_PICK_WORKSPACE_MIN,
        workspace_max=XARM6_PICK_WORKSPACE_MAX,
        max_tracking_error_m=XARM6_PICK_MAX_TRACKING_ERROR_M,
    )


def build_xarm6_rollout(
    *,
    checkpoint: str | None = None,
    task: str = XARM6_ROLLOUT_TASK,
    device: str | None = None,
    fps: float = XARM6_ROLLOUT_FPS,
    guard: ChunkGuardConfig | None = None,
    simulated: bool = False,
) -> MetaBlueprint:
    """The xArm6, its wrist camera (the MuJoCo one when simulated) and the policy.

    ``guard`` defaults to ``xarm6_pick_guard()``.
    """
    policy = LeRobotPolicyModule.blueprint(
        instance_name="policy",
        **({"policy_path": checkpoint} if checkpoint is not None else {}),
        task=task,
        device=device,
        joint_names=list(XARM6_ROLLOUT_JOINTS),
        fps=fps,
        robot_type="xarm6",
        image_width=_WRIST_WIDTH,
        image_height=_WRIST_HEIGHT,
        guard=guard if guard is not None else xarm6_pick_guard(),
    )
    trajectory = joint_trajectory_task(
        XARM6_ROLLOUT_JOINTS,
        velocity_limits={
            name: XARM6_ROLLOUT_GRIPPER_SPEED
            if name.endswith("/drive_joint")
            else XARM6_ROLLOUT_ARM_SPEED
            for name in XARM6_ROLLOUT_JOINTS
        },
    )
    if simulated:
        sim = {
            "address": str(XARM6_SIM_PATH),
            "headless": False,
            "dof": 6,
            "camera_name": "wrist_camera",
            "base_frame_id": "link6",
            "width": _WRIST_WIDTH,
            "height": _WRIST_HEIGHT,
            "fps": int(_TRAINING_FPS),
            "reset_joint_positions": list(XARM6_PICK_LOOK_POSE),
        }
        return autoconnect(
            policy,
            xarm_coordinator("xarm6", tasks=[trajectory], simulated=True, sim_module_kwargs=sim),
        )
    return autoconnect(
        policy,
        xarm_coordinator("xarm6", tasks=[trajectory]),
        RealSenseCamera.blueprint(width=_WRIST_WIDTH, height=_WRIST_HEIGHT, fps=int(_TRAINING_FPS)),
    )


xarm6_lerobot_rollout = autoconnect(build_xarm6_rollout(simulated=bool(global_config.simulation)))
