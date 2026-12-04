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

"""Quest-compatible controller IK feeding SONIC's upper-body reference."""

from dimos.control.components import make_humanoid_joints
from dimos.control.tasks.teleop_ik_task.teleop_ik_task import (
    TeleopHandBinding,
    TeleopIKTask,
    TeleopIKTaskConfig,
)
from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.unitree.g1.manip_config import G1_TELEOP_ARM_MODEL
from dimos.robot.unitree.g1.teleop_ik import G1PinkPoseTargetSolver


def sonic_arm_teleop() -> TeleopIKTask:
    """Use the existing bimanual clutch and bounded G1 IK inside the policy task."""
    arms = tuple(make_humanoid_joints("g1")[15:])
    # Control the tool mounting planes. The old rubber-hand frame includes a
    # lateral offset absent from the Dex1 mounts in the vendor G1 description.
    model = G1_TELEOP_ARM_MODEL
    for side in ("left", "right"):
        model = model.with_fixed_frame(
            f"{side}_tool_mount", f"{side}_wrist_yaw_link", xyz=(0.0415, 0.0, 0.0)
        )
    return TeleopIKTask(
        "sonic_arm_reference",
        TeleopIKTaskConfig(
            joint_names=arms,
            robot_model=RobotModelConfig(model=model, joint_names=list(arms), base_link="pelvis"),
            bindings=(
                TeleopHandBinding("left", "left_tool_mount"),
                TeleopHandBinding("right", "right_tool_mount"),
            ),
            pink=PinkKinematicsConfig(
                dt=0.02,
                position_cost=8.0,
                orientation_cost=2.0,
                posture_cost=0.01,
                joint_limit_posture_margin=0.3,
                lm_damping=0.01,
                gain=0.25,
            ),
            timeout=0.15,
            max_joint_velocity_rad_s=1.0,
            max_command_tracking_error_deg=10.0,
        ),
        solver_type=G1PinkPoseTargetSolver,
    )
