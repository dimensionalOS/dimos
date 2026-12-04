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

"""WebXR teleoperation for Dual OpenYAM, with each arm engaged by its own controller."""

from copy import deepcopy
from functools import partial

from dimos.control.coordinator import TaskConfig
from dimos.control.task import ControlTask
from dimos.control.tasks.operator_hold_task.operator_hold_task import operator_hold_task
from dimos.control.tasks.pose_target_ik import PoseTargetIKTask
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.core.stream import Out
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.manipulation.planning.planners.roboplan_config import RoboPlanPlannerConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.visualization.config import ManipulationVisualizationConfig
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoTeleopCoordinator,
    arm_connection,
    arm_declaration,
    arm_remaps,
)
from dimos.robot.manipulators.dual_openyam.blueprints.basic import (
    dual_openyam_trajectory_task,
)
from dimos.robot.manipulators.dual_openyam.config import (
    DUAL_OPENYAM_SIDES,
    dual_openyam_arm_joints,
    dual_openyam_model_config,
)
from dimos.robot.manipulators.dual_openyam.connection import DualOpenYamConnection
from dimos.robot.manipulators.dual_openyam.teleop_ik import (
    DualOpenYamPinkPoseTargetSolver,
)
from dimos.robot.manipulators.openyam.config import OPENYAM, OPENYAM_POLICY_TCP
from dimos.robot.manipulators.openyam.connection import OPENYAM_MEASURED_LIMIT_TOLERANCE
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS
from dimos.teleop.webxr.extensions import ArmTeleopModule

DUAL_OPENYAM_WEBXR_TASK_NAME = "teleop_dual_openyam"
_QUEST_INPUT_TIMEOUT_S = 0.25

_dual_openyam_webxr_pink = PinkKinematicsConfig(
    dt=0.01,
    position_cost=8.0,
    orientation_cost=2.0,
    posture_cost=0.01,
    joint_limit_posture_margin=0.3,
    lm_damping=0.01,
    gain=1.0,
)
_dual_openyam_webxr_model = dual_openyam_model_config(robot="arm")
_dual_openyam_webxr_tasks = {
    side: TaskConfig(
        type="teleop_ik",
        name=f"{DUAL_OPENYAM_WEBXR_TASK_NAME}_{side}",
        joint_names=[f"arm/{name}" for name in dual_openyam_arm_joints(side)],
        priority=20,
        stream_bind={
            f"{other}_cartesian_command": None for other in DUAL_OPENYAM_SIDES if other != side
        },
        params={
            "robot_model": _dual_openyam_webxr_model,
            "solver_type": DualOpenYamPinkPoseTargetSolver,
            "bindings": [{"hand": side, "target_frame": f"{side}_grasp_frame"}],
            "pink": _dual_openyam_webxr_pink,
            "timeout": 0.5,
            "max_command_tracking_error_deg": 10.0,
            "max_joint_velocity_rad_s": 2.0,
            "joint_command_filter_cutoff_hz": 30.0,
        },
    )
    for side in DUAL_OPENYAM_SIDES
}


class DualOpenYamTeleopCoordinator(DamiaoTeleopCoordinator):
    """Route each arbitrated pose to its own bus, in that actor's base frame."""

    left_ee_pose_command: Out[PoseStamped]
    right_ee_pose_command: Out[PoseStamped]

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        task = super()._create_task_from_config(cfg)
        if isinstance(task, PoseTargetIKTask) and task.direct_pose:
            side = next(
                side
                for side in DUAL_OPENYAM_SIDES
                if cfg.name == _dual_openyam_webxr_tasks[side].name
            )
            output = self.left_ee_pose_command if side == "left" else self.right_ee_pose_command
            task.bind_pose_output(partial(self._publish_side_pose, output))
        return task

    def _publish_side_pose(self, output: Out[PoseStamped], pose: PoseStamped) -> None:
        with self._hardware_lock:
            if not self._estopped:
                output.publish(pose)


def _quest_task(side: str, direct_pose: bool) -> TaskConfig:
    task = _dual_openyam_webxr_tasks[side]
    if direct_pose:
        task = deepcopy(task)
        # The dual planning URDF's grasp kinematics do not match the actor's
        # TCP. Anchor WebXR on the same FK as the actor, with side-scoped joints.
        task.params.update(
            robot_model=RobotModelConfig(
                model=OPENYAM.model.with_renamed_joints(
                    dict(zip(OPENYAM_ARM_JOINTS, task.joint_names, strict=True))
                ),
                joint_names=task.joint_names,
                base_link=OPENYAM.base_link,
            ),
            output_mode="pose",
            bindings=[{"hand": side, "target_frame": OPENYAM_POLICY_TCP}],
            timeout=_QUEST_INPUT_TIMEOUT_S,
        )
    return task


def build_dual_openyam_webxr(
    *,
    visualization: ManipulationVisualizationConfig = ViserVisualizationConfig(),
    direct_pose: bool = False,
    trajectory_joint_names: list[str] | None = None,
) -> MetaBlueprint:
    """Compose dual-arm teleop with deployment-specific visualization."""
    direct_pose = direct_pose and not global_config.simulation
    coordinator = DualOpenYamTeleopCoordinator if direct_pose else DamiaoTeleopCoordinator
    start_limit_tolerance = OPENYAM_MEASURED_LIMIT_TOLERANCE if direct_pose else 0.05
    trajectory = dual_openyam_trajectory_task(
        priority=10, start_position_tolerance=start_limit_tolerance
    )
    if trajectory_joint_names is not None:
        trajectory.joint_names = list(trajectory_joint_names)
    grippers = []
    for side in DUAL_OPENYAM_SIDES:
        jaw = f"arm/{side}_gripper"
        grippers.append(
            TaskConfig(
                name=f"{side}_arm_gripper",
                type="gripper",
                joint_names=[jaw],
                priority=20,
                stream_bind={"gripper_command": f"{side}_gripper_command"},
                # Give a jaw trajectory back control when Quest stops streaming.
                # The coordinator still holds the last opening in the meantime.
                params={"hold_duration": _QUEST_INPUT_TIMEOUT_S}
                if jaw in trajectory.joint_names
                else {},
            )
        )
    connection = (
        DualOpenYamConnection.blueprint(
            **arm_declaration(DualOpenYamConnection).model_dump(), require_pose_policy=True
        )
        if direct_pose
        else arm_connection(DualOpenYamConnection)
    )
    webxr = (
        ArmTeleopModule.blueprint(home_button="Y", input_timeout_s=_QUEST_INPUT_TIMEOUT_S)
        if direct_pose
        else ArmTeleopModule.blueprint(home_button="Y")
    )
    return autoconnect(
        webxr,
        autoconnect(
            coordinator.blueprint(
                instance_name="ControlCoordinator",
                connections=[arm_declaration(DualOpenYamConnection)],
                tasks=[
                    operator_hold_task(),
                    *(_quest_task(side, direct_pose) for side in DUAL_OPENYAM_SIDES),
                    *grippers,
                    trajectory,
                ],
                zero_stiffness_joints=[],
            ),
            connection,
        ).remappings(arm_remaps(DualOpenYamConnection, coordinator)),
        ManipulationModule.blueprint(
            gripper_tasks={
                "left_manipulator": "left_arm_gripper",
                "right_manipulator": "right_arm_gripper",
            },
            model=_dual_openyam_webxr_model,
            kinematics=_dual_openyam_webxr_pink,
            planner=RoboPlanPlannerConfig(measured_start_limit_tolerance_rad=start_limit_tolerance),
            visualization=visualization,
        ),
    ).remappings(
        [
            (ArmTeleopModule, "left_controller_output", "left_cartesian_command"),
            (ArmTeleopModule, "left_gripper_command", "left_gripper_command"),
            (ArmTeleopModule, "right_controller_output", "right_cartesian_command"),
            (ArmTeleopModule, "right_gripper_command", "right_gripper_command"),
        ]
    )


teleop_webxr_dual_openyam = autoconnect(build_dual_openyam_webxr())
