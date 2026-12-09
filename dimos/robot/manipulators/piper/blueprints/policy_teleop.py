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

"""Piper-H Pi HTTP policy blended with keyboard EEF teleoperation."""

from __future__ import annotations

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import movable_joints
from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import ChoiceAtom, MetaBlueprint, autoconnect
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.webcam import WebcamConfig
from dimos.imitation.policy.pi_http.module import (
    DEFAULT_IMAGE_HEIGHT,
    DEFAULT_IMAGE_WIDTH,
    DEFAULT_PI_FPS,
    PiHttpPolicyModule,
)
from dimos.robot.manipulators.common.blueprints import policy_teleop_task
from dimos.robot.manipulators.common.topics import EEF_TWIST_TASK_NAME
from dimos.robot.manipulators.piper.blueprints.basic import (
    PIPER_ARM_JOINTS,
    PIPER_JOINTS,
    SIMULATED,
    piper_remaps,
)
from dimos.robot.manipulators.piper.blueprints.teleop import PiperKeyboardCoordinator
from dimos.robot.manipulators.piper.config import (
    PIPER_DOF,
    PIPER_GRIPPER_STROKE_M,
    PIPER_H_DATASET_HOME_GRIPPER_M,
    PIPER_H_DATASET_HOME_JOINTS,
    PIPER_SIM_PATH,
    make_piper_model_config,
    piper_model,
)
from dimos.robot.manipulators.piper.connection import PiperConnection
from dimos.robot.urdf_manager import UrdfManager
from dimos.simulation.engines.mujoco_arm_connection import MujocoArmConnection
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule

_PIPER_H_IK_MODEL = make_piper_model_config(robot="arm", variant="piper_h")
_PIPER_H_MODEL = piper_model(gripper=True, robot="arm", variant="piper_h")

_PIPER_H_JOINT_LOWER: dict[str, float] = {
    "arm/joint1": -2.6179,
    "arm/joint2": 0.0,
    "arm/joint3": -2.9670,
    "arm/joint4": -2.3561,
    "arm/joint5": -1.5620,
    "arm/joint6": -2.0943,
    "arm/gripper": 0.0,
}
_PIPER_H_JOINT_UPPER: dict[str, float] = {
    "arm/joint1": 2.6179,
    "arm/joint2": 3.1415,
    "arm/joint3": 0.0,
    "arm/joint4": 2.3561,
    "arm/joint5": 1.5620,
    "arm/joint6": 2.0943,
    "arm/gripper": PIPER_GRIPPER_STROKE_M,
}
_POLICY_VELOCITY_LIMITS: dict[str, float] = {
    **dict.fromkeys(PIPER_ARM_JOINTS, 2.5),
    "arm/gripper": 2.0,
}
_MOCK_INITIAL_POSITIONS: dict[str, float] = dict(
    zip(
        PIPER_JOINTS,
        [*PIPER_H_DATASET_HOME_JOINTS, PIPER_H_DATASET_HOME_GRIPPER_M],
        strict=True,
    )
)

# Matches pi_eval.py defaults (speed=40%, 2.4 N squeeze effort, 0.25 s jump window).
_REAL_SPEED_PERCENT = 40
_REAL_GRIPPER_EFFORT = 2400
_REAL_JUMP_LIMIT_S = 0.25
_POLICY_START_TOLERANCE_RAD = 0.5
_POLICY_SOURCE_TIMEOUT_S = 0.8
_KEYBOARD_LINEAR_SPEED = 0.10
_KEYBOARD_ANGULAR_SPEED = 0.8


def _piper_h_declaration() -> ConnectionConfig:
    """Coordinator connection contract for a Piper-H named ``arm`` with gripper."""
    return ConnectionConfig(
        source="arm",
        model=_PIPER_H_MODEL,
        joint_commands={
            joint.name: (Interface.POSITION,) for joint in movable_joints(_PIPER_H_MODEL)
        },
    )


def _piper_h_hardware(*, simulated: bool) -> MetaBlueprint:
    """Real/mock Piper-H + V4L2 wrist camera, or MuJoCo arm + simulated wrist camera."""
    if not simulated:
        declaration = _piper_h_declaration()
        real = PiperConnection.blueprint(
            gripper=True,
            variant="piper_h",
            home=PIPER_H_DATASET_HOME_JOINTS,
            home_gripper=PIPER_H_DATASET_HOME_GRIPPER_M,
            hold_on_stop=True,
            speed_percent=_REAL_SPEED_PERCENT,
            gripper_effort=_REAL_GRIPPER_EFFORT,
            jump_limit_s=_REAL_JUMP_LIMIT_S,
        ).remappings([(PiperConnection, "position_command", "arm_position_command")])
        mock = MockJointConnection.blueprint(
            source=declaration.source,
            model=declaration.model,
            joint_commands=declaration.joint_commands,
            initial_positions=_MOCK_INITIAL_POSITIONS,
        ).remappings([(MockJointConnection, "position_command", "arm_position_command")])
        wrist_camera = WebcamModule.blueprint(
            instance_name="WristCamera",
            frame_id="wrist_camera_link",
            hardware=WebcamConfig(
                camera_index="auto",
                fourcc="MJPG",
                buffer_size=1,
                width=DEFAULT_IMAGE_WIDTH,
                height=DEFAULT_IMAGE_HEIGHT,
                fps=DEFAULT_PI_FPS,
                frame_id_prefix="wrist",
            ),
        )
        return autoconnect(
            ChoiceAtom(name="arm", default="real", choices={"real": real, "mock": mock}),
            wrist_camera,
        )

    # mujoco is optional; import it only when a blueprint runs the sim.
    from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule

    return autoconnect(
        MujocoArmConnection.blueprint(
            model=piper_model(gripper=True, variant="piper_h"),
            gripper_joint="gripper",
            gripper_scale=2.0,
        ),
        MujocoSimModule.blueprint(
            address=str(PIPER_SIM_PATH),
            headless=False,
            dof=PIPER_DOF,
            camera_name="wrist_camera",
            base_frame_id="gripper_base",
            width=DEFAULT_IMAGE_WIDTH,
            height=DEFAULT_IMAGE_HEIGHT,
            fps=int(DEFAULT_PI_FPS),
            enable_depth=False,
            reset_joint_positions=list(PIPER_H_DATASET_HOME_JOINTS),
        ),
    ).remappings([(MujocoArmConnection, "position_command", "arm_position_command")])


def _make_piper_policy_teleop(alpha: float) -> MetaBlueprint:
    operator = TaskConfig(
        name=EEF_TWIST_TASK_NAME,
        type="eef_twist",
        joint_names=PIPER_ARM_JOINTS,
        priority=10,
        params={
            "robot_model": _PIPER_H_IK_MODEL,
            "target_frame": "gripper_base",
            "timeout": 0.3,
            "max_joint_velocity_rad_s": 5.0,
            "max_command_tracking_error_deg": 10.0,
        },
    )
    policy = joint_trajectory_task(
        PIPER_JOINTS,
        start_position_tolerance=_POLICY_START_TOLERANCE_RAD,
        velocity_limits=_POLICY_VELOCITY_LIMITS,
    )
    return autoconnect(
        KeyboardTeleopModule.blueprint(
            linear_speed=_KEYBOARD_LINEAR_SPEED,
            angular_speed=_KEYBOARD_ANGULAR_SPEED,
        ),
        PiperKeyboardCoordinator.blueprint(
            instance_name="ControlCoordinator",
            publish_frame_poses=True,
            connections=[_piper_h_declaration()],
            tasks=[
                operator,
                policy,
                policy_teleop_task(
                    PIPER_JOINTS,
                    operator_tasks=[operator.name],
                    policy_tasks=[policy.name],
                    alpha=alpha,
                    source_timeout_s=_POLICY_SOURCE_TIMEOUT_S,
                ),
            ],
        ),
        PiHttpPolicyModule.blueprint(
            instance_name="policy",
            joint_names=list(PIPER_JOINTS),
            joint_lower=_PIPER_H_JOINT_LOWER,
            joint_upper=_PIPER_H_JOINT_UPPER,
        ),
        _piper_h_hardware(simulated=SIMULATED),
        UrdfManager.blueprint(model=_PIPER_H_MODEL),
    )


piper_policy_teleop = _make_piper_policy_teleop(0.5).remappings(
    piper_remaps(PiperKeyboardCoordinator)
)
demo_piper_policy_teleop_human = _make_piper_policy_teleop(0.0).remappings(
    piper_remaps(PiperKeyboardCoordinator)
)
demo_piper_policy_teleop_policy = _make_piper_policy_teleop(1.0).remappings(
    piper_remaps(PiperKeyboardCoordinator)
)
