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

"""Keyboard teleoperation of one FAIRINO FR5 v6 with WebAPP 3.9.5, in a pygame window.

DimOS fetches the SDK and model on first run. Enable the arm locally, then
`dimos run keyboard-teleop-fr5` jogs the wrist from the
keyboard, and plans and runs trajectories from the Viser UI (the planning
extra); a jog takes over from a running trajectory.
`[` and `]` open and close the controller's configured gripper.

Nothing here stops a jog at the edge of the arm's reach or before the arm
meets itself: keep jogs short and watch the arm.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Protocol

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.module import ModuleBase
from dimos.core.stream import In, Out
from dimos.manipulation.grippers.description import PGI_140_80_URDF
from dimos.manipulation.manipulation_module import ManipulationModule, ManipulationModuleConfig
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.manipulators.common.coordinators import ArmTwistCoordinator
from dimos.robot.manipulators.common.topics import EEF_TWIST_TASK_NAME
from dimos.robot.manipulators.fr5.config import (
    FR5_GRIPPER_MOUNT_M,
    FR5_JOINT_NAMES,
    FR5_MAX_JOINT_VELOCITY_RAD_S,
    fr5_coordinator_connection,
    make_fr5_model_config,
)
from dimos.robot.manipulators.fr5.connection import LINK_TIMEOUT_S, SERVO_PERIOD_S, FR5Connection
from dimos.spec.utils import Spec
from dimos.teleop.keyboard.keyboard_teleop_module import KeyboardTeleopModule
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class FR5GripperMount(Spec, Protocol):
    def gripper_mount(self) -> tuple[str, float]: ...


class FR5GripperStop(Spec, Protocol):
    def set_gripper_estop(self, estopped: bool) -> None: ...


class FR5TwistCoordinator(ArmTwistCoordinator):
    """End-effector twists in, from the keyboard; one FR5 named "arm" out,
    driven through ``FR5Connection`` by joint targets."""

    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]
    tool_opening: Out[Float32]
    _planner: FR5GripperMount | None = None
    _gripper: FR5GripperStop | None = None

    @rpc
    def start(self) -> None:
        urdf, mount_m = self._planner.gripper_mount() if self._planner else ("", 0.0)
        if urdf:
            # Jog about the planner's gripper tip.
            model = make_fr5_model_config(Path(urdf), mount_m)
            logger.info("FR5 jogs turn about the gripper", frame=model.planning_groups[0].tip_link)
            self.config.tasks = [
                replace(
                    task,
                    params={
                        **task.params,
                        "robot_model": model,
                        "target_frame": model.planning_groups[0].tip_link,
                    },
                )
                if task.type == "eef_twist"
                else task
                for task in self.config.tasks
            ]
        super().start()
        self.register_disposable(Disposable(self.gripper_command.subscribe(self._forward_gripper)))

    @rpc
    def set_estop(self, estopped: bool) -> bool:
        try:
            return super().set_estop(estopped)
        finally:
            # The gripper follows the coordinator, which is also stopped after a stop
            # that raised, and still stopped after a clear that raised.
            if self._gripper is not None:
                with self._hardware_lock:
                    stopped = self._estopped
                self._gripper.set_gripper_estop(stopped)

    def _forward_gripper(self, opening: Float32) -> None:
        with self._hardware_lock:
            if not self._estopped:
                self.tool_opening.publish(opening)


class FR5ManipulationConfig(ManipulationModuleConfig):
    """
    Attributes:
        gripper_urdf: The gripper on the flange, for collision checks; see
            ``describe_gripper`` for what the file must hold. None plans the bare arm.
        gripper_mount_m: From the flange's face to the gripper's root link, metres.
    """

    # A factory, so that defining the class does not fetch the description.
    gripper_urdf: Path | None = Field(default_factory=lambda: PGI_140_80_URDF)
    gripper_mount_m: float = FR5_GRIPPER_MOUNT_M


class FR5ManipulationModule(ManipulationModule):
    """Plan with the configured gripper on the flange, its fingers where the
    controller measures them."""

    config: FR5ManipulationConfig
    tool_opening_state: In[Float32]
    # The one driven finger joint, with its open and closed positions.
    _jaw: tuple[str, float, float] | None = None
    _jaw_position = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.tool_opening_state.subscribe(self._on_opening)))

    @rpc
    def gripper_mount(self) -> tuple[str, float]:
        """The gripper's URDF ("" for none) and its distance from the flange's face."""
        return str(self.config.gripper_urdf or ""), self.config.gripper_mount_m

    def _initialize_planning(self) -> None:
        model = make_fr5_model_config(self.config.gripper_urdf, self.config.gripper_mount_m)
        fingers = model.gripper.finger_joints if model.gripper else {}
        if len(fingers) == 1 and model.home_joints is not None:
            [(joint, (opened, closed))] = fingers.items()
            # Open until the controller reports: the wider shape.
            self._jaw, self._jaw_position = (joint, opened, closed), opened
            model = model.model_copy(
                update={
                    "joint_names": [*model.joint_names, joint],
                    "home_joints": [*model.home_joints, opened],
                }
            )
        self.config.model = model
        super()._initialize_planning()

    def _on_opening(self, opening: Float32) -> None:
        if self._jaw is not None and 0 <= opening.data <= 1:
            _, opened, closed = self._jaw
            self._jaw_position = closed + (opened - closed) * opening.data

    def _on_joint_state(self, msg: JointState) -> None:
        if self._jaw is not None and self._jaw[0] not in msg.name:
            moving = len(msg.velocity) == len(msg.name)
            msg = JointState(
                ts=msg.ts,
                name=[*msg.name, self._jaw[0]],
                position=[*msg.position, self._jaw_position],
                velocity=[*msg.velocity, 0.0] if moving else [],
            )
        super()._on_joint_state(msg)


def fr5_remaps() -> list[tuple[type[ModuleBase], str, str]]:
    return [
        (FR5Connection, "position_command", "arm_position_command"),
        (FR5TwistCoordinator, "arm_joint_state", "joint_state"),
    ]


def _keyboard_teleop(gripper: bool = True) -> MetaBlueprint:
    """Jog an FR5's wrist from this computer's keyboard, and plan its motions.

    The coordinator names the joints ``arm/j1`` ... ``arm/j6``. Wire it up with
    ``.remappings(fr5_remaps())``. An arm away from FAIRINO's default address is
    given at run time, after the blueprint name (``--fr5connection.ip <IP>``)
    or as ``FR5CONNECTION__IP``.

    Args:
        gripper: Enable jaw commands on the controller, and plan with the gripper
            that ``--gripper-urdf`` names.
    """
    model = make_fr5_model_config()
    return autoconnect(
        KeyboardTeleopModule.blueprint(),
        FR5TwistCoordinator.blueprint(
            instance_name="ControlCoordinator",
            connections=[fr5_coordinator_connection()],
            tick_rate=1 / SERVO_PERIOD_S,
            reading_timeout_s=LINK_TIMEOUT_S,
            tasks=[
                # Move the wrist by the twists that come in on ``ee_twist_command``.
                TaskConfig(
                    name=EEF_TWIST_TASK_NAME,
                    type="eef_twist",
                    joint_names=list(model.joint_names),
                    # Above the trajectory task, so a jog takes over from a running trajectory.
                    priority=20,
                    params={
                        "robot_model": model,
                        "target_frame": "wrist3_link",
                        "max_joint_velocity_rad_s": FR5_MAX_JOINT_VELOCITY_RAD_S,
                    },
                ),
                # Planned trajectories and the Viser joint sliders.
                joint_trajectory_task(
                    FR5_JOINT_NAMES,
                    priority=10,
                    velocity_limits=dict.fromkeys(FR5_JOINT_NAMES, FR5_MAX_JOINT_VELOCITY_RAD_S),
                ),
            ],
        ),
        FR5Connection.blueprint(gripper=gripper),
        FR5ManipulationModule.blueprint(
            model=model,
            visualization={"backend": "viser"},
            **({} if gripper else {"gripper_urdf": None}),
        ),
    )


# The blueprint registry finds a blueprint only by a line ending in a call like `.remappings`.
keyboard_teleop_fr5 = _keyboard_teleop().remappings(fr5_remaps())
