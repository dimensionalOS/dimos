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

"""Two ARX X5 arms on the standard control and manipulation stack.

The ControlCoordinator runs the canonical joint-trajectory task over both arms and one
gripper task per arm; ManipulationModule plans on the two-arm model (the table and each
arm an obstacle of the other) with multi-start IK and runs its plans there, with stop
guards when asked. The arms stand in RoboDojo's table rig (``simulation.robodojo.rig``).
The connection is left to the stack: RoboDojo's simulator (``agentic.robodojo_stack``) or a
mock (``arx-x5-mock-mcp``).

On RoboDojo the coordinator ticks in lockstep with the simulator, one tick per step
(``rig.STEP_S``); plans then run at the simulator's planning speeds, and each step a tick
commands is one step of the episode's limit. On the wall clock it ticks at the same rate.
"""

from __future__ import annotations

from typing import Any

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryGuards,
    joint_trajectory_task,
)
from dimos.manipulation.grasp_verification import GraspVerificationConfig
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.kinematics.config import MultiStartKinematicsConfig
from dimos.manipulation.planning.planners.roboplan_config import RoboPlanCartesianPathConfig
from dimos.robot.manipulators.arx_x5.cameras import x5_camera_mounts
from dimos.robot.manipulators.arx_x5.config import (
    SIDES,
    X5_ARM_JOINTS,
    X5_GRIPPER_JOINT,
    X5_JOINT_ACCELERATION_LIMIT,
    X5_JOINT_VELOCITY_LIMIT,
    X5_SIM_JOINT_ACCELERATION_LIMIT,
    X5_SIM_JOINT_VELOCITY_LIMIT,
    X5_TRAVEL_WEIGHTS,
    opening_to_finger,
    x5_connection_model,
    x5_joint_commands,
)
from dimos.robot.manipulators.arx_x5.coordinator import X5Coordinator
from dimos.robot.manipulators.arx_x5.self_mask import X5_SELF_MASK_LINKS, x5_finger_tf_joints
from dimos.simulation.robodojo.rig import (
    STEP_S,
    robodojo_dual_x5_model_config,
    robodojo_table_obstacles,
)

#: The robot's name in the coordinator: joints are ``x5/<side>_joint<n>``.
X5_ROBOT = "x5"
#: The JTT's command rate limit over the planning speed: room for sampling noise.
_RATE_MARGIN = 1.2


def x5_arm_joints(side: str) -> list[str]:
    return [f"{X5_ROBOT}/{side}_{joint}" for joint in X5_ARM_JOINTS]


def x5_gripper_joint(side: str) -> str:
    return f"{X5_ROBOT}/{side}_{X5_GRIPPER_JOINT}"


def x5_connection() -> ConnectionConfig:
    """The coordinator's view of the arms: every arm and finger joint, position commands."""
    return ConnectionConfig(
        source=X5_ROBOT, model=x5_connection_model(), joint_commands=x5_joint_commands()
    )


def x5_tasks(*, lockstep: bool) -> list[TaskConfig]:
    """The joint-trajectory task over both arms and a settling gripper task per arm.

    Args:
        lockstep: The coordinator steps a simulator: trajectories command each step where
            the joints should be at the next reading, at the simulator's planning speeds.
    """
    speed = X5_SIM_JOINT_VELOCITY_LIMIT if lockstep else X5_JOINT_VELOCITY_LIMIT
    joints = [joint for side in SIDES for joint in x5_arm_joints(side)]
    return [
        joint_trajectory_task(
            joints,
            velocity_limits={joint: speed * _RATE_MARGIN for joint in joints},
            sample_ahead=lockstep,
        ),
        *(
            TaskConfig(
                name=f"{side}_gripper",
                type="gripper",
                joint_names=[x5_gripper_joint(side)],
                priority=10,
                params={
                    # The connection's finger limits are a little wider than the jaws travel.
                    "travel": [(opening_to_finger(0.0), opening_to_finger(1.0))],
                    # Stop commanding once 3 readings agree (open, closed, or on an object),
                    # or after 20 steps.
                    "settle_ticks": 3,
                    "settle_tolerance": 0.005,
                    "hold_duration": 20 * STEP_S,
                },
            )
            for side in SIDES
        ),
    ]


def x5_guards() -> TrajectoryGuards:
    """When a guarded X5 move ends (ticks are control steps).

    Reached within about 4 mm of the target; stalled after 4 steps without progress;
    short after 8 steps of settling; contact when a joint lags its command by more than
    0.3 rad for 3 steps.
    """
    return TrajectoryGuards(
        reach_tolerance=0.01,
        stall_ticks=4,
        weights={
            joint: weight
            for side in SIDES
            for joint, weight in zip(x5_arm_joints(side), X5_TRAVEL_WEIGHTS, strict=True)
        },
        contact_tolerance=0.3,
        contact_ticks=3,
    )


def x5_planner(*, lockstep: bool, **overrides: Any) -> Any:
    """ManipulationModule for both arms: planning world, guards, grippers, and tf of the
    camera mounts and of every arm link (fingers at their measured opening), for self-masks.

    Args:
        lockstep: The arms are a stepped simulator's: plan at its speeds, never call the
            joint state stale while it waits, and publish tf at every step.
        overrides: Other ManipulationModule settings.
    """
    speeds = (
        (X5_SIM_JOINT_VELOCITY_LIMIT, X5_SIM_JOINT_ACCELERATION_LIMIT)
        if lockstep
        else (X5_JOINT_VELOCITY_LIMIT, X5_JOINT_ACCELERATION_LIMIT)
    )
    model = robodojo_dual_x5_model_config(
        robot=X5_ROBOT, velocity=speeds[0], acceleration=speeds[1]
    ).model_copy(
        update={
            "tf_extra_links": list(X5_SELF_MASK_LINKS),
            "tf_measured_joints": x5_finger_tf_joints(X5_ROBOT),
        }
    )
    settings: dict[str, Any] = {
        "model": model,
        "kinematics": MultiStartKinematicsConfig(travel_weights=list(X5_TRAVEL_WEIGHTS)),
        "gripper_tasks": {f"{side}_arm": f"{side}_gripper" for side in SIDES},
        "static_obstacles": robodojo_table_obstacles(),
        "static_transforms": x5_camera_mounts(),
        "cartesian_path": RoboPlanCartesianPathConfig(
            max_linear_speed=0.8 if lockstep else 0.25,
            max_angular_speed=3.0 if lockstep else 1.0,
            max_linear_acceleration=4.0 if lockstep else 1.0,
            max_angular_acceleration=15.0 if lockstep else 5.0,
        ),
        "guards": x5_guards(),
        # A move that stops within this of its target counts as reached.
        "stop_short_tolerance": 0.025,
        "grasp_verification": GraspVerificationConfig(
            empty_epsilon=0.002, settle_tolerance=0.005, timeout=600.0
        ),
        "tf_per_reading": lockstep,
        "planning_timeout": 30.0,
    }
    if lockstep:
        # A stepped simulator's last reading stays current however long it waits.
        settings["state_max_age"] = float("inf")
        settings["execution_timeout"] = 3600.0
    settings.update(overrides)
    return ManipulationModule.blueprint(**settings).remappings(
        [(ManipulationModule, "coordinator_joint_state", f"{X5_ROBOT}_joint_state")]
    )


def x5_coordinator(*, lockstep: bool) -> Any:
    """The coordinator: lockstep with the simulator's steps, or at the same rate on the wall
    clock."""
    return X5Coordinator.blueprint(
        instance_name="ControlCoordinator",
        tick_rate=1.0 / STEP_S,
        clock="lockstep" if lockstep else "wall",
        connections=[x5_connection()],
        tasks=x5_tasks(lockstep=lockstep),
    )
