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

"""Runnable dimOS Live Imitation blueprint for the Galaxea A1Z arm."""

from __future__ import annotations

from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import model_limit, movable_joints
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import ChoiceAtom, MetaBlueprint, autoconnect
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.hardware.sensors.camera.webcam import WebcamConfig
from dimos.imitation.live.blueprints import _build_actor_camera_choice
from dimos.robot.manipulators._modeling import joint_names as numbered_joint_names
from dimos.robot.manipulators.a1z.blueprints.basic import A1ZCoordinator
from dimos.robot.manipulators.a1z.config import A1Z_DOF, a1z_coordinator_connection, a1z_model
from dimos.robot.manipulators.a1z.connection import A1ZConnection

A1Z_JOINTS: list[str] = [*numbered_joint_names(A1Z_DOF, prefix="arm/arm_joint"), "arm/gripper"]
A1Z_LIVE_MAX_STEP: list[float] = [0.15, 0.15, 0.15, 0.2, 0.2, 0.25, 0.015]
A1Z_LIVE_ACCEL_LIMITS: list[float] = [300.0, 300.0, 300.0, 300.0, 300.0, 300.0, 8.0]


def _a1z_live_bounds() -> list[tuple[float, float]]:
    model = a1z_model(gripper=True, robot="arm")
    by_name = {
        joint.name: model_limit(joint, Interface.POSITION) for joint in movable_joints(model)
    }
    out: list[tuple[float, float]] = []
    for name in A1Z_JOINTS:
        lim = by_name[name]
        lo = float(lim.lo) if lim.lo is not None else -3.14
        hi = float(lim.hi) if lim.hi is not None else 3.14
        out.append((lo, hi))
    return out


def _a1z_arm_choice() -> MetaBlueprint:
    declaration = a1z_coordinator_connection()
    real = A1ZConnection.blueprint(gripper=True).remappings(
        [(A1ZConnection, "position_command", "arm_position_command")]
    )
    mock = MockJointConnection.blueprint(
        source=declaration.source,
        model=declaration.model,
        joint_commands=declaration.joint_commands,
    ).remappings([(MockJointConnection, "position_command", "arm_position_command")])
    return autoconnect(ChoiceAtom(name="arm", default="real", choices={"real": real, "mock": mock}))


def _a1z_actor_and_cameras() -> MetaBlueprint:
    """Actor + camera choices for A1Z: dual V4L2/UVC, single webcam, or single RealSense."""
    ext_v4l2 = WebcamModule.blueprint(
        instance_name="ExternalCamera",
        hardware=WebcamConfig(camera_index=0, width=640, height=480, fps=30.0),
    ).remappings([("ExternalCamera", "color_image", "external_image")])

    wrist_v4l2 = WebcamModule.blueprint(
        instance_name="WristCamera",
        hardware=WebcamConfig(camera_index=1, width=640, height=480, fps=30.0),
    ).remappings([("WristCamera", "color_image", "wrist_image")])

    realsense_ext = RealSenseCamera.blueprint(
        instance_name="ExternalCamera",
        width=640,
        height=480,
        fps=30,
        enable_depth=False,
    ).remappings([(RealSenseCamera, "color_image", "external_image")])

    return _build_actor_camera_choice(
        joint_names=A1Z_JOINTS,
        bounds=_a1z_live_bounds(),
        max_step=A1Z_LIVE_MAX_STEP,
        accel_limits=A1Z_LIVE_ACCEL_LIMITS,
        default="dual-v4l2",
        camera_choices={
            "dual-v4l2": (("external", "wrist"), autoconnect(ext_v4l2, wrist_v4l2)),
            "webcam": (("external",), ext_v4l2),
            "realsense": (("external",), realsense_ext),
        },
    )


_a1z_control = autoconnect(
    A1ZCoordinator.blueprint(
        instance_name="ControlCoordinator",
        tick_rate=100.0,
        publish_joint_state=False,
        connections=[a1z_coordinator_connection()],
        tasks=[joint_trajectory_task(A1Z_JOINTS, start_position_tolerance=0.25)],
    ),
    _a1z_arm_choice(),
).remappings([(A1ZCoordinator, "arm_joint_state", "joint_state")])

live_imitation_a1z = autoconnect(
    _a1z_control,
    _a1z_actor_and_cameras(),
).remappings([("LiveImitation", "coordinator_joint_state", "joint_state")])
