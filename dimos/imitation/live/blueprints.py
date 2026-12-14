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

"""Runnable dimOS blueprints for Live Imitation (generic factory + Piper stack)."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

from dimos.control.connection.mock_joint_connection import MockJointConnection
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import model_limit, movable_joints
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.module import ModuleBase
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.orbbec.camera import OrbbecCamera
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.hardware.sensors.camera.webcam import WebcamConfig
from dimos.imitation.live.module import LiveImitationModule
from dimos.imitation.live.wire import DEFAULT_LEARNER_PORT
from dimos.robot.manipulators._modeling import joint_names as numbered_joint_names
from dimos.robot.manipulators.a1z.blueprints.basic import A1ZCoordinator
from dimos.robot.manipulators.a1z.config import A1Z_DOF, a1z_coordinator_connection, a1z_model
from dimos.robot.manipulators.a1z.connection import A1ZConnection
from dimos.robot.manipulators.piper.blueprints.basic import (
    PIPER_JOINTS,
    SIMULATED,
    PiperCoordinator,
    piper_arm,
    piper_declaration,
    piper_remaps,
)
from dimos.robot.manipulators.piper.config import piper_model

PIPER_LIVE_MAX_STEP: list[float] = [0.15, 0.15, 0.15, 0.2, 0.2, 0.25, 0.015]
PIPER_LIVE_ACCEL_LIMITS: list[float] = [300.0, 300.0, 300.0, 300.0, 300.0, 300.0, 8.0]


def _piper_live_bounds() -> list[tuple[float, float]]:
    model = piper_model(gripper=True, robot="arm")
    by_name = {
        joint.name: model_limit(joint, Interface.POSITION) for joint in movable_joints(model)
    }
    out: list[tuple[float, float]] = []
    for name in PIPER_JOINTS:
        lim = by_name[name]
        lo = float(lim.lo) if lim.lo is not None else -3.14
        hi = float(lim.hi) if lim.hi is not None else 3.14
        out.append((lo, hi))
    return out


PIPER_LIVE_BOUNDS: list[tuple[float, float]] = _piper_live_bounds()


def build_live_imitation_blueprint(
    arm_stack: MetaBlueprint,
    *,
    joint_names: Sequence[str],
    cameras: Sequence[str] = ("external",),
    camera_modules: MetaBlueprint | None = None,
    learner_address: str = f"127.0.0.1:{DEFAULT_LEARNER_PORT}",
    bounds: Sequence[tuple[float, float]] | None = None,
    max_step: Sequence[float] | None = None,
    accel_limits: Sequence[float] | None = None,
    extra_remaps: Sequence[tuple[type[ModuleBase], str, str]] = (),
) -> MetaBlueprint:
    """Compose :class:`LiveImitationModule` onto any arm coordinator stack and camera choice."""
    actor = LiveImitationModule.blueprint(
        instance_name="LiveImitation",
        joint_names=list(joint_names),
        cameras=list(cameras),
        learner_address=learner_address,
        bounds=list(bounds) if bounds is not None else None,
        max_step=list(max_step) if max_step is not None else None,
        accel_limits=list(accel_limits) if accel_limits is not None else None,
    )
    parts: list[Blueprint | MetaBlueprint] = [arm_stack, actor]
    if camera_modules is not None:
        parts.append(camera_modules)
    bp = autoconnect(*parts)
    return bp.remappings(list(extra_remaps)) if extra_remaps else bp


def _build_actor_camera_choice(
    *,
    joint_names: Sequence[str],
    bounds: Sequence[tuple[float, float]] | None,
    max_step: Sequence[float] | None,
    accel_limits: Sequence[float] | None,
    camera_choices: Mapping[str, tuple[Sequence[str], Blueprint | MetaBlueprint]],
    default: str,
) -> MetaBlueprint:
    """Pair each camera choice with a matching ``LiveImitationModule(cameras=...)``."""
    choices: dict[str, Blueprint | MetaBlueprint] = {}
    for choice_name, (cam_names, cam_bp) in camera_choices.items():
        actor = LiveImitationModule.blueprint(
            instance_name="LiveImitation",
            joint_names=list(joint_names),
            cameras=list(cam_names),
            bounds=list(bounds) if bounds is not None else None,
            max_step=list(max_step) if max_step is not None else None,
            accel_limits=list(accel_limits) if accel_limits is not None else None,
        )
        choices[choice_name] = autoconnect(actor, cam_bp)
    return autoconnect(ChoiceAtom(name="camera", default=default, choices=choices))


def _piper_actor_and_cameras(*, simulated: bool) -> MetaBlueprint:
    """Actor + camera selection for Piper Live Imitation.

    In ``--simulation`` the MuJoCo simulator publishes ``color_image`` directly, so we
    remap ``LiveImitationModule.external_image`` to ``color_image``. On real hardware,
    each camera choice configures ``LiveImitationModule.cameras`` to match its streams:
    ``dual-v4l2`` / ``dual`` (external + wrist) or ``realsense`` / ``webcam`` (external only).
    """
    if simulated:
        return build_live_imitation_blueprint(
            autoconnect(),
            joint_names=PIPER_JOINTS,
            cameras=["external"],
            camera_modules=autoconnect().remappings(
                [(LiveImitationModule, "external_image", "color_image")]
            ),
            bounds=PIPER_LIVE_BOUNDS,
            max_step=PIPER_LIVE_MAX_STEP,
            accel_limits=PIPER_LIVE_ACCEL_LIMITS,
        )

    realsense_ext = RealSenseCamera.blueprint(
        instance_name="ExternalCamera",
        width=640,
        height=480,
        fps=30,
        enable_depth=False,
    ).remappings([(RealSenseCamera, "color_image", "external_image")])

    dual = autoconnect(
        realsense_ext,
        OrbbecCamera.blueprint(
            instance_name="WristCamera",
            width=640,
            height=480,
            fps=30,
            enable_depth=False,
        ).remappings([(OrbbecCamera, "color_image", "wrist_image")]),
    )

    ext_v4l2 = WebcamModule.blueprint(
        instance_name="ExternalCamera",
        hardware=WebcamConfig(camera_index=0, width=640, height=480, fps=30.0),
    ).remappings([("ExternalCamera", "color_image", "external_image")])

    wrist_v4l2 = WebcamModule.blueprint(
        instance_name="WristCamera",
        hardware=WebcamConfig(camera_index=1, width=640, height=480, fps=30.0),
    ).remappings([("WristCamera", "color_image", "wrist_image")])

    webcam = WebcamModule.blueprint(
        instance_name="ExternalWebcam",
        hardware=WebcamConfig(camera_index=0, width=640, height=480, fps=30.0),
    ).remappings([(WebcamModule, "color_image", "external_image")])

    return _build_actor_camera_choice(
        joint_names=PIPER_JOINTS,
        bounds=PIPER_LIVE_BOUNDS,
        max_step=PIPER_LIVE_MAX_STEP,
        accel_limits=PIPER_LIVE_ACCEL_LIMITS,
        default="dual-v4l2",
        camera_choices={
            "dual-v4l2": (("external", "wrist"), autoconnect(ext_v4l2, wrist_v4l2)),
            "realsense": (("external",), realsense_ext),
            "dual": (("external", "wrist"), dual),
            "webcam": (("external",), webcam),
        },
    )


_piper_control = autoconnect(
    PiperCoordinator.blueprint(
        instance_name="ControlCoordinator",
        tick_rate=100.0,
        publish_joint_state=True,
        connections=[piper_declaration()],
        tasks=[joint_trajectory_task(PIPER_JOINTS, start_position_tolerance=0.25)],
    ),
    piper_arm(simulated=SIMULATED),
).remappings(piper_remaps(PiperCoordinator))

live_imitation_piper = autoconnect(
    _piper_control,
    _piper_actor_and_cameras(simulated=SIMULATED),
)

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
        publish_joint_state=True,
        connections=[a1z_coordinator_connection()],
        tasks=[joint_trajectory_task(A1Z_JOINTS, start_position_tolerance=0.25)],
    ),
    _a1z_arm_choice(),
).remappings([(A1ZCoordinator, "arm_joint_state", "joint_state")])

live_imitation_a1z = autoconnect(
    _a1z_control,
    _a1z_actor_and_cameras(),
)
