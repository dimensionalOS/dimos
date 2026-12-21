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

"""Runnable dimOS Live Imitation blueprint for the AgileX Piper arm."""

from __future__ import annotations

from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import model_limit, movable_joints
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.hardware.sensors.camera.orbbec.camera import OrbbecCamera
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.hardware.sensors.camera.webcam import WebcamConfig
from dimos.imitation.live.blueprints import (
    _build_actor_camera_choice,
    build_live_imitation_blueprint,
)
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


def _piper_actor_and_cameras(*, simulated: bool) -> MetaBlueprint:
    """Actor + camera selection for Piper Live Imitation.

    In ``--simulation`` the MuJoCo simulator publishes ``color_image`` directly, so we
    remap ``LiveImitation.external_image`` to ``color_image``. On real hardware,
    each camera choice configures ``LiveImitationModule.cameras`` to match its streams:
    ``dual-v4l2`` / ``dual`` (external + wrist) or ``realsense`` / ``webcam`` (external only).
    """
    if simulated:
        return build_live_imitation_blueprint(
            autoconnect(),
            joint_names=PIPER_JOINTS,
            cameras=["external"],
            bounds=PIPER_LIVE_BOUNDS,
            max_step=PIPER_LIVE_MAX_STEP,
            accel_limits=PIPER_LIVE_ACCEL_LIMITS,
            extra_remaps=[("LiveImitation", "external_image", "color_image")],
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
        publish_joint_state=False,
        connections=[piper_declaration()],
        tasks=[joint_trajectory_task(PIPER_JOINTS, start_position_tolerance=0.25)],
    ),
    piper_arm(simulated=SIMULATED),
).remappings(piper_remaps(PiperCoordinator))

live_imitation_piper = autoconnect(
    _piper_control,
    _piper_actor_and_cameras(simulated=SIMULATED),
).remappings([("LiveImitation", "coordinator_joint_state", "joint_state")])
