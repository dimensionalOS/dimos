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

"""G1s walked by GR00T in office 555: one on its ``main`` spawn point, or three on ``main``, ``left`` and ``right``."""

from pydantic import Field

from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.hardware_module import Mount
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.modules.sim2_policy import G1PolicyModule
from dimos.robot.unitree.g1.modules.sim2_scene import G1, g1_model
from dimos.sim2.modules.scene import SimScene, SimSceneConfig
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.scene import SpawnMounts, scene_usd
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import SimCameraModule
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.utils.data import LfsPath

OFFICE_555 = LfsPath("9c3b99a59493ea0053b4963bef2f62a2/office_555_usd/scene.usda")


class Office555Config(SimSceneConfig):
    usd: UsdModel = Field(default_factory=lambda: scene_usd(OFFICE_555))


class Office555(SimScene):
    """Office 555: two floors of offices; ``main``, ``left`` and ``right`` are three floor spots 1.5 m apart."""

    config: Office555Config
    mounts = SpawnMounts(OFFICE_555)


def _g1(spot: Mount, camera: bool = False):  # type: ignore[no-untyped-def]
    parts = [
        G1.blueprint(attached_to=spot.name),
        SimImuModule.attach(
            G1.mounts.imu_mount, instance_name="imu", sensor=ImuConfig("imu", orientation="ideal")
        ).remappings([(SimImuModule, "imu", "imu")]),
        G1PolicyModule.blueprint(robot_model=g1_model, joint_prefix=f"{spot.name}/"),
    ]
    if camera:
        parts.append(
            SimCameraModule.attach(
                G1.mounts.camera_mount, instance_name="camera", sensor=CameraConfig("camera")
            )
        )
    return autoconnect(*parts).namespace(
        spot.name, shared=("observations", "joint_state", "actions")
    )


def _office(*robots, cameras: tuple[str, ...] = ()):  # type: ignore[no-untyped-def]
    return autoconnect(
        Office555.blueprint(instance_name="scene"),
        *robots,
        *(
            [CameraRenderModule.blueprint(renderer=MujocoRenderer, cameras=cameras)]
            if cameras
            else []
        ),
        SimModule.blueprint(backend=MujocoBackend, observation_hz=200),
        SimJointEncoderModule.blueprint(sensor=EncoderConfig(joints=None, hz=50)),
    ).global_config(viewer="none", transport="zenoh", n_workers=8)


# The head camera's instance: its mount's namespace under its G1's.
_MAIN_CAMERA = ("main/camera_mount/camera",)
unitree_g1_sim2_office = _office(_g1(Office555.mounts.main, camera=True), cameras=_MAIN_CAMERA)
unitree_g1_sim2_office_three = _office(
    _g1(Office555.mounts.main, camera=True),
    _g1(Office555.mounts.left),
    _g1(Office555.mounts.right),
    cameras=_MAIN_CAMERA,
)
