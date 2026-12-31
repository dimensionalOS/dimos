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

"""The M20 cameras' sim twin: dimos-sim2-camera (a native module, no Python in its render path) on each M20 camera mount, drawing straight off ``observations`` and publishing the real cameras' own streams. The real ``RockchipH264Cameras`` publishes ``front_camera`` / ``rear_camera`` (H.264 ``CompressedVideo``) and their ``*_camera_info``; the twin publishes the same, from sim2's camera renderer (usdcam) drawing the M20's own mount. ``M20CameraSim`` mounts the camera's own USD (its Camera prim and tf edges, the same as a hardware driver's calibration does) for the native module to draw from; its own ``color_image``/``camera_info`` stay unconnected, since the native module publishes those directly."""

from __future__ import annotations

from pathlib import Path

from dimos.core.stream import Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.sim2.sensors.camera.config import USD_CAMERA, CameraConfig
from dimos.sim2.sensors.camera.modules.camera import CameraModuleConfig, _SimCameraDevice


def m20_camera(
    calibration: Path, width: int | None, height: int | None, hz: float, frame_id: str
) -> CameraConfig:
    """A color camera with a real M20 camera's ``calibration`` (a ROS camera_calibration YAML) scaled to ``width`` x ``height`` (None: the calibration's own size), its optical frame ``frame_id``, mounted on a camera frame (x forward, z up)."""
    lens = CameraInfo.from_yaml(str(calibration), frame_id)
    width, height = width or lens.width, height or lens.height
    # Its frames go to H.264 as yuv420p, which halves both dimensions for color.
    if width % 2 or height % 2:
        raise ValueError(f"an M20 camera's size must be even for H.264, got {width}x{height}")
    across, down = width / lens.width, height / lens.height
    return CameraConfig(
        frame_id,
        hz=hz,
        width=width,
        height=height,
        fx=float(lens.K[0]) * across,
        fy=float(lens.K[4]) * down,
        cx=float(lens.K[2]) * across,
        cy=float(lens.K[5]) * down,
        # An equidistant (fisheye) model's coefficients act on angles, so they hold at any size.
        distortion_model=lens.distortion_model,
        distortion=tuple(map(float, lens.D)),
        depth=False,
        # No contact shadows: each camera sees the robot's own body cm from its lens, which a screen-space trace reads as an overhang and darkens a body-shaped patch of ground.
        look=(("contactShadow", 0.0),),
    )


# The real cameras' calibrations, one ``<topic>.yaml`` each (``front_camera``, ``rear_camera``).
CALIBRATION_DIR = Path(__file__).parent.parent / "calibration"


def camera_mount_frame(mount: Mount, camera: CameraConfig) -> str:
    """``camera``'s USD Camera prim's tf frame once mounted on ``mount`` (unprefixed by any further spawn namespace, as ``on_mount()`` adds): computed statically from ``_SimCameraDevice``'s own tf frame math, matching what ``M20CameraSim.attach(mount, sensor=camera)`` mounts once deployed."""
    atom = _SimCameraDevice.attach(mount, sensor=camera).blueprints[0]
    return _SimCameraDevice.frame_ids_of(atom)[USD_CAMERA]


class M20CameraSimConfig(CameraModuleConfig):
    # No renderer: dimos-sim2-camera (a NativeCamera given this mount's usd_frame_id) draws and publishes directly.
    renderer_name: str | None = None


class M20CameraSim(_SimCameraDevice):
    """Mounts one M20 camera's USD (its Camera prim and tf edges) on an M20 camera mount; give it ``sensor=m20_camera(...)``. Its own outputs stay unconnected: dimos-sim2-camera (a ``NativeCamera``, this mount's ``usd_frame_id``) renders and publishes the real streams directly."""

    config: M20CameraSimConfig
    color_image: Out[CompressedVideo]
