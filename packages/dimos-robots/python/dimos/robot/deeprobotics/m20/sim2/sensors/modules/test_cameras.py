# Copyright 2026-2027 Dimensional Inc.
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

import pytest

from dimos.hardware.hardware_module import Mount
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.cameras import (
    CALIBRATION_DIR,
    camera_mount_frame,
    m20_camera,
)


def test_m20_camera_takes_the_real_cameras_fisheye_calibration_at_its_size():
    calibration = CALIBRATION_DIR / "rear_camera.yaml"
    real = CameraInfo.from_yaml(str(calibration))
    camera = m20_camera(calibration, real.width // 3, real.height // 3, 10, "rear_camera_optical")
    assert (camera.fx, camera.cx, camera.fy, camera.cy) == pytest.approx(
        (real.K[0] / 3, real.K[2] / 3, real.K[4] / 3, real.K[5] / 3)
    )
    assert (camera.distortion_model, camera.distortion) == ("equidistant", tuple(real.D))
    # it sees the robot's own body near its lens, which contact shadows would darken the ground under
    assert dict(camera.look)["contactShadow"] == 0


def test_m20_camera_rejects_a_size_h264_cannot_encode():
    with pytest.raises(ValueError, match="even"):
        m20_camera(
            CALIBRATION_DIR / "front_camera.yaml", 63, 36, hz=10, frame_id="front_camera_optical"
        )


def test_camera_mount_frame_is_the_usd_camera_prim_under_the_mount():
    camera = m20_camera(CALIBRATION_DIR / "front_camera.yaml", 64, 36, 10, "front_camera_optical")
    frame = camera_mount_frame(Mount("world/camera_link", "front_camera"), camera)
    assert frame == "front_camera/usd_camera"
