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

"""The X5 cameras' tf mounts and calibrations agree with the rig's model."""

import math

import numpy as np
import pytest

pytest.importorskip("roboplan.cartesian_planning")

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.perception.camera_view import CameraView
from dimos.protocol.tf.tf import MultiTBuffer
from dimos.robot.manipulators.arx_x5.cameras import (
    X5_CAMERA_TF_LINKS,
    x5_camera_infos,
    x5_camera_mounts,
    x5_cameras,
)
from dimos.robot.manipulators.arx_x5.config import x5_description_missing
from dimos.simulation.robodojo.testing import RoboDojoKinematics

_X5_MISSING = x5_description_missing()
needs_x5 = pytest.mark.skipif(_X5_MISSING is not None, reason=str(_X5_MISSING))


@pytest.fixture(scope="module")
def kinematics() -> RoboDojoKinematics:
    return RoboDojoKinematics()


def test_each_camera_has_its_published_calibration_in_its_optical_frame() -> None:
    infos = x5_camera_infos(ts=1.04)
    assert {name: info.frame_id for name, info in infos.items()} == {
        "cam_head": "head_camera_optical",
        "cam_left_wrist": "left_wrist_camera_optical",
        "cam_right_wrist": "right_wrist_camera_optical",
    }
    head = infos["cam_head"]
    assert (head.width, head.height, head.ts) == (640, 480, 1.04)
    np.testing.assert_allclose(
        head.get_K_matrix(), np.array([[288.1325, 0, 320], [0, 288.1325, 240], [0, 0, 1]])
    )
    assert infos["cam_left_wrist"].get_K_matrix()[0, 0] == pytest.approx(397.0413)
    assert not any(info.D and any(info.D) for info in infos.values())


@needs_x5
def test_the_mounts_hang_the_cameras_where_the_model_puts_them(
    kinematics: RoboDojoKinematics,
) -> None:
    q = np.array([0.3, 0.8, 0.6, -0.4, 0.2, 0.5, -0.2, 1.1, 0.4, 0.3, -0.6, -0.1])
    cameras = kinematics.cameras(q)
    tf = MultiTBuffer(buffer_size=math.inf)
    links = kinematics.frame_poses(q, list(X5_CAMERA_TF_LINKS))
    mounts = x5_camera_mounts()
    for mount in mounts:
        mount.ts = 1.0  # ManipulationModule stamps them with the joint state's time
    tf.receive_transform(
        *[
            Transform.from_matrix(pose, ts=1.0, frame_id="world", child_frame_id=link)
            for link, pose in links.items()
        ],
        *mounts,
    )
    infos = x5_camera_infos()
    for name, camera in x5_cameras().items():
        world_to_optical = tf.get(camera.frame, "world", 1.0, 0.02)
        assert world_to_optical is not None, name
        view = CameraView.from_transform(infos[name], world_to_optical)
        np.testing.assert_allclose(
            view.world_from_optical, cameras[name].world_from_optical, atol=1e-6
        )
        np.testing.assert_allclose(view.K, cameras[name].K)
