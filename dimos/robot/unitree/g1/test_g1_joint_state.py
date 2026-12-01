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

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.tf.tf import TF
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES, G1_LIDAR_FRAME, G1_TF_MODEL
from dimos.robot.unitree.g1.g1_joint_state import joint_state
from dimos.robot.urdf_manager import UrdfManager

# rt/lowstate motor index of the waist yaw, and the Mid-360's pitch on its mount in g1.urdf.
WAIST_YAW_MOTOR = 12
MID360_PITCH = 0.04014257279586953
LIDAR_Z = 1.3


@pytest.mark.self_hosted
def test_low_state_and_the_lidar_pose_put_base_link_upright_under_the_lidar() -> None:
    waist_yaw = 0.4
    motors = [SimpleNamespace(q=0.0) for _ in G1_JOINT_NAMES]
    motors[WAIST_YAW_MOTOR].q = waist_yaw
    state = joint_state(SimpleNamespace(motor_state=motors), ts=1.0)
    manager = UrdfManager(model=G1_TF_MODEL, root_frame=G1_LIDAR_FRAME)
    try:
        edges = manager.joint_transforms(state)
    finally:
        manager.dispose()
    # The lidar as Point-LIO reports it on a level torso: pitched on its mount and upside down.
    lidar = Rotation.from_euler("y", MID360_PITCH) * Rotation.from_euler("x", np.pi)
    tf = TF()
    tf.receive_transform(
        Transform(
            translation=Vector3(0.0, 0.0, LIDAR_Z),
            rotation=Quaternion(*lidar.as_quat()),
            frame_id="world",
            child_frame_id=G1_LIDAR_FRAME,
            ts=1.0,
        ),
        *edges,
    )

    base = tf.get("world", "base_link", time_point=1.0, time_tolerance=0.001)

    assert base is not None
    # The torso holds the lidar, so turning the waist swings the pelvis the other way under it.
    np.testing.assert_allclose(
        Rotation.from_quat(base.rotation.to_tuple()).as_euler("xyz"), [0, 0, -waist_yaw], atol=1e-9
    )
    np.testing.assert_allclose(base.translation.z, LIDAR_Z - 0.41618 - 0.044, atol=1e-6)
