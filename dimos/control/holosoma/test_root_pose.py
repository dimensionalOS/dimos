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

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.root_pose import (
    CaptureClock,
    GyroHistory,
    root_innovation,
    validate_root,
)
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu


def test_duplicate_or_nonfinite_encoder_capture_cannot_refresh_root_age():
    clock = CaptureClock()
    assert clock.age(1, 10) is None
    clock.observe(1, 10)
    clock.observe(1, 10.1)
    clock.observe(np.nan, 10.2)
    assert clock.age(0.95, 10.2) == pytest.approx(0.25)


def test_root_innovation_uses_child_local_velocity_and_composes_body_rotation():
    initial = Rotation.from_euler("z", np.pi / 2)
    previous = Odometry(
        ts=1,
        pose=Pose(position=[2, 3, 0.8], orientation=initial.as_quat()),
        twist=Twist(linear=[1, 0, 0], angular=[0, 0, 0.5]),
    )
    current = Odometry(
        ts=1.1,
        pose=Pose(
            position=[2, 3.1, 0.8],
            orientation=(initial * Rotation.from_rotvec([0, 0, 0.05])).as_quat(),
        ),
    )
    np.testing.assert_allclose(
        root_innovation(previous, current, Rotation.from_rotvec([0, 0, 0.05])), [0, 0], atol=1e-12
    )


def test_nonunit_root_quaternion_is_rejected_without_normalization():
    msg = Odometry(ts=1, pose=Pose(orientation=[0, 0, 0, 2]))
    with pytest.raises(ValueError, match="unit quaternion"):
        validate_root(msg)


def test_gyro_integration_uses_capture_time_and_refuses_extrapolation_or_gaps():
    history = GyroHistory()
    history.add(Imu(ts=1, angular_velocity=Vector3()))
    history.add(Imu(ts=1.01, angular_velocity=Vector3(0, 0, 2)))
    history.add(Imu(ts=1.02, angular_velocity=Vector3()))
    np.testing.assert_allclose(
        history.rotation(1.005, 1.015).as_rotvec(), [0, 0, 0.015], atol=1e-12
    )
    with pytest.raises(ValueError, match="bracket"):
        history.rotation(1, 1.03)
    history.add(Imu(ts=1.1, angular_velocity=Vector3()))
    with pytest.raises(ValueError, match="gap"):
        history.rotation(1, 1.1)
