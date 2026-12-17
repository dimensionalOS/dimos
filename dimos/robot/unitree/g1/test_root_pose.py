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

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.robot.unitree.g1.root_pose import (
    CaptureClock,
    FusedAttitudeHistory,
    ImuHistory,
    root_innovation,
    validate_root,
)


def test_duplicate_or_nonfinite_encoder_capture_cannot_refresh_root_age() -> None:
    clock = CaptureClock()
    assert clock.age(1, 10) is None
    clock.observe(1, 10)
    clock.observe(1, 10.1)
    clock.observe(np.nan, 10.2)
    assert clock.age(0.95, 10.2) == pytest.approx(0.25)


def test_root_innovation_uses_child_local_velocity_and_composes_body_rotation() -> None:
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


def test_nonunit_root_quaternion_is_rejected_without_normalization() -> None:
    msg = Odometry(ts=1, pose=Pose(orientation=[0, 0, 0, 2]))
    with pytest.raises(ValueError, match="unit quaternion"):
        validate_root(msg)


def test_gyro_integration_uses_capture_time_and_refuses_extrapolation_or_gaps() -> None:
    history = ImuHistory()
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


def test_pelvis_propagation_integrates_specific_force_without_refreshing_root() -> None:
    history = ImuHistory()
    root = Odometry(
        ts=1,
        pose=Pose(position=[2, 3, 0.8], orientation=Rotation.from_euler("z", np.pi / 2).as_quat()),
        twist=Twist(linear=[1, 0, 0]),
    )
    for t in (0.99, 1.01, 1.03, 1.05, 1.07):
        history.add(Imu(ts=t, linear_acceleration=Vector3(2, 0, 9.81)))
    x, v, r = history.propagate(root, 1.05, np.zeros(3), max_age=0.065)
    np.testing.assert_allclose(x, [2, 3.0525, 0.8], atol=1e-8)
    np.testing.assert_allclose(v, [0, 1.1, 0], atol=1e-8)
    assert r.as_rotvec()[2] == pytest.approx(np.pi / 2)
    assert root.ts == 1
    with pytest.raises(ValueError, match="deadline"):
        history.propagate(root, 1.07, np.zeros(3), max_age=0.065)


def test_offset_accelerometer_on_a_turn_does_not_translate_the_pelvis() -> None:
    history = ImuHistory()
    root = Odometry(ts=1, pose=Pose(position=[0, 0, 0.8]))
    for t in np.linspace(1, 1.06, 31):
        history.add(
            Imu(ts=t, angular_velocity=Vector3(0, 0, 4), linear_acceleration=Vector3(-1.6, 0, 9.81))
        )
    x, v, r = history.propagate(root, 1.06, np.array([0.1, 0, -0.05]), max_age=0.065)
    np.testing.assert_allclose(x, [0, 0, 0.8], atol=1e-7)
    np.testing.assert_allclose(v, [0, 0, 0], atol=1e-6)
    assert r.as_rotvec()[2] == pytest.approx(0.24)


def test_fused_pelvis_uses_relative_rotation_even_across_a_dropped_sample() -> None:
    history = FusedAttitudeHistory(0.1)
    for dt in (0.0, 0.04, 0.05, 0.17, 0.18):
        attitude = Rotation.from_euler("z", 3.1 + 2 * dt)
        history.add(Imu(ts=1.0 + dt, orientation=Quaternion(*attitude.as_quat())))
    np.testing.assert_allclose(history.rotation(1.01, 1.05).as_rotvec(), [0, 0, 0.08], atol=1e-10)
    with pytest.raises(ValueError, match="timeout"):
        history.rotation(1.04, 1.18)
    with pytest.raises(ValueError, match="bracket"):
        history.rotation(1.17, 1.20)
