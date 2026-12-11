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

"""Pose, lever-arm velocity and capture-time contracts for G1 localization."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.lio import WAIST_JOINTS, G1Lio, WaistHistory, pelvis_odometry


def test_waist_motion_does_not_invent_pelvis_translation():
    # Sensor on a 0.4m lever, currently facing world +y, rotating at 2 rad/s.
    pose = Pose(position=[0, 0.4, 0], orientation=Rotation.from_euler("z", np.pi / 2).as_quat())
    sensor = Odometry(
        ts=5,
        frame_id="lio",
        child_frame_id="imu",
        pose=pose,
        twist=Twist(linear=[0, 0.8, 0], angular=[0, 0, 2]),
    )
    result = pelvis_odometry(sensor, pose, Twist(linear=[-0.8, 0, 0], angular=[0, 0, 2]), "pelvis")
    np.testing.assert_allclose(tuple(result.position), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.linear_velocity), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.angular_velocity), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.orientation), [0, 0, 0, 1], atol=1e-12)
    assert (result.ts, result.frame_id, result.child_frame_id) == (5, "lio", "pelvis")


def test_base_rotation_removes_sensor_lever_arm_velocity():
    # Pelvis yaw is 90deg, body velocity +x=1, angular velocity +z=2.
    # Sensor is 0.4m along pelvis x, rotated upside down like the MID-360.
    world_pelvis = Rotation.from_euler("z", np.pi / 2)
    pelvis_sensor = Rotation.from_euler("x", np.pi)
    sensor = Odometry(
        ts=6,
        frame_id="lio",
        child_frame_id="imu",
        pose=Pose(position=[2, 3.4, 0.8], orientation=(world_pelvis * pelvis_sensor).as_quat()),
        twist=Twist(linear=[1, -0.8, 0], angular=[0, 0, -2]),
    )
    result = pelvis_odometry(
        sensor, Pose(position=[0.4, 0, 0], orientation=pelvis_sensor.as_quat()), Twist(), "pelvis"
    )
    np.testing.assert_allclose(tuple(result.position), [2, 3, 0.8], atol=1e-12)
    np.testing.assert_allclose(tuple(result.linear_velocity), [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.angular_velocity), [0, 0, 2], atol=1e-12)
    np.testing.assert_allclose(tuple(result.orientation), world_pelvis.as_quat(), atol=1e-12)


def joints(ts, value=0, speed=0):
    return JointState(ts=ts, name=list(WAIST_JOINTS), position=[value] * 3, velocity=[speed] * 3)


def test_waist_interpolation_uses_capture_time_and_rejects_extrapolation():
    history = WaistHistory(0.02)
    history.add(joints(1, 0, 1))
    history.add(joints(1.01, 0.02, 3))
    sample = history.at(1.005)
    np.testing.assert_allclose(sample.q, [0.01] * 3)
    np.testing.assert_allclose(sample.dq, [2] * 3)
    for stamp in (0.99, 1.02):
        with pytest.raises(ValueError, match="bracketing"):
            history.at(stamp)
    history.add(joints(1.10))
    with pytest.raises(ValueError, match="gap"):
        history.at(1.05)


@pytest.mark.parametrize(
    "bad",
    [
        joints(1),
        joints(float("nan")),
        joints(2, float("nan")),
        JointState(ts=2, name=list(WAIST_JOINTS), position=[0] * 3),
        JointState(ts=2, name=[WAIST_JOINTS[0]] * 3, position=[0] * 3, velocity=[0] * 3),
    ],
)
def test_bad_encoder_data_cannot_replace_valid_history(bad):
    history = WaistHistory(0.02)
    history.add(joints(1))
    with pytest.raises(ValueError):
        history.add(bad)
    assert len(history.samples) == 1
    assert history.at(1).ts == 1


@pytest.fixture
def module():
    m = G1Lio(
        sensor_frame="imu",
        pelvis_frame="pelvis",
        odometry_frame="lio",
        torso_from_imu_xyz=(0, 0, 0.4),
        torso_from_imu_rpy=(np.pi, 0, 0),
    )
    m.pelvis_odometry.transport = LocalTransport()
    try:
        yield m
    finally:
        m.stop()


@pytest.mark.asyncio
async def test_module_waits_for_matching_encoders_and_ignores_duplicate_odometry(module):
    output = []
    unsubscribe = module.pelvis_odometry.subscribe(output.append)
    try:
        await module.handle_joint_state(joints(1))
        odom = Odometry(ts=1.005, frame_id="lio", child_frame_id="imu")
        await module.handle_lidar_odometry(odom)
        assert output == []
        assert "bracketing" in module.status()["reason"]
        await module.handle_joint_state(joints(1.01))
        assert len(output) == 1
        assert output[0].ts == 1.005
        assert output[0].child_frame_id == "pelvis"
        assert module.status()["world_aligned"] is False
        await module.handle_lidar_odometry(odom)
        assert len(output) == 1
        assert "did not increase" in module.status()["reason"]
    finally:
        unsubscribe()


@pytest.mark.asyncio
async def test_wrong_localization_frame_is_rejected(module):
    await module.handle_lidar_odometry(Odometry(ts=1, frame_id="truth", child_frame_id="imu"))
    assert module.status()["published"] == 0
    assert module.status()["reason"] == "Point-LIO odometry frame mismatch"
