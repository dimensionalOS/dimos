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

from pydantic import ValidationError
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, ImuModuleConfig, SimImuModule
from dimos.sim2.state import entity_id

pytestmark = pytest.mark.self_hosted  # Motion truth is acquired from a real USD physics scene.


IMU_FRAME = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/imu"


@pytest.fixture
def imu(mocker, world):
    module = SimImuModule(
        usd=world,
        sensor=ImuConfig(
            IMU_FRAME,
            gyro_bias=(0.1, 0.2, 0.3),
            accel_std=0.02,
            seed=4,
        ),
    )
    client = mocker.Mock()
    client.simulation_config.return_value = {"sim_gravity_world": (0, 0, -9.81)}
    module._simulation = client
    module.build()
    yield module
    module.dispose()


def test_noise_is_acquired_once_and_timestamp_survives_codec(poses, imu):
    truth = poses()
    a = imu.measure(truth)
    b = imu.measure(truth)
    assert a is b
    assert a.angular_velocity.x == pytest.approx(0.1)
    restored = Imu.lcm_decode(a.lcm_encode())
    assert restored.ts == 0
    assert restored.frame_id == IMU_FRAME
    assert restored.linear_acceleration.z == a.linear_acceleration.z
    assert restored.orientation_covariance[0] == -1
    imu.measure(poses(time_ns=5_000_000, sequence=1))
    c = imu.measure(poses(time_ns=0, sequence=2))
    assert c.ts == 0
    assert c.linear_acceleration.z != a.linear_acceleration.z


def test_wrong_frame_cannot_feed_imu(poses, imu):
    truth = poses()
    body = next(b for b in truth.bodies if b.entity_id == entity_id(IMU_FRAME))
    body.entity_id = entity_id("other/imu")
    with pytest.raises(ValueError, match="lacks configured IMU body"):
        imu.measure(truth)


@pytest.fixture
def ideal_imu(mocker, world):
    module = SimImuModule(
        usd=world,
        sensor=ImuConfig(
            frame_id=IMU_FRAME,
            orientation="ideal",
        ),
    )
    client = mocker.Mock()
    client.simulation_config.return_value = {"sim_gravity_world": (0, 0, -9.81)}
    module._simulation = client
    module.build()
    yield module
    module.dispose()


def test_stationary_motion_is_kinematic_and_imu_adds_specific_force(
    backend, numbered_poses, ideal_imu
):
    body = next(b for b in backend.read_bodies() if b.entity_id == entity_id(IMU_FRAME))
    a = body.acceleration.linear
    assert [a.x, a.y, a.z] == pytest.approx([0, 0, 0], abs=1e-9)
    sample = ideal_imu.measure(numbered_poses())
    assert sample is not None
    assert sample.linear_acceleration.z == pytest.approx(9.81)
    assert backend.model.nsensor == 0


def test_free_fall_measures_zero_specific_force(poses, ideal_imu):
    truth = poses()
    body = next(b for b in truth.bodies if b.entity_id == entity_id(IMU_FRAME))
    body.acceleration.linear.z = -9.81
    measured = ideal_imu.measure(truth)
    a = measured.linear_acceleration
    assert [a.x, a.y, a.z] == pytest.approx([0, 0, 0], abs=1e-9)


@pytest.mark.parametrize("gravity", [(0.0, 0.0, -1.62), (0.0, 0.0, 0.0)])
def test_configured_gravity_is_rotated_into_sensor_axes(poses, ideal_imu, gravity, mocker):
    client = mocker.Mock()
    client.simulation_config.return_value = {"sim_gravity_world": gravity}
    ideal_imu._simulation = client
    ideal_imu.build()
    truth = poses()
    body = next(b for b in truth.bodies if b.entity_id == entity_id(IMU_FRAME))
    body.pose.orientation = Quaternion(*Rotation.from_euler("y", 90, degrees=True).as_quat())
    measured = ideal_imu.measure(truth)
    assert measured is not None
    a = measured.linear_acceleration
    assert [a.x, a.y, a.z] == pytest.approx([gravity[2], 0, 0], abs=1e-9)


@pytest.mark.parametrize("gravity", [(0, 0), (0, 0, float("nan"))])
def test_invalid_gravity_fails_build(ideal_imu, gravity, mocker):
    client = mocker.Mock()
    client.simulation_config.return_value = {"sim_gravity_world": gravity}
    ideal_imu._simulation = client
    with pytest.raises(ValueError, match="finite 3-vector"):
        ideal_imu.build()


async def test_rate_warning_counts_only_successfully_published_imu_samples(
    imu, poses, publication_clock, mocker
):
    mocker.patch.object(imu, "_tf")  # TF transport is outside this publication-rate check.
    publish = mocker.patch.object(imu.imu, "publish")
    warning = mocker.patch("dimos.sim2.utils.publication.logger.warning")
    for tick in range(10):
        await imu.handle_observations(poses(time_ns=tick * 5_000_000))
    publish.side_effect = RuntimeError("transport failed")
    with pytest.raises(RuntimeError, match="transport failed"):
        await imu.handle_observations(poses(time_ns=50_000_000))
    publication_clock.advance_to(5)
    assert warning.call_count == 1
    assert warning.call_args.kwargs["output"] == "imu"
    assert warning.call_args.kwargs["requested_hz"] == 200
    assert warning.call_args.kwargs["actual_hz"] == 2
    assert warning.call_args.kwargs["published"] == 10


@pytest.mark.parametrize(
    "settings", [{}, {"sensor": {}}, {"sensor": {"frame_id": "imu", "gyro_bias": [1]}}]
)
def test_implicit_imu_model_validates_sensor_before_describing_it(settings):
    with pytest.raises(ValidationError):
        ImuModuleConfig.model_validate(settings)
