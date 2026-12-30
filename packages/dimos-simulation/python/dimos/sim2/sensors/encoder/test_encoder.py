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

import pytest

from dimos.msgs.raw.sensor_msgs.Imu import Imu as WireImu
from dimos.msgs.raw.sensor_msgs.JointState import JointState as WireJointState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.sim2.conftest import STEP_NS
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.imu.test_imu import IMU
from dimos.sim2.state import joint_names, joint_rows

pytestmark = pytest.mark.self_hosted  # Joint truth is acquired from a real USD physics scene.


@pytest.fixture
def encoder():
    module = SimJointEncoderModule(
        sensor=EncoderConfig(
            ("world/world/left_mount/cartesian_pusher/joints/slide_x",),
            offset=0.013,
            resolution=0.01,
        )
    )
    yield module
    module.dispose()


def test_encoder_calibration_is_used_and_effort_is_not_fabricated(poses, encoder):
    truth = poses()
    measured = encoder.measure(truth)
    assert measured.position == pytest.approx([0.01])
    assert measured.effort == []
    restored = JointState.lcm_decode(measured.lcm_encode())
    assert restored.ts == 0
    assert restored.position == measured.position
    assert encoder.measure(truth) is measured


async def test_rate_warning_counts_encoder_outputs_rather_than_input_observations(
    encoder, poses, publication_clock, mocker
):
    publish = mocker.patch.object(encoder.joint_state, "publish")
    warning = mocker.patch("dimos.sim2.publication.logger.warning")
    for tick in range(20):
        await encoder.handle_observations(poses(time_ns=tick * 1_000_000))
    assert publish.call_count == 10
    publication_clock.advance_to(5)
    # The rate is judged when the next input arrives.
    await encoder.handle_observations(poses(time_ns=20 * 1_000_000))
    assert warning.call_count == 1
    assert warning.call_args.kwargs["output"] == "joint_state"
    assert warning.call_args.kwargs["requested_hz"] == 500
    assert warning.call_args.kwargs["actual_hz"] == 2
    assert warning.call_args.kwargs["published"] == 10


def test_encoder_can_select_the_complete_runtime_layout(poses):
    encoder = SimJointEncoderModule(sensor=EncoderConfig(joints=None))
    try:
        truth = poses()
        measured = encoder.measure(truth)
        assert measured.name == joint_names(truth)
        assert measured.position == pytest.approx(joint_rows(truth)[:, 0])
        assert measured.velocity == pytest.approx(joint_rows(truth)[:, 1])
    finally:
        encoder.dispose()


def test_encoder_wire_stamp_matches_physics_tick(poses, encoder):
    sample = encoder.measure(poses(time_ns=1_126_000_000))
    stamp = WireJointState.lcm_decode(sample.lcm_encode()).header.stamp
    imu_stamp = WireImu.lcm_decode(Imu(ts=sample.ts).lcm_encode()).header.stamp
    assert (stamp.sec, stamp.nsec) == (imu_stamp.sec, imu_stamp.nsec) == (1, 126_000_000)


def test_encoder_noise_is_independent_of_the_imu_stream(poses, world, mocker):
    encoder = SimJointEncoderModule(sensor=EncoderConfig(joints=None, noise_std=1))
    # Two IMUs with the encoder's seed, one noiseless: their difference is the IMU's gyro noise.
    imus = [
        SimImuModule(usd=world, sensor=ImuConfig(IMU, gyro_std=gyro_std), sim_step_ns=STEP_NS)
        for gyro_std in (1, 0)
    ]
    client = mocker.Mock()
    client.get_world_usd.return_value = world.usd
    for imu in imus:
        imu.set_module_ref("_simulation", client)
    try:
        truth = poses()
        sample = encoder.measure(truth)
        noisy, ideal = (imu.measure(truth) for imu in imus)
        gyro_noise = noisy.angular_velocity.x - ideal.angular_velocity.x
        assert gyro_noise != 0
        assert sample.position[0] - joint_rows(truth)[0, 0] != pytest.approx(gyro_noise)
    finally:
        for module in (encoder, *imus):
            module.dispose()
