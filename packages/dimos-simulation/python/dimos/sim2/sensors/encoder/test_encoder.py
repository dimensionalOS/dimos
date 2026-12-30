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

from dimos.msgs.raw.sensor_msgs.Imu import Imu as WireImu
from dimos.msgs.raw.sensor_msgs.JointState import JointState as WireJointState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.state import entity_paths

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
    assert warning.call_count == 1
    assert warning.call_args.kwargs["output"] == "joint_state"
    assert warning.call_args.kwargs["requested_hz"] == 500
    assert warning.call_args.kwargs["actual_hz"] == 2
    assert warning.call_args.kwargs["published"] == 10


def test_encoder_can_select_the_complete_runtime_layout(poses, backend):
    encoder = SimJointEncoderModule(sensor=EncoderConfig(joints=None))
    try:
        truth = poses()
        measured = encoder.measure(truth)
        assert measured.name == list(backend.joint_ids)
        assert measured.position == pytest.approx([j.position for j in truth.joints])
        assert measured.velocity == pytest.approx([j.velocity for j in truth.joints])
    finally:
        encoder.dispose()


def test_selected_encoder_uses_numeric_id_across_wire_and_row_permutation(numbered_poses, encoder):
    truth = numbered_poses()
    paths = entity_paths(truth)
    joint = next(j for j in truth.joints if paths[j.entity_id] == encoder.config.sensor.joints[0])
    joint.position = 0.3
    joint.velocity = 0.4
    truth.joints.reverse()
    sample = encoder.measure(type(truth).lcm_decode(truth.lcm_encode()))
    assert sample.position == pytest.approx([0.31])
    assert sample.velocity == pytest.approx([0.4])


def test_encoder_wire_stamp_matches_physics_tick(poses, encoder):
    sample = encoder.measure(poses(time_ns=1_126_000_000))
    stamp = WireJointState.lcm_decode(sample.lcm_encode()).header.stamp
    imu_stamp = WireImu.lcm_decode(Imu(ts=sample.ts).lcm_encode()).header.stamp
    assert (stamp.sec, stamp.nsec) == (imu_stamp.sec, imu_stamp.nsec) == (1, 126_000_000)


def test_encoder_noise_is_independent_of_the_imu_stream(poses):
    encoder = SimJointEncoderModule(sensor=EncoderConfig(joints=None, noise_std=1))
    try:
        truth = poses()
        sample = encoder.measure(truth)
        gyro_noise = np.random.default_rng(
            [0, truth.header.sequence, truth.header.time_ns]
        ).normal()
        assert sample.position[0] - truth.joints[0].position != pytest.approx(gyro_noise)
    finally:
        encoder.dispose()
