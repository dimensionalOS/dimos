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

from dataclasses import replace

import pytest

from dimos.control.task import CoordinatorState, JointStateSnapshot, SensorStateSnapshot
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_history import PublishedControlFrame, PublishedControlHistory


@pytest.fixture
def frame():
    state = CoordinatorState(
        t_now=10.0,
        joints=JointStateSnapshot(
            joint_positions=dict.fromkeys(G1_JOINT_NAMES, 0.1),
            joint_velocities=dict.fromkeys(G1_JOINT_NAMES, 0.2),
        ),
        sensors=SensorStateSnapshot(
            readings={"g1/imu": dict(qw=1.0, qx=0.0, qy=0.0, qz=0.0, gx=0.3, gy=0.4, gz=0.5)}
        ),
    )
    command = {
        f"{name}/{field}": value
        for name in G1_JOINT_NAMES
        for field, value in (
            ("position", 0.6),
            ("velocity", 0.7),
            ("effort", 0.8),
            ("kp", 20.0),
            ("kd", 1.0),
        )
    }
    return state, command


def test_published_frame_owns_feedback_and_every_motor_interface(frame):
    state, command = frame

    captured = PublishedControlFrame.capture(state, command, 10.001)
    state.joints.joint_positions[G1_JOINT_NAMES[0]] = 10
    command[f"{G1_JOINT_NAMES[0]}/position"] = 20

    assert captured.q == (0.1,) * 29
    assert captured.dq == (0.2,) * 29
    assert captured.target == (0.6,) * 29
    assert captured.target_velocity == (0.7,) * 29
    assert captured.feedforward == (0.8,) * 29
    assert captured.kp == (20.0,) * 29
    assert captured.kd == (1.0,) * 29
    assert captured.gyro == (0.3, 0.4, 0.5)


@pytest.mark.parametrize("change", ["gap", "backwards", "duplicate", "owner"])
def test_discontinuity_cannot_satisfy_a_two_frame_history(frame, change):
    state, command = frame
    sample = PublishedControlFrame.capture(state, command, 10.001)
    history = PublishedControlHistory()
    history.append(1, sample)
    at = {"gap": 10.1, "backwards": 9.9, "duplicate": 10.0, "owner": 10.02}[change]
    history.append(
        2 if change == "owner" else 1, replace(sample, observed_at=at, published_at=at + 0.001)
    )

    with pytest.raises(ValueError, match="Not enough contiguous"):
        history.recent(2, at + 0.002)
    assert len(history.recent(1, at + 0.002)) == 1


def test_delayed_publication_breaks_history_without_claiming_a_fresh_sample(frame):
    state, command = frame
    history = PublishedControlHistory()
    history.append(1, PublishedControlFrame.capture(state, command, 10.05))

    assert history.status(10.05)["frames"] == 0
    assert history.status(10.05)["reason"] == "Observation expired before motor publication"


@pytest.mark.parametrize("now", [9.9, 10.0005, 10.1, float("nan")])
def test_future_or_stale_history_cannot_initialize_a_policy(frame, now):
    state, command = frame
    history = PublishedControlHistory()
    history.append(1, PublishedControlFrame.capture(state, command, 10.001))

    with pytest.raises(ValueError, match="stale or in the future"):
        history.recent(1, now)
