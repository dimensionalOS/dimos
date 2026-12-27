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

"""The G1 policy's wall-clock step on its latest readings, with the time passed in (no clock, no sleeps)."""

from types import SimpleNamespace

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.modules import sim2_policy
from dimos.robot.unitree.g1.modules.sim2_policy import JOINTS, G1PolicyModule

NOW = 1_700_000_000_000_000_000


class FakeTask:
    def __init__(self, *_: object) -> None:
        self.computed = 0

    def set_velocity_command(self, *_: object, **__: object) -> None:
        pass

    def compute(self, state: object) -> SimpleNamespace:
        self.computed += 1
        return SimpleNamespace(positions=[0.1 * self.computed] * 15)

    def state_snapshot(self) -> dict[str, object]:
        return {}

    def stop(self) -> None:
        pass


@pytest.fixture
def policy(monkeypatch):
    monkeypatch.setattr(sim2_policy, "G1GrootWBCTask", FakeTask)
    module = G1PolicyModule()
    module._clock_id = "sim"
    module._joint_ids = tuple("g1/" + name for name in JOINTS)
    module._lower = np.full(len(JOINTS), -3.0)
    module._upper = np.full(len(JOINTS), 3.0)
    yield module
    module.dispose()


def readings(policy, stamp_ns, position=0.0):
    ts = stamp_ns / 1e9
    policy._joints = JointState(
        ts=ts,
        name=list(policy._joint_ids),
        position=[position] * len(JOINTS),
        velocity=[0.0] * len(JOINTS),
    )
    policy._imu = Imu(orientation=Quaternion(0, 0, 0, 1), ts=ts)


def positions(action):
    (row,) = (row for row in action.joint_commands if row.interface_name == "position")
    return row.values


def test_fresh_readings_step_the_policy_and_apply_now(policy):
    readings(policy, NOW - 10_000_000)
    action = policy.act(NOW)
    assert policy._task.computed == 1
    assert action.apply_at_ns == action.based_on_time_ns <= NOW
    assert action.valid_until_ns == NOW + policy.config.command_ttl_ns
    assert positions(action)[:15] == pytest.approx([0.1] * 15)


def test_stale_readings_hold_the_last_targets_without_stepping(policy):
    readings(policy, NOW - 10_000_000)
    first = policy.act(NOW)
    later = NOW + round(policy.config.reading_timeout_s * 1e9) + 20_000_000
    held = policy.act(later)
    assert policy._task.computed == 1
    assert policy.holds == 1
    assert positions(held) == positions(first)
    assert held.valid_until_ns == later + policy.config.command_ttl_ns
    assert held.header.sequence > first.header.sequence


def test_non_finite_readings_hold(policy):
    readings(policy, NOW - 10_000_000)
    policy.act(NOW)
    readings(policy, NOW, position=float("nan"))
    policy.act(NOW + 20_000_000)
    assert policy._task.computed == 1
    assert policy.holds == 1


def test_nothing_is_commanded_before_its_first_step(policy):
    assert policy.act(NOW) is None
    readings(policy, NOW - 1_000_000_000)
    assert policy.act(NOW) is None
    assert policy.holds == 2


def test_the_default_reading_timeout_is_the_real_g1_connections():
    timeout = sim2_policy.G1WholeBodyConnectionConfig.model_fields["feedback_timeout_s"].default
    assert sim2_policy.G1PolicyConfig().reading_timeout_s == timeout
