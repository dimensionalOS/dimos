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

"""The controller twin's policy step on its latest readings, the time passed in (no clock, no sleeps)."""

from __future__ import annotations

import numpy as np
import pytest

from dimos.m20_sim2.modules import controller
from dimos.m20_sim2.modules.controller import M20ControllerSim, real_target_limits
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.simulation.m20_sim.policy import LEG_JOINTS, M20Policy

NOW = 1_700_000_000_000_000_000


class FakePolicy:
    """Every step a little further from the standing pose, the wheels told to spin."""

    def __init__(self) -> None:
        self.steps = 0

    def act(self, observed: object, command: np.ndarray) -> np.ndarray:
        self.steps += 1
        return np.r_[M20Policy.default_pose[:LEG_JOINTS] + 0.01 * self.steps, [1.0, 2.0, 3.0, 4.0]]


@pytest.fixture
def twin():
    module = M20ControllerSim()
    module._clock_id = "sim"
    module._policy = FakePolicy()
    module._world_names = tuple(f"robot_open/{name}" for name in M20Policy.joint_names)
    yield module
    module.dispose()


def readings(twin: M20ControllerSim, stamp_ns: int) -> None:
    ts = stamp_ns / 1e9
    twin._joints = JointState(
        ts=ts,
        name=list(M20Policy.joint_names),
        position=list(M20Policy.default_pose),
        velocity=[0.0] * len(M20Policy.joint_names),
    )
    twin._imu = Imu(orientation=Quaternion(0, 0, 0, 1), ts=ts)


def rows(action) -> dict[str, list[float]]:
    return {row.interface_name: list(row.values) for row in action.joint_commands}


def test_fresh_readings_step_the_policy_onto_the_world_joints(twin):
    readings(twin, NOW - 10_000_000)
    action = twin.act(NOW)
    assert twin._policy.steps == 1
    assert action.joint_commands[0].joint_names == list(twin._world_names)
    # applied from the readings' stamp, valid for its TTL past now
    assert abs(action.apply_at_ns - (NOW - 10_000_000)) < 1_000
    assert action.valid_until_ns == NOW + round(twin.config.command_ttl_s * 1e9)


def test_stale_readings_hold_the_legs_and_stop_the_wheels(twin):
    readings(twin, NOW - 10_000_000)
    stepped = rows(twin.act(NOW))
    late = NOW + round(2 * twin.config.reading_timeout_s * 1e9)
    held = rows(twin.act(late))
    assert twin._policy.steps == 1
    assert held["position"][:LEG_JOINTS] == stepped["position"][:LEG_JOINTS]
    assert held["velocity"] == [0.0] * len(M20Policy.joint_names)
    assert twin.holds == 1


def test_no_step_before_any_reading(twin):
    assert twin.act(NOW) is None


def test_a_zero_command_cancels_the_wheels_common_drift(twin):
    readings(twin, NOW)
    wheels = rows(twin.act(NOW))["velocity"][LEG_JOINTS:]
    assert abs(sum(wheels)) < 1e-9


def test_a_command_reaches_the_policy_clamped(twin, monkeypatch):
    seen = []
    monkeypatch.setattr(
        twin._policy,
        "act",
        lambda observed, command: seen.append(command) or np.r_[M20Policy.default_pose],
    )
    # the command is followed from the controller's wall clock, held here at NOW
    monkeypatch.setattr(controller.time, "time", lambda: NOW / 1e9)
    readings(twin, NOW)
    twin.move(Twist(linear=Vector3(9.0, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.5)))
    twin.act(NOW)
    assert seen[-1][0] == twin.config.cmd_vel_limits[0]
    assert seen[-1][2] == 0.5


def test_real_limits_cover_every_policy_joint():
    low, high = real_target_limits(M20Policy.joint_names)
    assert (low < high).all() and len(low) == len(M20Policy.joint_names)
