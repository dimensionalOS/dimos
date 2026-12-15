# Copyright 2025-2026 Dimensional Inc.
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

import pytest

from dimos.control._control_test_helpers import fake_arm_model
from dimos.control.contract.convert import (
    IMU_INTERFACES,
    dynamic_joint_state_from_values,
    dynamic_joint_state_to_values,
    imu_from_values,
    imu_to_values,
    joint_state_from_values,
    joint_state_to_values,
    motor_joints,
)
from dimos.control.contract.keys import Interface
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.control_msgs.DynamicJointState import DynamicJointState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState


def test_a_joint_state_gives_only_the_fields_asked_for() -> None:
    msg = JointState(name=["arm/j1", "arm/j2"], position=[0.1, 0.2], velocity=[1.0, 2.0])
    assert joint_state_to_values(msg, (Interface.POSITION,)) == {
        "arm/j1/position": 0.1,
        "arm/j2/position": 0.2,
    }
    assert joint_state_to_values(msg, (Interface.VELOCITY, Interface.EFFORT)) == {
        "arm/j1/velocity": 1.0,
        "arm/j2/velocity": 2.0,
    }


def test_a_malformed_joint_state_raises() -> None:
    with pytest.raises(ValueError, match="2 names but 1 position"):
        joint_state_to_values(
            JointState(name=["a/j1", "a/j2"], position=[0.1]), (Interface.POSITION,)
        )
    with pytest.raises(ValueError, match="no 'stiffness' field"):
        joint_state_to_values(JointState(name=["a/j1"]), ("stiffness",))


def test_a_joint_state_from_values_fills_the_fields_every_joint_has() -> None:
    values = {"arm/j1/position": 0.1, "arm/j2/position": 0.2, "arm/j1/effort": 3.0}
    msg = joint_state_from_values(values, ["arm/j1"], ts=5.0)
    assert (msg.ts, msg.name, msg.position, msg.velocity, msg.effort) == (
        5.0,
        ["arm/j1"],
        [0.1],
        [],
        [3.0],
    )
    assert joint_state_to_values(
        msg, (Interface.POSITION, Interface.VELOCITY, Interface.EFFORT)
    ) == {
        "arm/j1/position": 0.1,
        "arm/j1/effort": 3.0,
    }
    with pytest.raises(ValueError, match=r"effort is missing for \['arm/j2'\]"):
        joint_state_from_values(values, ["arm/j1", "arm/j2"])
    with pytest.raises(ValueError, match="no position"):
        joint_state_from_values(values, ["arm/j3"])


def test_a_dynamic_joint_state_round_trips_whichever_numbers_each_joint_has() -> None:
    values = {
        "arm/j1/position": 0.1,
        "arm/j1/velocity": 0.2,
        "arm/j1/effort": 1.5,
        "arm/j1/stiffness": 30.0,
        "arm/j1/damping": 2.0,
        "arm/j2/position": -0.3,
        "arm/j2/stiffness": 10.0,
    }
    msg = dynamic_joint_state_from_values(values, ["arm/j1", "arm/j2"], ts=5.25)

    decoded = DynamicJointState.lcm_decode(msg.lcm_encode())

    assert (decoded.header.stamp.sec, decoded.header.stamp.nsec) == (5, 250_000_000)
    assert decoded.joint_names == ["arm/j1", "arm/j2"]
    assert dynamic_joint_state_to_values(decoded) == values


def test_a_malformed_dynamic_joint_state_raises() -> None:
    msg = dynamic_joint_state_from_values(
        {"arm/j1/position": 0.1, "arm/j1/stiffness": 30.0}, ["arm/j1"]
    )
    msg.interface_values[0].values = [0.1]
    with pytest.raises(ValueError, match="arm/j1 has 2 names but 1 numbers"):
        dynamic_joint_state_to_values(msg)
    msg.interface_values = []
    with pytest.raises(ValueError, match="1 names but 0 sets of numbers"):
        dynamic_joint_state_to_values(msg)


def test_motor_joints_are_the_models_moving_joints_named_in_full() -> None:
    model = fake_arm_model(("left_knee", "right_knee"))
    assert motor_joints(model, "g1") == ["g1/left_knee", "g1/right_knee"]
    named = model.with_renamed_joints({"left_knee": "g1/left_knee", "right_knee": "g1/right_knee"})
    assert motor_joints(named, "g1") == ["g1/left_knee", "g1/right_knee"]


def test_an_imu_round_trips_all_ten_readings() -> None:
    imu = Imu(
        orientation=Quaternion(0.1, 0.2, 0.3, 0.9),
        angular_velocity=Vector3(1.0, 2.0, 3.0),
        linear_acceleration=Vector3(4.0, 5.0, 9.8),
    )
    values = imu_to_values(imu, "g1/imu")
    assert list(values) == [f"g1/imu/{i}" for i in IMU_INTERFACES]
    assert values["g1/imu/qw"] == 0.9
    assert values["g1/imu/gy"] == 2.0
    assert values["g1/imu/az"] == 9.8
    assert imu_to_values(imu_from_values(values, "g1/imu", ts=1.0), "g1/imu") == values


def test_from_values_names_what_is_missing() -> None:
    with pytest.raises(ValueError, match="g1/imu/qx"):
        imu_from_values({}, "g1/imu")
