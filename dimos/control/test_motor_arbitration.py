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

import threading

import pytest

from dimos.control._control_test_helpers import RecordingTask
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.task import ControlMode, JointCommandOutput, ResourceClaim
from dimos.control.test_connection_source import ARM_MODEL, J1, J2, reading
from dimos.control.tick_loop import TickLoop


def test_winning_joint_keeps_its_own_pd_gains_and_rejects_missing_gains(mocker):
    source = ConnectionSource(
        ConnectionConfig(
            source="arm", model=ARM_MODEL, joint_commands={n: PD_INTERFACES for n in (J1, J2)}
        ),
        ["motor_command"],
        ["joint_state"],
        60,
    )
    source.on_message("joint_state", reading(0.0, 0.0))
    low = RecordingTask("low", frozenset((J1, J2)))
    high = RecordingTask("high", frozenset((J1,)))
    for task in (low, high):
        mocker.patch.object(task, "is_active", return_value=True)
    mocker.patch.object(
        low, "claim", return_value=ResourceClaim(joints=frozenset((J1, J2)), priority=10)
    )
    mocker.patch.object(
        high, "claim", return_value=ResourceClaim(joints=frozenset((J1,)), priority=20)
    )
    mocker.patch.object(
        low,
        "compute",
        return_value=JointCommandOutput(
            joint_names=[J1, J2],
            positions=[0.1, 0.2],
            stiffness=[10, 20],
            damping=[1, 2],
            mode=ControlMode.SERVO_POSITION,
        ),
    )
    high_compute = mocker.patch.object(
        high,
        "compute",
        return_value=JointCommandOutput(
            joint_names=[J1],
            positions=[0.3],
            stiffness=[30],
            damping=[3],
            mode=ControlMode.SERVO_POSITION,
        ),
    )
    sent = []

    def publish(name, values):
        sent.extend(source.command_messages(values, ts=1.0))

    tick = TickLoop(
        50,
        threading.Lock(),
        {"low": low, "high": high},
        threading.Lock(),
        {J1: "arm", J2: "arm"},
        connections={"arm": source},
        connection_command_callback=publish,
    )
    tick._tick()
    assert sent[-1].message.q == pytest.approx([0.3, 0.2])
    assert sent[-1].message.kp == [30, 20]
    high_compute.return_value = JointCommandOutput(joint_names=[J1], positions=[0.4])
    tick._tick()
    assert len(sent) == 1  # neither the losing task's gains nor last tick's gains are reused
