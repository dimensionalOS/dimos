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

"""Exercise the hardware control choices without connecting a physical motor writer."""

from unittest.mock import Mock

import numpy as np
import pytest

from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.tasks.g1_hiking_task.g1_hiking_task import G1HikingTask
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnection
from dimos.robot.unitree.g1.test_hiking_coordinator import _Rig, rig as rig
from dimos.robot.unitree.g1.test_wholebody_connection import (
    _wire,
    connection as connection,
    motion_switcher as motion_switcher,
)


def _preview(rig: _Rig) -> Mock:
    task = rig.control.get_task("hiking")
    assert isinstance(task, G1HikingTask) and task.preview is not None
    body = Mock()
    task.preview.body = body
    assert rig.control.task_invoke("hiking", "arm")
    return body


@pytest.mark.parametrize("rig", ["shadow", "operator"], indirect=True)
def test_preview_never_writes_or_activates_on_its_own(rig: _Rig) -> None:
    body = _preview(rig)
    predictions: list[MotorCommandArray] = []
    unsubscribe = rig.control.motor_preview.subscribe(predictions.append)
    try:
        for _ in range(55):
            rig.drive()
        assert rig.status()["preview"]["samples"] >= 50
        assert predictions and not rig.sent
        assert all(m.num_joints == 29 for m in predictions)
        assert not body.prepare_supported_stand.called
        with pytest.raises(G1ControlError):
            rig.control.task_invoke("hiking", "set_dry_run", {"enabled": False})
        if rig.status()["commissioning"] == "shadow":
            assert not rig.control.task_invoke("hiking", "activate")
            assert "shadow" in rig.status()["reason"]
            assert not body.prepare_supported_stand.called
        rig.drive(0.45)
        assert not rig.control.task_invoke("hiking", "activate")
        assert not rig.sent and not body.prepare_supported_stand.called
    finally:
        unsubscribe()


@pytest.mark.parametrize("rig", ["operator"], indirect=True)
def test_ownership_check_invalidated_by_disarm(rig: _Rig) -> None:
    body = _preview(rig)
    for _ in range(50):
        rig.drive()
    body.prepare_supported_stand.side_effect = lambda: rig.control.task_invoke("hiking", "disarm")
    assert not rig.control.task_invoke("hiking", "activate")
    body.prepare_supported_stand.assert_called_once()
    rig.drive(0.4)
    assert rig.status()["dry_run"] and not rig.sent


@pytest.mark.parametrize("rig", ["operator"], indirect=True)
def test_operator_requires_dwell_ownership_and_measured_ramp(rig: _Rig) -> None:
    body = _preview(rig)
    for _ in range(49):
        rig.drive()
    assert not rig.control.task_invoke("hiking", "activate")
    assert not body.prepare_supported_stand.called
    rig.drive()
    assert rig.control.task_invoke("hiking", "activate")
    body.prepare_supported_stand.assert_called_once()
    assert not rig.sent
    q = rig.policy.default_q.copy()
    q[0] += 0.1
    rig.feedback()
    rig.control.g1_joint_state.transport.publish(
        JointState(ts=rig.now, name=G1_JOINT_NAMES, position=q.tolist(), velocity=[0.0] * 29)
    )
    rig.tick()
    assert rig.sent[0].q == pytest.approx(q)
    assert not np.any(rig.sent[0].dq) and not np.any(rig.sent[0].tau)
    for _ in range(75):
        rig.drive(0.4)
    assert rig.status()["control_state"] == "initializing"
    assert rig.sent[-1].q[0] == pytest.approx(q[0] - 0.05)
    for _ in range(80):
        rig.drive()
    rig.drive(0.45)
    rig.check_output(0.45)
    count = len(rig.sent)
    rig.control.set_estop(True)
    rig.drive(0.4)
    assert len(rig.sent) == count
    assert not rig.control.task_invoke("hiking", "activate")


@pytest.mark.parametrize("rig", ["operator"], indirect=True)
def test_stale_depth_invalidates_pending_authorization(rig: _Rig) -> None:
    body = _preview(rig)
    for _ in range(50):
        rig.drive()
    for _ in range(6):
        rig.feedback(age=None)
        rig.tick()
    assert not rig.status()["depth_ready"]
    assert not rig.control.task_invoke("hiking", "activate")
    assert not body.prepare_supported_stand.called and not rig.sent


@pytest.mark.parametrize("rig", ["operator"], indirect=True)
def test_drive_pulse_during_ownership_check_invalidates_the_grant(rig: _Rig) -> None:
    body = _preview(rig)
    for _ in range(50):
        rig.drive()

    def move_and_release() -> None:
        rig.drive(0.45)
        rig.drive()

    body.prepare_supported_stand.side_effect = move_and_release
    assert not rig.control.task_invoke("hiking", "activate")
    assert rig.status()["dry_run"] and not rig.sent


def test_fast_ankle_braking_respects_both_effort_limits(rig: _Rig) -> None:
    task = rig.control.get_task("hiking")
    assert isinstance(task, G1HikingTask)
    q = rig.policy.default_q.copy()
    dq = np.zeros(29)
    q[10] = task.bounds[10, 1] - 0.01
    dq[10] = 9.0
    target = q.copy()
    target[10] += 1.8
    bounded, tau = task._motor_targets(q, dq, target)
    torque = task.policy.kp * (bounded - q) - task.policy.kd * dq + tau
    assert 0 < tau[10] <= task.effort[10] * 0.75
    assert np.all(np.abs(torque) <= task.effort * 0.75 + 1e-8)
    assert bounded[10] < task.bounds[10, 1]


@pytest.mark.parametrize("rig", ["operator"], indirect=True)
async def test_same_motor_array_reaches_unitree_writer_with_fake_dds(
    rig: _Rig, connection: G1WholeBodyConnection, motion_switcher: Mock
) -> None:
    """Retain the production ownership, admission, decoder and soft start."""
    connection.config.commissioning = "operator"
    connection.config.release_sport_mode = False
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    publisher = _wire(connection, 3.0)
    connection._mode_machine_verified = True
    motion_switcher.CheckMode.return_value = (0, {"name": ""})
    assert connection._low_state is not None
    for motor, position in zip(
        connection._low_state.motor_state, rig.policy.default_q, strict=True
    ):
        motor.q = float(position)
    task = rig.control.get_task("hiking")
    assert isinstance(task, G1HikingTask) and task.preview is not None
    task.preview.body = connection
    assert rig.control.task_invoke("hiking", "arm")
    for _ in range(50):
        rig.drive()
    assert not publisher.frames
    connection._state_received_at = rig.now
    assert rig.control.task_invoke("hiking", "activate")
    connection._connected = True
    try:
        for i in range(160):
            rig.drive(0.45 if i >= 155 else 0)
            connection._state_received_at = rig.now
            message = MotorCommandArray.lcm_decode(rig.sent[-1].lcm_encode())
            await connection.handle_motor_command(message)
            assert len(publisher.frames) == i + 1, connection.status()
    finally:
        connection._connected = False
    motion_switcher.ReleaseMode.assert_not_called()
    assert publisher.frames[0][0][2] == 0
    assert publisher.frames[-1][0][0] > rig.policy.default_q[0]
    assert publisher.frames[-1][0][2] == pytest.approx(rig.policy.kp[0])
