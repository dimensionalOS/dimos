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

import math
from types import SimpleNamespace
from typing import Any

import pytest
from pytest_mock import MockerFixture

from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.hardware.end_effectors.unitree.dex1.model import DEX1_USD
from dimos.hardware.end_effectors.unitree.dex1.modules import module as driver
from dimos.hardware.end_effectors.unitree.dex1.modules.module import Dex1
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems


def _gripper(side: str, **kwargs) -> Dex1:
    # HardwareModule validates the mount and TF edges against the USD at construction.
    pytest.importorskip("pxr")
    return Dex1(side=side, **kwargs)


@pytest.fixture
def channels(mocker):
    # Exercise the real IDL constructors when installed, without opening DDS.
    if driver.dds_ is None:
        mocker.patch.object(
            driver,
            "dds_",
            SimpleNamespace(
                MotorCmd_=SimpleNamespace, MotorCmds_=SimpleNamespace, MotorStates_=SimpleNamespace
            ),
        )
    return mocker.patch.object(driver, "channel")


def test_hardware_connect_reports_the_missing_extra(mocker):
    mocker.patch.object(driver, "channel", None)
    device = _gripper(side="right")
    try:
        with pytest.raises(RuntimeError, match="dds"):
            device.connect()
    finally:
        device.stop()


@pytest.fixture
def device(mocker, channels):
    clock = mocker.patch(
        "dimos.hardware.end_effectors.unitree.dex1.modules.base.time.monotonic", return_value=10.0
    )
    publisher = channels.ChannelPublisher.return_value
    publisher.Write.return_value = True
    subscriber = channels.ChannelSubscriber.return_value
    module = _gripper(side="left", instance_name="left/dex1")
    module.connect()
    try:
        yield module, publisher, subscriber, clock
    finally:
        module.stop()


def reading(module, q=1.0):
    motor = SimpleNamespace(q=q, dq=0.0, tau_est=0.0)
    module._receive(driver.dds_.MotorStates_(states=[motor]))


def target(module, q):
    return {"dex1/finger_1/position": module.config.calibration.finger_position(q)}


def test_commands_use_output_shaft_radians_and_bound_target_speed(device):
    module, publisher, _, clock = device
    reading(module, 1.0)
    module.write(target(module, 5.4))
    command = publisher.Write.call_args.args[0].cmds[0]
    assert (command.q, command.dq, command.tau, command.kp, command.kd) == pytest.approx(
        (1.06, 0, 0, 5, 0.05)
    )
    assert command.reserve == [0, 0, 0]
    clock.return_value = 10.02
    module.write(target(module, 5.4))
    assert publisher.Write.call_args.args[0].cmds[0].q == pytest.approx(1.12)


def test_missing_or_stale_feedback_never_generates_a_position_command(device):
    module, publisher, _, clock = device
    with pytest.raises(RuntimeError, match="absent or stale"):
        module.write(target(module, 2.0))
    reading(module)
    clock.return_value = 10.2
    with pytest.raises(RuntimeError, match="absent or stale"):
        module.write(target(module, 2.0))
    publisher.Write.assert_not_called()


def test_invalid_samples_do_not_refresh_feedback_or_hide_unknown_motor_faults(device):
    module, _, _, clock = device
    reading(module)
    clock.return_value = 10.2
    reading(module, math.nan)
    status = module.dex1_status()
    assert status["feedback_age_s"] == pytest.approx(0.2)
    assert status["feedback_fresh"] is False
    assert status["motor_fault"] is None
    assert status["serial_feedback_age_s"] is None
    assert status["motor_position_rad"] == 1.0


def test_halt_removes_effort_and_resumes_from_feedback(device):
    module, publisher, _, clock = device
    reading(module, 1.0)
    module.write(target(module, 5.4))
    module.halt()
    command = publisher.Write.call_args.args[0].cmds[0]
    assert (command.q, command.dq, command.tau, command.kp, command.kd) == (0, 0, 0, 0, 0)
    clock.return_value = 20.0
    reading(module, 3.0)
    module.write(target(module, 5.4))
    assert publisher.Write.call_args.args[0].cmds[0].q == pytest.approx(3.06)


def test_estop_removes_effort_and_rejects_fresh_commands_and_clear(device):
    module, publisher, _, _ = device
    reading(module)
    module.write(target(module, 2.0))
    assert module.set_estop(True)
    command = publisher.Write.call_args.args[0].cmds[0]
    assert (command.q, command.dq, command.tau, command.kp, command.kd) == (0, 0, 0, 0, 0)
    publisher.Write.reset_mock()
    reading(module, 2.0)
    with pytest.raises(RuntimeError, match="latched"):
        module.write(target(module, 3.0))
    with pytest.raises(RuntimeError, match="latched"):
        module.set_estop(False)
    publisher.Write.assert_not_called()
    assert module.dex1_status()["estopped"]


def test_estop_latches_even_when_the_stop_write_fails(device):
    module, publisher, _, _ = device
    publisher.Write.return_value = False
    with pytest.raises(RuntimeError, match="write failed"):
        module.set_estop(True)
    publisher.Write.return_value = True
    assert module.set_estop(True)
    reading(module)
    with pytest.raises(RuntimeError, match="latched"):
        module.write(target(module, 3.0))


def test_dds_write_failure_is_reported(device):
    module, publisher, _, _ = device
    reading(module)
    publisher.Write.return_value = False
    with pytest.raises(RuntimeError, match="write failed"):
        module.write(target(module, 2.0))


@pytest.mark.parametrize("opening", [math.nan, math.inf, -0.1, 1.1])
def test_invalid_opening_is_refused(opening):
    with pytest.raises(ValueError, match="opening"):
        Dex1Calibration().opening_position(opening)


def test_vendor_endpoint_mapping_preserves_units():
    calibration = Dex1Calibration()
    assert calibration.finger_position(0.0) == -0.02
    assert calibration.finger_position(math.radians(322)) == pytest.approx(0.0245)
    assert calibration.motor_position(-0.02) == 0.0
    assert calibration.opening_position(1.0) == 5.4


def test_usd_is_a_skeleton_with_opposed_finger_axes_and_hashed_assets():
    pytest.importorskip("pxr")
    assert usd_skeleton_problems(DEX1_USD) == []
    joints = DEX1_USD.joints
    assert [(j.name, j.axis) for j in joints] == [
        ("finger_1_joint", (0, -1, 0)),
        ("finger_2_joint", (0, 1, 0)),
    ]
    assert [j.upper for j in joints] == pytest.approx([0.0245, 0.0245])
    assert [j.lower for j in joints] == pytest.approx([-0.02, -0.02])


def test_failed_connect_closes_every_allocated_channel(channels):
    publisher = channels.ChannelPublisher.return_value
    subscriber = channels.ChannelSubscriber.return_value
    subscriber.Init.side_effect = RuntimeError("subscriber failed")
    module = _gripper(side="right")
    with pytest.raises(RuntimeError, match="subscriber failed"):
        module.connect()
    publisher.Close.assert_called_once()
    subscriber.Close.assert_called_once()
    with pytest.raises(RuntimeError, match="not connected"):
        module._send(1.0, 5.0, 0.05)
    module.stop()


def test_stop_closes_publisher_even_if_subscriber_close_fails(device):
    module, publisher, subscriber, _ = device
    subscriber.Close.side_effect = RuntimeError("close failed")
    with pytest.raises(RuntimeError, match="close failed"):
        module.stop()
    publisher.Close.assert_called_once()
    module.stop()


@pytest.mark.parametrize("side", ["left", "right"])
def test_feedback_only_has_no_publisher_even_on_stop(channels, side):
    module = _gripper(side=side, feedback_only=True)
    try:
        module.connect()
        channels.ChannelSubscriber.assert_called_once()
        reading(module, 1.0)
        with pytest.raises(RuntimeError, match="feedback only"):
            module.write(target(module, 2.0))
        module.set_estop(True)
        module.halt()
    finally:
        module.stop()
    channels.ChannelPublisher.assert_not_called()


def test_calibration_records_only_successful_slewed_shaft_writes(
    device: Any, mocker: MockerFixture
) -> None:
    module, publisher, _, clock = device
    module.config.record_motor_writes = True
    mocker.patch.object(module, "_on_loop", side_effect=lambda callback: callback())
    record = mocker.patch.object(module.motor_write, "publish")
    reading(module, 1.0)
    module.write(target(module, 5.4))
    sent = record.call_args.args[0]
    assert sent.q == pytest.approx([1.06])
    assert sent.kp == [5] and sent.kd == pytest.approx([0.05])
    assert sent.timestamp > 0
    publisher.Write.return_value = False
    clock.return_value += 0.01
    with pytest.raises(RuntimeError, match="write failed"):
        module.write(target(module, 5.4))
    record.assert_called_once()
    publisher.Write.return_value = True
    module.halt()
    stopped = record.call_args.args[0]
    assert stopped.kp == stopped.kd == [0.0]


def test_write_limits_stalled_grasp_torque_and_opens_immediately_on_release(device):
    module, publisher, _, clock = device
    # Simulate jaws hitting a bottle at 1.86 rad while commanding full close (0.5 rad).
    for i in range(50):
        clock.return_value = 10.0 + i * 0.02
        reading(module, 1.86)
        module.write(target(module, 0.5))
    stalled_q = publisher.Write.call_args.args[0].cmds[0].q
    expected_floor = 1.86 - module.config.max_grasp_torque_nm / module.config.kp
    assert stalled_q == pytest.approx(expected_floor)

    # Releasing trigger immediately steps open from measured 1.86 rad (no unwind lag).
    clock.return_value += 0.02
    reading(module, 1.86)
    module.write(target(module, 5.4))
    assert publisher.Write.call_args.args[0].cmds[0].q == pytest.approx(1.92)


def test_feedback_uses_one_acquisition_for_motor_and_both_fingers(device):
    module, _, _, clock = device
    assert module.feedback(0.0) is None
    module.receive_motor(1.0, 0.2, 0.3, stamp=123.25)
    at, motor, fingers = module.feedback(0.0)
    assert motor.ts == fingers.ts == 123.25
    assert motor.name == ["dex1/motor"]
    assert motor.position == [1.0] and motor.effort == [0.3]
    assert fingers.name == ["dex1/finger_1", "dex1/finger_2"]
    calibration = module.config.calibration
    assert fingers.position == pytest.approx([calibration.finger_position(1.0)] * 2)
    assert fingers.velocity == pytest.approx([0.2 * calibration.meters_per_radian] * 2)
    assert module.feedback(at) is None
    clock.return_value += 0.01
    reading(module, 2.0)
    _, next_motor, next_fingers = module.feedback(at)
    assert next_motor.ts == next_fingers.ts
    assert next_motor.position == [2.0]


async def test_publication_emits_each_sample_once_and_zeroes_effort_when_stale(device, mocker):
    module, publisher, _, clock = device
    reading(module)
    module.write(target(module, 2.0))

    async def ticks():
        yield
        clock.return_value += module.config.feedback_timeout_s + 0.01
        yield

    mocker.patch.object(module, "_feedback_ticks", ticks)
    motor = mocker.patch.object(module.motor_state, "publish")
    fingers = mocker.patch.object(module.joint_state, "publish")
    transforms = mocker.patch.object(module.tf, "publish")
    await module._publish_readings()
    motor.assert_called_once()
    fingers.assert_called_once()
    transforms.assert_called_once()
    assert motor.call_args.args[0].ts == fingers.call_args.args[0].ts
    stopped = publisher.Write.call_args.args[0].cmds[0]
    assert (stopped.kp, stopped.kd, stopped.tau) == (0.0, 0.0, 0.0)


async def test_trigger_and_joint_ports_route_the_same_calibrated_target(device, mocker):
    from dimos.msgs.sensor_msgs.JointState import JointState
    from dimos.msgs.std_msgs.Float32 import Float32

    module, _, _, _ = device
    command = mocker.patch.object(module, "command")
    await module.handle_gripper_command(Float32(data=1.0))
    expected = target(module, 5.4)
    command.assert_called_once_with(expected)
    command.reset_mock()
    await module.handle_position_command(
        JointState(name=["dex1/finger_1"], position=list(expected.values()))
    )
    command.assert_called_once_with(expected)
    with pytest.raises(ValueError, match="exactly one"):
        await module.handle_position_command(JointState(name=["other/finger_1"], position=[0.0]))
    module.config.feedback_only = True
    await module.handle_position_command(JointState())
    await module.handle_gripper_command(Float32(data=0.5))
    command.assert_called_once()


@pytest.mark.parametrize(
    "kwargs", [{"command_open_rad": 6.0}, {"finger_open_m": -0.02}, {"full_stroke_rad": math.nan}]
)
def test_invalid_shaft_and_finger_calibrations_are_rejected(kwargs):
    with pytest.raises(ValueError):
        Dex1Calibration(**kwargs)
