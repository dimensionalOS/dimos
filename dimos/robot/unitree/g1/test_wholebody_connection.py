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

from __future__ import annotations

from collections.abc import Iterator
import sys
import time
from types import SimpleNamespace

from pydantic import ValidationError
import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.convert import motor_command_to_values
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS, SONIC_KD, SONIC_KP
from dimos.control.task import ControlMode
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import DAMPING_KD, G1ControlError
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import (
    _NUM_MOTOR_SLOTS,
    _NUM_MOTORS,
    POS_STOP,
    G1WholeBodyConnection,
    G1WholeBodyConnectionConfig,
)
from dimos.utils.testing.waiting import wait_until


@pytest.fixture
def connection() -> Iterator[G1WholeBodyConnection]:
    connection = G1WholeBodyConnection()
    try:
        yield connection
    finally:
        connection._publisher = None  # keep stop() away from the fake DDS state
        connection._low_cmd = None
        connection.stop()


class _FakePublisher:
    def __init__(self):
        self.frames = []

    def Write(self, low_cmd):
        self.modes = [motor.mode for motor in low_cmd.motor_cmd]
        self.frames.append(
            [(m.q, m.dq, m.kp, m.kd, m.tau) for m in low_cmd.motor_cmd[:_NUM_MOTORS]]
        )

    def Close(self):
        pass


def _wire(connection, soft_start_seconds):
    """Give the connection just enough fake DDS state to accept commands."""
    connection.config.soft_start_seconds = soft_start_seconds
    connection._publisher = _FakePublisher()
    connection._low_cmd = SimpleNamespace(
        mode_machine=0,
        crc=0,
        motor_cmd=[
            SimpleNamespace(mode=1, q=0.0, dq=0.0, kp=0.0, kd=0.0, tau=0.0)
            for _ in range(_NUM_MOTOR_SLOTS)
        ],
    )
    connection._crc = SimpleNamespace(Crc=lambda _cmd: 0)
    connection._mode_machine = 5
    connection._low_state = SimpleNamespace()
    connection._state_received_at = time.monotonic()
    return connection._publisher


def _command():
    values = {f"{name}/position": 0.0 for name in G1_JOINT_NAMES}
    values[f"{G1_JOINT_NAMES[0]}/position"] = 1.0
    return values


@pytest.fixture
def motion_switcher(mocker, monkeypatch):
    mocker.patch("dimos.robot.unitree.g1.effectors.low_level.groot_wholebody.time.sleep")
    client = mocker.Mock()
    monkeypatch.setitem(
        sys.modules,
        "unitree_sdk2py.comm.motion_switcher.motion_switcher_client",
        SimpleNamespace(MotionSwitcherClient=mocker.Mock(return_value=client)),
    )
    client.ReleaseMode.return_value = (0, None)
    return client


def test_unreachable_motion_switcher_does_not_mean_controller_is_released(
    connection, motion_switcher
):
    motion_switcher.CheckMode.return_value = (3102, None)
    with pytest.raises(G1ControlError, match="Cannot verify"):
        connection._release_sport_mode()
    motion_switcher.ReleaseMode.assert_not_called()


def test_already_released_controller_is_not_toggled_again(connection, motion_switcher):
    motion_switcher.CheckMode.return_value = (0, None)
    connection._release_sport_mode()
    motion_switcher.ReleaseMode.assert_not_called()


@pytest.mark.parametrize("release_code,check_code", [(3102, 0), (0, 3102)])
def test_release_must_be_acknowledged_and_confirmed(
    connection, motion_switcher, release_code, check_code
):
    motion_switcher.CheckMode.side_effect = [(0, {"name": "ai"}), (check_code, None)]
    motion_switcher.ReleaseMode.return_value = (release_code, None)
    with pytest.raises(G1ControlError, match="release"):
        connection._release_sport_mode()


def test_controller_release_wait_is_bounded(connection, motion_switcher, mocker):
    motion_switcher.CheckMode.return_value = (0, {"name": "ai"})
    mocker.patch(
        "dimos.robot.unitree.g1.effectors.low_level.groot_wholebody.time.monotonic",
        side_effect=[0.0, 0.0, 16.0],
    )
    with pytest.raises(G1ControlError, match="within 15 seconds"):
        connection._release_sport_mode()
    motion_switcher.ReleaseMode.assert_called_once()


def test_soft_start_is_damping_first(connection: G1WholeBodyConnection):
    publisher = _wire(connection, soft_start_seconds=1000.0)

    connection.write(_command())

    q, dq, kp, kd, tau = publisher.frames[0][0]
    # First frame: target and damping pass through, stiffness does not —
    # this is what keeps taking control from slamming the robot.
    assert q == 1.0
    assert kd == 3.0
    assert kp < 1.0
    assert abs(tau) < 0.1


def test_stiffness_ramps_to_full(connection: G1WholeBodyConnection):
    publisher = _wire(connection, soft_start_seconds=0.05)

    connection.write(_command())
    # Rewind the clock instead of sleeping through the window.
    connection._soft_start_t0 -= 1.0
    connection.write(_command())

    _q, _dq, kp, kd, tau = publisher.frames[-1][0]
    assert kp == 40.0
    assert kd == 3.0
    assert tau == 0.0


def test_soft_start_disabled_passes_through(connection: G1WholeBodyConnection):
    publisher = _wire(connection, soft_start_seconds=0.0)

    connection.write(_command())

    _q, _dq, kp, _kd, tau = publisher.frames[0][0]
    assert kp == 40.0
    assert tau == 0.0


def test_incomplete_joint_positions_are_rejected(connection: G1WholeBodyConnection):
    publisher = _wire(connection, soft_start_seconds=0.0)

    with pytest.raises(ValueError, match="complete 29-joint"):
        connection.write({f"{G1_JOINT_NAMES[0]}/position": 0.0})

    assert publisher.frames == []


def test_canonical_source_routes_model_order_and_keeps_limits(connection):
    publisher = _wire(connection, soft_start_seconds=0.0)
    # A stall after an accepted command must not let the 0.1 s default deadman
    # halt before the frame checks; the deadman has its own test below.
    connection.config.deadman_timeout_s = 60.0
    connection._connected = True
    source = ConnectionSource(connection.config, ["position_command"], ["joint_state"], 0.2)
    # A real model-valid pose, including asymmetric knee/ankle limits.
    pose = {
        name: max(limit.lo or 0.0, min(0.0, limit.hi or 0.0))
        for name in G1_JOINT_NAMES
        for limit in [source.position_limit(name)]
    }
    source.on_message(
        "joint_state",
        JointState(
            name=list(reversed(G1_JOINT_NAMES)),
            position=[pose[name] for name in reversed(G1_JOINT_NAMES)],
        ),
    )
    assert source.ready_for_control()
    values = source.command({name: (q, ControlMode.POSITION) for name, q in pose.items()})
    # Mark the low-state fresh only now. Building the source loaded the G1
    # model, which can take longer than feedback_timeout_s on a busy runner.
    connection._low_state = SimpleNamespace()
    connection._state_received_at = time.monotonic()
    connection.command(values)
    assert [frame[0] for frame in publisher.frames[-1]] == [pose[n] for n in G1_JOINT_NAMES]
    assert all(frame[2:4] == (40.0, 3.0) for frame in publisher.frames[-1])
    assert all(
        interfaces == frozenset({Interface.POSITION})
        for interfaces in source.joint_command_interfaces.values()
    )
    before = len(publisher.frames)
    connection.command({f"{G1_JOINT_NAMES[0]}/position": POS_STOP})
    assert len(publisher.frames) == before
    assert connection.status().last_rejection
    connection.halt()
    assert all(
        q == POS_STOP and kp == 0.0 and kd == DAMPING_KD and tau == 0.0
        for q, _, kp, kd, tau in publisher.frames[-1]
    )
    assert all(m.mode == 1 for m in connection._low_cmd.motor_cmd[:29])
    connection._state_received_at -= 1.0
    with pytest.raises(G1ControlError, match="halted"):
        connection.write(values)


def test_canonical_port_deadman_damping_and_final_firmware_stop(connection, monkeypatch):
    publisher = _wire(connection, soft_start_seconds=0.0)
    connection.config.deadman_timeout_s = 0.03
    monkeypatch.setattr(connection, "connect", lambda: None)
    commands = LocalTransport()
    connection.set_transport("position_command", commands)
    connection.set_transport("motor_command", LocalTransport())
    connection.start()
    connection._low_state = SimpleNamespace()
    connection._state_received_at = time.monotonic()
    source = ConnectionSource(connection.config, ["position_command"], ["joint_state"], 0.2)
    pose = [max(source.position_limit(n).lo or 0.0, 0.0) for n in G1_JOINT_NAMES]
    command = JointState(name=G1_JOINT_NAMES, position=pose)
    commands.publish(command)
    assert len(publisher.frames) == 1
    wait_until(lambda: connection.status().deadman_fired, timeout=2.0)
    assert all(mode == 1 for mode in publisher.modes)
    assert all(q == POS_STOP and kp == 0.0 for q, _, kp, _, _ in publisher.frames[-1])
    connection.stop()
    assert all(mode == 1 for mode in publisher.modes)
    assert all(
        q == POS_STOP and kp == tau == 0.0 and kd == DAMPING_KD
        for q, _, kp, kd, tau in publisher.frames[-1]
    )
    count = len(publisher.frames)
    commands.publish(command)
    assert len(publisher.frames) == count


def test_lowstate_snapshot_motor_order_and_imu_quaternion(connection, mocker):
    sample = SimpleNamespace(
        mode_machine=7,
        tick=1,
        motor_state=[
            SimpleNamespace(q=float(i), dq=float(i + 1), tau_est=float(i + 2)) for i in range(29)
        ],
        imu_state=SimpleNamespace(
            quaternion=[1.0, 0.0, 0.0, 0.0],
            gyroscope=[1.0, 2.0, 3.0],
            accelerometer=[4.0, 5.0, 6.0],
        ),
    )
    connection._subscriber = SimpleNamespace(Read=lambda: sample)
    joint_state = mocker.patch.object(connection.joint_state, "publish")
    imu = mocker.patch.object(connection.imu, "publish")
    assert connection._drain_low_state()
    snapshot = connection._snapshot_motor_imu()
    connection._publish_motor_state_and_imu(10.0, "g1_pelvis", snapshot)
    assert joint_state.call_args.args[0].name == G1_JOINT_NAMES
    assert joint_state.call_args.args[0].position == list(range(29))
    assert imu.call_args.args[0].orientation.w == 1.0
    assert imu.call_args.args[0].orientation.x == 0.0
    assert list(imu.call_args.args[0].angular_velocity) == [1.0, 2.0, 3.0]
    assert connection._mode_machine == 7
    connection._subscriber = None


def test_lowstate_is_not_republished_as_fresh(connection, mocker):
    connection._subscriber = SimpleNamespace(Read=lambda: None)
    connection._low_state = SimpleNamespace()
    assert not connection._drain_low_state()
    assert connection._state_received_at == float("-inf")
    connection._subscriber = None


@pytest.mark.parametrize("value", [float("inf"), float("-inf"), float("nan")])
def test_non_finite_soft_start_is_rejected(value):
    # inf satisfies a bare ge=0.0, and every finite elapsed time over inf is
    # zero, so the scale would pin at 0 forever: full damping, no stiffness,
    # and no way back to the commanded gains.
    with pytest.raises(ValidationError):
        G1WholeBodyConnectionConfig(soft_start_seconds=value)


def test_writer_refreshes_target_without_new_policy_command(connection):
    publisher = _wire(connection, soft_start_seconds=0.0)
    connection.write(_command())
    connection._publish_latest_command(connection._command_received_at + 0.002)
    assert len(publisher.frames) == 2
    assert publisher.frames[1] == publisher.frames[0]


@pytest.mark.parametrize("stale", ["command", "feedback"])
def test_writer_latches_damping_on_stale_input_and_rejects_recovery(connection, stale):
    publisher = _wire(connection, soft_start_seconds=0.0)
    connection.write(_command())
    now = connection._command_received_at + 0.002
    if stale == "command":
        connection._command_received_at -= 1.0
    else:
        connection._state_received_at -= 1.0
    connection._publish_latest_command(now)
    assert all(
        kp == 0.0 and kd == DAMPING_KD and tau == 0.0 for _, _, kp, kd, tau in publisher.frames[-1]
    )
    connection._state_received_at = time.monotonic()
    with pytest.raises(G1ControlError, match="timeout"):
        connection.write(_command())
    connection._publish_latest_command(now + 0.002)
    assert all(kp == 0.0 for _, _, kp, _, _ in publisher.frames[-1])
    assert "timeout" in connection.status().last_error


def test_repeated_firmware_tick_does_not_refresh_feedback_age(connection):
    sample = SimpleNamespace(tick=12)
    connection._last_feedback_tick = 12
    connection._subscriber = SimpleNamespace(Read=lambda: sample)
    try:
        assert not connection._drain_low_state()
        assert connection._state_received_at == float("-inf")
    finally:
        connection._subscriber = None


def test_pd_position_velocity_gains_and_torque_are_sent_atomically(connection):
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    publisher = _wire(connection, soft_start_seconds=0.0)
    command = {
        f"{name}/{key}": value
        for name in G1_JOINT_NAMES
        for key, value in {
            "position": 0.1,
            "velocity": 0.2,
            "kp": 30.0,
            "kd": 1.5,
            "effort": 0.4,
        }.items()
    }
    connection.write(command)
    assert publisher.frames[-1] == [(0.1, 0.2, 30.0, 1.5, 0.4)] * 29
    del command[f"{G1_JOINT_NAMES[0]}/kp"]
    with pytest.raises(ValueError):
        connection.write(command)
    assert publisher.frames[-1] == [(0.1, 0.2, 30.0, 1.5, 0.4)] * 29


def test_sonic_explicit_gains_preserve_the_position_routes_dds_motor_values(connection):
    connection.config.kp, connection.config.kd = tuple(SONIC_KP), tuple(SONIC_KD)
    publisher = _wire(connection, soft_start_seconds=0.0)
    positions = DEFAULT_ANGLES_DDS.tolist()
    connection.write(
        {f"{name}/position": q for name, q in zip(G1_JOINT_NAMES, positions, strict=True)}
    )
    legacy_frame = publisher.frames[-1]
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    command = MotorCommandArray(q=positions, kp=list(SONIC_KP), kd=list(SONIC_KD))

    connection.write(motor_command_to_values(command, G1_JOINT_NAMES))

    assert publisher.frames[-1] == legacy_frame
    assert legacy_frame == list(
        zip(positions, [0.0] * 29, SONIC_KP, SONIC_KD, [0.0] * 29, strict=True)
    )
