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
import hashlib
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any, Literal
from unittest.mock import Mock

from pydantic import ValidationError
import pytest
from pytest_mock import MockerFixture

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
    def __init__(self) -> None:
        self.frames: list[list[tuple[float, float, float, float, float]]] = []

    def Write(self, low_cmd: Any) -> None:
        self.modes = [motor.mode for motor in low_cmd.motor_cmd]
        self.frames.append(
            [(m.q, m.dq, m.kp, m.kd, m.tau) for m in low_cmd.motor_cmd[:_NUM_MOTORS]]
        )

    def Close(self) -> None:
        pass


def _wire(connection: G1WholeBodyConnection, soft_start_seconds: float) -> _FakePublisher:
    """Give the connection just enough fake DDS state to accept commands."""
    connection.config.soft_start_seconds = soft_start_seconds
    publisher = _FakePublisher()
    connection._publisher = publisher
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
    connection._low_state = SimpleNamespace(
        motor_state=[SimpleNamespace(q=0.1, dq=0.0) for _ in range(_NUM_MOTORS)]
    )
    connection._state_received_at = time.monotonic()
    return publisher


def _command() -> dict[str, float]:
    values = {f"{name}/position": 0.0 for name in G1_JOINT_NAMES}
    values[f"{G1_JOINT_NAMES[0]}/position"] = 1.0
    return values


@pytest.fixture
def motion_switcher(mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch) -> Mock:
    mocker.patch("dimos.robot.unitree.g1.effectors.low_level.groot_wholebody.time.sleep")
    client = Mock()
    monkeypatch.setitem(
        sys.modules,
        "unitree_sdk2py.comm.motion_switcher.motion_switcher_client",
        SimpleNamespace(MotionSwitcherClient=mocker.Mock(return_value=client)),
    )
    client.ReleaseMode.return_value = (0, None)
    return client


def test_unreachable_motion_switcher_does_not_mean_controller_is_released(
    connection: G1WholeBodyConnection, motion_switcher: Mock
) -> None:
    motion_switcher.CheckMode.return_value = (3102, None)
    with pytest.raises(G1ControlError, match="Cannot verify"):
        connection._release_sport_mode()
    motion_switcher.ReleaseMode.assert_not_called()


def test_already_released_controller_is_not_toggled_again(
    connection: G1WholeBodyConnection, motion_switcher: Mock
) -> None:
    motion_switcher.CheckMode.return_value = (0, None)
    connection._release_sport_mode()
    motion_switcher.ReleaseMode.assert_not_called()


@pytest.mark.parametrize("release_code,check_code", [(3102, 0), (0, 3102)])
def test_release_must_be_acknowledged_and_confirmed(
    connection: G1WholeBodyConnection, motion_switcher: Mock, release_code: int, check_code: int
) -> None:
    motion_switcher.CheckMode.side_effect = [(0, {"name": "ai"}), (check_code, None)]
    motion_switcher.ReleaseMode.return_value = (release_code, None)
    with pytest.raises(G1ControlError, match="release"):
        connection._release_sport_mode()


def test_controller_release_wait_is_bounded(
    connection: G1WholeBodyConnection, motion_switcher: Mock, mocker: MockerFixture
) -> None:
    motion_switcher.CheckMode.return_value = (0, {"name": "ai"})
    mocker.patch(
        "dimos.robot.unitree.g1.effectors.low_level.groot_wholebody.time.monotonic",
        side_effect=[0.0, 0.0, 16.0],
    )
    with pytest.raises(G1ControlError, match="within 15 seconds"):
        connection._release_sport_mode()
    motion_switcher.ReleaseMode.assert_called_once()


def test_soft_start_is_damping_first(connection: G1WholeBodyConnection) -> None:
    publisher = _wire(connection, soft_start_seconds=1000.0)

    connection.write(_command())

    q, dq, kp, kd, tau = publisher.frames[0][0]
    # First frame: target and damping pass through, stiffness does not —
    # this is what keeps taking control from slamming the robot.
    assert q == 1.0
    assert kd == 3.0
    assert kp < 1.0
    assert abs(tau) < 0.1


def test_stiffness_ramps_to_full(connection: G1WholeBodyConnection) -> None:
    publisher = _wire(connection, soft_start_seconds=0.05)

    connection.write(_command())
    # Rewind the clock instead of sleeping through the window.
    assert connection._soft_start_t0 is not None
    connection._soft_start_t0 -= 1.0
    connection.write(_command())

    _q, _dq, kp, kd, tau = publisher.frames[-1][0]
    assert kp == 40.0
    assert kd == 3.0
    assert tau == 0.0


def test_soft_start_disabled_passes_through(connection: G1WholeBodyConnection) -> None:
    publisher = _wire(connection, soft_start_seconds=0.0)

    connection.write(_command())

    _q, _dq, kp, _kd, tau = publisher.frames[0][0]
    assert kp == 40.0
    assert tau == 0.0


def test_incomplete_joint_positions_are_rejected(connection: G1WholeBodyConnection) -> None:
    publisher = _wire(connection, soft_start_seconds=0.0)

    with pytest.raises(ValueError, match="complete 29-joint"):
        connection.write({f"{G1_JOINT_NAMES[0]}/position": 0.0})

    assert publisher.frames == []


def test_canonical_source_routes_model_order_and_keeps_limits(
    connection: G1WholeBodyConnection,
) -> None:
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
    assert connection._low_cmd is not None
    assert all(m.mode == 1 for m in connection._low_cmd.motor_cmd[:29])
    connection._state_received_at -= 1.0
    with pytest.raises(G1ControlError, match="halted"):
        connection.write(values)


def test_canonical_port_deadman_damping_and_final_firmware_stop(
    connection: G1WholeBodyConnection, monkeypatch: pytest.MonkeyPatch
) -> None:
    publisher = _wire(connection, soft_start_seconds=0.0)
    connection.config.deadman_timeout_s = 0.03
    monkeypatch.setattr(connection, "connect", lambda: None)
    commands = LocalTransport()
    connection.set_transport("position_command", commands)
    connection.set_transport("motor_command", LocalTransport())
    connection.set_transport("motor_preview", LocalTransport())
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


def test_lowstate_snapshot_motor_order_and_imu_quaternion(
    connection: G1WholeBodyConnection, mocker: MockerFixture
) -> None:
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
    assert snapshot is not None
    connection._publish_motor_state_and_imu(10.0, "g1_pelvis", snapshot)
    assert joint_state.call_args.args[0].name == G1_JOINT_NAMES
    assert joint_state.call_args.args[0].position == list(range(29))
    assert imu.call_args.args[0].orientation.w == 1.0
    assert imu.call_args.args[0].orientation.x == 0.0
    assert list(imu.call_args.args[0].angular_velocity) == [1.0, 2.0, 3.0]
    assert connection._mode_machine == 7
    connection._subscriber = None


def test_lowstate_is_not_republished_as_fresh(
    connection: G1WholeBodyConnection, mocker: MockerFixture
) -> None:
    connection._subscriber = SimpleNamespace(Read=lambda: None)
    connection._low_state = SimpleNamespace()
    assert not connection._drain_low_state()
    assert connection._state_received_at == float("-inf")
    connection._subscriber = None


@pytest.mark.parametrize("value", [float("inf"), float("-inf"), float("nan")])
def test_non_finite_soft_start_is_rejected(value: float) -> None:
    # inf satisfies a bare ge=0.0, and every finite elapsed time over inf is
    # zero, so the scale would pin at 0 forever: full damping, no stiffness,
    # and no way back to the commanded gains.
    with pytest.raises(ValidationError):
        G1WholeBodyConnectionConfig(soft_start_seconds=value)


def test_writer_refreshes_target_without_new_policy_command(
    connection: G1WholeBodyConnection,
) -> None:
    publisher = _wire(connection, soft_start_seconds=0.0)
    connection.write(_command())
    connection._publish_latest_command(connection._command_received_at + 0.002)
    assert len(publisher.frames) == 2
    assert publisher.frames[1] == publisher.frames[0]


@pytest.mark.parametrize("stale", ["command", "feedback"])
def test_writer_latches_damping_on_stale_input_and_rejects_recovery(
    connection: G1WholeBodyConnection, stale: str
) -> None:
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
    assert "timeout" in (connection.status().last_error or "")


def test_repeated_firmware_tick_does_not_refresh_feedback_age(
    connection: G1WholeBodyConnection,
) -> None:
    sample = SimpleNamespace(tick=12)
    connection._last_feedback_tick = 12
    connection._subscriber = SimpleNamespace(Read=lambda: sample)
    try:
        assert not connection._drain_low_state()
        assert connection._state_received_at == float("-inf")
    finally:
        connection._subscriber = None


def test_pd_position_velocity_gains_and_torque_are_sent_atomically(
    connection: G1WholeBodyConnection,
) -> None:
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


def test_sonic_explicit_gains_preserve_the_position_routes_dds_motor_values(
    connection: G1WholeBodyConnection,
) -> None:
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


def _stand_command() -> dict[str, float]:
    return {
        f"{name}/{key}": value
        for name in G1_JOINT_NAMES
        for key, value in {"position": 0.1, "velocity": 0, "kp": 30, "kd": 2, "effort": 0}.items()
    }


@pytest.mark.self_hosted
def test_commissioning_checks_real_hg_packet_before_publishing_feedback(
    connection: G1WholeBodyConnection,
) -> None:
    """Run the actual SDK checksum and IDL layout without opening a DDS participant."""
    messages = pytest.importorskip("unitree_sdk2py.idl.default")
    crc = pytest.importorskip("unitree_sdk2py.utils.crc").CRC()
    frame = messages.unitree_hg_msg_dds__LowState_()
    frame.mode_machine = 5
    frame.imu_state.quaternion[0] = 1.0
    frame.tick = 100
    frame.crc = crc.Crc(frame)
    bad = messages.unitree_hg_msg_dds__LowState_()
    bad.mode_machine = 5
    bad.imu_state.quaternion[0] = 1.0
    bad.tick = 101
    bad.crc = crc.Crc(bad)
    bad.motor_state[23].q = 0.04
    packets = iter([frame, bad])
    connection.config.commissioning = "shadow"
    connection._crc = crc
    connection._mode_machine = 5
    connection._subscriber = SimpleNamespace(Read=lambda: next(packets))
    try:
        assert connection._drain_low_state()
        assert connection.command_stream_status()["reported_mode_machine"] == 5
        assert connection.command_stream_status()["mode_machine_verified"]
        assert not connection._drain_low_state()
        assert connection._low_state is frame
        assert connection.command_stream_status()["last_feedback_tick"] == 100
        assert "CRC" in connection.command_stream_status()["fault_reason"]
    finally:
        connection._subscriber = None


def test_shadow_opens_only_feedback(
    connection: G1WholeBodyConnection,
    mocker: MockerFixture,
    monkeypatch: pytest.MonkeyPatch,
    motion_switcher: Mock,
) -> None:
    channel = mocker.Mock()
    for name in (
        "unitree_sdk2py.core.channel",
        "unitree_sdk2py.idl.default",
        "unitree_sdk2py.idl.unitree_hg.msg.dds_",
        "unitree_sdk2py.utils.crc",
    ):
        monkeypatch.setitem(sys.modules, name, channel)
    start_feedback = mocker.patch.object(connection, "_start_feedback")
    connection.config.commissioning = "shadow"
    connection.config.release_sport_mode = False
    connection.connect()
    start_feedback.assert_called_once_with()
    assert connection._command_thread is None
    with pytest.raises(G1ControlError, match="Shadow"):
        connection.write(_stand_command())
    with pytest.raises(G1ControlError, match="stand commissioning"):
        connection.prepare_supported_stand()
    connection.halt()
    connection.stop()
    motion_switcher.CheckMode.assert_not_called()
    motion_switcher.ReleaseMode.assert_not_called()
    channel.ChannelSubscriber.assert_called_once()
    channel.ChannelPublisher.assert_not_called()


@pytest.mark.parametrize(
    "owner", [(0, {"name": "sport"}), (11, None), (0, None), (0, {}), (0, "unknown")]
)
def test_supported_stand_never_takes_control_from_another_owner(
    connection: G1WholeBodyConnection, motion_switcher: Mock, owner: tuple[int, Any]
) -> None:
    connection.config.commissioning = "supported_stand"
    connection.config.release_sport_mode = False
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    publisher = _wire(connection, 3.0)
    connection._mode_machine_verified = True
    motion_switcher.CheckMode.return_value = owner
    with pytest.raises(G1ControlError):
        connection.prepare_supported_stand()
    with pytest.raises(G1ControlError, match="expired stand activation"):
        connection.write(_stand_command())
    connection.halt()
    assert not publisher.frames
    motion_switcher.ReleaseMode.assert_not_called()


def test_supported_stand_requires_fresh_grant_and_feedback_before_first_target(
    connection: G1WholeBodyConnection, motion_switcher: Mock, mocker: MockerFixture
) -> None:
    now = mocker.patch("time.monotonic", return_value=10.0)
    connection.config.commissioning = "supported_stand"
    connection.config.release_sport_mode = False
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    publisher = _wire(connection, 3.0)
    motion_switcher.CheckMode.return_value = (0, {"name": ""})
    with pytest.raises(G1ControlError, match="verified idle"):
        connection.prepare_supported_stand()
    connection._mode_machine_verified = True
    connection.prepare_supported_stand()
    assert not publisher.frames
    now.return_value += 0.11
    with pytest.raises(G1ControlError, match="expired stand activation"):
        connection.write(_stand_command())
    with pytest.raises(G1ControlError, match="verified idle"):
        connection.prepare_supported_stand()
    connection._state_received_at = now.return_value
    connection.prepare_supported_stand()
    connection.write(_stand_command())
    assert len(publisher.frames) == 1
    assert publisher.frames[0][0][2:] == (0, 2, 0)
    connection.halt()
    assert publisher.frames[-1][0] == (POS_STOP, 0, 0, DAMPING_KD, 0)
    with pytest.raises(G1ControlError):
        connection.write(_stand_command())
    motion_switcher.ReleaseMode.assert_not_called()


def test_rejected_dds_frame_is_never_retried_as_a_position_target(
    connection: G1WholeBodyConnection, mocker: MockerFixture
) -> None:
    publisher = _wire(connection, 0)
    mocker.patch.object(publisher, "Write", return_value=False)
    with pytest.raises(G1ControlError, match="DDS writer rejected"):
        connection.write(_command())
    assert connection._command_frames_sent == 0
    assert connection._targets is None
    with pytest.raises(G1ControlError, match="publication failed"):
        connection.write(_command())


@pytest.mark.parametrize("stage", ["shadow", "supported_stand", "operator"])
@pytest.mark.parametrize(
    ("value", "problem"),
    [
        ("imu", "IMU"),
        ("torque", "non-finite"),
        ("clock", "backwards"),
        ("mode", "mode_machine 6"),
        ("checksum", "CRC"),
        ("encoding", "pitch/roll"),
        ("joint", "motor 28 reports 0x80"),
    ],
)
def test_commissioning_rejects_bad_lowstate_without_refreshing_feedback(
    connection: G1WholeBodyConnection,
    stage: Literal["shadow", "supported_stand", "operator"],
    value: str,
    problem: str,
) -> None:
    connection.config.commissioning = stage
    connection._crc = SimpleNamespace(Crc=lambda state: 42)
    connection._mode_machine = 5
    connection._mode_machine_verified = True
    connection._last_feedback_tick = 77
    sample = SimpleNamespace(
        crc=77 if value == "checksum" else 42,
        mode_pr=int(value == "encoding"),
        mode_machine=6 if value == "mode" else 5,
        tick=76 if value == "clock" else 78,
        motor_state=[
            SimpleNamespace(
                q=0.1,
                dq=0,
                tau_est=float("nan") if value == "torque" else 0,
                motorstate=128 if value == "joint" and i == 28 else 0,
            )
            for i in range(29)
        ],
        imu_state=SimpleNamespace(
            quaternion=[0 if value == "imu" else 1, 0, 0, 0],
            gyroscope=[0.0] * 3,
            accelerometer=[0, 0, 9.81],
        ),
    )
    connection._subscriber = SimpleNamespace(Read=lambda: sample)
    try:
        assert not connection._drain_low_state()
        assert problem in connection.command_stream_status()["fault_reason"]
        assert connection._last_feedback_tick == 77
        assert connection._low_state is None
        assert connection._state_received_at == -float("inf")
    finally:
        connection._subscriber = None


@pytest.mark.parametrize(
    ("key", "value"),
    [("position", 0.17), ("effort", 0.01), ("velocity", -0.1), ("kd", 0), ("kp", float("inf"))],
)
def test_first_stand_target_must_be_the_supported_posture(
    connection: G1WholeBodyConnection, motion_switcher: Mock, key: str, value: float
) -> None:
    publisher = _wire(connection, 3.0)
    connection.config.commissioning = "supported_stand"
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    connection._mode_machine_verified = True
    motion_switcher.CheckMode.return_value = (0, {"name": ""})
    connection.prepare_supported_stand()
    command = _stand_command()
    command[f"{G1_JOINT_NAMES[-1]}/{key}"] = value
    with pytest.raises(G1ControlError, match="Unsafe supported"):
        connection.write(command)
    connection._publish_latest_command(time.monotonic())
    assert not publisher.frames


@pytest.mark.parametrize("delta", [-0.01, 0, 0.07, float("nan")])
def test_stand_grant_cannot_be_consumed_by_a_queued_packet(
    connection: G1WholeBodyConnection, motion_switcher: Mock, mocker: MockerFixture, delta: float
) -> None:
    publisher = _wire(connection, 3.0)
    connection.config.commissioning = "supported_stand"
    connection._mode_machine_verified = True
    motion_switcher.CheckMode.return_value = (0, {"name": ""})
    now = mocker.patch("time.time", return_value=20.0)
    connection.prepare_supported_stand()
    now.return_value += 0.02
    connection._on_motor_command(
        MotorCommandArray(q=[0.1] * 29, kp=[30] * 29, kd=[2] * 29, timestamp=20 + delta)
    )
    assert "stale" in (connection._fault_reason or "")
    connection._publish_latest_command(time.monotonic())
    assert not publisher.frames


def test_shadow_receipt_detects_original_gap_without_feeding_deadman(
    connection: G1WholeBodyConnection, mocker: MockerFixture
) -> None:
    connection.config.commissioning = "shadow"
    now = mocker.patch("time.monotonic", return_value=10.0)
    clock = mocker.patch("time.time", return_value=20.0)
    validate = mocker.patch.object(
        connection, "_validate_own_command", return_value=_stand_command()
    )
    for gap in [0.0, 0.020, 0.10281]:
        now.return_value += gap
        clock.return_value += gap
        connection._on_motor_preview(
            MotorCommandArray(
                q=[0.1] * 29, kp=[30] * 29, kd=[2] * 29, timestamp=clock.return_value - 0.002
            )
        )
    assert validate.call_count == 3
    status = connection.command_stream_status()
    assert status["deliveries"] == 3 and status["delivery_timeouts"] == 1
    assert status["max_delivery_gap_ms"] == pytest.approx(102.81)
    assert status["max_source_gap_ms"] == pytest.approx(102.81)
    assert status["delivery_gaps_over_40ms"] == 1
    assert status["max_transport_age_ms"] == pytest.approx(2)
    assert status["frames_sent"] == 0 and status["latest_command_age_ms"] is None
    assert connection._targets is None and connection._publisher is None


def test_inflight_dds_write_does_not_delay_operator_target(
    connection: G1WholeBodyConnection,
    mocker: MockerFixture,
) -> None:
    """A second fresh target can be admitted while DDS still has the first."""
    connection.config.commissioning = "operator"
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    publisher = _wire(connection, 3)
    connection._connected = True
    connection._mode_machine_verified = True
    connection._command_thread = threading.Thread()
    wall = mocker.patch("time.time", return_value=20.0)
    entered, release = threading.Event(), threading.Event()
    write = publisher.Write

    def delayed(cmd: Any) -> None:
        entered.set()
        if not release.wait(1):
            raise TimeoutError("writer held target admission lock")
        write(cmd)

    mocker.patch.object(publisher, "Write", side_effect=delayed)

    def target(q: float) -> MotorCommandArray:
        return MotorCommandArray(
            q=[q, *([0.1] * 28)], kp=[30] * 29, kd=[2] * 29, timestamp=wall.return_value
        )

    wall.return_value += 0.02
    connection._on_motor_command(target(0.1))
    assert not publisher.frames
    writer = threading.Thread(target=connection._publish_latest_command, args=(time.monotonic(),))
    writer.start()
    try:
        assert entered.wait(1)
        wall.return_value += 0.02
        next_target = target(0.6)
        # A wall-clock step affects delivery telemetry, not the monotonic watchdog.
        wall.return_value += 0.05
        connection._on_motor_command(next_target)
        assert connection._targets == tuple(next_target.q) and writer.is_alive()
    finally:
        release.set()
        writer.join(1)
        connection._command_thread = None
    connection._publish_latest_command(time.monotonic())
    assert [f[0][0] for f in publisher.frames] == [0.1, 0.6]
    assert not connection._fault_reason


@pytest.mark.parametrize("calibration", [False, True])
def test_transport_has_no_async_hop_and_records_first_dds_write(
    connection: G1WholeBodyConnection, mocker: MockerFixture, calibration: bool
) -> None:
    connection.config.record_motor_writes = calibration
    connection.config.commissioning = None if calibration else "operator"
    if calibration:
        connection.set_transport("position_command", LocalTransport())
    connection.config.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    publisher = _wire(connection, 0)
    mocker.patch.object(connection, "connect")
    commands = LocalTransport()
    connection.set_transport("motor_command", commands)
    connection.start()
    # Park event-loop callbacks, as when the body is posing the USD.
    deferred = mocker.patch.object(connection, "_on_loop")
    record = mocker.patch.object(connection.motor_write, "publish")
    crc = mocker.spy(connection._crc, "Crc")
    connection._command_thread = threading.Thread()
    wall = mocker.patch("time.time", return_value=100.002)
    connection._state_received_at = time.monotonic()
    try:
        cmd = MotorCommandArray(q=[0.1] * 29, kp=[30] * 29, kd=[2] * 29, timestamp=100.0)
        commands.publish(cmd)
        assert connection._targets == tuple(cmd.q) and not publisher.frames
        wall.return_value = 100.004
        connection._publish_latest_command(time.monotonic())
        report = deferred.call_args.args[0]
        for _ in range(4):
            connection._publish_latest_command(time.monotonic())
        assert len(publisher.frames) == 5 and crc.call_count == 1
        assert not record.called
        # Change only stiffness while the previous timing report is queued.
        commands.publish(
            MotorCommandArray(q=[0.1] * 29, kp=[33] * 29, kd=[2] * 29, timestamp=100.004)
        )
        connection._publish_latest_command(time.monotonic())
        assert publisher.frames[-1][0][2] == 33 and crc.call_count == 2
        report()
        event = record.call_args.args[0]
        assert event.ts == 100 and event.received_ts == 100.002
        assert event.boundary == "dds" and event.kp_tau_scale == 1.0
        assert event.write_start_ts == event.write_end_ts == 100.004
        assert event.command_sha256 == hashlib.sha256(cmd.lcm_encode()).hexdigest()
        status = connection.command_stream_status()
        assert status["pd_commands_written"] == 2
        assert status["max_command_to_dds_ms"] == pytest.approx(4)
        # Cached packets still expire on the original watchdog.
        connection._publish_latest_command(connection._command_received_at + 1.0)
        assert all(f[0] == POS_STOP and f[2] == 0.0 for f in publisher.frames[-1])
        assert connection._fault_reason == "motor command timeout"
    finally:
        connection._command_thread = None


def test_packet_reencoded_during_ramp_and_when_firmware_mode_changes(
    connection: G1WholeBodyConnection, mocker: MockerFixture
) -> None:
    publisher = _wire(connection, 0.02)
    crc = mocker.spy(connection._crc, "Crc")
    connection.write(_command())
    start = connection._command_received_at
    for dt in (0.01, 0.021, 0.03):
        connection._publish_latest_command(start + dt)
    assert [frame[0][2] for frame in publisher.frames] == pytest.approx([0, 20, 40, 40])
    assert crc.call_count == 3
    connection._verify_mode_machine_once(SimpleNamespace(mode_machine=7))
    connection._publish_latest_command(start + 0.04)
    assert connection._low_cmd is not None and connection._low_cmd.mode_machine == 7
    assert crc.call_count == 4
