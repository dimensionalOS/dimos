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

"""Exercise FR5 joint streams against an in-process fake of the vendor SDK."""

from collections.abc import Iterator
from dataclasses import dataclass
from hashlib import sha256
from itertools import count
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock, call
import xmlrpc.client

import pytest
from pytest_mock import MockerFixture
import requests
from requests_mock import Mocker

from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.protocol.rpc.spec import RPCSpec
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.robot.manipulators.fr5 import connection
from dimos.robot.manipulators.fr5.config import FR5_MAX_JOINT_VELOCITY_RAD_S
from dimos.robot.manipulators.fr5.connection import FR5Connection
from dimos.utils.testing.waiting import wait_until

_IP = "192.0.2.1"
_JOINTS = [f"arm/j{i}" for i in range(1, 7)]
_MEASURED_DEG = [10.0, -15.0, 20.0, -25.0, 30.0, -35.0]
_TARGET_OFFSET_DEG = 0.001
_SPEED_DEG_S = [1.0, -2.0, 3.0, -4.0, 5.0, -6.0]
_TORQUE_NM = [0.5, -1.5, 2.5, -3.5, 4.5, -5.5]


class LocalRPC(Mock, RPCSpec):
    """Keep module lifecycle calls in process."""


@dataclass
class Rig:
    arm: FR5Connection
    sdk: Mock
    targets: Out[JointState]
    openings: Out[Float32]

    def move(self) -> None:
        # Reversed stream order must still reach the SDK in controller joint order.
        angles = [math.radians(angle + _TARGET_OFFSET_DEG) for angle in reversed(_MEASURED_DEG)]
        self.targets.publish(JointState(name=_JOINTS[::-1], position=angles))

    def ack(self, frame: int, command: int, content: str = "1") -> None:
        callback = self.sdk.SetUDPCmdRpyCallback.call_args.args[0]
        callback(0, frame, command, len(content), content)

    def begin_motion(self) -> None:
        self.arm.start()
        self.move()
        self.ack(0, 689)
        self.move()


@pytest.fixture
def rig(monkeypatch: pytest.MonkeyPatch) -> Iterator[Rig]:
    model = RobotModel.from_root_link("base").with_added_joints(
        *(
            JointDescription(
                name, "revolute", "base", f"link{i}", lower=-math.pi, upper=math.pi, velocity=2.0
            )
            for i, name in enumerate(_JOINTS)
        )
    )
    sdk = Mock(is_connect=True, feedback_age=0.0)
    sdk.StopMotion.return_value = sdk.ResetAllError.return_value = sdk.RobotEnable.return_value = 0
    sdk.feedback = SimpleNamespace(
        jt_cur_pos=_MEASURED_DEG,
        actual_qd=_SPEED_DEG_S,
        jt_cur_tor=_TORQUE_NM,
        robot_mode=0,
        rbtEnableState=1,
        main_code=0,
        sub_code=0,
        EmergencyStop=0,
        collisionState=0,
        safety_stop0_state=0,
        safety_stop1_state=0,
        gripper_active=1,
        gripper_fault=0,
        gripper_motiondone=1,
        gripper_position=100,
    )
    frame = SimpleNamespace(_dimos_sample=None)
    ticks = count(59_984, 8)

    def next_frame() -> tuple[int, SimpleNamespace]:
        second, millisecond = divmod(next(ticks) % 60_000, 1000)
        sample = SimpleNamespace(second=second, millisecond=millisecond, **vars(sdk.feedback))
        frame._dimos_sample = (sample, connection.time.monotonic() - sdk.feedback_age)
        return 0, frame

    sdk.GetRobotRealTimeState.side_effect = next_frame
    sdk.GetRobotRealTimeState.return_value = (0, frame)
    sdk._udp_count = 0

    def send_udp(*_: object, **__: object) -> int:
        # Every UDP command takes the SDK's next frame number, as the vendor's does.
        sdk._udp_count += 1
        return 0

    def send_servo_end(*_: object, **__: object) -> int:
        sent_frame = sdk._udp_count
        sdk._udp_count += 1
        if sdk.SetUDPCmdRpyCallback.call_args is not None:
            callback = sdk.SetUDPCmdRpyCallback.call_args.args[0]
            callback(0, sent_frame, connection._SERVO_END, 1, "1")
        return 0

    sdk.ServoMoveStart.side_effect = sdk.ServoJ.side_effect = send_udp
    sdk.ServoMoveEnd.side_effect = send_servo_end
    monkeypatch.setattr(connection, "_open_sdk", Mock(return_value=sdk))
    monkeypatch.setattr(connection, "_STEADY_S", 0.1)
    monkeypatch.setattr(connection, "_SETTLE_S", 0.4)
    monkeypatch.setattr(connection, "_GRIPPER_RESET_DELAY_S", 0.0)
    targets = Out(JointState, "targets")
    arm = FR5Connection(ip=_IP, model=model, deadman_timeout_s=2.0, rpc_transport=LocalRPC)
    arm.set_transport(
        "position_command", Mock(subscribe=lambda callback, _: targets.subscribe(callback))
    )
    openings = Out(Float32, "openings")
    arm.set_transport(
        "tool_opening", Mock(subscribe=lambda callback, _: openings.subscribe(callback))
    )
    yield Rig(arm, sdk, targets, openings)
    arm.stop()


@pytest.mark.parametrize(
    ("model", "webapp"),
    [("FR5-WML", "v3.9.5"), ("FR5-V1-002(V6.0)", "v3.9.8")],
)
def test_rejects_an_unsupported_robot_before_opening_the_sdk(
    mocker: MockerFixture, requests_mock: Mocker, model: str, webapp: str
) -> None:
    load_sdk = mocker.patch.object(connection, "_load_sdk")
    xml = xmlrpc.client.dumps(([0, model, webapp, "V3.9.25-QX"],), methodresponse=True)
    requests_mock.post(f"http://{_IP}:{connection._SDK_RPC_PORT}/RPC2", text=xml)

    with pytest.raises(ValueError, match="expected FR5 v6 with WebAPP 3.9.5"):
        connection._open_sdk(_IP)

    load_sdk.assert_not_called()


def test_an_arm_that_does_not_answer_is_reported_with_what_to_check(
    mocker: MockerFixture, requests_mock: Mocker
) -> None:
    load_sdk = mocker.patch.object(connection, "_load_sdk")
    requests_mock.post(f"http://{_IP}:{connection._SDK_RPC_PORT}/RPC2", exc=requests.ConnectTimeout)

    with pytest.raises(ConnectionError, match=f"no FR5 answers at {_IP}: check the cable"):
        connection._open_sdk(_IP)

    load_sdk.assert_not_called()


def test_sdk_download_is_verified_and_reused_from_cache(
    mocker: MockerFixture, requests_mock: Mocker, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    source = tmp_path / "fairino" / connection._SDK_TAG / "Robot.py"
    content = (
        b"from dataclasses import dataclass\n@dataclass\nclass Version:\n    tag: str\n"
        b"print('vendor', 'status')\n"
    )
    mocker.patch.object(connection, "CACHE_DIR", tmp_path)
    mocker.patch.object(connection, "_SDK_SOURCE_SHA256", sha256(content).hexdigest())
    download = requests_mock.get(
        connection._SDK_URL,
        [{"content": b"raise AssertionError('Unverified SDK code ran')\n"}, {"content": content}],
    )
    debug = mocker.patch.object(connection.logger, "debug")

    with pytest.raises(ImportError, match="Unexpected FAIRINO SDK source"):
        connection._load_sdk()
    assert not source.exists()

    assert connection._load_sdk().Version("FR5").tag == "FR5"
    assert source.read_bytes() == content
    assert connection._load_sdk().Version("FR5").tag == "FR5"
    assert download.call_count == 2
    debug.assert_called_with("FAIRINO SDK", output="vendor status")
    assert capsys.readouterr().out == ""


def test_feedback_is_in_radians_and_targets_start_with_a_hold_in_degrees(rig: Rig) -> None:
    readings: list[JointState] = []
    rig.arm.joint_state.subscribe(readings.append)
    rig.begin_motion()
    rig.ack(1, 376)
    rig.move()
    wait_until(lambda: readings, timeout=1, interval=0.01)
    rig.arm.stop()

    assert readings[0].name == _JOINTS
    assert readings[0].position == pytest.approx(list(map(math.radians, _MEASURED_DEG)))
    assert readings[0].velocity == pytest.approx(list(map(math.radians, _SPEED_DEG_S)))
    assert readings[0].effort == pytest.approx(_TORQUE_NM)
    rig.sdk.ServoMoveStart.assert_called_once_with(cmdType=1)
    assert rig.sdk.ServoJ.call_args_list == [
        call(pytest.approx(angles), [0.0] * 4, cmdT=0.008, cmdType=1)
        for angles in (_MEASURED_DEG, [angle + _TARGET_OFFSET_DEG for angle in _MEASURED_DEG])
    ]
    rig.sdk.ServoMoveEnd.assert_called_once_with(cmdType=1)
    rig.sdk.RobotEnable.assert_not_called()


def test_a_target_ahead_of_the_joint_speed_is_approached_one_step_per_servoj(rig: Rig) -> None:
    # One 8 ms step at the operating speed, below the rig's 2 rad/s; the target is
    # three steps ahead, as after commands dropped during a gripper move.
    step = FR5_MAX_JOINT_VELOCITY_RAD_S * 0.008
    ahead = [math.radians(angle) + 3 * step for angle in _MEASURED_DEG]
    rig.begin_motion()
    for frame in (1, 2):
        rig.ack(frame, 376)
        rig.targets.publish(JointState(name=_JOINTS, position=ahead))

    assert [servo.args[0] for servo in rig.sdk.ServoJ.call_args_list[1:]] == [
        pytest.approx([angle + math.degrees(steps * step) for angle in _MEASURED_DEG])
        for steps in (1, 2)
    ]
    assert rig.arm.status().last_error is None


def _clear_fault_code(rig: Rig) -> int:
    rig.sdk.feedback.main_code = rig.sdk.feedback.sub_code = 0
    return 0


def test_an_arm_with_a_fault_starts_reporting_its_joints_and_moves_after_clear_errors(
    rig: Rig,
) -> None:
    rig.sdk.feedback.main_code, rig.sdk.feedback.sub_code = 4, 1
    rig.sdk.ResetAllError.side_effect = lambda: _clear_fault_code(rig)
    readings: list[JointState] = []
    rig.arm.joint_state.subscribe(readings.append)
    rig.arm.start()
    rig.move()

    wait_until(lambda: readings, timeout=1, interval=0.01)
    assert "FR5 fault 4/1: collision" in str(rig.arm.status().last_error)
    assert "clear_errors()" in str(rig.arm.status().last_error)
    rig.sdk.ServoMoveStart.assert_not_called()

    rig.arm.clear_errors()
    rig.move()

    rig.sdk.RobotEnable.assert_called_once_with(1)
    rig.sdk.ServoMoveStart.assert_called_once_with(cmdType=1)


def test_a_fault_while_moving_keeps_the_joints_coming_and_clear_errors_resumes(rig: Rig) -> None:
    rig.begin_motion()
    rig.ack(1, 376)
    rig.sdk.feedback.main_code, rig.sdk.feedback.sub_code = 3, 2
    wait_until(lambda: rig.arm.status().last_error is not None, timeout=1, interval=0.01)
    readings: list[JointState] = []
    rig.arm.joint_state.subscribe(readings.append)

    wait_until(lambda: readings, timeout=1, interval=0.01)
    assert "a joint is past its soft limit" in str(rig.arm.status().last_error)

    rig.sdk.ResetAllError.side_effect = lambda: _clear_fault_code(rig)
    rig.arm.clear_errors()
    rig.move()

    assert rig.sdk.ServoMoveStart.call_count == 2


def test_clear_errors_drops_what_the_commander_had_under_way(rig: Rig) -> None:
    rig.sdk.feedback.main_code, rig.sdk.feedback.sub_code = 4, 1
    calls = Mock()
    calls.attach_mock(rig.sdk.ResetAllError, "reset")
    rig.sdk.ResetAllError.side_effect = lambda: _clear_fault_code(rig)
    rig.arm._commander = calls.commander
    rig.arm.start()

    rig.arm.clear_errors()

    assert calls.mock_calls == [
        call.commander.set_estop(True),
        call.reset(),
        call.commander.set_estop(False),
    ]


def test_clear_errors_that_fails_still_releases_the_commander(rig: Rig) -> None:
    rig.sdk.feedback.EmergencyStop = 1
    commander = Mock()
    rig.arm._commander = commander
    rig.arm.start()

    with pytest.raises(RuntimeError, match="emergency stop is pressed"):
        rig.arm.clear_errors()

    assert commander.set_estop.call_args_list == [call(True), call(False)]


def test_clear_errors_fails_while_the_fault_still_holds(rig: Rig) -> None:
    rig.sdk.feedback.main_code, rig.sdk.feedback.sub_code = 3, 2
    rig.arm.start()
    with pytest.raises(RuntimeError, match="FR5 fault 3/2"):
        rig.arm.clear_errors()
    rig.move()

    rig.sdk.ServoMoveStart.assert_not_called()


def test_clear_errors_fails_if_the_fault_comes_back_before_the_arm_has_settled(rig: Rig) -> None:
    rig.sdk.feedback.main_code, rig.sdk.feedback.sub_code = 4, 1
    rig.arm.start()

    read = rig.sdk.GetRobotRealTimeState.side_effect

    def read_then_fault_again() -> tuple[int, SimpleNamespace]:
        sample = read()
        if rig.sdk.ResetAllError.called:
            rig.sdk.feedback.main_code = 4
        return sample  # type: ignore[no-any-return]

    rig.sdk.GetRobotRealTimeState.side_effect = read_then_fault_again
    rig.sdk.ResetAllError.side_effect = lambda: _clear_fault_code(rig)
    with pytest.raises(RuntimeError, match="FR5 fault 4/0"):
        rig.arm.clear_errors()
    rig.move()

    rig.sdk.ServoMoveStart.assert_not_called()


@pytest.mark.parametrize(
    ("field", "error"),
    [
        ("EmergencyStop", "emergency stop is pressed"),
        ("safety_stop0_state", "safety stop input is active"),
    ],
)
def test_clear_errors_refuses_at_once_under_a_stop_only_a_person_can_release(
    rig: Rig, field: str, error: str
) -> None:
    setattr(rig.sdk.feedback, field, 1)
    rig.arm.start()
    with pytest.raises(RuntimeError, match=error):
        rig.arm.clear_errors()

    rig.sdk.ResetAllError.assert_not_called()
    rig.sdk.RobotEnable.assert_not_called()


def test_manual_mode_accepts_arm_commands_without_gripper_feedback(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.sdk.feedback.robot_mode = 1
    del rig.sdk.feedback.gripper_active, rig.sdk.feedback.gripper_fault
    rig.arm.config.gripper = True
    controller_rpc = mocker.patch.object(connection, "_rpc")

    rig.begin_motion()
    rig.ack(1, 376)
    rig.move()

    assert rig.sdk.ServoJ.call_args.args[0] == pytest.approx(
        [angle + _TARGET_OFFSET_DEG for angle in _MEASURED_DEG]
    )
    assert rig.arm.status().last_error is None
    controller_rpc.assert_not_called()


@pytest.mark.parametrize(("jaw_type", "opening", "position"), [(0, 1.0, 100), (1, 0.0, 0)])
def test_gripper_move_pauses_servoj_sends_nonblocking_move_and_resumes_servoj(
    rig: Rig, requests_mock: Mocker, jaw_type: int, opening: float, position: int
) -> None:
    rig.arm.config.gripper = True
    rig.arm.config.gripper_index = 3
    rig.sdk.feedback.gripper_active = 1 << 2
    rig.arm.config.gripper_type = jaw_type
    rig.arm.config.gripper_speed_pct = 17
    rig.arm.config.gripper_force_pct = 23
    rig.arm.config.gripper_timeout_ms = 8100
    received, release = threading.Event(), threading.Event()

    def move_gripper(_request: object, _context: object) -> str:
        # ServoJ must already be ended before MoveGripper is sent.
        assert rig.sdk.ServoMoveEnd.call_count == 1
        received.set()
        assert release.wait(2)
        rig.sdk.feedback.gripper_position = position
        rig.sdk.feedback.gripper_motiondone = 1
        return xmlrpc.client.dumps((0,), methodresponse=True)

    controller = requests_mock.post(
        f"http://{_IP}:{connection._SDK_RPC_PORT}/RPC2", text=move_gripper
    )
    rig.begin_motion()
    rig.ack(1, 376)
    try:
        rig.openings.publish(Float32(data=opening))
        assert received.wait(1)
        # Arm commands during a gripper move wait cleanly without faulting.
        rig.move()
        assert rig.sdk.ServoJ.call_count == 1
        assert rig.arm.status().last_error is None
    finally:
        release.set()

    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)
    assert controller.call_count == 1
    request = controller.last_request
    assert xmlrpc.client.loads(request.body) == (
        (3, position, 17, 23, 8100, 1, jaw_type, 0.0, 0, 0),
        "MoveGripper",
    )
    assert request.timeout == (2.0, 10.1)

    # Next arm command resumes ServoJ with a fresh ServoMoveStart.
    rig.move()
    assert rig.sdk.ServoMoveStart.call_count == 2
    assert rig.arm.status().last_error is None


def test_rapid_gripper_commands_coalesce_to_latest_target_and_drop_duplicates(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    first_started, release_first = threading.Event(), threading.Event()
    targets_sent: list[int] = []

    def move_rpc(_ip: str, method: str, *args: Any, **_kwargs: Any) -> int:
        assert method == "MoveGripper"
        target = int(args[1])
        targets_sent.append(target)
        if len(targets_sent) in (1, 3):
            first_started.set()
            assert release_first.wait(2)
        rig.sdk.feedback.gripper_position = target
        rig.sdk.feedback.gripper_motiondone = 1
        return 0

    mocker.patch.object(connection, "_rpc", side_effect=move_rpc)
    rig.arm.start()
    rig.openings.publish(Float32(data=0.0))
    try:
        assert first_started.wait(1)
        # Rapid burst while first move is in flight coalesces to the latest target (100).
        rig.openings.publish(Float32(data=1.0))
        rig.openings.publish(Float32(data=0.0))
        rig.openings.publish(Float32(data=1.0))
    finally:
        release_first.set()

    wait_until(lambda: len(targets_sent) == 2 and not rig.arm._gripper_busy, timeout=2)
    assert targets_sent == [0, 100]
    assert rig.arm.status().last_error is None

    # A duplicate press of the same target during an in-flight move is dropped.
    first_started.clear()
    release_first.clear()
    rig.openings.publish(Float32(data=0.0))
    assert first_started.wait(1)
    rig.openings.publish(Float32(data=0.0))
    release_first.set()
    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)
    assert targets_sent == [0, 100, 0]


def test_deadman_halt_during_gripper_move_does_not_abort_the_gripper(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    started, release = threading.Event(), threading.Event()

    def move_rpc(_ip: str, _method: str, *args: Any, **_kwargs: Any) -> int:
        started.set()
        assert release.wait(2)
        rig.sdk.feedback.gripper_position = int(args[1])
        rig.sdk.feedback.gripper_motiondone = 1
        return 0

    mocker.patch.object(connection, "_rpc", side_effect=move_rpc)
    rig.begin_motion()
    rig.ack(1, 376)
    rig.openings.publish(Float32(data=0.0))
    try:
        assert started.wait(1)
        with rig.arm._hardware_lock:
            rig.arm.halt()
    finally:
        release.set()

    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)
    assert rig.sdk.feedback.gripper_position == 0
    assert rig.arm.status().last_error is None


def test_inactive_jaw_activates_once_then_moves_to_the_latest_target(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    rig.arm.config.gripper_index = 3
    controller = mocker.patch.object(connection, "_rpc", return_value=0)
    rig.begin_motion()
    rig.ack(1, 376)
    rig.openings.publish(Float32(data=1))
    wait_until(lambda: controller.call_count == 2, timeout=1)
    assert controller.call_args_list == [
        call(_IP, "ActGripper", 3, 0, read_timeout_s=15.0),
        call(_IP, "ActGripper", 3, 1, read_timeout_s=15.0),
    ]
    rig.sdk.ServoMoveEnd.assert_called_once_with(cmdType=1)

    rig.openings.publish(Float32(data=0))
    rig.sdk.feedback.gripper_active = 1 << 2
    rig.sdk.feedback.gripper_position = 0
    wait_until(lambda: controller.call_count == 3 and not rig.arm._gripper_busy, timeout=1)
    assert controller.call_args == call(
        _IP, "MoveGripper", 3, 0, 100, 20, 10000, 1, 0, 0.0, 0, 0, read_timeout_s=12
    )
    rig.move()
    assert rig.sdk.ServoMoveStart.call_count == 2


def test_unconfirmed_activation_reports_the_jaw_and_skips_the_move(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    rig.sdk.feedback.gripper_active = 0
    mocker.patch.object(connection, "_GRIPPER_ACTIVATION_TIMEOUT_S", 0)
    controller = mocker.patch.object(connection, "_rpc", return_value=0)
    rig.arm.start()
    rig.openings.publish(Float32(data=1))
    wait_until(
        lambda: "gripper 1 did not confirm activation" in (rig.arm.status().last_error or ""),
        timeout=1,
    )
    assert controller.call_args_list == [
        call(_IP, "ActGripper", 1, 0, read_timeout_s=0),
        call(_IP, "ActGripper", 1, 1, read_timeout_s=0),
    ]
    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)
    rig.move()
    rig.sdk.ServoMoveStart.assert_called_once_with(cmdType=1)


@pytest.mark.parametrize(
    ("opening", "motion", "position", "error"),
    [
        (1, 1, 99, None),
        (0, 2, 24, None),
        (1, 2, 60, "did not confirm 100%"),
        (1, 1, 60, "did not confirm 100%"),
        (1, 0, 100, "did not confirm 100%"),
        (1, 15, 100, "motion status=15"),
    ],
)
def test_gripper_move_checks_reported_motion_and_position(
    rig: Rig, mocker: MockerFixture, opening: int, motion: int, position: int, error: str | None
) -> None:
    rig.arm.config.gripper = True
    rig.arm.config.gripper_timeout_ms = 200
    rig.sdk.feedback.gripper_position = 50

    def move(*args: object, **kwargs: object) -> int:
        rig.sdk.feedback.gripper_position = position
        rig.sdk.feedback.gripper_motiondone = motion
        return 0

    controller = mocker.patch.object(connection, "_rpc", side_effect=move)
    log = mocker.patch.object(connection.logger, "info")
    finished = mocker.spy(rig.arm, "_drive_gripper")
    rig.arm.start()
    rig.openings.publish(Float32(data=opening))
    wait_until(lambda: finished.spy_return_list == [None], timeout=2)

    target = 100 * opening
    controller.assert_called_once_with(
        _IP, "MoveGripper", 1, target, 100, 20, 200, 1, 0, 0.0, 0, 0, read_timeout_s=2.2
    )
    if error is None:
        assert rig.arm.status().last_error is None
        log.assert_any_call(
            "FR5 gripper move confirmed",
            index=1,
            target_pct=target,
            position_pct=position,
            motion_status=motion,
        )
    else:
        assert error in (rig.arm.status().last_error or "")
        assert all(c.args[0] != "FR5 gripper move confirmed" for c in log.call_args_list)


def test_a_reply_timeout_discards_the_queued_target_and_accepts_fresh_input(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    received, release = threading.Event(), threading.Event()

    def move(*args: object, **kwargs: object) -> int:
        if not received.is_set():
            received.set()
            assert release.wait(2)
            raise TimeoutError("MoveGripper did not reply")
        return 0

    controller = mocker.patch.object(connection, "_rpc", side_effect=move)
    rig.arm.start()
    rig.openings.publish(Float32(data=1))
    try:
        assert received.wait(1)
        rig.openings.publish(Float32(data=0))
    finally:
        release.set()
    wait_until(
        lambda: "MoveGripper did not reply" in (rig.arm.status().last_error or ""), timeout=1
    )
    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)
    rig.openings.publish(Float32(data=1))
    wait_until(lambda: controller.call_count >= 2, timeout=1)
    assert [c.args[3] for c in controller.call_args_list] == [100, 100]


@pytest.mark.parametrize("retry_code", [73, 203])
def test_move_gripper_reactivates_and_retries_once_on_73_or_203(
    rig: Rig, mocker: MockerFixture, retry_code: int
) -> None:
    rig.arm.config.gripper = True
    rig.arm.config.gripper_index = 1
    controller = mocker.patch.object(connection, "_rpc", side_effect=[retry_code, 0, 0, 0])
    rig.arm.start()
    rig.openings.publish(Float32(data=1))
    wait_until(lambda: controller.call_count == 4 and not rig.arm._gripper_busy, timeout=1)

    assert controller.call_args_list == [
        call(_IP, "MoveGripper", 1, 100, 100, 20, 10000, 1, 0, 0.0, 0, 0, read_timeout_s=12),
        call(_IP, "ActGripper", 1, 0, read_timeout_s=15.0),
        call(_IP, "ActGripper", 1, 1, read_timeout_s=15.0),
        call(_IP, "MoveGripper", 1, 100, 100, 20, 10000, 1, 0, 0.0, 0, 0, read_timeout_s=12),
    ]
    assert rig.arm.status().last_error is None


def test_refused_gripper_move_reports_73_and_leaves_the_arm_running(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    rig.arm.config.gripper_index = 1
    mocker.patch.object(connection, "_rpc", side_effect=[73, 0, 0, 73])
    rig.arm.start()
    rig.openings.publish(Float32(data=1))
    wait_until(lambda: "MoveGripper returned 73" in (rig.arm.status().last_error or ""), timeout=1)
    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)

    rig.move()
    rig.ack(0, 689)
    rig.move()
    assert rig.sdk.ServoJ.call_count == 1
    rig.sdk.ServoMoveEnd.assert_not_called()


def test_safety_stop_during_activation_drops_the_pending_move(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    rig.sdk.feedback.gripper_active = 0
    reset_started, release = threading.Event(), threading.Event()

    def rpc_stub(_ip: str, method: str, *args: object, **_kwargs: object) -> int:
        if method == "ActGripper" and args == (1, 0):
            reset_started.set()
            assert release.wait(2)
        return 0

    controller = mocker.patch.object(connection, "_rpc", side_effect=rpc_stub)
    worker = mocker.spy(rig.arm, "_drive_gripper")
    rig.arm.start()
    rig.openings.publish(Float32(data=1))
    try:
        assert reset_started.wait(1)
        rig.openings.publish(Float32(data=0))  # Queued behind the move in flight.
        rig.sdk.feedback.safety_stop1_state = 1
        wait_until(lambda: "safety stop" in (rig.arm.status().last_error or ""), timeout=1)
    finally:
        release.set()
    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)
    assert worker.spy_return_list == [None]
    controller.assert_called_once_with(_IP, "ActGripper", 1, 0, read_timeout_s=15.0)


def test_an_estop_during_activation_sends_the_gripper_nothing_more_until_it_is_cleared(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    rig.sdk.feedback.gripper_active = 0
    reset_started, release = threading.Event(), threading.Event()

    def rpc_stub(_ip: str, method: str, *args: object, **_kwargs: object) -> int:
        if method == "ActGripper" and args == (1, 0):
            reset_started.set()
            assert release.wait(2)
        return 0

    controller = mocker.patch.object(connection, "_rpc", side_effect=rpc_stub)
    rig.arm.start()
    rig.openings.publish(Float32(data=1))
    try:
        assert reset_started.wait(1)
        rig.arm.set_gripper_estop(True)
        rig.openings.publish(Float32(data=0))
    finally:
        release.set()
    wait_until(lambda: not rig.arm._gripper_busy, timeout=1)

    controller.assert_called_once_with(_IP, "ActGripper", 1, 0, read_timeout_s=15.0)
    assert "emergency stop" in (rig.arm.status().last_error or "")

    rig.arm.set_gripper_estop(False)
    rig.openings.publish(Float32(data=0))
    wait_until(lambda: controller.call_count > 1, timeout=1)


def test_a_latched_fault_holds_the_gripper_until_clear_errors(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.arm.config.gripper = True
    controller = mocker.patch.object(connection, "_rpc", return_value=0)
    worker = mocker.spy(rig.arm, "_drive_gripper")
    rig.sdk.feedback.rbtEnableState = 0
    rig.arm.start()
    wait_until(lambda: rig.arm.status().last_error is not None, timeout=1)

    rig.openings.publish(Float32(data=0.0))
    wait_until(lambda: worker.spy_return_list == [None], timeout=1)

    controller.assert_not_called()
    assert "clear_errors()" in (rig.arm.status().last_error or "")


def test_simulation_cannot_open_a_hardware_connection(
    rig: Rig, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setattr(connection.global_config, "simulation", "mujoco")
    open_sdk = mocker.patch.object(connection, "_open_sdk")
    with pytest.raises(ValueError, match="requires hardware"):
        rig.arm.start()
    open_sdk.assert_not_called()


def test_a_command_takes_feedback_the_reader_has_not_got_to_yet(rig: Rig) -> None:
    rig.arm.start()
    with rig.arm._hardware_lock:  # The reader is held up for longer than the link timeout.
        connection.time.sleep(connection.LINK_TIMEOUT_S * 1.5)
        rig.arm.write({})

    assert rig.arm.status().last_error is None
    rig.sdk.ServoMoveStart.assert_called_once_with(cmdType=1)


def test_a_disabled_arm_takes_no_command_until_clear_errors_enables_it(rig: Rig) -> None:
    rig.sdk.feedback.rbtEnableState = 0

    def enable(_: int) -> int:
        rig.sdk.feedback.rbtEnableState = 1
        return 0

    rig.sdk.RobotEnable.side_effect = enable
    rig.arm.start()
    rig.move()
    rig.sdk.ServoMoveStart.assert_not_called()

    rig.arm.clear_errors()
    rig.move()

    rig.sdk.ServoMoveStart.assert_called_once_with(cmdType=1)


def test_deadman_ends_the_servo_session_and_the_next_command_starts_another(
    rig: Rig, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A pause of the whole test process, such as a full garbage collection in a busy
    # CI worker, outlasts both 0.1 s timers. Neither is under test here: the deadman
    # is fired by hand, its timer being ConnectionModule's, and feedback may age.
    monkeypatch.setattr(connection, "LINK_TIMEOUT_S", 10.0)
    rig.begin_motion()
    rig.ack(1, 376)

    rig.arm._on_loop(lambda: rig.arm._deadman_expired(rig.arm._command_seq))
    wait_until(lambda: rig.arm.status().deadman_fired, timeout=10, interval=0.01)
    rig.sdk.ServoMoveEnd.assert_called_once_with(cmdType=1)

    # Frames 0 and 1 were the first session; ServoMoveEnd took frame 2.
    rig.move()
    rig.ack(3, 689)
    rig.move()

    assert rig.sdk.ServoMoveStart.call_count == 2
    assert rig.sdk.ServoJ.call_args_list[-1] == call(
        pytest.approx(_MEASURED_DEG), [0.0] * 4, cmdT=0.008, cmdType=1
    )
    assert rig.arm.status().last_error is None


def test_a_deadman_due_while_the_reader_is_held_up_ends_the_session_once(
    rig: Rig, mocker: MockerFixture
) -> None:
    # As when the process pauses between the reader taking a sample and checking it.
    rig.arm.config.deadman_timeout_s = 0.1
    expired = mocker.spy(rig.arm, "_deadman_expired")
    read = rig.sdk.GetRobotRealTimeState.side_effect
    held_since: list[float] = []
    release = threading.Event()

    def read_then_hold_the_reader() -> tuple[int, SimpleNamespace]:
        sample = read()
        if threading.current_thread() is rig.arm._reader and not held_since:
            held_since.append(time.monotonic())
            assert release.wait(10)
        return sample  # type: ignore[no-any-return]

    rig.begin_motion()
    rig.ack(1, 376)
    rig.sdk.GetRobotRealTimeState.side_effect = read_then_hold_the_reader
    try:
        # The deadman falls due and waits for the hardware lock the reader holds.
        wait_until(
            lambda: bool(held_since)
            and expired.called
            and time.monotonic() - held_since[0] > connection.LINK_TIMEOUT_S,
            timeout=10,
            interval=0.01,
        )
    finally:
        release.set()

    wait_until(lambda: rig.arm.status().deadman_fired, timeout=10, interval=0.01)
    assert "feedback timed out" in str(rig.arm.status().last_error)
    rig.sdk.ServoMoveEnd.assert_called_once_with(cmdType=1)
    rig.move()
    rig.sdk.ServoMoveStart.assert_called_once_with(cmdType=1)


@pytest.mark.parametrize(
    ("reply_content", "feedback_age", "error"),
    [("1", 1.0, "feedback timed out"), ("errcode:14", 0.0, "rejected UDP command 376")],
    ids=["stale_feedback", "rejected_reply"],
)
def test_stale_feedback_or_rejected_udp_reply_ends_the_servo_session(
    rig: Rig, reply_content: str, feedback_age: float, error: str
) -> None:
    rig.begin_motion()
    rig.ack(1, 376, reply_content)
    rig.sdk.feedback_age = feedback_age

    wait_until(lambda: rig.arm.status().last_error is not None, timeout=1, interval=0.01)
    assert error in str(rig.arm.status().last_error)
    rig.sdk.ServoMoveEnd.assert_called_once_with(cmdType=1)

    rig.sdk.feedback_age = 0.0
    rig.move()
    rig.sdk.ServoJ.assert_called_once()


def test_delayed_udp_reply_waits_without_faulting_while_feedback_is_fresh(rig: Rig) -> None:
    rig.begin_motion()
    # Leave frame 1 (ServoJ) unacknowledged for longer than LINK_TIMEOUT_S.
    connection.time.sleep(connection.LINK_TIMEOUT_S * 1.5)
    rig.move()

    assert rig.arm.status().last_error is None
    rig.sdk.ServoMoveEnd.assert_not_called()
    # Stop-and-wait: no second ServoJ was queued behind the pending frame.
    rig.sdk.ServoJ.assert_called_once()

    rig.ack(1, 376)
    rig.move()
    assert rig.sdk.ServoJ.call_count == 2
    assert rig.arm.status().last_error is None


def test_the_singular_pose_notice_does_not_end_the_servo_session(rig: Rig) -> None:
    rig.sdk.feedback.main_code = 10
    rig.begin_motion()
    rig.ack(1, 376)
    rig.move()

    assert rig.sdk.ServoJ.call_count == 2
    assert rig.arm.status().last_error is None
    rig.sdk.ServoMoveEnd.assert_not_called()


def test_a_controller_fault_ends_the_servo_session(rig: Rig) -> None:
    rig.begin_motion()
    rig.ack(1, 376)
    rig.sdk.feedback.main_code, rig.sdk.feedback.sub_code = 4, 4

    wait_until(lambda: rig.arm.status().last_error is not None, timeout=1, interval=0.01)

    assert "FR5 fault 4/4" in str(rig.arm.status().last_error)
    rig.sdk.ServoMoveEnd.assert_called_once_with(cmdType=1)


def test_measured_jaw_opening_is_published_on_change(rig: Rig) -> None:
    rig.arm.config.gripper = True
    rig.sdk.feedback.gripper_position = 40
    openings: list[Float32] = []
    rig.arm.tool_opening_state.subscribe(openings.append)

    rig.arm.start()
    wait_until(lambda: len(openings) == 1, timeout=1)
    rig.sdk.feedback.gripper_position = 100
    wait_until(lambda: len(openings) == 2, timeout=1)

    assert [opening.data for opening in openings] == pytest.approx([0.4, 1.0])


def test_no_jaw_opening_is_published_while_the_jaw_is_inactive(rig: Rig) -> None:
    rig.arm.config.gripper = True
    rig.sdk.feedback.gripper_active = 0
    openings: list[Float32] = []
    readings: list[JointState] = []
    rig.arm.tool_opening_state.subscribe(openings.append)
    rig.arm.joint_state.subscribe(readings.append)

    rig.arm.start()
    wait_until(lambda: len(readings) >= 5, timeout=1)

    assert not openings
