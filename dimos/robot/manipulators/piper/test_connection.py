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

"""Tests for ``PiperConnection`` against a fake SDK, with no arm attached.

The fake stands in for piper_sdk's ``C_PiperInterface_V2`` where the module
opens it and records what the module sends. Every port gets an in-process
transport, and the robot model is a small URDF written here, so nothing
touches a CAN bus.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from itertools import pairwise
from pathlib import Path
import time
from types import SimpleNamespace
from typing import Any

import pytest

from dimos.control.contract.limits import limits
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.piper import connection
from dimos.robot.manipulators.piper.connection import PiperConfig, PiperConnection, PiperError
from dimos.robot.manipulators.piper.gravity import PiperGravityConfig
from dimos.utils.testing.waiting import wait_until

PORT = "can9"
# Long enough that the deadman never halts mid-test.
DEADMAN_S = 5.0
# The fake's status codes, as the SDK reports them.
STANDBY, CAN_CONTROL, TEACHING = 0x00, 0x01, 0x02
COLLISION = 0x07

Call = tuple[str, tuple[Any, ...], dict[str, Any]]


class FakeCanBus:
    """In-memory stand-in for piper_sdk's raw CAN sender used by MIT V3 framing."""

    def __init__(self) -> None:
        self.frames: list[tuple[int, list[int]]] = []

    def SendCanMessage(self, can_id: int, data: list[int]) -> None:
        self.frames.append((can_id, list(data)))


class FakePiper:
    """A Piper at rest, powered up in standby, at the end of ``C_PiperInterface_V2``.

    Every command is kept in ``calls``. Reads answer from ``positions``
    (0.001 degrees), ``speeds`` (0.001 rad/s), ``efforts`` (0.001 N·m),
    ``gap`` (the gripper's, 0.001 mm), ``ctrl_mode``, ``arm_status`` and
    ``motors_on``, each read a new CAN frame unless ``silent``; ``status_reads``
    counts the status reads. Commands act as on the arm: MotionCtrl_2 sets the
    control mode, EnablePiper turns the motors on, a joint target is reached at
    once, a reset clears the status and turns them off.
    """

    def __init__(
        self,
        arm_status: int = 0,
        firmware_version: Any = "S-V1.7-3",
        with_arm_can: bool = False,
    ) -> None:
        self.positions = [0] * 6
        self.speeds = [0] * 6
        self.efforts = [0] * 6
        self.gap = 30_000
        self.ctrl_mode = STANDBY
        self.arm_status = arm_status
        self.motors_on = False
        self.silent = False
        self.status_reads = 0
        self.calls: list[Call] = []
        self._frames = 0
        self.firmware_version: Any = firmware_version
        self.firmware_searches = 0
        self.arm_can: FakeCanBus | None = FakeCanBus() if with_arm_can else None
        if self.arm_can is not None:
            self._C_PiperInterface_V2__arm_can = self.arm_can

    def MotionCtrl_1(self, *args: int) -> None:
        self._record("MotionCtrl_1", *args)
        if args[0] == 0x02:
            self.arm_status, self.ctrl_mode, self.motors_on = 0, STANDBY, False

    def MotionCtrl_2(self, *args: int) -> None:
        self._record("MotionCtrl_2", *args)
        # Like the real arm, CAN mode commands cannot leave teach mode or a fault until reset.
        if self.ctrl_mode in (STANDBY, CAN_CONTROL) and self.arm_status == 0:
            self.ctrl_mode = args[0]

    def EnablePiper(self) -> bool:
        self._record("EnablePiper")
        # Like the SDK: whether the motors were on, then the command to turn them on.
        was_on, self.motors_on = self.motors_on, True
        return was_on

    def JointCtrl(self, *args: int) -> None:
        self._record("JointCtrl", *args)
        self.positions = list(args)

    def GripperCtrl(self, *args: int) -> None:
        self._record("GripperCtrl", *args)

    def JointMitCtrl(self, *args: Any) -> None:
        self._record("JointMitCtrl", *args)

    def GetPiperFirmwareVersion(self) -> Any:
        return self.firmware_version

    def SearchPiperFirmwareVersion(self) -> None:
        self.firmware_searches += 1

    def DisconnectPort(self) -> None:
        self._record("DisconnectPort")

    def GetArmJointMsgs(self) -> SimpleNamespace:
        joints = {f"joint_{i}": value for i, value in enumerate(self.positions, 1)}
        return SimpleNamespace(time_stamp=self._frame(), joint_state=SimpleNamespace(**joints))

    def GetArmHighSpdInfoMsgs(self) -> SimpleNamespace:
        motors = {
            f"motor_{i}": SimpleNamespace(motor_speed=speed, effort=effort)
            for i, (speed, effort) in enumerate(zip(self.speeds, self.efforts, strict=True), 1)
        }
        return SimpleNamespace(time_stamp=self._frame(), **motors)

    def GetArmGripperMsgs(self) -> SimpleNamespace:
        state = SimpleNamespace(grippers_angle=self.gap)
        return SimpleNamespace(time_stamp=self._frame(), gripper_state=state)

    def GetArmStatus(self) -> SimpleNamespace:
        self.status_reads += 1
        state = SimpleNamespace(ctrl_mode=self.ctrl_mode, arm_status=self.arm_status)
        return SimpleNamespace(time_stamp=self._frame(), arm_status=state)

    def GetArmEnableStatus(self) -> list[bool]:
        return [self.motors_on] * 6

    def sent(self, name: str) -> list[tuple[Any, ...]]:
        """The arguments of each call to ``name`` so far, oldest first."""
        return [args for each, args, _ in self.calls if each == name]

    def _record(self, name: str, *args: Any, **kwargs: Any) -> None:
        self.calls.append((name, args, kwargs))

    def _frame(self) -> float:
        """The time of the latest CAN frame: a new one on every read, unless silent."""
        if not self.silent:
            self._frames += 1
        return float(self._frames)


class LocalTransport:
    """An in-process transport: publishing calls every subscriber at once."""

    def __init__(self) -> None:
        self.sent: list[Any] = []
        self.subscribers: list[Callable[[Any], Any]] = []

    def broadcast(self, selfstream: Any, value: Any) -> None:
        self.sent.append(value)
        for cb in list(self.subscribers):
            cb(value)

    def publish(self, value: Any) -> None:
        self.broadcast(None, value)

    def subscribe(self, cb: Callable[[Any], Any], selfstream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


def piper_like_model(tmp_path: Path) -> RobotModel:
    """A stand-in for the Piper's URDF: joint1 to joint6, each within 2 rad of
    0 at up to 3 rad/s, and a gripper gap from 0 to 0.07 m with two fingers
    that copy it."""
    limit = '<limit lower="-2" upper="2" velocity="3" effort="100"/>'
    joints = [
        f'<joint name="joint{i}" type="revolute"><parent link="link{i - 1}"/>'
        f'<child link="link{i}"/>{limit}</joint>'
        for i in range(1, 7)
    ]
    grip = '<limit lower="0" upper="0.07" velocity="3" effort="10"/>'
    joints += [
        '<joint name="gripper" type="prismatic"><parent link="link6"/>'
        f'<child link="gripper_link"/>{grip}</joint>',
        *(
            f'<joint name="gripper_joint{i}" type="prismatic"><parent link="link6"/>'
            f'<child link="finger{i}"/>{grip}<mimic joint="gripper" multiplier="0.5"/></joint>'
            for i in (1, 2)
        ),
    ]
    links = [f'<link name="{name}"/>' for name in ("gripper_link", "finger1", "finger2")]
    links += [f'<link name="link{i}"/>' for i in range(7)]
    path = tmp_path / "piper.urdf"
    path.write_text(f'<robot name="piper">{"".join(links)}{"".join(joints)}</robot>')
    return RobotModel.from_file(path)


class Rig:
    """One ``PiperConnection`` on a fake SDK, with an in-process transport on every port."""

    def __init__(self, module: PiperConnection, sdk: FakePiper) -> None:
        self.module = module
        self.sdk = sdk
        self.ports = {name: LocalTransport() for name in {**module.inputs, **module.outputs}}
        for name, transport in self.ports.items():
            module.set_transport(name, transport)  # type: ignore[arg-type]

    def move(self, **positions: float) -> None:
        """Send targets in rad (m for the gripper) on ``position_command``, e.g. ``move(joint1=0.2)``."""
        names = [f"arm/{joint}" for joint in positions]
        msg = JointState(name=names, position=list(positions.values()))
        self.ports["position_command"].publish(msg)

    def readings(self) -> list[JointState]:
        return list(self.ports["joint_state"].sent)

    def last_error(self) -> str:
        return str(self.module.status().last_error)


@pytest.fixture
def rig(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[Callable[..., Rig]]:
    """Build a ``PiperConnection`` with its gripper on a fake SDK, start it,
    and stop every one at the end of the test."""
    monkeypatch.setattr(connection, "_RESET_SETTLE_S", 0.0)
    monkeypatch.setattr(connection, "_MOTORS_SETTLE_S", 0.0)
    made: list[Rig] = []

    def build(sdk: FakePiper | None = None, **config_kwargs: Any) -> Rig:
        fake = sdk or FakePiper()
        monkeypatch.setattr(connection, "_open_sdk", lambda port: fake)
        module = PiperConnection(
            can_port=PORT,
            gripper=True,
            deadman_timeout_s=DEADMAN_S,
            model=piper_like_model(tmp_path),
            **config_kwargs,
        )
        made.append(Rig(module, fake))
        module.start()
        return made[-1]

    yield build
    for each in made:
        each.module.stop()


def test_start_resets_the_arm_turns_its_motors_on_and_sends_it_home(
    rig: Callable[..., Rig],
) -> None:
    sdk = FakePiper(arm_status=COLLISION)
    sdk.positions = [10_000, 0, 0, 0, 0, 0]
    r = rig(sdk)
    assert [name for name, _, _ in r.sdk.calls] == [
        "MotionCtrl_1",
        "EnablePiper",
        "EnablePiper",
        "MotionCtrl_2",
        "JointCtrl",
        "GripperCtrl",
        "GripperCtrl",
        "JointCtrl",
        "MotionCtrl_2",
        "JointCtrl",
        "MotionCtrl_2",
    ]
    assert r.sdk.sent("MotionCtrl_1") == [(0x02, 0, 0)]
    # Held where it is (again once it takes commands), then sent home (all joints at 0) at
    # 30 %, then back to half speed.
    assert r.sdk.sent("JointCtrl") == [(10_000, 0, 0, 0, 0, 0)] * 2 + [(0, 0, 0, 0, 0, 0)]
    assert [args[2] for args in r.sdk.sent("MotionCtrl_2")] == [50, 30, 50]
    # Off with its errors cleared, then on, at the 30 mm it is at.
    assert [args[0::2] for args in r.sdk.sent("GripperCtrl")] == [(30_000, 0x02), (30_000, 0x01)]
    assert r.module.status().last_error is None


def test_joint_targets_go_out_in_thousandths_of_a_degree(rig: Callable[..., Rig]) -> None:
    r = rig()
    r.move(joint1=0.2, joint6=-0.1)
    # A joint left out stays where it is.
    assert r.sdk.sent("JointCtrl")[-1] == (11_459, 0, 0, 0, 0, -5_730)


def test_joint_state_names_each_joint_with_its_position_speed_and_torque(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    r.sdk.positions = [90_000, -45_000, 0, 0, 0, 0]
    r.sdk.speeds = [1_500, 0, 0, 0, 0, -250]
    r.sdk.efforts = [2_000, 0, 0, 0, 0, 0]

    def moved() -> list[JointState]:
        return [m for m in r.readings() if len(m.name) == 6 and m.position[0] > 1.0]

    wait_until(lambda: bool(moved()), timeout=2.0)
    msg = moved()[0]
    assert msg.name == [f"arm/joint{i}" for i in range(1, 7)]
    assert msg.position == pytest.approx([1.5708, -0.7854, 0, 0, 0, 0], abs=1e-4)
    assert msg.velocity == pytest.approx([1.5, 0, 0, 0, 0, -0.25])
    assert msg.effort == pytest.approx([2.0, 0, 0, 0, 0, 0])


def test_the_gripper_goes_out_as_its_gap_with_every_command(rig: Callable[..., Rig]) -> None:
    r = rig()
    before = len(r.sdk.sent("GripperCtrl"))
    sent = len(r.sdk.sent("JointCtrl"))
    r.move(gripper=0.07)
    r.move(gripper=0.07)
    r.move(gripper=0.0)
    # The gap in 0.001 mm, 1 N·m of squeeze, on.
    assert r.sdk.sent("GripperCtrl")[before:] == [
        (70_000, 1000, 0x01, 0),
        (70_000, 1000, 0x01, 0),
        (0, 1000, 0x01, 0),
    ]
    # The gripper alone moves no arm joint.
    assert len(r.sdk.sent("JointCtrl")) == sent


def test_the_gripper_is_read_in_metres_in_a_message_of_its_own(rig: Callable[..., Rig]) -> None:
    r = rig()
    wait_until(lambda: any(m.name == ["arm/gripper"] for m in r.readings()), timeout=2.0)
    gripper = next(m for m in r.readings() if m.name == ["arm/gripper"])
    assert gripper.position == pytest.approx([0.03])
    assert gripper.velocity == gripper.effort == []


def test_a_target_past_the_jump_guard_is_refused_and_nothing_reaches_the_sdk(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    before = list(r.sdk.calls)
    # 3 rad/s for 0.1 s allows 0.3 rad from where joint 3 is (0).
    r.move(joint3=0.4, gripper=0.05)
    assert r.sdk.calls == before
    assert "arm/joint3 told 0.400 rad" in r.last_error()
    r.move(joint3=0.3)
    assert r.sdk.sent("JointCtrl")[-1] == (0, 0, 17_189, 0, 0, 0)


def test_an_arm_stopped_outside_dimos_takes_no_command_until_its_errors_are_cleared(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    # Readings flow once the arm is taking commands.
    wait_until(lambda: bool(r.readings()), timeout=2.0)
    # What the arm reports once its power is cut and back: standby, motors off.
    r.sdk.ctrl_mode, r.sdk.motors_on = STANDBY, False
    wait_until(lambda: "stopped outside DimOS" in r.last_error(), timeout=2.0)
    sent = len(r.sdk.sent("JointCtrl"))
    r.move(joint1=0.1)
    assert len(r.sdk.sent("JointCtrl")) == sent

    r.module.clear_errors()
    resets = len(r.sdk.sent("MotionCtrl_1"))
    # Joint targets need a reading at most 0.1 s old: move on the first one since the clear.
    count = len(r.readings())
    wait_until(lambda: len(r.readings()) > count, timeout=2.0, interval=0.01)
    r.move(joint1=0.1)
    assert r.sdk.sent("JointCtrl")[-1][0] == 5_730
    # Already taking commands: a second clear does not reset the arm again.
    r.module.clear_errors()
    assert len(r.sdk.sent("MotionCtrl_1")) == resets


def test_teach_mode_stops_every_command(rig: Callable[..., Rig]) -> None:
    r = rig()
    r.sdk.ctrl_mode = TEACHING
    wait_until(lambda: "control mode 2" in r.last_error(), timeout=2.0)
    sent = len(r.sdk.sent("JointCtrl"))
    r.move(joint1=0.1)
    assert len(r.sdk.sent("JointCtrl")) == sent


def test_a_silent_arm_is_not_reported_and_takes_no_joint_target(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    r = rig()
    wait_until(lambda: bool(r.readings()), timeout=2.0)
    r.sdk.silent = True
    # Two status reads later, a reading started before the arm fell silent is done.
    reads = r.sdk.status_reads
    wait_until(lambda: r.sdk.status_reads >= reads + 2, timeout=2.0)
    count = len(r.readings())
    real = time.monotonic
    monkeypatch.setattr(time, "monotonic", lambda: real() + 1.0)
    reads = r.sdk.status_reads
    wait_until(lambda: r.sdk.status_reads >= reads + 2, timeout=2.0)
    assert len(r.readings()) == count
    sent = len(r.sdk.sent("JointCtrl"))
    with pytest.raises(PiperError, match="the joints were last read .* s ago"):
        r.module.write({"arm/joint1/position": 0.1})
    assert len(r.sdk.sent("JointCtrl")) == sent


def test_stopping_sends_the_arm_home_then_puts_it_in_its_emergency_stop(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    r.move(joint1=0.1)
    before = len(r.sdk.calls)
    r.module.stop()
    assert r.sdk.sent("JointCtrl")[-1] == (0, 0, 0, 0, 0, 0)
    assert r.sdk.calls[-2:] == [("MotionCtrl_1", (0x01, 0, 0), {}), ("DisconnectPort", (), {})]
    assert len(r.sdk.calls) > before + 2
    assert not r.module.status().connected


def test_a_failed_start_puts_the_arm_in_its_emergency_stop(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    def stuck(self: PiperConnection, home: list[float], timeout_s: float = 0.0) -> None:
        raise PiperError("the arm did not reach home")

    monkeypatch.setattr(PiperConnection, "_go_home", stuck)
    sdk = FakePiper()
    with pytest.raises(PiperError):
        rig(sdk)
    assert sdk.calls[-2:] == [("MotionCtrl_1", (0x01, 0, 0), {}), ("DisconnectPort", (), {})]


def test_a_home_outside_the_limits_is_refused_before_the_arm_is_touched(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    sdk = FakePiper()
    monkeypatch.setattr(connection, "_open_sdk", lambda port: sdk)
    module = PiperConnection(
        can_port=PORT, home=(10.0, 0.0, 0.0, 0.0, 0.0, 0.0), model=piper_like_model(tmp_path)
    )
    Rig(module, sdk)
    try:
        with pytest.raises(ValueError, match="joint1"):
            module.start()
        assert sdk.calls == []
    finally:
        module.stop()


def test_an_arm_with_a_fault_is_not_sent_home_when_stopping(rig: Callable[..., Rig]) -> None:
    r = rig()
    r.sdk.ctrl_mode = TEACHING
    wait_until(lambda: "control mode 2" in r.last_error(), timeout=2.0)
    before = len(r.sdk.calls)
    r.module.stop()
    assert r.sdk.calls[before:] == [("MotionCtrl_1", (0x01, 0, 0), {}), ("DisconnectPort", (), {})]


@pytest.mark.self_hosted
def test_the_piper_urdf_drives_six_joints_and_the_gripper_but_not_its_fingers() -> None:
    table = limits(PiperConfig(can_port=PORT, gripper=True))
    assert list(table) == [
        *(f"arm/joint{i}/position" for i in range(1, 7)),
        "arm/gripper/position",
    ]
    assert table["arm/gripper/position"].hi == pytest.approx(0.07)


def test_gravity_float_streams_mit_torques_ignores_writes_and_locks_in_place(
    rig: Callable[..., Rig],
) -> None:
    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0)

    assert harness.module.set_gravity_float(True) is True
    assert harness.sdk.sent("GripperCtrl")[-1] == (0, 0, 0x00, 0)
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0)
    assert harness.sdk.sent("MotionCtrl_2")[-1] == (CAN_CONTROL, 0x04, 0, 0xAD)

    # Simulate hand-guiding the arm to a new pose while floating; position writes are ignored.
    joint_sent = len(harness.sdk.sent("JointCtrl"))
    harness.sdk.positions = [30_000, 45_000, -20_000, 0, 0, 15_000]
    harness.sdk.gap = 42_000
    harness.move(joint1=0.0)
    assert len(harness.sdk.sent("JointCtrl")) == joint_sent

    assert harness.module.set_gravity_float(False) is False
    assert harness.sdk.sent("MotionCtrl_2")[-1] == (CAN_CONTROL, 0x01, 50, 0x00)
    assert harness.sdk.sent("JointCtrl")[-1] == (30_000, 45_000, -20_000, 0, 0, 15_000)
    assert harness.sdk.sent("GripperCtrl")[-1] == (42_000, 1000, 0x01, 0)


def test_mit_v3_firmware_detection_and_exact_can_frames(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FIRMWARE_QUERY_TIMEOUT_S", 0.02)

    assert connection._parse_firmware_tuple("S-V1.9-0") == (1, 9, 0)
    assert connection._parse_firmware_tuple("S-V1.8-8") == (1, 8, 8)
    assert connection._parse_firmware_tuple("S-V1.7-3") == (1, 7, 3)
    assert connection._parse_firmware_tuple(-0x4AF) is None

    # Direct _detect_mit_v3 checks: V3, V2, delayed search reply, unknown/timeout, missing API.
    assert connection._detect_mit_v3(FakePiper(firmware_version="S-V1.9-0")) is True
    assert connection._detect_mit_v3(FakePiper(firmware_version="S-V1.8-8")) is True
    assert connection._detect_mit_v3(FakePiper(firmware_version="S-V1.7-3")) is False
    assert connection._detect_mit_v3(FakePiper(firmware_version=-0x4AF)) is None
    assert connection._detect_mit_v3(SimpleNamespace()) is None

    delayed_sdk = FakePiper(firmware_version=-0x4AF)
    original_search = delayed_sdk.SearchPiperFirmwareVersion

    def answer_on_search() -> None:
        original_search()
        delayed_sdk.firmware_version = "S-V1.8-8"

    monkeypatch.setattr(delayed_sdk, "SearchPiperFirmwareVersion", answer_on_search)
    assert connection._detect_mit_v3(delayed_sdk) is True
    assert delayed_sdk.firmware_searches == 1

    # Hand-verified 8-byte CAN payloads for _pack_mit_v3_joint_bytes.
    assert connection._pack_mit_v3_joint_bytes(0.0, 0.0, 0.0, 0.0, 0.0) == [
        0x7F,
        0xFF,
        0x7F,
        0xF0,
        0x00,
        0x7F,
        0xF7,
        0xFF,
    ]
    assert connection._pack_mit_v3_joint_bytes(0.25, 0.0, 0.0, 0.05, -2.5) == [
        0x82,
        0x8E,
        0x7F,
        0xF0,
        0x00,
        0x81,
        0x36,
        0xBF,
    ]
    assert connection._pack_mit_v3_joint_bytes(12.5, -45.0, 500.0, 5.0, -16.0) == [
        0xFF,
        0xFF,
        0x00,
        0x0F,
        0xFF,
        0xFF,
        0xF0,
        0x00,
    ]

    # Full V3 gravity float end-to-end against a fake V3 SDK with deterministic torques.
    sdk_v3 = FakePiper(firmware_version="S-V1.9-0", with_arm_can=True)
    gravity_cfg = PiperGravityConfig(
        torque_scale=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        torque_bias_nm=(0.0, -2.5, 1.5, -0.5, 0.25, 0.0),
        float_kd=(0.05, 0.0, 0.0, 0.0, 0.0, 0.0),
    )
    harness = rig(sdk_v3, gravity=gravity_cfg)
    wait_until(lambda: bool(harness.readings()), timeout=5.0)

    assert harness.module.set_gravity_float(True) is True
    arm_can = sdk_v3.arm_can
    assert arm_can is not None
    wait_until(lambda: len(arm_can.frames) >= 7, timeout=5.0, interval=0.01)
    assert sdk_v3.sent("JointMitCtrl") == []

    first_batch = arm_can.frames[:7]
    assert first_batch[0] == (0x151, [CAN_CONTROL, 0x06, 0x00, 0xAD, 0x00, 0x00, 0x00, 0x00])
    expected_joint_frames = [
        (0x15A, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x81, 0x37, 0xFF]),
        (0x15B, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x7F, 0xF6, 0xBF]),
        (0x15C, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x7F, 0xF8, 0xBF]),
        (0x15D, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x7F, 0xF7, 0xBF]),
        (0x15E, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x7F, 0xF8, 0x1F]),
        (0x15F, [0x7F, 0xFF, 0x7F, 0xF0, 0x00, 0x7F, 0xF7, 0xFF]),
    ]
    assert first_batch[1:] == expected_joint_frames


def test_unknown_firmware_refuses_float_retries_later_and_respects_explicit_protocol(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FIRMWARE_QUERY_TIMEOUT_S", 0.02)

    sdk = FakePiper(firmware_version=-0x4AF, with_arm_can=True)
    harness = rig(sdk)
    wait_until(lambda: bool(harness.readings()), timeout=5.0)

    before_calls = list(harness.sdk.calls)
    with pytest.raises(PiperError, match="firmware version is unknown"):
        harness.module.set_gravity_float(True)
    assert harness.module._mit_v3 is None
    assert harness.module._gravity_float is False
    assert harness.sdk.calls == before_calls
    assert sdk.arm_can is not None and sdk.arm_can.frames == []

    # Once firmware answers on a subsequent retry, auto-detection succeeds and uses V3.
    sdk.firmware_version = "S-V1.9-0"
    assert harness.module.set_gravity_float(True) is True
    assert harness.module._mit_v3 is True
    assert sdk.arm_can.frames[0][0] == 0x151
    assert sdk.sent("JointMitCtrl") == []

    # Explicit mit_protocol="v2" / "v3" bypasses firmware detection even when firmware is unknown.
    explicit_v2_sdk = FakePiper(firmware_version=-0x4AF)
    v2_harness = rig(explicit_v2_sdk, mit_protocol="v2")
    wait_until(lambda: bool(v2_harness.readings()), timeout=5.0)
    assert v2_harness.module.set_gravity_float(True) is True
    assert explicit_v2_sdk.firmware_searches == 0
    assert explicit_v2_sdk.sent("MotionCtrl_2")[-1] == (CAN_CONTROL, 0x04, 0, 0xAD)

    explicit_v3_sdk = FakePiper(firmware_version=-0x4AF, with_arm_can=True)
    v3_harness = rig(explicit_v3_sdk, mit_protocol="v3")
    wait_until(lambda: bool(v3_harness.readings()), timeout=5.0)
    assert v3_harness.module.set_gravity_float(True) is True
    assert explicit_v3_sdk.firmware_searches == 0
    assert explicit_v3_sdk.arm_can is not None
    assert explicit_v3_sdk.arm_can.frames[0][0] == 0x151


def test_first_gravity_float_firmware_wait_does_not_starve_reader_freshness(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_FIRMWARE_QUERY_TIMEOUT_S", 1.0)
    sdk = FakePiper(firmware_version=-0x4AF, with_arm_can=True)
    reads_at_search = [0]
    original_search = sdk.SearchPiperFirmwareVersion

    def on_search() -> None:
        original_search()
        reads_at_search[0] = sdk.status_reads

    def delayed_firmware_version() -> Any:
        # Require the reader thread to run _watch_status() during the firmware wait.
        if sdk.firmware_searches > 0 and sdk.status_reads >= reads_at_search[0] + 3:
            return "S-V1.9-0"
        return -0x4AF

    monkeypatch.setattr(sdk, "SearchPiperFirmwareVersion", on_search)
    monkeypatch.setattr(sdk, "GetPiperFirmwareVersion", delayed_firmware_version)

    harness = rig(sdk)
    wait_until(lambda: bool(harness.readings()), timeout=5.0, interval=0.01)

    assert harness.module.set_gravity_float(True) is True
    assert harness.module._mit_v3 is True
    assert sdk.firmware_searches == 1
    assert sdk.status_reads >= reads_at_search[0] + 3
    assert sdk.arm_can is not None
    assert sdk.arm_can.frames[0][0] == 0x151


def test_fault_stops_gravity_float_and_requires_explicit_reenable(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    # Fault-handling test; widen freshness window so slow CI thread scheduling cannot flake it.
    monkeypatch.setattr(connection, "_READING_MAX_AGE_S", 1.0)
    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0, interval=0.01)

    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0, interval=0.01)

    harness.sdk.ctrl_mode = TEACHING
    wait_until(lambda: "control mode 2" in harness.last_error(), timeout=5.0, interval=0.01)
    wait_until(lambda: not harness.module._gravity_float, timeout=5.0, interval=0.01)

    mit_count = len(harness.sdk.sent("JointMitCtrl"))
    mode_count = len(harness.sdk.sent("MotionCtrl_2"))
    reads_after_fault = harness.sdk.status_reads
    wait_until(
        lambda: harness.sdk.status_reads >= reads_after_fault + 5,
        timeout=5.0,
        interval=0.01,
    )
    assert len(harness.sdk.sent("JointMitCtrl")) == mit_count
    assert len(harness.sdk.sent("MotionCtrl_2")) == mode_count

    # Disabling float while faulted safely clears state without sending CAN commands.
    calls_before_clear_float = len(harness.sdk.calls)
    assert harness.module.set_gravity_float(False) is False
    assert len(harness.sdk.calls) == calls_before_clear_float
    with pytest.raises(PiperError, match="control mode 2"):
        harness.module.set_gravity_float(True)

    # Clearing errors does not auto-resume float until explicitly re-enabled.
    harness.module.clear_errors()
    reading_count = len(harness.readings())
    reads_after_clear = harness.sdk.status_reads
    wait_until(
        lambda: (
            harness.sdk.status_reads >= reads_after_clear + 5
            and len(harness.readings()) > reading_count
        ),
        timeout=5.0,
        interval=0.01,
    )
    assert harness.module._gravity_float is False
    assert len(harness.sdk.sent("JointMitCtrl")) == mit_count

    assert harness.module.set_gravity_float(True) is True
    wait_until(
        lambda: len(harness.sdk.sent("JointMitCtrl")) > mit_count, timeout=5.0, interval=0.01
    )


def test_halt_and_deadman_stop_gravity_float_without_deadlock(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_READING_MAX_AGE_S", 1.0)
    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0)

    # Arm deadman via a normal command, then enter float and hand-guide to a new pose.
    harness.move(joint1=0.1)
    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0)
    harness.sdk.positions = [25_000, 15_000, -10_000, 0, 0, 5_000]

    # Deadman expiry acquires _hardware_lock before calling halt() (simulating coordinator E-stop).
    harness.module._deadman_expired(harness.module._command_seq)
    assert harness.module._gravity_float is False
    assert harness.module.status().deadman_fired is True
    assert harness.sdk.sent("MotionCtrl_2")[-1] == (CAN_CONTROL, 0x01, 50, 0x00)
    assert harness.sdk.sent("JointCtrl")[-1] == (25_000, 15_000, -10_000, 0, 0, 5_000)

    mit_count = len(harness.sdk.sent("JointMitCtrl"))
    reads_after_deadman = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads_after_deadman + 5, timeout=5.0)
    assert len(harness.sdk.sent("JointMitCtrl")) == mit_count

    # Direct halt() while in gravity float also stops MIT streaming immediately.
    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) > mit_count, timeout=5.0)
    harness.module.halt()
    assert harness.module._gravity_float is False
    mit_after_halt = len(harness.sdk.sent("JointMitCtrl"))
    reads_after_halt = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads_after_halt + 5, timeout=5.0)
    assert len(harness.sdk.sent("JointMitCtrl")) == mit_after_halt


def test_post_float_hold_filter_blocks_stale_commands_past_half_second_and_keeps_gripper(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_READING_MAX_AGE_S", 1.0)
    real_monotonic = time.monotonic
    clock_offset_s = 0.0
    monkeypatch.setattr(time, "monotonic", lambda: real_monotonic() + clock_offset_s)

    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0)

    # Establish pre-float commanded pose.
    harness.move(joint1=0.1, joint2=-0.1)
    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0)

    # Hand-guide arm far away from pre-float pose, then exit float.
    moved_pose_sdk = [45_000, 30_000, -25_000, 0, 0, 15_000]
    harness.sdk.positions = list(moved_pose_sdk)
    assert harness.module.set_gravity_float(False) is False
    assert harness.sdk.sent("JointCtrl")[-1] == tuple(moved_pose_sdk)

    # Advance well past the old 0.5 s window while keeping joint readings fresh.
    clock_offset_s = 2.0
    reading_count = len(harness.readings())
    wait_until(lambda: len(harness.readings()) > reading_count, timeout=5.0)

    # Stale pre-float coordinator hold must NOT snap back or error, and gripper still goes through.
    harness.move(
        joint1=0.1,
        joint2=-0.1,
        joint3=0.0,
        joint4=0.0,
        joint5=0.0,
        joint6=0.0,
        gripper=0.05,
    )
    assert harness.module.status().last_error is None
    assert harness.sdk.sent("JointCtrl")[-1] == tuple(moved_pose_sdk)
    assert harness.sdk.sent("GripperCtrl")[-1] == (50_000, 1000, 0x01, 0)

    # A new target still far from the measured post-float pose does not release that joint.
    harness.move(joint1=0.3)
    assert harness.module.status().last_error is None
    assert harness.sdk.sent("JointCtrl")[-1] == tuple(moved_pose_sdk)
    assert 0 in harness.module._post_float_unsynced

    # Fresh targets within sync tolerance of the new pose take over cleanly and clear filter state.
    harness.move(
        joint1=0.80,
        joint2=0.54,
        joint3=-0.42,
        joint4=0.0,
        joint5=0.0,
        joint6=0.25,
    )
    assert harness.module.status().last_error is None
    assert harness.module._post_float_unsynced == set()
    assert harness.module._pre_float_cmd is None
    assert harness.module._post_float_hold is None
    expected_synced = tuple(
        round(angle * connection._SDK_PER_RAD) for angle in (0.80, 0.54, -0.42, 0.0, 0.0, 0.25)
    )
    assert harness.sdk.sent("JointCtrl")[-1] == expected_synced

    # Normal jump guard remains enforced once synced.
    wait_until(
        lambda: abs(harness.module._measured[0] - 0.80) < 0.01,
        timeout=5.0,
    )
    before_jump = len(harness.sdk.sent("JointCtrl"))
    harness.move(joint1=1.4)
    assert len(harness.sdk.sent("JointCtrl")) == before_jump
    assert "arm/joint1 told 1.400 rad" in harness.last_error()


def test_stale_feedback_refuses_and_stops_gravity_float(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0)

    # Part 1: Entering float while feedback is stale is refused without sending commands.
    harness.sdk.silent = True
    reads = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads + 2, timeout=5.0)
    real_monotonic = time.monotonic
    offset_s = 1.0
    monkeypatch.setattr(time, "monotonic", lambda: real_monotonic() + offset_s)
    before_calls = list(harness.sdk.calls)
    with pytest.raises(PiperError, match="the joints were last read .* s ago"):
        harness.module.set_gravity_float(True)
    assert harness.sdk.calls == before_calls
    assert harness.module._gravity_float is False

    # Restore fresh feedback (keep monotonic clock moving forward) and enter float.
    harness.sdk.silent = False
    reading_count = len(harness.readings())
    wait_until(lambda: len(harness.readings()) > reading_count, timeout=5.0, interval=0.01)

    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0, interval=0.01)

    # Part 2: Feedback going stale during active float stops float via emergency stop.
    joint_ctrl_before = len(harness.sdk.sent("JointCtrl"))
    harness.sdk.silent = True
    reads = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads + 2, timeout=5.0, interval=0.01)
    offset_s = 2.0
    wait_until(lambda: not harness.module._gravity_float, timeout=5.0, interval=0.01)
    wait_until(lambda: "gravity float stopped" in harness.last_error(), timeout=5.0, interval=0.01)

    assert harness.sdk.sent("MotionCtrl_1")[-1] == (0x01, 0, 0)
    assert len(harness.sdk.sent("JointCtrl")) == joint_ctrl_before
    mit_count = len(harness.sdk.sent("JointMitCtrl"))
    reads_after_stop = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads_after_stop + 5, timeout=5.0)
    assert len(harness.sdk.sent("JointMitCtrl")) == mit_count


def test_gravity_float_exit_clamps_overtravel_and_eases_smoothly_inside_model_limits(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection, "_RESET_SETTLE_S", 0.0)
    monkeypatch.setattr(connection, "_MOTORS_SETTLE_S", 0.0)
    monkeypatch.setattr(connection, "_FLOAT_EXIT_STEP_S", 0.001)
    monkeypatch.setattr(connection, "_READING_MAX_AGE_S", 1.0)

    # Use Piper-realistic limits (including joint2 >= 0, joint3 <= 0, joint5 in [-1.222, 1.222]).
    joint_limits = [
        (-2.618, 2.618),
        (0.0, 3.14),
        (-2.967, 0.0),
        (-1.745, 1.745),
        (-1.222, 1.222),
        (-2.0944, 2.0944),
    ]
    joints = [
        f'<joint name="joint{idx}" type="revolute"><parent link="link{idx - 1}"/>'
        f'<child link="link{idx}"/>'
        f'<limit lower="{lo}" upper="{hi}" velocity="3" effort="100"/></joint>'
        for idx, (lo, hi) in enumerate(joint_limits, 1)
    ]
    links = [f'<link name="link{idx}"/>' for idx in range(7)]
    urdf_path = tmp_path / "piper_limits.urdf"
    urdf_path.write_text(f'<robot name="piper">{"".join(links)}{"".join(joints)}</robot>')
    model = RobotModel.from_file(urdf_path)

    sdk = FakePiper()
    monkeypatch.setattr(connection, "_open_sdk", lambda port: sdk)
    module = PiperConnection(
        can_port=PORT,
        gripper=False,
        deadman_timeout_s=DEADMAN_S,
        model=model,
        home=(0.0, 0.5, -0.5, 0.0, 0.0, 0.0),
    )
    harness = Rig(module, sdk)
    module.start()
    try:
        wait_until(lambda: bool(harness.readings()), timeout=5.0)
        assert module.set_gravity_float(True) is True
        wait_until(lambda: len(sdk.sent("JointMitCtrl")) >= 12, timeout=5.0)

        # Simulate hand-guiding joint2 below 0.0 (-0.05 rad) and joint5 past 1.222 (1.325 rad),
        # while joint1/joint3/joint4/joint6 remain comfortably inside limits.
        overtravel_rad = [0.2, -0.05, -0.6, 0.1, 1.325, -0.3]
        sdk.positions = [round(angle * connection._SDK_PER_RAD) for angle in overtravel_rad]

        # Simulate gradual hardware convergence on JointCtrl so settle waiting is exercised too.
        original_joint_ctrl = sdk.JointCtrl
        pending_target: list[int] = list(sdk.positions)

        def lagging_joint_ctrl(*args: int) -> None:
            sdk._record("JointCtrl", *args)
            pending_target[:] = list(args)

        original_get_joints = sdk.GetArmJointMsgs

        def converging_get_joints() -> SimpleNamespace:
            # Move 50% closer to pending_target on each read.
            sdk.positions = [
                cur + round(0.5 * (tgt - cur))
                for cur, tgt in zip(sdk.positions, pending_target, strict=True)
            ]
            return original_get_joints()

        monkeypatch.setattr(sdk, "JointCtrl", lagging_joint_ctrl)
        monkeypatch.setattr(sdk, "GetArmJointMsgs", converging_get_joints)

        joint_ctrl_before = len(sdk.sent("JointCtrl"))
        mode_before = len(sdk.sent("MotionCtrl_2"))
        assert module.set_gravity_float(False) is False

        # Restore normal FakePiper behavior after exit.
        monkeypatch.setattr(sdk, "JointCtrl", original_joint_ctrl)
        monkeypatch.setattr(sdk, "GetArmJointMsgs", original_get_joints)

        # MotionCtrl_2 eased at reduced speed (20%) then restored configured speed (50%).
        exit_modes = sdk.sent("MotionCtrl_2")[mode_before:]
        assert exit_modes == [
            (CAN_CONTROL, 0x01, connection._FLOAT_EXIT_SPEED_PERCENT, 0x00),
            (CAN_CONTROL, 0x01, 50, 0x00),
        ]

        # Multiple monotonic JointCtrl waypoints moved joint2 up and joint5 down inside limits.
        exit_targets = sdk.sent("JointCtrl")[joint_ctrl_before:]
        assert len(exit_targets) >= 4
        j2_path = [cmd[1] / connection._SDK_PER_RAD for cmd in exit_targets]
        j5_path = [cmd[4] / connection._SDK_PER_RAD for cmd in exit_targets]
        assert all(b >= a for a, b in pairwise(j2_path))
        assert all(b <= a for a, b in pairwise(j5_path))

        expected_j2 = 0.0 + connection._FLOAT_EXIT_LIMIT_MARGIN_RAD
        expected_j5 = 1.222 - connection._FLOAT_EXIT_LIMIT_MARGIN_RAD
        assert j2_path[-1] == pytest.approx(expected_j2, abs=1e-3)
        assert j5_path[-1] == pytest.approx(expected_j5, abs=1e-3)

        # Final measured and post-float hold positions are strictly inside URDF limits.
        for idx, (lo, hi) in enumerate(joint_limits):
            assert lo < module._measured[idx] < hi
        assert module._measured[1] == pytest.approx(expected_j2, abs=0.02)
        assert module._measured[4] == pytest.approx(expected_j5, abs=0.02)
        assert module._post_float_hold is not None
        for idx, (lo, hi) in enumerate(joint_limits):
            assert lo < module._post_float_hold[idx] < hi

        # Immediate write after ease succeeds (fresh _measured_at) and filters stale pre-float hold.
        harness.move(joint1=0.0, joint2=0.5, joint3=-0.5, joint4=0.0, joint5=0.0, joint6=0.0)
        assert module.status().last_error is None
    finally:
        module.stop()


def test_publish_error_does_not_skip_mit_torque_updates_or_stale_float_stop(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0)
    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0)

    def broken_broadcast(_selfstream: Any, _value: Any) -> None:
        raise RuntimeError("LCM publish failed")

    monkeypatch.setattr(harness.ports["joint_state"], "broadcast", broken_broadcast)

    # Even while joint_state publication raises on every tick, MIT torque updates keep streaming.
    mit_before = len(harness.sdk.sent("JointMitCtrl"))
    wait_until(lambda: "LCM publish failed" in harness.last_error(), timeout=5.0, interval=0.01)
    wait_until(
        lambda: len(harness.sdk.sent("JointMitCtrl")) >= mit_before + 18,
        timeout=5.0,
        interval=0.01,
    )
    assert harness.module._gravity_float is True

    # If joint feedback also goes stale while publish is failing, the stale-feedback abort still fires.
    harness.sdk.silent = True
    reads = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads + 2, timeout=5.0, interval=0.01)
    real_monotonic = time.monotonic
    monkeypatch.setattr(time, "monotonic", lambda: real_monotonic() + 2.0)

    wait_until(lambda: not harness.module._gravity_float, timeout=5.0, interval=0.01)
    assert harness.sdk.sent("MotionCtrl_1")[-1] == (0x01, 0, 0)
    assert "gravity float stopped" in harness.last_error()


def test_core_read_failure_stops_gravity_float_with_emergency_stop(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    harness = rig()
    wait_until(lambda: bool(harness.readings()), timeout=5.0)
    assert harness.module.set_gravity_float(True) is True
    wait_until(lambda: len(harness.sdk.sent("JointMitCtrl")) >= 12, timeout=5.0)

    def broken_joint_read() -> Any:
        raise RuntimeError("CAN read failed")

    monkeypatch.setattr(harness.sdk, "GetArmJointMsgs", broken_joint_read)

    wait_until(lambda: not harness.module._gravity_float, timeout=5.0, interval=0.01)
    wait_until(lambda: "gravity float stopped" in harness.last_error(), timeout=5.0, interval=0.01)
    assert harness.sdk.sent("MotionCtrl_1")[-1] == (0x01, 0, 0)

    mit_count = len(harness.sdk.sent("JointMitCtrl"))
    reads_after = harness.sdk.status_reads
    wait_until(lambda: harness.sdk.status_reads >= reads_after + 5, timeout=5.0, interval=0.01)
    assert len(harness.sdk.sent("JointMitCtrl")) == mit_count
