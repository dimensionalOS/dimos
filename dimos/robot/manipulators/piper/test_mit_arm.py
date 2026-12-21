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

"""``PiperMitArm`` against a fake piper_sdk: MIT mode, the wire's ranges, faults and stopping."""

from __future__ import annotations

from collections.abc import Iterator
import math
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from dimos.control.calibration._offline_models import require_model
from dimos.robot.manipulators.damiao._damiao_native_test_helpers import LocalTransport
from dimos.robot.manipulators.piper import arm as piper_arm, sdk as piper_sdk
from dimos.robot.manipulators.piper.arm import PiperMitArm
from dimos.robot.manipulators.piper.config import (
    PIPER_MIT,
    PIPER_MIT_KD,
    PIPER_MIT_KP,
    PIPER_MIT_SIGNS,
)
from dimos.robot.manipulators.piper.connection import PiperConnection
from dimos.robot.manipulators.piper.sdk import PiperError

_SDK_PER_RAD = 180_000.0 / math.pi
# A pose off every joint limit, rad.
POSE = [0.1, 0.8, -0.9, 0.2, 0.3, -0.1]


class FakePiper:
    """The piper_sdk calls ``PiperMitArm`` makes, with the firmware's mode and enable state."""

    def __init__(self) -> None:
        self.positions = list(POSE)
        self.frames: list[tuple[Any, ...]] = []
        self.arm_status = 0x00
        self.ctrl_mode = 0x00
        self.mode_feed = 0x01
        self.motors_on = False
        # Whether MotionCtrl_2's MOVE M takes, as on firmware V1.5-2 or later.
        self.knows_mit = True
        # While frozen the feedback stops: every report keeps its CAN frame time.
        self.frozen = False
        self.stamp = 0.0
        # Set, the status reports alone stop, at this CAN frame time.
        self.status_stamp: float | None = None
        self.disconnected = False
        # Set, joint readings raise it, as a broken SDK might.
        self.joint_error: Exception | None = None

    def _tick(self) -> float:
        if not self.frozen:
            self.stamp += 0.005
        return self.stamp

    def ConnectPort(self) -> None:
        pass

    def DisconnectPort(self) -> None:
        self.disconnected = True

    def GetArmJointMsgs(self) -> Any:
        if self.joint_error is not None:
            raise self.joint_error
        state = SimpleNamespace(
            **{f"joint_{i + 1}": round(q * _SDK_PER_RAD) for i, q in enumerate(self.positions)}
        )
        return SimpleNamespace(time_stamp=self._tick(), joint_state=state)

    def GetArmHighSpdInfoMsgs(self) -> Any:
        motors = {
            f"motor_{i}": SimpleNamespace(motor_speed=10 * i, effort=100 * i) for i in range(1, 7)
        }
        return SimpleNamespace(time_stamp=self._tick(), **motors)

    def GetArmStatus(self) -> Any:
        state = SimpleNamespace(
            arm_status=self.arm_status, ctrl_mode=self.ctrl_mode, mode_feed=self.mode_feed
        )
        stamp = self._tick() if self.status_stamp is None else self.status_stamp
        return SimpleNamespace(time_stamp=stamp, arm_status=state)

    def GetArmEnableStatus(self) -> list[bool]:
        return [self.motors_on] * 6

    def EnablePiper(self) -> bool:
        self.frames.append(("EnablePiper",))
        self.motors_on = True
        return True

    def MotionCtrl_1(self, *args: int) -> None:
        self.frames.append(("MotionCtrl_1", *args))
        if args[0] == 0x02:
            self.arm_status, self.ctrl_mode, self.motors_on = 0x00, 0x00, False

    def MotionCtrl_2(self, ctrl_mode: int, move_mode: int, speed: int, mit: int) -> None:
        self.frames.append(("MotionCtrl_2", ctrl_mode, move_mode, speed, mit))
        self.ctrl_mode = ctrl_mode
        if move_mode != 0x04 or self.knows_mit:
            self.mode_feed = move_mode

    def JointCtrl(self, *angles: int) -> None:
        self.frames.append(("JointCtrl", *angles))

    def JointMitCtrl(self, *args: float) -> None:
        self.frames.append(("JointMitCtrl", *args))

    def mit_frames(self) -> list[tuple[Any, ...]]:
        """The last tick's six JointMitCtrl frames: (motor, position, velocity, kp, kd, torque)."""
        return [frame[1:] for frame in self.frames if frame[0] == "JointMitCtrl"][-6:]


class Clock:
    """``time.monotonic`` and ``time.sleep`` for the module under test."""

    def __init__(self) -> None:
        self.now = 1000.0

    def monotonic(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += max(seconds, 0.001)


@pytest.fixture
def clock(monkeypatch: pytest.MonkeyPatch) -> Clock:
    """Fake time: the arm and the Piper connection's wait loop both read the time module."""
    clock = Clock()
    monkeypatch.setattr(time, "monotonic", clock.monotonic)
    monkeypatch.setattr(time, "sleep", clock.sleep)
    return clock


@pytest.fixture
def piper() -> FakePiper:
    require_model(PIPER_MIT.gravity_model, "Piper with gripper")
    return FakePiper()


@pytest.fixture
def arm(piper: FakePiper, clock: Clock) -> Iterator[PiperMitArm]:
    arm = PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: piper)
    arm.connect()
    yield arm
    arm.disable()


def test_enable_holds_every_joint_where_it_is_in_mit_mode(
    arm: PiperMitArm, piper: FakePiper
) -> None:
    arm.enable()

    assert ("MotionCtrl_2", 0x01, 0x04, 0, 0xAD) in piper.frames
    frames = piper.mit_frames()
    gravity = arm.gravity()
    for (motor, position, velocity, kp, kd, torque), name, q, want_kp, want_kd, sign in zip(
        frames, arm.joint_names, POSE, PIPER_MIT_KP, PIPER_MIT_KD, PIPER_MIT_SIGNS, strict=True
    ):
        assert motor == int(name.removeprefix("joint"))
        assert position == pytest.approx(sign * q, abs=1e-5)
        assert velocity == 0.0
        assert (kp, kd) == (want_kp, want_kd)
        assert torque == pytest.approx(sign * np.clip(gravity[name], -8.0, 8.0))
    # The pose loads the arm, so the torques checked above are not all zero.
    assert max(abs(torque) for torque in gravity.values()) > 1.0


def test_the_arm_is_held_by_position_mode_until_the_first_mit_tick(
    arm: PiperMitArm, piper: FakePiper
) -> None:
    arm.enable()

    first_mit = piper.frames.index(("MotionCtrl_2", 0x01, 0x04, 0, 0xAD))
    before = piper.frames[:first_mit]
    assert ("MotionCtrl_2", 0x01, 0x01, 10, 0x00) in before
    assert any(frame[0] == "JointCtrl" for frame in before)
    assert [frame[0] for frame in piper.frames[first_mit + 1 : first_mit + 7]] == [
        "JointMitCtrl"
    ] * 6


def test_an_arm_not_taking_commands_is_reset_first(arm: PiperMitArm, piper: FakePiper) -> None:
    piper.arm_status = 0x07

    arm.enable()

    assert piper.frames[0] == ("MotionCtrl_1", 0x02, 0, 0)


def test_every_field_is_clamped_into_the_frame_before_the_sdk(
    arm: PiperMitArm, piper: FakePiper
) -> None:
    arm.enable()
    rows = np.asarray(
        [
            [600.0, -1.0, 20.0, 50.0, 9.0],
            [1.0, 6.0, -20.0, -50.0, -9.0],
            *[[1.0, 1.0, 0.0, 0.0, 0.0]] * 4,
        ]
    )

    arm._write(rows, {})

    # Joints 1 and 2 run negated: each field is turned, then clamped.
    first, second = piper.mit_frames()[:2]
    assert first == (1, -12.5, -45.0, 500.0, 0.0, -8.0)
    assert second == (2, 12.5, 45.0, 1.0, 5.0, 8.0)


def test_signs_must_be_one_per_joint_and_unit(piper: FakePiper) -> None:
    with pytest.raises(ValueError, match="MIT signs"):
        PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: piper, signs=[1.0] * 5)
    with pytest.raises(ValueError, match="MIT signs"):
        PiperMitArm(
            PIPER_MIT, "can0", sdk_factory=lambda port: piper, signs=[1.0, 0.5, 1.0, 1.0, 1.0, 1.0]
        )


def test_a_floating_joint_gets_zero_stiffness_and_keeps_its_gravity_torque(
    arm: PiperMitArm, piper: FakePiper
) -> None:
    arm.enable()

    arm.set_float("joint2", 0.5)

    _motor, _position, _velocity, kp, kd, torque = piper.mit_frames()[1]
    assert (kp, kd) == (0.0, 0.5)
    assert torque == pytest.approx(PIPER_MIT_SIGNS[1] * arm.gravity()["joint2"])


def test_recovering_from_a_fault_undoes_floating_and_live_gains(
    arm: PiperMitArm, piper: FakePiper
) -> None:
    arm.enable()
    arm.set_float("joint2", 0.5)
    arm.set_gains("joint3", 5.0, 0.5)
    # A fault turns the arm off without the halt that would undo them.
    arm.disable()

    arm.recover()

    assert arm.floating == {}
    assert piper.mit_frames()[1][3:5] == (PIPER_MIT_KP[1], PIPER_MIT_KD[1])
    assert piper.mit_frames()[2][3:5] == (PIPER_MIT_KP[2], PIPER_MIT_KD[2])


def test_a_reading_resends_the_tick_only_when_none_went_lately(
    arm: PiperMitArm, piper: FakePiper, clock: Clock
) -> None:
    arm.enable()
    sent = len(piper.frames)

    arm.read()
    assert len(piper.frames) == sent
    clock.now += 0.01
    arm.read()
    assert len([f for f in piper.frames[sent:] if f[0] == "JointMitCtrl"]) == 6


def test_a_reading_reports_positions_speeds_and_torques(arm: PiperMitArm, piper: FakePiper) -> None:
    arm.enable()

    reading = arm.read()

    assert reading.position == pytest.approx(POSE, abs=1e-5)
    assert reading.velocity == pytest.approx([0.01 * i for i in range(1, 7)])
    assert reading.effort == pytest.approx([0.1 * i for i in range(1, 7)])


def test_an_all_zero_report_just_after_a_reset_keeps_the_last_positions(
    arm: PiperMitArm, piper: FakePiper, clock: Clock, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(piper_sdk, "_RESET_SETTLE_S", 0.0)
    monkeypatch.setattr(piper_arm, "_MIT_SETTLE_S", 0.0)
    arm.enable()
    assert piper.frames[0] == ("MotionCtrl_1", 0x02, 0, 0)
    piper.positions = [0.0] * 6

    assert arm.read().position == pytest.approx(POSE, abs=1e-5)
    piper.positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.01]
    assert arm.read().position[5] == pytest.approx(0.01, abs=1e-5)
    # Long after the reset, every joint at zero is where the arm is.
    clock.now += 1.0
    piper.positions = [0.0] * 6
    assert arm.read().position == [0.0] * 6


def test_an_all_zero_report_as_the_arm_comes_back_from_a_reset_is_not_a_target(
    piper: FakePiper, clock: Clock
) -> None:
    """With the real settle time: the glitch window runs from when readings resume."""

    class Glitchy(FakePiper):
        zero_until = 0.0

        def MotionCtrl_1(self, *args: int) -> None:
            super().MotionCtrl_1(*args)
            if args[0] == 0x02:
                self.zero_until = time.monotonic() + 0.55

        def GetArmJointMsgs(self) -> Any:
            real = self.positions
            if time.monotonic() < self.zero_until:
                self.positions = [0.0] * 6
            try:
                return super().GetArmJointMsgs()
            finally:
                self.positions = real

    glitchy = Glitchy()
    glitchy_arm = PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: glitchy)
    glitchy_arm.connect()
    try:
        glitchy_arm.enable()
        held = [frame[1:] for frame in glitchy.frames if frame[0] == "JointCtrl"]
        assert held
        assert all(any(angles) for angles in held)
    finally:
        glitchy_arm.disable()


def test_a_reading_fails_once_the_feedback_stops(
    arm: PiperMitArm, piper: FakePiper, clock: Clock
) -> None:
    arm.enable()
    piper.frozen = True
    arm.read()

    clock.now += 0.2
    with pytest.raises(RuntimeError, match="has sent no"):
        arm.read()


def test_a_reading_fails_once_the_status_reports_stop_alone(
    arm: PiperMitArm, piper: FakePiper, clock: Clock
) -> None:
    arm.enable()
    piper.status_stamp = piper.stamp
    arm.read()

    clock.now += 0.2
    with pytest.raises(RuntimeError, match="sent no status reports"):
        arm.read()


def test_a_reading_fails_once_the_arm_reports_a_problem(arm: PiperMitArm, piper: FakePiper) -> None:
    arm.enable()
    piper.arm_status = 0x02

    with pytest.raises(PiperError, match="reports"):
        arm.read()


def test_firmware_without_mit_mode_fails_after_the_grace(
    arm: PiperMitArm, piper: FakePiper, clock: Clock
) -> None:
    piper.knows_mit = False
    arm.enable()

    clock.now += 1.0
    with pytest.raises(PiperError, match="firmware V1.5-2"):
        arm.command({"joint1": POSE[0]})


def test_disabling_puts_the_arm_in_its_emergency_stop_only_once_enabled(
    piper: FakePiper, clock: Clock
) -> None:
    connected = PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: piper)
    connected.connect()
    connected.disable()
    assert piper.disconnected and not any(f[0] == "MotionCtrl_1" for f in piper.frames)

    again = FakePiper()
    enabled = PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: again)
    enabled.connect()
    enabled.enable()
    enabled.disable()
    assert again.frames[-1] == ("MotionCtrl_1", 0x01, 0, 0) and again.disconnected


def test_no_answer_on_the_port_fails_connect(piper: FakePiper, clock: Clock) -> None:
    piper.frozen = True
    arm = PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: piper)

    with pytest.raises(ConnectionError, match="no Piper answers"):
        arm.connect()
    assert piper.disconnected


def test_a_failure_while_waiting_for_an_answer_closes_the_port(
    piper: FakePiper, clock: Clock
) -> None:
    piper.joint_error = OSError("bus gone")
    arm = PiperMitArm(PIPER_MIT, "can0", sdk_factory=lambda port: piper)

    with pytest.raises(OSError, match="bus gone"):
        arm.connect()
    assert piper.disconnected


def test_the_frame_sets_the_torque_resolution_and_rating() -> None:
    joint2 = PIPER_MIT.mit_joints()[1]

    assert joint2.torque_limit_nm == 8.0
    assert joint2.torque_resolution_nm == pytest.approx(16.0 / 255)
    assert joint2.rated_torque_nm == 6.0


def test_the_connection_in_mit_mode_drives_a_piper_mit_arm_and_serves_get_config(
    piper: FakePiper, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(piper_sdk, "open_sdk", lambda port: piper)
    monkeypatch.setattr(piper_sdk, "_RESET_SETTLE_S", 0.0)
    monkeypatch.setattr(piper_arm, "_MIT_SETTLE_S", 0.0)
    module = PiperConnection(can_port="can0", mit=True, calibration="off", deadman_timeout_s=5.0)
    module.set_transport("position_command", LocalTransport())
    module.set_transport("joint_state", LocalTransport())
    try:
        module.start()
        assert isinstance(module._arm, PiperMitArm)
        assert ("MotionCtrl_2", 0x01, 0x04, 0, 0xAD) in piper.frames
        state = module.get_config()
        assert list(state) == ["piper"]
        assert state["piper"]["gains"]["joint1"] == {"kp": PIPER_MIT_KP[0], "kd": PIPER_MIT_KD[0]}
    finally:
        module.stop()
    assert piper.frames[-1] == ("MotionCtrl_1", 0x01, 0, 0) and piper.disconnected
