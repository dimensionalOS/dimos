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

"""The Piper's firmware through AgileX's piper_sdk, as both of its modes drive it.

``PiperSdk`` opens a CAN port, brings the arm up in joint position mode, reads
its joints, motors and gripper, and checks its status and that its feedback
keeps coming. The joint position driver and the MIT driver
(:mod:`dimos.robot.manipulators.piper.arm`) send their own commands through it.
"""

from __future__ import annotations

from collections.abc import Callable
import math
import time
from typing import Any

from dimos.robot.manipulators.piper.config import PIPER_DOF

SDK_PER_RAD = 180_000.0 / math.pi
SDK_PER_M = 1_000_000.0
SDK_PER_UNIT = 1000.0

STANDBY = 0x00
CAN_CONTROL = 0x01
NORMAL = 0x00
MOVE_J = 0x01
MIT_OFF = 0x00
EMERGENCY_STOP = 0x01
RESET = 0x02

# How long the first feedback may take after the port opens, in seconds.
_ANSWER_TIMEOUT_S = 2.0
_POLL_S = 0.005
_RESET_SETTLE_S = 0.5
_BRING_UP_TIMEOUT_S = 5.0
# A feedback is stale once its CAN frame time has not changed for this long, in seconds:
# the joints and motors report at about 200 Hz.
_FEEDBACK_MAX_AGE_S = 0.1
# How long after a reset an all-zero joint report is taken for the firmware's glitch, in seconds.
_ZERO_GLITCH_S = 0.1

SdkFactory = Callable[[str], Any]


class PiperError(RuntimeError):
    """The arm refused, or reports a problem; the message says what and why."""


def open_sdk(port: str) -> Any:
    """Open CAN port ``port`` with the Piper SDK and start its reading thread."""
    # Imported here so blueprints that use this module load without the SDK installed.
    from piper_sdk import C_PiperInterface_V2

    # The SDK's bitrate check fails on serial adapters (slcan), which report 0 bps;
    # PiperSdk.open checks instead that the arm answers.
    sdk = C_PiperInterface_V2(can_name=port, judge_flag=False)
    sdk.ConnectPort()
    return sdk


class PiperSdk:
    """One Piper on one CAN port.

    Args:
        port: The CAN interface, e.g. "can0".
        sdk_factory: Opens ``port`` with piper_sdk and starts its reader; ``None``
            for :func:`open_sdk`. Tests pass a fake.
    """

    def __init__(self, port: str, sdk_factory: SdkFactory | None = None) -> None:
        self.port = port
        self._sdk_factory = sdk_factory
        self._sdk: Any = None
        # When each feedback's CAN frame time last changed: (frame time, monotonic time).
        self._heard: dict[str, tuple[float, float]] = {}
        self._last_positions: list[float] | None = None
        self._reset_at = float("-inf")
        # The arm took commands at the last check: a later check that finds it not is a fault.
        self._ready = False
        # Brought up at least once: closing puts the arm in its emergency stop.
        self._touched = False

    @property
    def sdk(self) -> Any:
        """The open piper_sdk interface."""
        if self._sdk is None:
            raise RuntimeError("the Piper is disconnected")
        return self._sdk

    @property
    def is_open(self) -> bool:
        """The port is open."""
        return self._sdk is not None

    def open(self) -> None:
        """Open the port and wait for the arm to answer."""
        try:
            sdk = (self._sdk_factory or open_sdk)(self.port)
        except ConnectionError as error:
            # The SDK's own message only names the port; the reason is the error it caught.
            raise ConnectionError(
                f"cannot open CAN port {self.port}: {error.__context__ or error}"
            ) from error
        self._sdk = sdk
        try:
            first = self._frame_times()
            if not wait_for(
                lambda: all(
                    now != then for now, then in zip(self._frame_times(), first, strict=True)
                ),
                _ANSWER_TIMEOUT_S,
            ):
                raise ConnectionError(f"no Piper answers on CAN port {self.port}")
        except BaseException:
            self._sdk = None
            sdk.DisconnectPort()
            raise

    def close(self) -> None:
        """Put the arm in its emergency stop if it was ever brought up, and close the port.

        The emergency stop lets the arm sink slowly; the Piper has no brakes.
        """
        sdk, self._sdk = self._sdk, None
        self._ready = False
        if sdk is None:
            return
        try:
            if self._touched:
                sdk.MotionCtrl_1(EMERGENCY_STOP, 0, 0)
        finally:
            sdk.DisconnectPort()

    def taking_commands(self) -> bool:
        """The arm takes CAN commands, with its motors on and no problem reported."""
        state = self.sdk.GetArmStatus().arm_status
        return (
            _problem(state) is None
            and state.ctrl_mode == CAN_CONTROL
            and all(self.sdk.GetArmEnableStatus())
        )

    def bring_up(self, speed_percent: int, settle_s: float) -> None:
        """Make the arm take joint targets, holding where it is, as AgileX's demos do.

        The arm is reset first unless it takes commands already, which turns
        its motors off for half a second: rest it or hold it. Then its motors
        are turned on until it has taken commands for ``settle_s``. It always
        ends in joint position mode at ``speed_percent``, even if it took
        commands already, so no earlier program's mode or speed stays.

        Raises:
            PiperError: If the arm still takes no commands afterwards.
        """
        sdk = self.sdk
        self._touched = True
        if not self.taking_commands():
            try:
                # Where the arm is before the reset: what a zero report just after it gives way to.
                self.joints()
            except RuntimeError:
                pass
            sdk.MotionCtrl_1(RESET, 0, 0)
            time.sleep(_RESET_SETTLE_S)
            # The glitch is measured from when the readings resume, not from the reset.
            self._reset_at = time.monotonic()
        settled_from: float | None = None

        def settled() -> bool:
            nonlocal settled_from
            if self.taking_commands():
                settled_from = settled_from or time.monotonic()
                return time.monotonic() - settled_from >= settle_s
            settled_from = None
            # A mode command sent before every motor is on can be dropped (S-V1.5-8).
            if not all(sdk.GetArmEnableStatus()):
                sdk.EnablePiper()
                return False
            self.move_j(speed_percent)
            self.send_joints(self.joints())
            return False

        if not wait_for(settled, _BRING_UP_TIMEOUT_S):
            state = sdk.GetArmStatus().arm_status
            raise PiperError(
                f"the arm takes no commands {_BRING_UP_TIMEOUT_S} s on: it reports "
                f"{state.arm_status!s} in control mode {state.ctrl_mode!s}, motors on "
                f"{sdk.GetArmEnableStatus()}"
            )
        self.move_j(speed_percent)
        self.send_joints(self.joints())
        self._ready = True

    def check(self) -> Any:
        """The arm's status report, once it is fine.

        Raises:
            PiperError: If the arm reports a problem, or stopped taking
                commands (out of CAN control, or its motors off) since it last did.
        """
        sdk = self.sdk
        report = sdk.GetArmStatus()
        self._check_fresh("status reports", report.time_stamp)
        state = report.arm_status
        problem = _problem(state)
        if problem is not None:
            self._ready = False
            raise PiperError(problem)
        motors = sdk.GetArmEnableStatus()
        ready = state.ctrl_mode == CAN_CONTROL and all(motors)
        if self._ready and not ready:
            self._ready = False
            raise PiperError(
                f"the arm was stopped outside DimOS (control mode {state.ctrl_mode!s}, "
                f"motors on {motors}); call clear_errors() once it is safe"
            )
        self._ready = ready
        return state

    def joints(self) -> list[float]:
        """The joints' latest positions, rad.

        Raises:
            RuntimeError: If the joints stopped reporting.
        """
        report = self.sdk.GetArmJointMsgs()
        self._check_fresh("joint readings", report.time_stamp)
        state = report.joint_state
        positions = [getattr(state, f"joint_{i}") / SDK_PER_RAD for i in range(1, PIPER_DOF + 1)]
        # For about 25 ms after a reset the arm reports every joint at exactly zero
        # (seen on S-V1.5-8) while it has not moved: keep the last real report.
        glitch = time.monotonic() - self._reset_at < _ZERO_GLITCH_S
        if glitch and not any(positions) and self._last_positions is not None:
            return list(self._last_positions)
        self._last_positions = positions
        return list(positions)

    def joints_age(self) -> float:
        """How long since the joints last reported, in seconds."""
        heard = self._heard.get("joint readings")
        return math.inf if heard is None else time.monotonic() - heard[1]

    def motors(self) -> tuple[list[float], list[float]]:
        """The joint motors' speeds (rad/s) and torques (N m).

        Raises:
            RuntimeError: If the motors stopped reporting.
        """
        report = self.sdk.GetArmHighSpdInfoMsgs()
        self._check_fresh("motor readings", report.time_stamp)
        motors = [getattr(report, f"motor_{i}") for i in range(1, PIPER_DOF + 1)]
        return (
            [motor.motor_speed / SDK_PER_UNIT for motor in motors],
            [motor.effort / SDK_PER_UNIT for motor in motors],
        )

    def gripper(self) -> float:
        """The gripper's gap, m."""
        return float(self.sdk.GetArmGripperMsgs().gripper_state.grippers_angle) / SDK_PER_M

    def move_j(self, speed_percent: int) -> None:
        """Put the arm in joint position mode (MOVE J) at ``speed_percent`` of its top speed."""
        self.sdk.MotionCtrl_2(CAN_CONTROL, MOVE_J, speed_percent, MIT_OFF)

    def send_joints(self, angles: list[float]) -> None:
        """Send one joint target, in rad per joint."""
        self.sdk.JointCtrl(*(round(angle * SDK_PER_RAD) for angle in angles))

    def _frame_times(self) -> list[float]:
        sdk = self.sdk
        return [
            sdk.GetArmJointMsgs().time_stamp,
            sdk.GetArmHighSpdInfoMsgs().time_stamp,
            sdk.GetArmStatus().time_stamp,
        ]

    def _check_fresh(self, feedback: str, stamp: float) -> None:
        now = time.monotonic()
        heard = self._heard.get(feedback)
        if heard is None or heard[0] != stamp:
            self._heard[feedback] = (stamp, now)
            return
        age = now - heard[1]
        if age > _FEEDBACK_MAX_AGE_S:
            raise RuntimeError(f"the Piper has sent no {feedback} for {age:.2f} s")


def _problem(state: Any) -> str | None:
    """What stops the arm taking commands, from its status report, or ``None``."""
    if state.arm_status != NORMAL:
        return f"the arm reports {state.arm_status!s}; call clear_errors() once it is safe"
    if state.ctrl_mode not in (STANDBY, CAN_CONTROL):
        return (
            f"the arm is in control mode {state.ctrl_mode!s}, not taking CAN commands; "
            "call clear_errors() once it is safe"
        )
    return None


def wait_for(done: Callable[[], bool], timeout_s: float) -> bool:
    """Ask ``done`` until it says yes, for at most ``timeout_s`` seconds; whether it did."""
    deadline = time.monotonic() + timeout_s
    while not done():
        if time.monotonic() > deadline:
            return False
        time.sleep(_POLL_S)
    return True
