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

"""The Piper driven joint by joint in MIT mode, under the Damiao motor layer.

``PiperMitArm`` is a :class:`DamiaoArm` whose native robot is the Piper's
firmware, reached with piper_sdk, instead of Damiao motors. ``DamiaoArm`` keeps
doing everything above the wire: the gains and their calibration and live
layers, floating joints, the gravity torque of every MIT row and its clipping.
``_PiperNative`` only turns those rows into ``JointMitCtrl`` frames and the
SDK's feedback into readings, and fails a reading once the feedback stops or
the arm reports a problem, which makes the connection latch a fault and stop
the arm.

How the Piper is driven:

- Enabling resets the arm unless it already takes CAN commands (its motors go
  off for half a second: rest the arm first), turns its motors on, and holds it
  in joint position mode. The first MIT tick then puts it in MIT mode (MOVE M,
  firmware V1.5-2 or later) and holds every joint where it is, gravity
  compensated.
- Every MIT tick re-sends the mode command before the six joint frames, as
  AgileX's own MIT demo does, and every reading re-sends the last tick if none
  went for a few milliseconds, so the gravity torque follows the arm.
- Each frame is turned into the motor's direction first (``PIPER_MIT_SIGNS``):
  the firmware reads some joints' frames negated against their joint angles.
- Every field is clamped into its frame's range before the SDK sees it: the
  SDK does not clamp, and a torque past 8 N m would wrap to the other sign.
- Disabling puts the arm in its emergency stop, where it sinks slowly, never
  turns the motors off: the Piper has no brakes.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.robot.manipulators.damiao.arm import (
    MIT_KD_MAX,
    MIT_KP_MAX,
    ArmReading,
    DamiaoArm,
    PhysicalModel,
)
from dimos.robot.manipulators.damiao.robot import DamiaoProfile, DamiaoRobot
from dimos.robot.manipulators.piper.config import PIPER_MIT_SIGNS
from dimos.robot.manipulators.piper.connection import (
    _CAN_CONTROL,
    _EMERGENCY_STOP,
    _MIT_OFF,
    _MOVE_J,
    _RESET,
    _RESET_SETTLE_S,
    _SDK_PER_RAD,
    _SDK_PER_UNIT,
    PiperError,
    _open_sdk,
    _problem,
    _wait_for,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# MotionCtrl_2's move mode for per-joint MIT frames (MOVE M), and its MIT flag.
_MOVE_M = 0x04
_MIT_ON = 0xAD
# How fast the arm holds itself in joint position mode until the first MIT tick, in percent.
_HOLD_SPEED_PERCENT = 10
# A reading fails once the joints or motors have not reported for this long, in seconds:
# both report at about 200 Hz.
_FEEDBACK_MAX_AGE_S = 0.1
# How long the arm may still report another mode after the MIT mode command, in seconds.
_MODE_GRACE_S = 0.5
# Bringing the arm up: how long it must keep taking commands, and how long it may all take.
_ENABLED_SETTLE_S = 0.5
_ENABLE_TIMEOUT_S = 5.0
# How long the first feedback may take after the port opens, in seconds.
_ANSWER_TIMEOUT_S = 2.0
# A reading re-sends the last tick when none went for this long, in seconds: the
# connection reads at 100 Hz, so a streaming command keeps it from sending twice.
_RESEND_AFTER_S = 0.005

SdkFactory = Callable[[str], Any]


class _PiperNativeArm:
    """The arm group ``DamiaoArm`` drives: MIT rows in, joint states out."""

    def __init__(self, native: _PiperNative) -> None:
        self._native = native

    def set_mode(self, mode: str) -> None:
        if mode != "mit":
            raise ValueError(f"the Piper is driven in MIT mode only, not {mode!r}")

    def mit_control(self, rows: NDArray[np.float64]) -> None:
        self._native.send_mit(rows)

    def positions(self) -> NDArray[np.float64]:
        return self._native.positions()

    def velocities(self) -> NDArray[np.float64]:
        return self._native.velocities.copy()

    def torques(self) -> NDArray[np.float64]:
        return self._native.torques.copy()


class _PiperNative:
    """The Piper's firmware as the native robot ``DamiaoArm`` drives.

    Args:
        port: The CAN interface, e.g. "can0".
        profiles: Each joint's MIT frame, in joint order.
        sdk_factory: Opens ``port`` with piper_sdk and starts its reader.
        signs: Each joint's MIT frame direction, +1 or -1, in joint order.
    """

    def __init__(
        self,
        port: str,
        profiles: Sequence[DamiaoProfile],
        sdk_factory: SdkFactory,
        signs: Sequence[float] = PIPER_MIT_SIGNS,
    ) -> None:
        if len(signs) != len(profiles) or any(sign not in (1.0, -1.0) for sign in signs):
            raise ValueError(f"MIT signs must be +1 or -1, one per joint: {list(signs)}")
        self._port = port
        self._profiles = list(profiles)
        self._signs = [float(sign) for sign in signs]
        self._sdk_factory = sdk_factory
        self._sdk: Any = None
        self.arm = _PiperNativeArm(self)
        self.velocities = np.zeros(len(self._profiles))
        self.torques = np.zeros(len(self._profiles))
        # When each feedback's CAN frame time last changed: (frame time, monotonic time).
        self._heard: dict[str, tuple[float, float]] = {}
        self._enabled = False
        # Asked to stop at least once: disable puts the arm in its emergency stop.
        self._touched = False
        # time.monotonic() of the first MIT mode command since enable, None before it.
        self._mit_since: float | None = None
        self._last_positions: NDArray[np.float64] | None = None

    def __getitem__(self, name: str) -> _PiperNativeArm:
        return self.arm

    def connect(self) -> None:
        """Open the port and wait for the arm to answer."""
        try:
            sdk = self._sdk_factory(self._port)
        except ConnectionError as error:
            # The SDK's own message only names the port; the reason is the error it caught.
            raise ConnectionError(
                f"cannot open CAN port {self._port}: {error.__context__ or error}"
            ) from error
        self._sdk = sdk
        first = self._frame_times()
        if not _wait_for(
            lambda: all(now != then for now, then in zip(self._frame_times(), first, strict=True)),
            _ANSWER_TIMEOUT_S,
        ):
            self._sdk = None
            sdk.DisconnectPort()
            raise ConnectionError(f"no Piper answers on CAN port {self._port}")
        self.refresh()

    def enable(self) -> None:
        """Turn the motors on and hold the arm where it is in joint position mode.

        The arm is reset first unless it already takes CAN commands, which
        turns its motors off for half a second.

        Raises:
            PiperError: If the arm still takes no commands afterwards.
        """
        sdk = self._require()
        self._touched = True
        if not self._taking_commands():
            sdk.MotionCtrl_1(_RESET, 0, 0)
            time.sleep(_RESET_SETTLE_S)
        settled_from: float | None = None

        def settled() -> bool:
            nonlocal settled_from
            if self._taking_commands():
                settled_from = settled_from or time.monotonic()
                return time.monotonic() - settled_from >= _ENABLED_SETTLE_S
            settled_from = None
            # A mode command sent before every motor is on can be dropped (S-V1.5-8).
            if not all(sdk.GetArmEnableStatus()):
                sdk.EnablePiper()
                return False
            sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, _HOLD_SPEED_PERCENT, _MIT_OFF)
            sdk.JointCtrl(*(round(angle * _SDK_PER_RAD) for angle in self.positions()))
            return False

        if not _wait_for(settled, _ENABLE_TIMEOUT_S):
            state = sdk.GetArmStatus().arm_status
            raise PiperError(
                f"the arm takes no commands {_ENABLE_TIMEOUT_S} s on: it reports "
                f"{state.arm_status!s} in control mode {state.ctrl_mode!s}, motors on "
                f"{sdk.GetArmEnableStatus()}"
            )
        self._enabled = True
        self._mit_since = None

    def disable(self) -> None:
        """Put the arm in its emergency stop if it was ever enabled, and close the port."""
        sdk, self._sdk = self._sdk, None
        self._enabled = False
        if sdk is None:
            return
        try:
            if self._touched:
                sdk.MotionCtrl_1(_EMERGENCY_STOP, 0, 0)
        finally:
            sdk.DisconnectPort()

    def tick(self, _timeout_us: int) -> None:
        """Nothing to wait for: the SDK sends each frame at once."""

    def refresh(self) -> None:
        """Take the motors' speeds and torques, and check the arm is fine.

        Raises:
            RuntimeError: If the joints or motors stopped reporting.
            PiperError: If the arm reports a problem, stops taking commands or
                leaves MIT mode while enabled.
        """
        sdk = self._require()
        report = sdk.GetArmHighSpdInfoMsgs()
        self._check_fresh("motor", report.time_stamp)
        motors = [getattr(report, f"motor_{i}") for i in range(1, len(self._profiles) + 1)]
        self.velocities = np.asarray([m.motor_speed / _SDK_PER_UNIT for m in motors], dtype=float)
        self.torques = np.asarray([m.effort / _SDK_PER_UNIT for m in motors], dtype=float)
        self._check_status()

    def positions(self) -> NDArray[np.float64]:
        """The joints' latest positions, rad.

        Raises:
            RuntimeError: If the joints stopped reporting.
        """
        report = self._require().GetArmJointMsgs()
        self._check_fresh("joint", report.time_stamp)
        state = report.joint_state
        positions = np.asarray(
            [
                getattr(state, f"joint_{i}") / _SDK_PER_RAD
                for i in range(1, len(self._profiles) + 1)
            ],
            dtype=np.float64,
        )
        # For about 25 ms after a reset the arm reports every joint at exactly zero
        # (seen on S-V1.5-8) while it has not moved: keep the last real report.
        if not positions.any() and self._last_positions is not None:
            return self._last_positions.copy()
        self._last_positions = positions
        return positions.copy()

    def send_mit(self, rows: NDArray[np.float64]) -> None:
        """Send one MIT tick: rows of (kp, kd, position, velocity, torque), joint order."""
        sdk = self._require()
        if not self._enabled:
            raise PiperError("the arm is not enabled")
        if rows.shape != (len(self._profiles), 5) or not np.isfinite(rows).all():
            raise ValueError(f"MIT rows must be finite, {len(self._profiles)} by 5")
        self._check_status()
        if self._mit_since is None:
            self._mit_since = time.monotonic()
        sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_M, 0, _MIT_ON)
        for motor, ((kp, kd, position, velocity, torque), profile, sign) in enumerate(
            zip(rows.tolist(), self._profiles, self._signs, strict=True), start=1
        ):
            sdk.JointMitCtrl(
                motor,
                _clamp(sign * position, profile.p_max),
                _clamp(sign * velocity, profile.v_max),
                min(max(kp, 0.0), MIT_KP_MAX),
                min(max(kd, 0.0), MIT_KD_MAX),
                _clamp(sign * torque, profile.t_max),
            )

    def _require(self) -> Any:
        if self._sdk is None:
            raise RuntimeError("the Piper is disconnected")
        return self._sdk

    def _frame_times(self) -> list[float]:
        sdk = self._require()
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
            raise RuntimeError(f"the Piper's {feedback}s have not reported for {age:.2f} s")

    def _taking_commands(self) -> bool:
        """The arm takes CAN commands, with its motors on and no problem reported."""
        sdk = self._require()
        state = sdk.GetArmStatus().arm_status
        return (
            _problem(state) is None
            and state.ctrl_mode == _CAN_CONTROL
            and all(sdk.GetArmEnableStatus())
        )

    def _check_status(self) -> None:
        if not self._enabled:
            return
        sdk = self._require()
        state = sdk.GetArmStatus().arm_status
        problem = _problem(state)
        if problem is not None:
            raise PiperError(problem)
        motors = sdk.GetArmEnableStatus()
        if state.ctrl_mode != _CAN_CONTROL or not all(motors):
            raise PiperError(
                f"the arm stopped taking commands (control mode {state.ctrl_mode!s}, "
                f"motors on {motors})"
            )
        since = self._mit_since
        if (
            since is not None
            and time.monotonic() - since > _MODE_GRACE_S
            and state.mode_feed != _MOVE_M
        ):
            raise PiperError(
                f"the arm reports move mode {state.mode_feed!s}, not MIT (MOVE M), "
                f"{_MODE_GRACE_S} s after it was asked: MIT mode needs firmware V1.5-2 or later"
            )


class PiperMitArm(DamiaoArm):
    """One Piper on one CAN port, driven by ``DamiaoArm`` through piper_sdk in MIT mode.

    Args:
        robot: The Piper's data, one bus of six joints and no driven gripper,
            each motor's ``profile`` its MIT frame (see ``PIPER_MIT``).
        can_ports: The one CAN interface, e.g. ["can0"].
        teach: As for ``DamiaoArm``; needs ``teach_kd`` in ``robot``.
        sdk_factory: Opens a port with piper_sdk; tests pass a fake.
    """

    def __init__(
        self,
        robot: DamiaoRobot,
        can_ports: Sequence[str],
        *,
        teach: bool = False,
        sdk_factory: SdkFactory = _open_sdk,
    ) -> None:
        super().__init__(robot, can_ports, teach=teach)
        if len(robot.buses) != 1 or robot.grippers:
            raise ValueError("a Piper is one bus of arm joints, its gripper not driven")
        motors = robot.buses[0].arm
        missing = [motor.name for motor in motors if motor.profile is None]
        if missing:
            raise ValueError(f"Piper joints {missing} need their MIT frame as a profile")
        self._profiles = [motor.profile for motor in motors if motor.profile is not None]
        self._sdk_factory = sdk_factory
        self._last_sent = float("-inf")

    def connect(self) -> None:
        """Build the gravity model, open the port and take a first reading."""
        self._physical = PhysicalModel(
            self._robot.gravity_model,
            self._robot.arm_joint_names,
            gravity_comp=self._robot.gravity,
            inertial_overrides=self._inertial_overrides,
        )
        self._torque_tables()
        native = _PiperNative(self._ports[0], self._profiles, self._sdk_factory)
        native.connect()
        # DamiaoArm drives its native robot by duck typing.
        self._native = native  # type: ignore[assignment]
        self._arms = {self._robot.buses[0].name: native.arm}  # type: ignore[dict-item]

    def enable(self) -> None:
        """Enable as ``DamiaoArm`` does, then send the first MIT tick at once.

        That tick puts the arm in MIT mode holding every joint where it is,
        gravity compensated, so it never waits in MIT mode for a command.
        """
        super().enable()
        self._send()

    def read(self) -> ArmReading:
        """Sample every joint, and re-send the last tick if none went for a few milliseconds."""
        reading = self._sample()
        if self._active and time.monotonic() - self._last_sent >= _RESEND_AFTER_S:
            self._send()
        return reading

    def _send(self) -> None:
        super()._send()
        self._last_sent = time.monotonic()


def _clamp(value: float, limit: float) -> float:
    return min(max(value, -limit), limit)
