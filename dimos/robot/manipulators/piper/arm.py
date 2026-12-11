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

"""The Piper's two drivers, over one :class:`~dimos.robot.manipulators.piper.sdk.PiperSdk`.

``PiperPositionArm`` gives the arm joint targets for its own position
controller (MOVE J) and drives its gripper. ``PiperMitArm`` is a
:class:`~dimos.control.mit.arm.MitArm`: it sends ``JointMitCtrl`` frames
(MOVE M, firmware V1.5-2 or later) with the gains and gravity torque the MIT
arm layer works out, so the arm can be calibrated.

How MIT mode drives the Piper:

- Enabling holds the arm in joint position mode; the first MIT tick then puts
  it in MIT mode, holding every joint where it is, gravity compensated.
- Every MIT tick re-sends the mode command before the six joint frames, as
  AgileX's own MIT demo does, and every reading re-sends the last tick if none
  went for a few milliseconds, so the gravity torque follows the arm.
- Each frame is turned into the motor's direction first (``PIPER_MIT_SIGNS``):
  the firmware reads some joints' frames negated against their joint angles.
- Every field is clamped into its frame's range before the SDK sees it: the
  SDK does not clamp, and a torque past 8 N m would wrap to the other sign.

Disabling, in either mode, puts the arm in its emergency stop, where it sinks
slowly: the Piper has no brakes.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import time

import numpy as np
from numpy.typing import NDArray

from dimos.control.mit.arm import MIT_KD_MAX, MIT_KP_MAX, ArmReading, MitArm
from dimos.robot.manipulators.piper.config import (
    PIPER_DOF,
    PIPER_MIT_P_MAX,
    PIPER_MIT_SIGNS,
    PIPER_MIT_V_MAX,
    PiperRobot,
)
from dimos.robot.manipulators.piper.sdk import (
    CAN_CONTROL,
    SDK_PER_M,
    PiperError,
    PiperSdk,
    SdkFactory,
    wait_for,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# MotionCtrl_2's move mode for per-joint MIT frames (MOVE M), and its MIT flag.
_MOVE_M = 0x04
_MIT_ON = 0xAD
# How fast the arm holds itself in joint position mode until the first MIT tick, in percent.
_HOLD_SPEED_PERCENT = 10
# How long the arm must keep taking commands when brought up, by mode.
_MIT_SETTLE_S = 0.5
_POSITION_SETTLE_S = 1.0
# How long the arm may still report another mode after the MIT mode command, in seconds.
_MODE_GRACE_S = 0.5
# A reading re-sends the last tick when none went for this long, in seconds: the
# connection reads at 100 Hz, so a streaming command keeps it from sending twice.
_RESEND_AFTER_S = 0.005
_READING_MAX_AGE_S = 0.1
_GRIPPER_ON = 0x01
_GRIPPER_OFF_CLEARED = 0x02
_GRIPPER_EFFORT = 1000
_HOME_SPEED_PERCENT = 30
_HOME_TOLERANCE_RAD = 0.02
_HOME_TIMEOUT_S = 15.0
_PARK_TIMEOUT_S = 4.0


class PiperPositionArm:
    """One Piper driven by its own joint position controller, and its gripper if on.

    Args:
        port: The CAN interface, e.g. "can0".
        reach: How far each joint's target may be from where it is, rad.
        speed_percent: How fast the arm moves to each target, in percent of its top speed.
        home: Where the arm moves when enabled and before it is disabled, rad;
            ``None`` to leave it where it is.
        gripper: The gripper is on: it is read and driven as the joint ``gripper``.
        sdk_factory: Opens the port with piper_sdk (``None``); tests pass a fake.
    """

    def __init__(
        self,
        port: str,
        *,
        reach: Sequence[float],
        speed_percent: int,
        home: Sequence[float] | None,
        gripper: bool,
        sdk_factory: SdkFactory | None = None,
    ) -> None:
        self._sdk = PiperSdk(port, sdk_factory)
        self._reach = list(reach)
        self._speed_percent = speed_percent
        self._home = None if home is None else list(home)
        self._gripper = gripper
        self._joints = [f"joint{i}" for i in range(1, PIPER_DOF + 1)]
        self._enabled = False
        self._faulted = False
        self._measured: list[float] = []

    def connect(self) -> None:
        self._sdk.open()

    def enable(self) -> None:
        """Bring the arm up holding where it is, turn its gripper on, and move it home."""
        self.recover()
        if self._home is not None:
            try:
                self._go_home(self._home)
            except BaseException:
                # Not enabled, so disabling does not drive on toward home: it stops the arm.
                self._enabled = False
                raise

    def recover(self) -> None:
        """Bring the arm up again, holding where it is, after a fault.

        An arm not taking commands is reset first, which turns its motors off
        for half a second: rest the arm or hold it.
        """
        self._sdk.bring_up(self._speed_percent, _POSITION_SETTLE_S)
        # So a joint target right after this has a reading to check, before the reader runs.
        self._measured = self._sdk.joints()
        if self._gripper:
            # Errors cleared, then on, at the gap it is at: after a fault as well as at start-up.
            gap = max(0, round(self._sdk.gripper() * SDK_PER_M))
            self._sdk.sdk.GripperCtrl(gap, _GRIPPER_EFFORT, _GRIPPER_OFF_CLEARED, 0)
            self._sdk.sdk.GripperCtrl(gap, _GRIPPER_EFFORT, _GRIPPER_ON, 0)
        self._enabled = True
        self._faulted = False

    def command(self, targets: Mapping[str, float]) -> None:
        """Send joint targets by joint name (rad), and the gripper's gap (m) if given.

        A joint left out stays where it is.

        Raises:
            PiperError: If the joints were last read over 0.1 s ago, or a
                target is too far from where its joint is.
        """
        if not self._enabled:
            raise PiperError("the arm is not enabled")
        angles = [targets.get(joint) for joint in self._joints]
        gripper = targets.get("gripper") if self._gripper else None
        if any(angle is not None for angle in angles):
            age = self._sdk.joints_age()
            if age > _READING_MAX_AGE_S or not self._measured:
                raise PiperError(
                    f"the joints were last read {age:.2f} s ago; joint targets need a "
                    f"reading at most {_READING_MAX_AGE_S} s old"
                )
            measured = self._measured
            full = [m if a is None else a for a, m in zip(angles, measured, strict=True)]
            self._check_jump(full, measured)
            self._sdk.send_joints(full)
        if gripper is not None:
            # Sent with every command, as AgileX's gripper demo does.
            self._sdk.sdk.GripperCtrl(round(gripper * SDK_PER_M), _GRIPPER_EFFORT, _GRIPPER_ON, 0)

    def hold(self) -> None:
        """Nothing to send: the arm finishes its last joint target, which the
        jump guard keeps close, and holds there."""

    def read(self) -> ArmReading:
        """The joints' positions, speeds and torques, then the gripper's gap if on.

        Raises:
            PiperError: Once enabled and until a fault, if the arm reports a
                problem or stopped taking commands.
            RuntimeError: If the joints or motors stopped reporting.
        """
        if self._enabled and not self._faulted:
            self._sdk.check()
        positions = self._sdk.joints()
        speeds, efforts = self._sdk.motors()
        self._measured = positions
        if self._gripper:
            return ArmReading(
                position=[*positions, self._sdk.gripper()],
                velocity=[*speeds, 0.0],
                effort=[*efforts, 0.0],
            )
        return ArmReading(position=positions, velocity=speeds, effort=efforts)

    def latch_fault(self) -> None:
        """Leave the arm holding its last target, as its own controller does, rather
        than let it sink. Until ``recover``, readings skip the status check and
        the arm is not moved home when it stops."""
        self._faulted = True

    def disable(self) -> None:
        """Move the arm home, unless it has a fault, then put it in its emergency stop."""
        try:
            if (
                self._enabled
                and self._home is not None
                and not self._faulted
                and self._sdk.taking_commands()
            ):
                self._go_home(self._home, _PARK_TIMEOUT_S)
        except Exception as error:
            logger.warning(f"Piper: the arm did not go home before stopping: {error}")
        finally:
            self._enabled = False
            self._sdk.close()

    def _go_home(self, home: list[float], timeout_s: float = _HOME_TIMEOUT_S) -> None:
        """Move the arm to ``home`` (rad) slowly, and wait until it is there.

        Raises:
            PiperError: If the arm is not there within ``timeout_s`` seconds.
        """
        self._sdk.move_j(_HOME_SPEED_PERCENT)
        self._sdk.send_joints(home)

        def there() -> bool:
            positions = self._sdk.joints()
            return all(
                abs(now - goal) <= _HOME_TOLERANCE_RAD
                for now, goal in zip(positions, home, strict=True)
            )

        if not wait_for(there, timeout_s):
            at = ", ".join(f"{angle:.3f}" for angle in self._sdk.joints())
            raise PiperError(f"the arm did not reach home within {timeout_s} s; it is at {at} rad")
        self._sdk.move_j(self._speed_percent)

    def _check_jump(self, angles: list[float], measured: list[float]) -> None:
        """Refuse joint targets (rad) too far from where the joints are now (rad)."""
        for joint, target, now, reach in zip(
            self._joints, angles, measured, self._reach, strict=True
        ):
            if abs(target - now) > reach:
                raise PiperError(
                    f"{joint} told {target:.3f} rad, {abs(target - now):.3f} rad from where it "
                    f"is; at most {reach:.3f} rad away is taken"
                )


class PiperMitArm(MitArm):
    """One Piper on one CAN port, driven joint by joint in MIT mode.

    Args:
        robot: The Piper's MIT description (``PIPER_MIT``).
        port: The CAN interface, e.g. "can0".
        sdk_factory: Opens the port with piper_sdk (``None``); tests pass a fake.
        signs: Each joint's MIT frame direction, +1 or -1, in joint order.
        teach: Float every joint for guiding by hand; needs ``teach_kd`` in ``robot``.
    """

    label = "Piper"

    def __init__(
        self,
        robot: PiperRobot,
        port: str,
        *,
        sdk_factory: SdkFactory | None = None,
        signs: Sequence[float] = PIPER_MIT_SIGNS,
        teach: bool = False,
    ) -> None:
        super().__init__(robot, teach=teach)
        if len(signs) != PIPER_DOF or any(sign not in (1.0, -1.0) for sign in signs):
            raise ValueError(f"MIT signs must be +1 or -1, one per joint: {list(signs)}")
        self._signs = [float(sign) for sign in signs]
        self._sdk = PiperSdk(port, sdk_factory)
        self._enabled = False
        # time.monotonic() of the first MIT mode command since enable, None before it.
        self._mit_since: float | None = None
        self._last_sent = float("-inf")

    def enable(self) -> None:
        """Enable as ``MitArm`` does, then send the first MIT tick at once.

        That tick puts the arm in MIT mode holding every joint where it is,
        gravity compensated, so it never waits in MIT mode for a command.
        """
        super().enable()
        self._send()

    def recover(self) -> None:
        """Open the port again if a fault closed it, and enable the arm again,
        with every live gain change and floating joint undone."""
        # The fault skipped the halt that undoes them; the arm is off, so this sends nothing.
        self.hold()
        if not self._sdk.is_open:
            self._sdk.open()
        self.enable()

    def read(self) -> ArmReading:
        """Sample every joint, and re-send the last tick if none went for a few milliseconds."""
        reading = self._sample()
        if self._active and time.monotonic() - self._last_sent >= _RESEND_AFTER_S:
            self._send()
        return reading

    def _open(self) -> None:
        self._sdk.open()

    def _energize(self) -> None:
        self._sdk.bring_up(_HOLD_SPEED_PERCENT, _MIT_SETTLE_S)
        self._enabled = True
        self._mit_since = None

    def _close(self) -> None:
        self._enabled = False
        self._sdk.close()

    def _arm_positions(self) -> NDArray[np.float64]:
        return np.asarray(self._sdk.joints(), dtype=np.float64)

    def _write(self, rows: NDArray[np.float64], grippers: Mapping[str, float]) -> None:
        """Send one MIT tick: the mode command, then a JointMitCtrl frame per joint."""
        if not self._enabled:
            raise PiperError("the arm is not enabled")
        self._check_mode()
        if self._mit_since is None:
            self._mit_since = time.monotonic()
        sdk = self._sdk.sdk
        sdk.MotionCtrl_2(CAN_CONTROL, _MOVE_M, 0, _MIT_ON)
        limits = self._torque_tables()[0]
        for motor, ((kp, kd, position, velocity, torque), sign, limit) in enumerate(
            zip(rows.tolist(), self._signs, limits.tolist(), strict=True), start=1
        ):
            sdk.JointMitCtrl(
                motor,
                _clamp(sign * position, PIPER_MIT_P_MAX),
                _clamp(sign * velocity, PIPER_MIT_V_MAX),
                min(max(kp, 0.0), MIT_KP_MAX),
                min(max(kd, 0.0), MIT_KD_MAX),
                _clamp(sign * torque, limit),
            )
        self._last_sent = time.monotonic()

    def _measure(self) -> ArmReading:
        if self._enabled:
            self._check_mode()
        positions = self._sdk.joints()
        speeds, efforts = self._sdk.motors()
        return ArmReading(position=positions, velocity=speeds, effort=efforts)

    def _check_mode(self) -> None:
        """Raise ``PiperError`` if the arm reports a problem, stopped taking commands, or
        left MIT mode a while after it was asked."""
        state = self._sdk.check()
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


def _clamp(value: float, limit: float) -> float:
    return min(max(value, -limit), limit)
