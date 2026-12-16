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

"""An AgileX Piper arm as a connection module, over CAN with AgileX's piper_sdk."""

from __future__ import annotations

from collections.abc import Callable
from importlib import import_module
import math
from pathlib import Path
import subprocess
import threading
import time
from typing import Any, Literal

from pydantic import Field, model_validator
from reactivex.disposable import Disposable
from typing_extensions import Self

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.connection.connection_module import (
    ConnectionConfig,
    ConnectionModule,
    Values,
)
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import SEPARATOR, Interface
from dimos.control.contract.limits import model_limit, movable_joints
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.piper.config import PIPER_DOF, piper_model
from dimos.robot.manipulators.piper.gravity import PiperGravityConfig, PiperGravityModel
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# The SDK's units: joint angles in 0.001 degrees, the gripper's gap in 0.001 mm,
# and motor speeds and torques in 0.001 rad/s and 0.001 N·m.
_SDK_PER_RAD = 180_000.0 / math.pi
_SDK_PER_M = 1_000_000.0
_SDK_PER_UNIT = 1000.0

# The arm's control modes: standby (as it powers up) and taking CAN commands.
_STANDBY = 0x00
_CAN_CONTROL = 0x01
# The arm's status when nothing is wrong.
_NORMAL = 0x00
# MotionCtrl_2's move modes: joint targets (MOVE J), and MIT pass-through (0x04 on
# firmware < S-V1.8-8, 0x06 on firmware >= S-V1.8-8).
_MOVE_J = 0x01
_MOVE_MIT_V2 = 0x04
_MOVE_MIT_V3 = 0x06
_MIT_OFF = 0x00
_MIT_ON = 0xAD
# MotionCtrl_1's emergency stop, where the motors brake the arm as it sinks
# slowly, and its reset, which clears that and the arm's errors and turns its
# motors off.
_EMERGENCY_STOP = 0x01
_RESET = 0x02
# GripperCtrl's codes: on, and off with its errors cleared.
_GRIPPER_ON = 0x01
_GRIPPER_OFF_CLEARED = 0x02
# How hard the gripper squeezes, in 0.001 N·m.
_GRIPPER_EFFORT = 1000

_READ_HZ = 100.0
# Joint targets are refused once the latest joint reading is older than this,
# in seconds: ten missed readings.
_READING_MAX_AGE_S = 10 / _READ_HZ
# The gripper is read on every 10th reading of the joints.
_GRIPPER_READ_EVERY = 10
# How long the arm has to answer, turn its motors on or clear its errors, in seconds.
_ANSWER_TIMEOUT_S = 2.0
_FIRMWARE_QUERY_TIMEOUT_S = 0.15
_POLL_S = 0.005
# How long the arm takes to reset before its motors can be turned on, in seconds.
_RESET_SETTLE_S = 0.5
# Bringing the arm up: how long every motor must stay on, and how long it may
# all take, in seconds. Just after a reset a motor can turn off again by itself.
_MOTORS_SETTLE_S = 1.0
_BRING_UP_TIMEOUT_S = 5.0
# Going home at start: how fast, in percent of the arm's top speed (as AgileX's
# demo does), how close every joint must come, in rad, and within how many seconds.
_HOME_SPEED_PERCENT = 30
_HOME_TOLERANCE_RAD = 0.02
_HOME_TIMEOUT_S = 15.0
# How long the arm may take to go home when it stops, in seconds: DimOS gives a
# module about 5 s to stop.
_PARK_TIMEOUT_S = 4.0
# Tolerance for recognizing an untouched pre-float hold vs. a fresh post-float target (rad).
_PRE_FLOAT_HOLD_TOL_RAD = 1e-4
# Maximum distance from measured pose for a post-float target to take over a joint (rad).
_POST_FLOAT_SYNC_TOL_RAD = 0.06
# Margin inside URDF limits on float exit, plus gentle inward MOVE_J ease parameters.
_FLOAT_EXIT_LIMIT_MARGIN_RAD = 0.06
_FLOAT_EXIT_SPEED_PERCENT = 20
_FLOAT_EXIT_RATE_RAD_S = 0.5
_FLOAT_EXIT_STEP_S = 0.03
_FLOAT_EXIT_TOLERANCE_RAD = 0.02
_FLOAT_EXIT_SETTLE_TIMEOUT_S = 2.0


class PiperError(RuntimeError):
    """The arm refused, or reports a problem; the message says what and why."""


class PiperConfig(ConnectionConfig):
    """Where the Piper is, and whether its gripper is on.

    Attributes:
        can_port: The CAN interface the arm is on, e.g. "can0".
        setup_can: Bring ``can_port`` up at 1 Mbit/s with ``can_setup.sh``
            before any module starts, unless it is up already. The script
            asks for sudo in the terminal.
        gripper: The gripper is on its flange. It is driven as its URDF joint
            ``gripper``, the gap between the fingers in metres.
        speed_percent: How fast the arm moves to each joint target, in percent
            of its top speed.
        home: The joint angles the arm moves to when it starts and when it
            stops, in rad, one per joint; ``None`` to leave it where it is.
        jump_limit_s: How far a joint target may be from where the joint is,
            in seconds at the joint's top speed (its URDF velocity limit). A
            target further away is refused.
        mit_protocol: MIT protocol framing for gravity float: ``"auto"`` detects
            from arm firmware (V3 for ``>= S-V1.8-8``, V2 for older), or force
            ``"v2"`` / ``"v3"`` explicitly.
    """

    can_port: str
    setup_can: bool = True
    gripper: bool = False
    source: str = "arm"
    joint_commands: dict[str, tuple[Interface, ...]] = {}
    speed_percent: int = Field(default=50, ge=1, le=100)
    gripper_effort: int = Field(default=_GRIPPER_EFFORT, ge=0, le=5000)
    home: tuple[float, ...] | None = (0.0,) * PIPER_DOF
    jump_limit_s: float = 0.1
    gravity: PiperGravityConfig = Field(default_factory=PiperGravityConfig)
    mit_protocol: Literal["auto", "v2", "v3"] = "auto"

    @model_validator(mode="after")
    def _model_from_gripper(self) -> Self:
        if self.home is not None and len(self.home) != PIPER_DOF:
            raise ValueError(f"home gives {len(self.home)} joint angles; the Piper has {PIPER_DOF}")
        if self.model is None:
            self.model = piper_model(self.gripper)
        if not self.joint_commands:
            from dimos.control.contract.limits import movable_joints

            self.joint_commands = {
                joint.name: (Interface.POSITION,) for joint in movable_joints(self.model)
            }
        return self


class PiperConnection(ConnectionModule):
    """A Piper driven over CAN at ``config.can_port``, by joint targets only.

    Joint targets come in on ``position_command`` in rad; the gripper is its
    URDF joint ``gripper`` (0 m closed, 0.07 m open). ``joint_state`` goes out
    about 100 times a second, the gripper in a message of its own. At start
    the arm is reset unless it already takes commands, its motors turned on,
    and it moves to ``config.home``. Once the arm reports a problem, or stops
    taking commands without DimOS asking (teach mode, a power cut, another
    program), it takes no command until ``clear_errors()``. Joint targets are refused while the latest joint
    reading is over 0.1 s old. Stopping moves the arm home, then puts it in
    its emergency stop, where it sinks slowly to rest.
    """

    config: PiperConfig

    position_command: In[JointState]
    joint_state: Out[JointState]

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        try:
            import_module("piper_sdk")
        except ImportError as exc:
            raise ImportError(
                f"Piper vendor SDK unavailable: {exc}. "
                "Install piper-sdk via the control extra: `uv sync --extra control`."
            ) from exc

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        prefix = f"{self.config.source}{SEPARATOR}"
        self._joints = [f"{prefix}joint{joint_index}" for joint_index in range(1, PIPER_DOF + 1)]
        self._gripper = f"{prefix}gripper" if self.config.gripper else None
        self._sdk: Any = None
        # Set when the arm reports a problem or stops taking commands; only
        # clear_errors() clears it.
        self._fault: str | None = None
        # The arm was last seen taking CAN commands with its motors on. Only
        # the reading thread touches it.
        self._ready = False
        # The joints' latest measured positions (rad), replaced whole by the
        # reading thread.
        self._measured: list[float] = []
        # time.monotonic() when _measured was read.
        self._measured_at = float("-inf")
        # How far each joint's target may be from where it is, in rad.
        self._reach: list[float] = []
        self._gravity_model = PiperGravityModel(self.config.gravity)
        # Serializes gravity-float state transitions with _read_loop MIT streaming and halt().
        # Always acquired after self._hardware_lock when both are held.
        self._float_lock = threading.RLock()
        self._gravity_float = False
        self._last_commanded: list[float] | None = None
        self._pre_float_cmd: list[float] | None = None
        self._post_float_hold: list[float] | None = None
        self._post_float_unsynced: set[int] = set()
        self._mit_v3: bool | None = (
            True
            if self.config.mit_protocol == "v3"
            else False
            if self.config.mit_protocol == "v2"
            else None
        )
        self._stop_reading = threading.Event()
        self._reader: threading.Thread | None = None

    @rpc
    def build(self) -> None:
        super().build()
        # In build, so the CAN port is up before any module starts.
        if self.config.setup_can:
            setup = Path(__file__).with_name("can_setup.sh")
            subprocess.run(["bash", str(setup), self.config.can_port], check=True)

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            Disposable(
                self.position_command.subscribe(
                    lambda msg: self.command(joint_state_to_values(msg, (Interface.POSITION,)))
                )
            )
        )
        self._reader = threading.Thread(
            target=self._read_loop, daemon=True, name="PiperConnection-read"
        )
        self._reader.start()

    @rpc
    def stop(self) -> None:
        self._stop_reading.set()
        if self._reader is not None:
            self._reader.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        super().stop()
        sdk = self._sdk
        if sdk is not None:
            if self._gravity_float:
                try:
                    with self._hardware_lock, self._float_lock:
                        if self._gravity_float and self._fault is None:
                            self._exit_gravity_float(sdk)
                        else:
                            self._gravity_float = False
                except Exception as error:
                    logger.warning(
                        f"PiperConnection: could not exit gravity float on stop: {error}"
                    )
            try:
                self._park()
            except Exception as error:
                logger.warning(f"PiperConnection: the arm did not go home before stopping: {error}")
            sdk.MotionCtrl_1(_EMERGENCY_STOP, 0, 0)
            self._sdk = None
            sdk.DisconnectPort()

    @rpc
    def set_gravity_float(self, enabled: bool) -> bool:
        """Toggle MIT-mode zero-gravity hand-guiding float (arm ``kp=0`` + gripper free-drive).

        When disabling float mode, any joint hand-guided past its model limits is
        eased smoothly back inside limits before ``MOVE_J`` position hold is
        restored so the arm locks cleanly in place. If the arm is faulted,
        disabling float clears local float state without sending commands.
        """
        want_float = bool(enabled)
        detected_mit_v3: bool | None = None
        detected_sdk: Any = None
        if want_float and self._mit_v3 is None:
            with self._hardware_lock, self._float_lock:
                sdk = self._sdk
                if sdk is None:
                    raise PiperError("not connected")
                if self._fault is not None:
                    raise PiperError(self._fault)
                if self._gravity_float:
                    return True
                self._check_reading_freshness("gravity float")
                needs_detect = self._mit_v3 is None
            if needs_detect:
                detected_mit_v3 = _detect_mit_v3(sdk)
                if detected_mit_v3 is None:
                    raise PiperError(
                        "cannot enable gravity float: arm firmware version is unknown; "
                        "retry once the arm replies or set mit_protocol='v2'/'v3'"
                    )
                detected_sdk = sdk

        with self._hardware_lock, self._float_lock:
            sdk = self._sdk
            if sdk is None:
                raise PiperError("not connected")
            if not want_float:
                if self._fault is not None:
                    self._gravity_float = False
                    return False
                if not self._gravity_float:
                    return False
                self._exit_gravity_float(sdk)
                return False
            if self._fault is not None:
                raise PiperError(self._fault)
            if self._gravity_float:
                return True
            if self._mit_v3 is None and detected_mit_v3 is not None and sdk is detected_sdk:
                self._mit_v3 = detected_mit_v3
            mit_v3 = self._mit_v3
            if mit_v3 is None:
                raise PiperError(
                    "cannot enable gravity float: arm firmware version is unknown; "
                    "retry once the arm replies or set mit_protocol='v2'/'v3'"
                )
            if mit_v3 and getattr(sdk, "_C_PiperInterface_V2__arm_can", None) is None:
                raise PiperError(
                    "cannot enable gravity float: V3 MIT framing requires raw CAN access on "
                    "piper_sdk"
                )
            self._check_reading_freshness("gravity float")
            positions = self._read_joints()[1]
            self._pre_float_cmd = (
                list(self._last_commanded)
                if self._last_commanded is not None and len(self._last_commanded) == PIPER_DOF
                else list(positions)
            )
            self._post_float_hold = None
            self._post_float_unsynced.clear()
            if self._gripper is not None:
                sdk.GripperCtrl(0, 0, 0x00, 0)
            self._send_mit_float(sdk, positions)
            self._gravity_float = True
            return True

    def _check_reading_freshness(self, purpose: str) -> None:
        """Raise ``PiperError`` if the latest joint reading is older than ``_READING_MAX_AGE_S``."""
        reading_age_s = time.monotonic() - self._measured_at
        if reading_age_s > _READING_MAX_AGE_S:
            raise PiperError(
                f"the joints were last read {reading_age_s:.2f} s ago; {purpose} needs a "
                f"reading at most {_READING_MAX_AGE_S} s old"
            )

    def _send_mit_float(self, sdk: Any, positions: list[float]) -> None:
        """Stream one MIT gravity-compensation torque frame for all 6 arm joints."""
        torques = self._gravity_model.gravity_torque(positions)
        float_kd = self.config.gravity.float_kd
        if self._mit_v3:
            _send_mit_v3_frames(sdk, positions, float_kd, [float(torque) for torque in torques])
            return
        sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_MIT_V2, 0, _MIT_ON)
        for joint_index in range(PIPER_DOF):
            sdk.JointMitCtrl(
                joint_index + 1,
                float(positions[joint_index]),
                0.0,
                0.0,
                float(float_kd[joint_index]),
                float(torques[joint_index]),
            )

    def _clamp_model_pos(self, positions: list[float]) -> list[float]:
        """Clamp joint angles slightly inside the model limits enforced by ControlCoordinator."""
        clamped = list(positions)
        for joint_index, joint in enumerate(self._joints):
            limit = self.limits.get(f"{joint}/{Interface.POSITION}")
            if limit is None:
                continue
            lower = -math.inf if limit.lo is None else float(limit.lo)
            upper = math.inf if limit.hi is None else float(limit.hi)
            span = upper - lower
            # Leave enough margin inside URDF limits so steady-state tracking error
            # never lets ControlCoordinator see a settled joint past a limit.
            margin = (
                min(_FLOAT_EXIT_LIMIT_MARGIN_RAD, 0.025 * max(0.0, span))
                if math.isfinite(span)
                else _FLOAT_EXIT_LIMIT_MARGIN_RAD
            )
            clamped[joint_index] = min(upper - margin, max(lower + margin, clamped[joint_index]))
        return clamped

    def _exit_gravity_float(self, sdk: Any) -> None:
        """Ease any over-limit joint smoothly inside model limits and restore MOVE_J hold."""
        reading_age_s = time.monotonic() - self._measured_at
        if reading_age_s > _READING_MAX_AGE_S:
            self._abort_gravity_float_locked(
                sdk,
                f"gravity float stopped: the joints were last read {reading_age_s:.2f} s ago "
                f"(max {_READING_MAX_AGE_S} s)",
            )
            return
        self._gravity_float = False
        start_heard, start_pos = self._read_joints()
        end_pos = self._clamp_model_pos(start_pos)
        max_err = max(abs(end - start) for start, end in zip(start_pos, end_pos, strict=True))
        if max_err > 1e-6:
            ease_speed = min(self.config.speed_percent, _FLOAT_EXIT_SPEED_PERCENT)
            sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, ease_speed, _MIT_OFF)
            steps = max(
                4,
                math.ceil(max(0.12, max_err / _FLOAT_EXIT_RATE_RAD_S) / _FLOAT_EXIT_STEP_S),
            )
            for step_index in range(1, steps + 1):
                alpha = step_index / steps
                target = [
                    start + alpha * (end - start)
                    for start, end in zip(start_pos, end_pos, strict=True)
                ]
                self._send_joints(target)
                if step_index < steps:
                    time.sleep(_FLOAT_EXIT_STEP_S)

            def settled() -> bool:
                positions = self._read_joints()[1]
                return all(
                    abs(now - goal) <= _FLOAT_EXIT_TOLERANCE_RAD
                    for now, goal in zip(positions, end_pos, strict=True)
                )

            if not _wait_for(settled, _FLOAT_EXIT_SETTLE_TIMEOUT_S):
                logger.warning(
                    "PiperConnection: joints did not fully settle inside model limits on float exit"
                )
            sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.config.speed_percent, _MIT_OFF)
            actual_heard, measured = self._read_joints()
            if actual_heard != start_heard:
                self._measured_at = time.monotonic()
        else:
            sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.config.speed_percent, _MIT_OFF)
            self._send_joints(end_pos)
            measured = start_pos
        if self._gripper is not None:
            gap_limit = self.limits.get(f"{self._gripper}/{Interface.POSITION}")
            max_gap_m = gap_limit.hi if gap_limit is not None and gap_limit.hi is not None else 0.07
            gap_m = min(float(max_gap_m), max(0.0, self._read_gripper()[1]))
            sdk.GripperCtrl(round(gap_m * _SDK_PER_M), self.config.gripper_effort, _GRIPPER_ON, 0)
        self._measured = measured
        if self._pre_float_cmd is not None:
            self._post_float_hold = list(measured)
            self._post_float_unsynced = {
                joint_index
                for joint_index in range(PIPER_DOF)
                if abs(measured[joint_index] - self._pre_float_cmd[joint_index])
                > _PRE_FLOAT_HOLD_TOL_RAD
            }
            if not self._post_float_unsynced:
                self._pre_float_cmd = None
                self._post_float_hold = None
        else:
            self._post_float_hold = None
            self._post_float_unsynced.clear()

    def _abort_gravity_float_locked(self, sdk: Any, reason: str) -> None:
        """Exit gravity float safely when joint feedback is stale or reading fails.

        Cannot restore ``MOVE_J`` at an unreliable pose, so drop out of MIT mode
        via emergency stop (damped brake) and stop streaming torques.
        """
        self._gravity_float = False
        self._pre_float_cmd = None
        self._post_float_hold = None
        self._post_float_unsynced.clear()
        try:
            sdk.MotionCtrl_1(_EMERGENCY_STOP, 0, 0)
        except Exception as error:
            logger.warning(
                f"PiperConnection: could not send emergency stop while aborting float: {error}"
            )
        self._report(reason)

    def _step_gravity_float(self, fresh_joints: bool, positions: list[float]) -> None:
        """Stream one MIT torque update or abort float if joint feedback has gone stale."""
        with self._hardware_lock, self._float_lock:
            if not self._gravity_float or self._sdk is None:
                return
            if self._fault is not None:
                self._gravity_float = False
                return
            reading_age_s = 0.0 if fresh_joints else time.monotonic() - self._measured_at
            if reading_age_s > _READING_MAX_AGE_S:
                self._abort_gravity_float_locked(
                    self._sdk,
                    f"gravity float stopped: the joints were last read "
                    f"{reading_age_s:.2f} s ago (max {_READING_MAX_AGE_S} s)",
                )
            else:
                self._send_mit_float(self._sdk, positions)

    @rpc
    def clear_errors(self) -> None:
        """Clear the arm's errors, turn its motors on, and let it take commands again.

        Call it once whatever stopped the arm is dealt with. An arm not taking
        commands is reset first, which turns its motors off for half a second:
        rest the arm or hold it.

        Raises:
            PiperError: If the arm still takes no commands afterwards.
        """
        with self._hardware_lock, self._float_lock:
            if self._sdk is None:
                raise PiperError("not connected")
            self._gravity_float = False
            self._pre_float_cmd = None
            self._post_float_hold = None
            self._post_float_unsynced.clear()
            self._bring_up()
            self._fault = None

    def connect(self) -> None:
        model = self.config.model
        assert model is not None, "PiperConfig fills in the model"
        prefix = f"{self.config.source}{SEPARATOR}"
        top_speeds = {
            f"{prefix}{joint.name}": model_limit(joint, Interface.VELOCITY).hi or 0.0
            for joint in movable_joints(model)
        }
        self._reach = [self.config.jump_limit_s * top_speeds[joint] for joint in self._joints]
        if self.config.home is not None:
            self._check_home(self.config.home)
        port = self.config.can_port
        try:
            sdk = _open_sdk(port)
        except ConnectionError as error:
            # The SDK's own message only names the port; the reason is the error it caught.
            raise ConnectionError(
                f"cannot open CAN port {port}: {error.__context__ or error}"
            ) from error
        try:
            self._sdk = sdk
            heard = self._report_times()
            if not _wait_for(
                lambda: all(
                    now != then for now, then in zip(self._report_times(), heard, strict=True)
                )
            ):
                raise ConnectionError(f"no Piper answers on CAN port {port}")
            self._bring_up()
            if self.config.home is not None:
                self._go_home(list(self.config.home))
            self._measured = self._read_joints()[1]
            self._measured_at = time.monotonic()
            self._last_commanded = list(self._measured)
        except Exception:
            self._sdk = None
            try:
                # Going home may have sent the arm a target: stop it before letting go of CAN.
                sdk.MotionCtrl_1(_EMERGENCY_STOP, 0, 0)
            except Exception as error:
                logger.warning(
                    f"PiperConnection: no emergency stop after the failed start: {error}"
                )
            sdk.DisconnectPort()
            raise

    def write(self, values: Values) -> None:
        with self._float_lock:
            if self._fault is not None:
                raise PiperError(self._fault)
            if self._gravity_float:
                return
            targets = [values.get(f"{joint}/{Interface.POSITION}") for joint in self._joints]
            gripper = None
            if self._gripper is not None:
                gripper = values.get(f"{self._gripper}/{Interface.POSITION}")
            if any(target is not None for target in targets):
                # Joints left out, and the jump guard, go by where the joints were last read.
                self._check_reading_freshness("joint targets")
                # A joint left out stays where it is.
                measured = self._measured
                angles = [
                    measured_angle if target is None else target
                    for target, measured_angle in zip(targets, measured, strict=True)
                ]
                newly_synced: list[int] = []
                if self._post_float_unsynced and self._post_float_hold is not None:
                    pre_float_cmd = self._pre_float_cmd
                    post_float_hold = self._post_float_hold
                    for joint_index in range(PIPER_DOF):
                        if joint_index not in self._post_float_unsynced:
                            continue
                        target = targets[joint_index]
                        if target is None:
                            angles[joint_index] = post_float_hold[joint_index]
                            continue
                        is_stale_hold = (
                            pre_float_cmd is not None
                            and abs(target - pre_float_cmd[joint_index]) <= _PRE_FLOAT_HOLD_TOL_RAD
                        )
                        if is_stale_hold:
                            angles[joint_index] = post_float_hold[joint_index]
                            continue
                        if abs(target - measured[joint_index]) <= _POST_FLOAT_SYNC_TOL_RAD:
                            newly_synced.append(joint_index)
                        else:
                            angles[joint_index] = post_float_hold[joint_index]
                self._check_jump(angles, measured)
                self._send_joints(angles)
                if newly_synced:
                    self._post_float_unsynced.difference_update(newly_synced)
                    if not self._post_float_unsynced:
                        self._pre_float_cmd = None
                        self._post_float_hold = None
                if self._last_commanded is None or len(self._last_commanded) != PIPER_DOF:
                    self._last_commanded = list(measured)
                for joint_index, target in enumerate(targets):
                    if target is not None and joint_index not in self._post_float_unsynced:
                        self._last_commanded[joint_index] = angles[joint_index]
            if gripper is not None:
                # Sent with every command, as AgileX's gripper demo does.
                self._sdk.GripperCtrl(
                    round(gripper * _SDK_PER_M), self.config.gripper_effort, _GRIPPER_ON, 0
                )

    def halt(self) -> None:
        """Stop gravity float immediately if active; otherwise hold the arm's last joint target."""
        with self._float_lock:
            if not self._gravity_float:
                return
            sdk = self._sdk
            if sdk is None or self._fault is not None:
                self._gravity_float = False
                return
            self._exit_gravity_float(sdk)

    def _bring_up(self) -> None:
        """Make the arm take joint targets, as AgileX's demos do: reset it unless
        it already takes them, turn its motors on and set its mode.

        Raises:
            PiperError: If the arm still takes no commands afterwards.
        """
        sdk = self._sdk
        if not self._taking_commands():
            # Turns the motors off for half a second.
            sdk.MotionCtrl_1(_RESET, 0, 0)
            time.sleep(_RESET_SETTLE_S)
        self._enable()
        heard = sdk.GetArmStatus().time_stamp
        settled_from: float | None = None

        def settled() -> bool:
            nonlocal settled_from
            if sdk.GetArmStatus().time_stamp != heard and self._taking_commands():
                settled_from = settled_from or time.monotonic()
                return time.monotonic() - settled_from >= _MOTORS_SETTLE_S
            settled_from = None
            # Just after a reset the arm can drop the mode command and stay in
            # standby, or turn a motor off again: ask again.
            sdk.EnablePiper()
            sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.config.speed_percent, _MIT_OFF)
            return False

        if not _wait_for(settled, _BRING_UP_TIMEOUT_S):
            state = sdk.GetArmStatus().arm_status
            raise PiperError(
                f"the arm takes no commands {_BRING_UP_TIMEOUT_S} s on: it reports "
                f"{state.arm_status!s} in control mode {state.ctrl_mode!s}, motors on "
                f"{sdk.GetArmEnableStatus()}"
            )
        self._send_joints(self._read_joints()[1])

    def _taking_commands(self) -> bool:
        """The arm takes CAN commands, with its motors on and no problem reported."""
        state = self._sdk.GetArmStatus().arm_status
        return (
            _problem(state) is None
            and state.ctrl_mode == _CAN_CONTROL
            and all(self._sdk.GetArmEnableStatus())
        )

    def _enable(self) -> None:
        """Turn the motors on, make the arm take joint targets and hold where it
        is, leaving the gripper where it is."""
        if not _wait_for(self._sdk.EnablePiper):
            raise PiperError(f"the arm's motors did not turn on within {_ANSWER_TIMEOUT_S} s")
        self._sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.config.speed_percent, _MIT_OFF)
        self._send_joints(self._read_joints()[1])
        if self._gripper is not None:
            gap = max(0, round(self._read_gripper()[1] * _SDK_PER_M))
            self._sdk.GripperCtrl(gap, self.config.gripper_effort, _GRIPPER_OFF_CLEARED, 0)
            self._sdk.GripperCtrl(gap, self.config.gripper_effort, _GRIPPER_ON, 0)

    def _park(self) -> None:
        """Move the arm home before it stops, unless it has a fault, takes no
        commands or has no home."""
        if self.config.home is None or self._fault is not None or not self._taking_commands():
            return
        self._go_home(list(self.config.home), _PARK_TIMEOUT_S)

    def _check_home(self, home: tuple[float, ...]) -> None:
        """Refuse a home (rad) outside the model's joint limits, before the arm is touched."""
        for joint, angle in zip(self._joints, home, strict=True):
            limit = self.limits[f"{joint}/{Interface.POSITION}"]
            low = -math.inf if limit.lo is None else limit.lo
            high = math.inf if limit.hi is None else limit.hi
            if not low <= angle <= high:
                raise ValueError(
                    f"home puts {joint} at {angle} rad, outside its limits {limit.lo} to {limit.hi}"
                )

    def _go_home(self, home: list[float], timeout_s: float = _HOME_TIMEOUT_S) -> None:
        """Move the arm to ``home`` (rad) slowly, and wait until it is there.

        Raises:
            PiperError: If the arm is not there within ``timeout_s`` seconds.
        """
        sdk = self._sdk
        sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, _HOME_SPEED_PERCENT, _MIT_OFF)
        self._send_joints(home)

        def there() -> bool:
            positions = self._read_joints()[1]
            return all(
                abs(now - goal) <= _HOME_TOLERANCE_RAD
                for now, goal in zip(positions, home, strict=True)
            )

        if not _wait_for(there, timeout_s):
            at = ", ".join(f"{angle:.3f}" for angle in self._read_joints()[1])
            raise PiperError(f"the arm did not reach home within {timeout_s} s; it is at {at} rad")
        sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.config.speed_percent, _MIT_OFF)

    def _send_joints(self, angles: list[float]) -> None:
        """Send one joint target, in rad per joint."""
        self._sdk.JointCtrl(*(round(angle * _SDK_PER_RAD) for angle in angles))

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

    def _watch_status(self) -> None:
        """Latch a fault once the arm reports a problem, or stops taking
        commands (out of CAN control, or its motors off) without DimOS asking."""
        with self._hardware_lock:
            if self._sdk is None:
                return
            state = self._sdk.GetArmStatus().arm_status
            motors = self._sdk.GetArmEnableStatus()
            ready = state.ctrl_mode == _CAN_CONTROL and all(motors)
            problem = _problem(state)
            if problem is None and self._ready and not ready:
                problem = (
                    f"the arm was stopped outside DimOS (control mode {state.ctrl_mode!s}, "
                    f"motors on {motors}); call clear_errors() once it is safe"
                )
            self._ready = ready
            if problem is not None and self._fault is None:
                self._fault = problem
                with self._float_lock:
                    self._gravity_float = False
                self._report(problem)

    def _report_times(self) -> list[float]:
        """When the joints, the status and the gripper (if on) last reported:
        their latest CAN frames' times."""
        times = [self._sdk.GetArmJointMsgs().time_stamp, self._sdk.GetArmStatus().time_stamp]
        if self._gripper is not None:
            times.append(self._sdk.GetArmGripperMsgs().time_stamp)
        return times

    def _read_joints(self) -> tuple[float, list[float]]:
        """When the joints last reported (the CAN frame's time), and their positions (rad)."""
        report = self._sdk.GetArmJointMsgs()
        state = report.joint_state
        positions = [getattr(state, f"joint_{i}") / _SDK_PER_RAD for i in range(1, PIPER_DOF + 1)]
        return report.time_stamp, positions

    def _read_motors(self) -> tuple[list[float], list[float]]:
        """The joint motors' speeds (rad/s) and torques (N·m)."""
        report = self._sdk.GetArmHighSpdInfoMsgs()
        motors = [getattr(report, f"motor_{i}") for i in range(1, PIPER_DOF + 1)]
        return (
            [motor.motor_speed / _SDK_PER_UNIT for motor in motors],
            [motor.effort / _SDK_PER_UNIT for motor in motors],
        )

    def _read_gripper(self) -> tuple[float, float]:
        """When the gripper last reported (the CAN frame's time), and its gap (m)."""
        report = self._sdk.GetArmGripperMsgs()
        return report.time_stamp, report.gripper_state.grippers_angle / _SDK_PER_M

    def _read_loop(self) -> None:
        period = 1.0 / _READ_HZ
        due = time.monotonic()
        count = 0
        # The CAN frame times of the last joint and gripper readings published:
        # one that has not changed is not new, and is not published again.
        joints_heard: float | None = None
        gripper_heard: float | None = None
        while not self._stop_reading.wait(max(0.0, due - time.monotonic())):
            due = max(due + period, time.monotonic())
            try:
                self._watch_status()
                heard, positions = self._read_joints()
                fresh_joints = heard != joints_heard
                if fresh_joints:
                    joints_heard = heard
                    self._measured = positions
                    self._measured_at = time.monotonic()
                if self._gravity_float:
                    self._step_gravity_float(fresh_joints, positions)
            except Exception as error:
                message = f"reading failed: {type(error).__name__}: {error}"
                if self._gravity_float:
                    with self._hardware_lock, self._float_lock:
                        if self._gravity_float and self._sdk is not None:
                            self._abort_gravity_float_locked(
                                self._sdk, f"gravity float stopped: {message}"
                            )
                        else:
                            self._gravity_float = False
                            self._report(message)
                else:
                    self._report(message)
                count += 1
                continue
            if fresh_joints:
                try:
                    speeds, efforts = self._read_motors()
                    self.joint_state.publish(
                        JointState(
                            ts=time.time(),
                            name=list(self._joints),
                            position=positions,
                            velocity=speeds,
                            effort=efforts,
                        )
                    )
                except Exception as error:
                    self._report(f"reading failed: {type(error).__name__}: {error}")
            if self._gripper is not None and count % _GRIPPER_READ_EVERY == 0:
                try:
                    heard, gap = self._read_gripper()
                    if heard != gripper_heard:
                        gripper_heard = heard
                        # The gripper reports no speed, so it has a message of its own.
                        self.joint_state.publish(
                            JointState(ts=time.time(), name=[self._gripper], position=[gap])
                        )
                except Exception as error:
                    self._report(f"reading failed: {type(error).__name__}: {error}")
            count += 1


def _open_sdk(port: str) -> Any:
    """Open CAN port ``port`` with the Piper SDK and start its reading thread."""
    # Imported here so blueprints that use this module load without the SDK installed.
    from piper_sdk import C_PiperInterface_V2

    # The SDK's bitrate check fails on serial adapters (slcan), which report 0 bps;
    # connect() checks instead that the arm answers.
    sdk = C_PiperInterface_V2(can_name=port, judge_flag=False)
    sdk.ConnectPort()
    return sdk


def _problem(state: Any) -> str | None:
    """What stops the arm taking commands, from its status report, or ``None``."""
    if state.arm_status != _NORMAL:
        return f"the arm reports {state.arm_status!s}; call clear_errors() once it is safe"
    if state.ctrl_mode not in (_STANDBY, _CAN_CONTROL):
        return (
            f"the arm is in control mode {state.ctrl_mode!s}, not taking CAN commands; "
            "call clear_errors() once it is safe"
        )
    return None


def _parse_firmware_tuple(version: Any) -> tuple[int, int, int] | None:
    """Parse a Piper firmware string like ``'S-V1.9-0'`` into ``(1, 9, 0)``."""
    if not isinstance(version, str) or "S-V" not in version:
        return None
    tail = version.split("S-V", 1)[1].strip()
    parts = [token for chunk in tail.split(".") for token in chunk.split("-") if token.isdigit()]
    if len(parts) < 3:
        return None
    return (int(parts[0]), int(parts[1]), int(parts[2]))


def _detect_mit_v3(sdk: Any) -> bool | None:
    """Detect whether connected Piper uses protocol V3 MIT framing (firmware >= S-V1.8-8).

    Returns ``True`` for confirmed V3 firmware, ``False`` for confirmed V2 firmware,
    or ``None`` when the firmware version cannot be determined.
    """
    get_firmware = getattr(sdk, "GetPiperFirmwareVersion", None)
    if not callable(get_firmware):
        return None
    parsed_version = _parse_firmware_tuple(get_firmware())
    if parsed_version is None and hasattr(sdk, "SearchPiperFirmwareVersion"):
        sdk.SearchPiperFirmwareVersion()
        deadline = time.monotonic() + _FIRMWARE_QUERY_TIMEOUT_S
        while time.monotonic() < deadline and parsed_version is None:
            time.sleep(_POLL_S)
            parsed_version = _parse_firmware_tuple(get_firmware())
    if parsed_version is None:
        return None
    return parsed_version >= (1, 8, 8)


def _float_to_uint(value: float, low: float, high: float, bits: int) -> int:
    clamped = min(high, max(low, value))
    return int((clamped - low) * float((1 << bits) - 1) / (high - low))


def _pack_mit_v3_joint_bytes(
    pos_ref: float, vel_ref: float, kp: float, kd: float, torque_ref: float
) -> list[int]:
    """Pack an 8-byte CAN frame for ``0x15A..0x15F`` matching ``C_PiperInterface_V3.JointMitCtrl``."""
    pos_uint = _float_to_uint(pos_ref, -12.5, 12.5, 16)
    vel_uint = _float_to_uint(vel_ref, -45.0, 45.0, 12)
    kp_uint = _float_to_uint(kp, 0.0, 500.0, 12)
    kd_uint = _float_to_uint(kd, -5.0, 5.0, 12)
    torque_uint = _float_to_uint(torque_ref, -16.0, 16.0, 12)
    return [
        (pos_uint >> 8) & 0xFF,
        pos_uint & 0xFF,
        (vel_uint >> 4) & 0xFF,
        ((vel_uint & 0xF) << 4) | ((kp_uint >> 8) & 0xF),
        kp_uint & 0xFF,
        (kd_uint >> 4) & 0xFF,
        ((kd_uint & 0xF) << 4) | ((torque_uint >> 8) & 0xF),
        torque_uint & 0xFF,
    ]


def _send_mit_v3_frames(
    sdk: Any,
    positions: list[float],
    float_kd: tuple[float, ...],
    torques: list[float],
) -> None:
    """Send V3 MIT ``0x151`` (``move_mode=0x06``) + ``0x15A..0x15F`` over ``piper_sdk 0.6.1``."""
    arm_can = sdk._C_PiperInterface_V2__arm_can
    arm_can.SendCanMessage(
        0x151, [_CAN_CONTROL, _MOVE_MIT_V3, 0x00, _MIT_ON, 0x00, 0x00, 0x00, 0x00]
    )
    for joint_index in range(PIPER_DOF):
        frame = _pack_mit_v3_joint_bytes(
            positions[joint_index],
            0.0,
            0.0,
            float(float_kd[joint_index]),
            torques[joint_index],
        )
        arm_can.SendCanMessage(0x15A + joint_index, frame)


def _wait_for(done: Callable[[], bool], timeout_s: float = _ANSWER_TIMEOUT_S) -> bool:
    """Ask ``done`` until it says yes, for at most ``timeout_s`` seconds; whether it did."""
    deadline = time.monotonic() + timeout_s
    while not done():
        if time.monotonic() > deadline:
            return False
        time.sleep(_POLL_S)
    return True
