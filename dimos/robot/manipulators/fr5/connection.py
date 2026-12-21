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

"""FR5 v6 with the matching FAIRINO Linux Python SDK cached by DimOS."""

from __future__ import annotations

from hashlib import sha256
import ipaddress
import math
from pathlib import Path
from queue import Empty, SimpleQueue
import re
from tempfile import TemporaryDirectory
import threading
import time
from types import ModuleType
from typing import Any, Literal, Protocol
import xmlrpc.client

from pydantic import Field, field_validator, model_validator
from reactivex.disposable import Disposable
import requests
from typing_extensions import Self

from dimos.constants import CACHE_DIR, DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.connection.connection_module import ConnectionConfig, ConnectionModule, Values
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import model_limit, movable_joints
from dimos.core.core import rpc
from dimos.core.global_config import global_config
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.manipulators.fr5.cnde import install_cnde_reader
from dimos.robot.manipulators.fr5.config import (
    FR5_JOINT_NAMES,
    FR5_MAX_JOINT_VELOCITY_RAD_S,
    fr5_coordinator_connection,
)
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

SERVO_PERIOD_S = 0.008
LINK_TIMEOUT_S = 0.1
# Codes the controller shows in its fault fields without stopping the arm or
# needing a reset. It flags 10/0 on and off while the wrist sits at j5 = 0,
# stays enabled, answers GetRobotErrorCode with 0/0, and moves away normally.
_NOTICES = {(10, 0): "a singular pose"}
_NOTICE_LOG_INTERVAL_S = 5.0
FR5_DEFAULT_IP = "192.168.58.2"
_SERVO_START = 689
_SERVO_END = 690
_SERVO_J = 376
_SERVO_END_TIMEOUT_S = 1.0
_SDK_RPC_PORT = 20003
_WEBAPP_VERSION = "3.9.5"
_SDK_TAG = "v2.2.5_robot_v3.9.5"
# The driver patches this SDK's private CNDE and UDP clients.
_SDK_URL = (
    "https://raw.githubusercontent.com/FAIR-INNOVATION/fairino-python-sdk/"
    "be272581c2ab65f6577f13ee7d0f676c89ab7a25/linux/fairino/Robot.py"
)
_SDK_SOURCE_SHA256 = "8dd4ec225a6d1cf149a149c6fdf09e112a5d6fd989426702997bd9cc38252da0"


# What to do about a fault, by its main code.
_FAULT_CAUSES = {
    3: ": a joint is past its soft limit; drag it back into range",
    4: ": collision; move the arm clear of it",
    8: ": the gripper, or another device on the tool end",
}
# After clear_errors(), the arm must report itself clear for _STEADY_S on end,
# within _SETTLE_S, before it takes commands again.
_STEADY_S = 0.5
_SETTLE_S = 3.0
_RPC_TIMEOUT_S = 2.0
_GRIPPER_RESET_DELAY_S = 1.0
_GRIPPER_ACTIVATION_TIMEOUT_S = 15.0
_GRIPPER_RETRY_CODES = frozenset({73, 203})


class FR5CommanderSpec(Spec, Protocol):
    """Whatever commands the arm, e.g. a ``ControlCoordinator``."""

    def set_estop(self, estopped: bool) -> bool: ...


class FR5ConnectionConfig(ConnectionConfig):
    """Where the FR5 is.

    Attributes:
        ip: The controller's IP address; FAIRINO ships it as 192.168.58.2.
        source: Always "arm": the driver names the joints ``arm/j1`` ... ``arm/j6``.
        jump_limit_s: How far a joint target may be from where the joint is,
            in seconds at the joint's top speed (its URDF velocity limit).
    """

    ip: str = FR5_DEFAULT_IP
    source: Literal["arm"] = "arm"
    joint_commands: dict[str, tuple[Interface, ...]] = {}
    jump_limit_s: float = LINK_TIMEOUT_S
    gripper: bool = False
    gripper_index: int = Field(default=1, ge=1, le=16)
    gripper_type: int = Field(default=0, ge=0, le=1, description="0 parallel, 1 rotary")
    gripper_speed_pct: int = Field(default=100, ge=0, le=100)
    gripper_force_pct: int = Field(default=20, ge=0, le=100)
    gripper_timeout_ms: int = Field(default=10000, ge=0, le=30000)

    @field_validator("ip")
    @classmethod
    def _ip_is_an_address(cls, ip: str) -> str:
        ipaddress.ip_address(ip)
        return ip

    @model_validator(mode="after")
    def _defaults(self) -> Self:
        declaration = fr5_coordinator_connection()
        if self.model is None:
            self.model = declaration.model
        if not self.joint_commands:
            self.joint_commands = declaration.joint_commands
        return self


class FR5Connection(ConnectionModule):
    """A six-joint FR5 streamed joint targets with ServoJ every 8 ms.

    A servo session starts with the first command and ends on ``halt``, e.g.
    when commands stop; the next command starts a new one. Stale feedback, a
    fault, a safety stop, a disabled arm, a target too far from the measured
    position, or a refused UDP command ends the session, and the arm takes no
    command until ``clear_errors()``; its joints are still reported. An arm in
    such a state at start-up starts the same way. A target further ahead than
    the joint's top speed covers in one period is approached one such step per
    ServoJ. The controller's singular-pose notice is logged and ends nothing.

    When ``gripper`` is enabled, a dedicated worker serializes and coalesces
    ``tool_opening`` commands, pauses any active ServoJ session before calling
    ``ActGripper`` / ``MoveGripper`` (non-blocking, confirmed on CNDE), and
    lets the next arm command resume ServoJ cleanly once the jaw finishes.
    """

    config: FR5ConnectionConfig
    # Set by the blueprint when it has a coordinator.
    _commander: FR5CommanderSpec | None = None
    position_command: In[JointState]
    tool_opening: In[Float32]
    joint_state: Out[JointState]
    tool_opening_state: Out[Float32]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sdk: Any = None
        # Per joint, in rad: how far one ServoJ step, and a target from the
        # measured position, may go.
        self._step_limits: list[float] = []
        self._reach: list[float] = []
        # The newest CNDE sample.
        self._state: Any = None
        self._measured: list[float] = []
        self._measured_at = 0.0
        self._feedback_stamp: tuple[int, int] | None = None
        self._last_target: list[float] = []
        self._started_servo = False
        # The UDP frame and command awaiting its reply (stop-and-wait flow control).
        self._pending: tuple[int, int] | None = None
        self._replies: SimpleQueue[tuple[int, int, str]] = SimpleQueue()
        self._fault: str | None = None
        self._notice_logged_at = float("-inf")
        self._stop_reader = threading.Event()
        self._reader: threading.Thread | None = None
        self._gripper_feedback = threading.Condition(self._hardware_lock)
        self._gripper_request: Float32 | None = None
        self._gripper_busy = False
        self._gripper_estopped = False
        self._gripper_worker: threading.Thread | None = None
        # The opening last published, and when.
        self._jaw_sent: tuple[float, float] | None = None

    def connect(self) -> None:
        if global_config.simulation:
            raise ValueError("FR5Connection requires hardware and cannot run with --simulation")
        assert self.config.model is not None
        joints = movable_joints(self.config.model)
        if tuple(joint.name for joint in joints) != FR5_JOINT_NAMES:
            raise ValueError(f"FR5Connection drives the joints {', '.join(FR5_JOINT_NAMES)}")
        speeds = [model_limit(joint, Interface.VELOCITY).hi or 0.0 for joint in joints]
        self._step_limits = [
            min(speed, FR5_MAX_JOINT_VELOCITY_RAD_S) * SERVO_PERIOD_S for speed in speeds
        ]
        self._reach = [speed * self.config.jump_limit_s for speed in speeds]
        sdk = self._sdk = _open_sdk(self.config.ip, gripper=self.config.gripper)
        try:
            if not sdk.is_connect:
                raise ConnectionError(f"FR5 SDK could not connect to {self.config.ip}")
            sdk.SetUDPCmdRpyCallback(self._reply)
            started = time.monotonic()
            while not (self._read_state() and self._measured_at > started):
                if time.monotonic() - started >= 1.0:
                    raise ConnectionError("FR5 has no fresh joint feedback")
                time.sleep(SERVO_PERIOD_S)
            # An arm that is stopped or has a fault still starts, reporting its
            # joints, and takes commands after clear_errors().
            try:
                self._check_state()
            except RuntimeError as error:
                self._latch(error)
                self._report(self._fault or "")
        except Exception:
            self._close_sdk()
            raise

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
        if self.config.gripper:
            self.register_disposable(Disposable(self.tool_opening.subscribe(self._on_tool_opening)))
            self._gripper_worker = threading.Thread(
                target=self._gripper_loop, name="FR5 gripper", daemon=True
            )
            self._gripper_worker.start()
        self._reader = threading.Thread(target=self._read_loop, name="FR5 feedback", daemon=True)
        self._reader.start()

    def _on_tool_opening(self, opening: Float32) -> None:
        with self._gripper_feedback:
            if self._gripper_estopped:
                return
            self._gripper_request = opening
            self._gripper_feedback.notify_all()

    @rpc
    def set_gripper_estop(self, estopped: bool) -> None:
        """Drop the gripper's work and take no more, or take commands again."""
        with self._hardware_lock:
            self._gripper_estopped = estopped
            self._gripper_request = None

    def _gripper_loop(self) -> None:
        while not self._stop_reader.is_set():
            with self._gripper_feedback:
                self._gripper_feedback.wait_for(
                    lambda: self._stop_reader.is_set() or self._gripper_request is not None
                )
                if self._stop_reader.is_set():
                    return
                opening = self._gripper_request
                assert opening is not None
                self._gripper_request = None
                self._gripper_busy = True
            try:
                self._drive_gripper(opening)
            finally:
                with self._gripper_feedback:
                    if self._gripper_request is None or self._stop_reader.is_set():
                        self._gripper_busy = False

    def _check_gripper_ready(self) -> None:
        if not self._connected or self._stop_reader.is_set():
            raise RuntimeError("FR5 is stopped")
        if self._gripper_estopped:
            raise RuntimeError("emergency stop")
        # Take a sample the reader has not got to yet, so that a late reader
        # is not mistaken for stale feedback.
        self._poll_state()
        if self._fault is not None:
            raise RuntimeError(self._fault)
        if time.monotonic() - self._measured_at > LINK_TIMEOUT_S:
            raise ConnectionError("FR5 joint feedback timed out")
        self._check_stops()

    def _gripper_active(self, index: int) -> bool:
        self._check_gripper_ready()
        return bool(self._state.gripper_active & (1 << (index - 1)))

    def _gripper_motion_status(self, index: int) -> int:
        status = int(self._state.gripper_motiondone)
        if self._state.gripper_fault or status not in (0, 1, 2):
            raise RuntimeError(
                f"gripper {index} reports fault={self._state.gripper_fault}, "
                f"motion status={status}, position={self._state.gripper_position}%"
            )
        return status

    def _await_udp_reply(
        self, frame: int, command: int, timeout_s: float = _SERVO_END_TIMEOUT_S
    ) -> None:
        deadline = time.monotonic() + timeout_s
        while not self._stop_reader.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            try:
                received, kind, content = self._replies.get(timeout=min(remaining, 0.05))
            except Empty:
                continue
            if (received, kind) != (frame, command):
                continue
            if content.strip() not in {"1", "errcode:0"}:
                logger.warning(
                    "FR5 UDP command returned unexpected reply before gripper move",
                    command=command,
                    frame=frame,
                    reply=content,
                )
            return

    def _end_servo_for_gripper(self) -> None:
        """End any active ServoJ session before an XML-RPC gripper call.

        On FR5 v3.9.5, MoveGripper and ServoJ share the controller's motion
        pipeline; calling MoveGripper repeatedly during an open ServoMoveStart
        session blocks XML-RPC indefinitely. Ending ServoJ cleanly first lets
        MoveGripper return in ~15 ms and ServoMoveStart resume seamlessly.
        """
        with self._hardware_lock:
            if not self._started_servo:
                return
            pending = self._pending
            self._started_servo = False
            self._pending = None
            self._last_target = []
        if pending is not None:
            self._await_udp_reply(pending[0], pending[1])
        with self._hardware_lock:
            if not self._connected or self._stop_reader.is_set() or self._sdk is None:
                return
            frame = self._sdk._udp_count
            _check("ServoMoveEnd", self._sdk.ServoMoveEnd(cmdType=1))
        self._await_udp_reply(frame, _SERVO_END)

    def _activate_gripper(self, index: int) -> None:
        _check(
            "ActGripper",
            _rpc(
                self.config.ip,
                "ActGripper",
                index,
                0,
                read_timeout_s=_GRIPPER_ACTIVATION_TIMEOUT_S,
            ),
        )
        if self._stop_reader.wait(_GRIPPER_RESET_DELAY_S):
            raise RuntimeError("FR5 is stopped")
        with self._hardware_lock:
            self._check_gripper_ready()
        _check(
            "ActGripper",
            _rpc(
                self.config.ip,
                "ActGripper",
                index,
                1,
                read_timeout_s=_GRIPPER_ACTIVATION_TIMEOUT_S,
            ),
        )
        with self._gripper_feedback:
            if not self._gripper_feedback.wait_for(
                lambda: self._gripper_active(index) and not self._state.gripper_fault,
                _GRIPPER_ACTIVATION_TIMEOUT_S,
            ):
                raise TimeoutError(
                    f"FR5 gripper {index} did not confirm activation "
                    f"(active={self._state.gripper_active}, fault={self._state.gripper_fault})"
                )

    def _move_gripper_rpc(self, index: int, target: int) -> int:
        timeout_s = self.config.gripper_timeout_ms / 1000
        return int(
            _rpc(
                self.config.ip,
                "MoveGripper",
                index,
                target,
                self.config.gripper_speed_pct,
                self.config.gripper_force_pct,
                self.config.gripper_timeout_ms,
                1,  # Non-blocking on the controller; confirm completion via CNDE feedback.
                self.config.gripper_type,
                0.0,
                0,
                0,
                read_timeout_s=timeout_s + _RPC_TIMEOUT_S,
            )
        )

    def _drive_gripper(self, opening: Float32) -> None:
        try:
            if not 0 <= opening.data <= 1:
                raise ValueError("gripper opening must be between 0 and 1")
            index = self.config.gripper_index
            target = round(100 * opening.data)
            with self._hardware_lock:
                needs_activation = not self._gripper_active(index) or bool(
                    self._state.gripper_fault
                )
            self._end_servo_for_gripper()
            if needs_activation:
                self._activate_gripper(index)
            with self._hardware_lock:
                if self._gripper_request is not None:
                    return
                if not self._gripper_active(index):
                    raise RuntimeError(f"FR5 gripper {index} lost activation")
                closing = target == 0 or target < self._state.gripper_position
            code = self._move_gripper_rpc(index, target)
            if code in _GRIPPER_RETRY_CODES:
                logger.warning(
                    "FR5 MoveGripper failed; re-activating gripper and retrying",
                    index=index,
                    code=code,
                )
                self._activate_gripper(index)
                with self._hardware_lock:
                    if self._gripper_request is not None:
                        return
                    closing = target == 0 or target < self._state.gripper_position
                code = self._move_gripper_rpc(index, target)
            _check("MoveGripper", code)
            replied_at = time.monotonic()
            timeout_s = self.config.gripper_timeout_ms / 1000
            with self._gripper_feedback:
                confirmed = self._gripper_feedback.wait_for(
                    lambda: self._gripper_at_target(index, target, closing, replied_at),
                    max(timeout_s, LINK_TIMEOUT_S),
                )
                position = self._state.gripper_position
                status = self._state.gripper_motiondone
                if (
                    confirmed
                    and self._gripper_request is not None
                    and 0 <= self._gripper_request.data <= 1
                    and round(100 * self._gripper_request.data) == target
                ):
                    self._gripper_request = None
            if not confirmed:
                raise TimeoutError(
                    f"gripper {index} did not confirm {target}% opening "
                    f"(position={position}%, motion status={status})"
                )
            logger.info(
                "FR5 gripper move confirmed",
                index=index,
                target_pct=target,
                position_pct=position,
                motion_status=status,
            )
        except TimeoutError as error:
            with self._hardware_lock:
                self._gripper_request = None
            self._report(f"gripper command failed: {error}")
        except (OSError, RuntimeError, ValueError, xmlrpc.client.Error) as error:
            self._report(f"gripper command failed: {error}")

    def _gripper_at_target(self, index: int, target: int, closing: bool, replied_at: float) -> bool:
        if not self._gripper_active(index):
            raise RuntimeError(f"FR5 gripper {index} lost activation")
        if self._measured_at <= replied_at:
            return False
        status = self._gripper_motion_status(index)
        if status == 2:
            return closing
        return bool(status == 1 and abs(self._state.gripper_position - target) <= 1)

    @rpc
    def stop(self) -> None:
        self._stop_reader.set()
        with self._gripper_feedback:
            self._gripper_feedback.notify_all()
        if self._gripper_worker is not None:
            self._gripper_worker.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        if self._reader is not None:
            self._reader.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        try:
            super().stop()
        finally:
            self._close_sdk()

    @rpc
    def clear_errors(self) -> None:
        """Clear the controller's errors, enable the arm, and let it take commands again.

        Call it once whatever stopped the arm, such as a collision or a joint
        past its soft limit, is dealt with. Whatever the arm was doing or was
        told to do meanwhile is dropped, not resumed: the commander's tasks are
        emergency-stopped and released, which cancels a running trajectory and
        a jog, and also releases an emergency stop set on the commander before.

        Raises:
            RuntimeError: If an emergency or safety stop is active, or the
                arm still reports a fault afterwards.
        """
        commander = self._commander
        if commander is not None:
            commander.set_estop(True)
        try:
            with self._hardware_lock:
                if self._sdk is None:
                    raise ConnectionError("FR5 is not connected")
                self.halt()
                self._read_state()
                self._check_stops()
                # Clear a paused controller state (program_state=3) if present.
                stop_code = self._sdk.StopMotion()
                if stop_code != 0:
                    logger.warning(
                        "FR5 StopMotion returned nonzero during clear_errors",
                        code=stop_code,
                    )
                _check("ResetAllError", self._sdk.ResetAllError())
                _check("RobotEnable", self._sdk.RobotEnable(1))
                started = time.monotonic()
                clear_since: float | None = None
                problem: Exception = ConnectionError("FR5 has no fresh joint feedback")
                while True:
                    try:
                        if self._read_state() and self._measured_at > started:
                            self._check_state()
                            if clear_since is None:
                                clear_since = self._measured_at
                            if self._measured_at - clear_since >= _STEADY_S:
                                break
                    except RuntimeError as error:
                        # The cleared fault may still be in the next few samples, or come back.
                        problem = error
                        clear_since = None
                    if time.monotonic() - started >= _SETTLE_S:
                        raise problem
                    time.sleep(SERVO_PERIOD_S)
                self._fault = None
        finally:
            if commander is not None:
                commander.set_estop(False)

    def write(self, values: Values) -> None:
        if self._fault is not None:
            raise RuntimeError(self._fault)
        try:
            # Take a sample the reader has not got to yet, so that a late reader
            # is not mistaken for stale feedback.
            if self._read_state():
                self._check_state()
            self._check_link()
            if self._gripper_busy or self._pending is not None:
                return  # Wait while the gripper holds the pipeline or a frame is in flight.
            frame = self._sdk._udp_count  # The frame number the SDK sends next.
            if not self._started_servo:
                self._pending = (frame, _SERVO_START)
                self._started_servo = True
                _check("ServoMoveStart", self._sdk.ServoMoveStart(cmdType=1))
                return
            # A session's first ServoJ holds the measured position.
            target = self._measured
            if self._last_target:
                target = self._bounded_target(
                    [
                        values.get(f"{joint}/{Interface.POSITION}", measured)
                        for joint, measured in zip(FR5_JOINT_NAMES, self._measured, strict=True)
                    ]
                )
            self._pending = (frame, _SERVO_J)
            _check(
                "ServoJ",
                self._sdk.ServoJ(
                    list(map(math.degrees, target)), [0.0] * 4, cmdT=SERVO_PERIOD_S, cmdType=1
                ),
            )
            self._last_target = target
        except Exception as error:
            self._latch(error)
            raise

    def _latch(self, error: Exception) -> None:
        """Take no more commands until clear_errors(), and log where the arm was, in degrees."""
        self._fault = f"{error}; call clear_errors() once it is safe"
        self._gripper_request = None
        logger.warning(
            "FR5Connection fault",
            error=str(error),
            measured_deg=[round(math.degrees(angle), 2) for angle in self._measured],
            last_target_deg=[round(math.degrees(angle), 2) for angle in self._last_target],
        )

    def halt(self) -> None:
        self._pending = None
        self._last_target = []
        if self._started_servo:
            self._started_servo = False
            _check("ServoMoveEnd", self._sdk.ServoMoveEnd(cmdType=1))

    def _bounded_target(self, target: list[float]) -> list[float]:
        """Step each joint toward ``target`` by at most its operating speed for one period.

        ServoJ reaches each target within one period, so the step from the last
        target is the commanded speed. Commands dropped while a reply is pending,
        or a late coordinator tick, put the next target more than a step ahead:
        the arm then lags it and catches up, never faster than that speed.
        """
        bounded = []
        for joint, angle, previous, measured, step, reach in zip(
            FR5_JOINT_NAMES,
            target,
            self._last_target,
            self._measured,
            self._step_limits,
            self._reach,
            strict=True,
        ):
            angle = min(max(angle, previous - step), previous + step)
            if abs(angle - measured) > reach:
                raise ValueError(f"FR5 {joint} target is too far from its measured position")
            bounded.append(angle)
        return bounded

    def _close_sdk(self) -> None:
        sdk, self._sdk = self._sdk, None
        if sdk is not None:
            try:
                if sdk.is_connect:
                    sdk.CloseRPC()
                else:
                    # CloseRPC itself returns early on a partially connected SDK.
                    sdk.CNDEDisconnect()
            finally:
                # The SDK omits the UDP client from CloseRPC.
                sdk._udp_client.close()

    def _read_state(self) -> bool:
        """Take the newest CNDE sample, if there is one, and publish its joints."""
        code, state = self._sdk.GetRobotRealTimeState()
        _check("GetRobotRealTimeState", code)
        sample = getattr(state, "_dimos_sample", None)
        if sample is None:
            return False
        state, received_at = sample
        if time.monotonic() - received_at >= LINK_TIMEOUT_S:
            return False
        stamp = (state.second, state.millisecond)
        if self._feedback_stamp == stamp:
            return False
        positions = [math.radians(angle) for angle in state.jt_cur_pos]
        if len(positions) != 6 or not all(map(math.isfinite, positions)):
            raise ValueError("FR5 reported invalid joint positions")
        self._feedback_stamp = stamp
        self._state = state
        self._measured = positions
        self._measured_at = received_at
        if self._connected:
            wall_time = time.time() - (time.monotonic() - received_at)
            self.joint_state.publish(
                JointState(
                    ts=wall_time,
                    name=list(FR5_JOINT_NAMES),
                    position=positions.copy(),
                    velocity=[math.radians(speed) for speed in state.actual_qd],
                    effort=list(state.jt_cur_tor),
                )
            )
            if self.config.gripper:
                self._publish_jaw(state)
        return True

    def _publish_jaw(self, state: Any) -> None:
        """Publish the measured opening, 0 closed to 1 open, on a change and once a second."""
        position = getattr(state, "gripper_position", None)
        active = getattr(state, "gripper_active", 0) & (1 << (self.config.gripper_index - 1))
        if position is None or not active:
            return
        opening = min(max(position / 100, 0.0), 1.0)
        now = time.monotonic()
        if self._jaw_sent is None or self._jaw_sent[0] != opening or now - self._jaw_sent[1] >= 1.0:
            self._jaw_sent = (opening, now)
            self.tool_opening_state.publish(Float32(data=opening))

    def _check_stops(self) -> None:
        """Raise if the newest sample shows a stop only a person can release."""
        state = self._state
        if state.EmergencyStop:
            raise RuntimeError("FR5 emergency stop is pressed; release it")
        if state.safety_stop0_state or state.safety_stop1_state:
            raise RuntimeError("FR5 safety stop input is active; release it")

    def _check_state(self) -> None:
        """Raise if the newest sample shows a stop, a fault or a disabled arm."""
        self._check_stops()
        state = self._state
        code = (state.main_code, state.sub_code)
        if code in _NOTICES:
            if self._measured_at - self._notice_logged_at >= _NOTICE_LOG_INTERVAL_S:
                self._notice_logged_at = self._measured_at
                logger.warning(
                    f"FR5 reports {_NOTICES[code]} ({code[0]}/{code[1]}); carrying on",
                    measured_deg=[round(math.degrees(angle), 2) for angle in self._measured],
                )
        elif any(code):
            cause = _FAULT_CAUSES.get(state.main_code, "")
            raise RuntimeError(f"FR5 fault {state.main_code}/{state.sub_code}{cause}")
        if state.collisionState:
            raise RuntimeError("FR5 reports a collision; move the arm clear of it")
        if state.rbtEnableState != 1:
            raise RuntimeError("FR5 is not enabled")

    def _read_loop(self) -> None:
        while not self._stop_reader.wait(SERVO_PERIOD_S):
            with self._hardware_lock:
                if not self._connected:
                    continue
                try:
                    self._poll_state()
                finally:
                    if self.config.gripper:
                        self._gripper_feedback.notify_all()

    def _poll_state(self) -> None:
        """Take the newest sample and act on it, as the reader does every period.

        Stale feedback, a fault or a refused UDP command is latched, halts the
        arm and is reported. Call it with the hardware lock held.
        """
        try:
            # Joints are read and published even while a fault holds.
            fresh = self._read_state()
            if self._fault is None:
                self._check_link()
                if fresh:
                    self._check_state()
        except Exception as error:
            if self._fault is not None:
                return
            self._latch(error)
            # Stop the arm before saying why.
            try:
                self.halt()
            except Exception as halt_error:
                self._report(f"halt failed: {halt_error}")
            self._report(self._fault or "")

    def _reply(self, _source: int, count: int, command: int, size: int, content: str) -> int:
        if command in (_SERVO_START, _SERVO_END, _SERVO_J) and size == len(content):
            self._replies.put((count, command, content))
        return 0

    def _check_link(self) -> None:
        """Raise if feedback is stale or the pending UDP command was refused."""
        if time.monotonic() - self._measured_at > LINK_TIMEOUT_S:
            raise ConnectionError("FR5 joint feedback timed out")
        while self._pending is not None:
            frame, command = self._pending
            try:
                received, kind, content = self._replies.get_nowait()
            except Empty:
                return
            if (received, kind) != (frame, command):
                continue
            if content.strip() not in {"1", "errcode:0"}:
                raise RuntimeError(f"FR5 rejected UDP command {command}: {content!a}")
            self._pending = None


def _check(call: str, code: int) -> None:
    if code != 0:
        raise ConnectionError(f"FR5 {call} returned {code}")


def _sdk_print(*values: object) -> None:
    logger.debug("FAIRINO SDK", output=" ".join(map(str, values)))


def _load_sdk() -> ModuleType:
    path = CACHE_DIR / "fairino" / _SDK_TAG / "Robot.py"
    try:
        source = path.read_bytes()
    except FileNotFoundError:
        source = b""
    if sha256(source).hexdigest() != _SDK_SOURCE_SHA256:
        response = requests.get(_SDK_URL, timeout=15.0)
        response.raise_for_status()
        source = response.content
        if sha256(source).hexdigest() != _SDK_SOURCE_SHA256:
            raise ImportError(f"Unexpected FAIRINO SDK source from {_SDK_URL}")
        path.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=path.parent) as staging:
            temporary = Path(staging) / path.name
            temporary.write_bytes(source)
            temporary.replace(path)
    sdk = ModuleType("_dimos_fairino_robot")
    sdk.__file__ = str(path)
    vars(sdk)["print"] = _sdk_print
    # Execute the exact bytes checked above, bypassing Python's bytecode cache.
    exec(compile(source, str(path), "exec", dont_inherit=True), vars(sdk))
    return sdk


def _rpc(ip: str, method: str, *args: Any, read_timeout_s: float = _RPC_TIMEOUT_S) -> Any:
    """Call the controller once over XML-RPC, with a timeout, on a connection of its own.

    The vendor SDK retries socket errors forever, and shares one connection
    between threads.
    """
    with requests.Session() as http:
        http.trust_env = False
        try:
            response = http.post(
                f"http://{ip}:{_SDK_RPC_PORT}/RPC2",
                data=xmlrpc.client.dumps(args, method),
                headers={"Content-Type": "text/xml"},
                timeout=(_RPC_TIMEOUT_S, read_timeout_s),
                allow_redirects=False,
            )
        except requests.ReadTimeout as error:
            raise TimeoutError(f"FR5 {method} did not reply within {read_timeout_s:g} s") from error
        except (requests.ConnectionError, requests.Timeout) as error:
            raise ConnectionError(
                f"no FR5 answers at {ip}: check the cable, and that this computer has an "
                f"address on the arm's subnet (see the FR5 README)"
            ) from error
        response.raise_for_status()
        result, _ = xmlrpc.client.loads(response.content)
    return result[0]


def _open_sdk(ip: str, *, gripper: bool = False) -> Any:
    # Identify the controller, read-only, before opening a session.
    match _rpc(ip, "GetSoftwareVersion"):
        case [int(code), str(model), str(web_version), str(controller_version)]:
            _check("GetSoftwareVersion", code)
        case _:
            raise ValueError("FR5 returned an invalid software version response")
    version = re.fullmatch(r"[vV]?(\d+\.\d+\.\d+)(?:-[\w.-]+)?", web_version.strip())
    if (
        model not in {"FR5", "FR5 V6.0", "FR5-V1-002(V6.0)"}
        or version is None
        or version[1] != _WEBAPP_VERSION
    ):
        raise ValueError(
            f"expected FR5 v6 with WebAPP {_WEBAPP_VERSION}, "
            f"found {model}, WebAPP {web_version}, controller {controller_version}"
        )
    Robot = _load_sdk()
    # FR5 v3.9.5 supplies robot_time but rejects frame_cnt. The SDK decodes
    # fields in subscription order, so put the timestamp after the state it dates.
    state = Robot.RobotState
    fields = [
        state.JointCurPos,
        state.ActualJointVel,
        state.ActualJointTorque,
        state.RbtEnableState,
        state.MainCode,
        state.SubCode,
        state.EmergencyStop,
        state.CollisionState,
        state.SafetyStop0State,
        state.SafetyStop1State,
    ]
    if gripper:
        fields.extend(
            (
                state.GripperActive,
                state.GripperFault,
                state.GripperMotiondone,
                state.GripperPosition,
            )
        )
    fields.append(state.RobotTime)
    _check(
        "SetRobotRealtimeStateConfig",
        Robot.SetRobotRealtimeStateConfig(fields, round(SERVO_PERIOD_S * 1000)),
    )
    install_cnde_reader(Robot, LINK_TIMEOUT_S)
    # Disable the SDK's reconnect loop before it starts its CNDE reader. UDP
    # sends, including ServoMoveEnd, can then only wait on the socket timeout.
    Robot.RPC._reconnect_enable = False
    sdk = Robot.RPC(ip)
    # The SDK treats send_data's nonzero error codes as truthy successes
    # in ServoJ. A successful datagram send returns the boolean True.
    send_data = sdk._udp_client.send_data
    sdk.SendUDPFrame = lambda packet: send_data(packet) is True
    return sdk
