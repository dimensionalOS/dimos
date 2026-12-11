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

"""The DimOS side of a Damiao robot: ports, limits, timing and faults.

The motor layer lives in :mod:`dimos.robot.manipulators.damiao.arm` and the
robot's data in :mod:`dimos.robot.manipulators.damiao.robot`. This module only
translates streams into targets, publishes readings at a fixed rate, and
latches a fault when feedback breaks.

At connect it applies each arm's saved calibration file
(``DamiaoConnectionConfig.calibration``) through
:class:`~dimos.control.calibration.arm_files.CalibrationFiles`.
``get_config`` reports how each arm is driven; with ``config_writes`` on
(calibration blueprints only) ``set_config`` changes gains live or saves them,
with fitted masses, to each arm's file. Every halt (the deadman, a failed
write or live change, stop) undoes the live changes and holds the arm where
it is.
"""

from __future__ import annotations

from abc import abstractmethod
import threading
import time
from typing import Any, ClassVar
import uuid

from pydantic import Field, model_validator
from reactivex.disposable import Disposable
from typing_extensions import Self

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.calibration.arm_files import CalibrationFiles
from dimos.control.connection.connection_module import ConnectionConfig, ConnectionModule, Values
from dimos.control.contract.convert import dynamic_joint_state_to_values, joint_state_to_values
from dimos.control.contract.keys import Interface, Key
from dimos.control.contract.limits import PD_INTERFACES, limits as limits_of, movable_joints
from dimos.control.mit.arm import ArmReading, Impedance
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.raw.control_msgs.DynamicJointState import DynamicJointState
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.damiao.arm import DamiaoArm
from dimos.robot.manipulators.damiao.robot import DamiaoRobot
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def zero_stiffness_joints(robot: DamiaoRobot, *, teach: bool, source: str = "arm") -> list[str]:
    """Joints a teaching connection commands with zero stiffness, in joint order.

    Hand-guided tasks use this declaration to prove the deployment will not
    fight the operator: every arm joint plus the jaws that follow the hand.
    Names carry the connection's robot name, e.g. ``arm/yam_joint1``.
    """
    if not teach:
        return []
    names = [
        *robot.arm_joint_names,
        *(gripper.joint for gripper in robot.grippers if gripper.name in robot.passive_grippers),
    ]
    return [f"{source}/{name}" for name in names]


class DamiaoConnectionConfig(ConnectionConfig):
    """Settings of a Damiao connection.

    Attributes:
        teach: Drive every arm joint with zero stiffness so an operator can
            guide it by hand.
        state_rate_hz: How often the joints are read and published.
        deadman_timeout_s: How long without a command before the arm holds.
        calibration: Which calibration to apply at connect. "auto" applies each
            arm's saved file (``calibration_path(arm_id)``) when there is one;
            "off" applies none; anything else is the path of one calibration
            file, applied to the arm it names. A file that does not load or
            fit makes connect raise.
        config_writes: Serve ``set_config``; calibration blueprints only.
    """

    teach: bool = False
    state_rate_hz: float = Field(default=100.0, gt=0, allow_inf_nan=False)
    deadman_timeout_s: float = Field(default=0.1, gt=0, allow_inf_nan=False)
    calibration: str = Field(default="auto", min_length=1)
    config_writes: bool = False

    @model_validator(mode="after")
    def _position_or_motor_command(self) -> Self:
        allowed = (frozenset({Interface.POSITION}), frozenset(PD_INTERFACES))
        told = [frozenset(interfaces) for interfaces in self.joint_commands.values()]
        if any(interfaces not in allowed for interfaces in told):
            raise ValueError(
                "Damiao connections accept position commands only, or all five of "
                "position, velocity, effort, stiffness and damping"
            )
        if self.teach and frozenset(PD_INTERFACES) in told:
            raise ValueError("teaching holds stiffness at 0, so it takes position commands only")
        return self


class DamiaoConnection(ConnectionModule):
    """Own one Damiao robot, its measured states and its targets.

    Commands arrive on ``position_command`` or ``motor_command``. Arm
    joints declared with all of ``PD_INTERFACES`` also take speed, extra
    torque, stiffness and damping; see ``DamiaoArm.command`` for what an
    unset number means. The jaws take a position only. ``get_config`` and
    ``set_config`` read and change how each arm is held; see the module
    docstring.
    """

    #: The robot this connection deploys: motors, gains, grippers and models.
    robot: ClassVar[DamiaoRobot]
    config: DamiaoConnectionConfig
    position_command: In[JointState]
    motor_command: In[DynamicJointState]
    joint_state: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        kwargs.setdefault(
            "joint_commands", {name: (Interface.POSITION,) for name in self.robot.joint_names}
        )
        super().__init__(**kwargs)
        self._arm: DamiaoArm | None = None
        self._fault: str | None = None
        self._state_frame = ""
        self._stop_reading = threading.Event()
        self._reader: threading.Thread | None = None
        # Guarded by _hardware_lock.
        self._calibration = CalibrationFiles(self.robot, self._label)

    @property
    def joint_names(self) -> list[str]:
        return list(self.robot.joint_names)

    @property
    def arm_joints(self) -> dict[str, list[str]]:
        return self.robot.arm_joints

    @property
    def gripper_joints(self) -> dict[str, str]:
        return self.robot.gripper_joints

    @abstractmethod
    def can_ports(self) -> list[str]:
        """Return one explicitly configured CAN selector per robot bus, in order."""

    def _make_arm(self, ports: list[str]) -> DamiaoArm:
        return DamiaoArm(self.robot, ports, teach=self.config.teach)

    def connect(self) -> None:
        """Validate the deployed model and topology, open the buses and read the calibrations."""
        assert self.config.model is not None
        if {joint.name for joint in movable_joints(self.config.model)} != set(self.joint_names):
            raise ValueError("connection model joints must match the vendor topology")
        jaws = [
            name
            for name in self.robot.gripper_joint_names
            if Interface.STIFFNESS in self.config.joint_commands.get(name, ())
        ]
        if jaws:
            raise ValueError(f"Damiao jaws take position commands only: {jaws}")
        self._state_frame = self.frame(self.config.model.load().root_link)
        ports = self.can_ports()
        if len(ports) != len(self.robot.buses) or any(not port.strip() for port in ports):
            raise ValueError("CAN selectors must cover exactly the robot buses")
        if len(set(ports)) != len(ports):
            raise ValueError("CAN selectors must be distinct")
        arm = self._make_arm(ports)
        arm.connect()
        self._arm = arm
        self._read_state()
        self._calibration.load(arm, self.config.calibration)

    @rpc
    def start(self) -> None:
        try:
            Module.start(self)
            self._session_id = uuid.uuid4().hex
            self._limits = limits_of(self.config)
            self.connect()
            with self._hardware_lock:
                arm = self._arm
                assert arm is not None
                logger.info(
                    "Enabling robot and calibrating grippers",
                    connection=type(self).__name__,
                    source=self.config.source,
                )
                arm.enable()
                self._read_state()
                self.register_disposable(
                    Disposable(self.position_command.subscribe(self._on_position))
                )
                if any(
                    Interface.STIFFNESS in interfaces
                    for interfaces in self.config.joint_commands.values()
                ):
                    self.register_disposable(
                        Disposable(self.motor_command.subscribe(self._on_motor_command))
                    )
                self._reader = threading.Thread(
                    target=self._read_loop, daemon=True, name=f"{self.config.source}-read"
                )
                self._reader.start()
                self._connected = True
                logger.info(
                    "Robot connection ready",
                    connection=type(self).__name__,
                    source=self.config.source,
                )
        except Exception:
            try:
                self.stop()
            except Exception as cleanup_error:
                self._report(
                    f"startup cleanup failed: {type(cleanup_error).__name__}: {cleanup_error}"
                )
            raise

    @rpc
    def stop(self) -> None:
        self._stop_reading.set()
        if (
            self._reader is not None
            and self._reader.is_alive()
            and self._reader is not threading.current_thread()
        ):
            self._reader.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        try:
            try:
                super().stop()
            finally:
                with self._hardware_lock:
                    arm, self._arm = self._arm, None
                    try:
                        if arm is not None:
                            arm.disable()
                    finally:
                        self._fault = None
        finally:
            if (
                self._reader is not None
                and self._reader.is_alive()
                and self._reader is not threading.current_thread()
            ):
                self._reader.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
                if self._reader.is_alive():
                    error = f"{self.config.source} reader did not stop before the shutdown timeout"
                    self._report(error)
                    raise RuntimeError(error)

    @rpc
    def get_config(self) -> dict[str, Any]:
        """How each arm is driven now, by arm id: ``ArmConfigState`` as a dict.

        While teaching every joint floats with the robot's ``teach_kd``, as sent.
        """
        with self._hardware_lock:
            return self._calibration.state(
                self._live_arm(),
                teach=self.config.teach,
                deadman_timeout_s=self.config.deadman_timeout_s,
            )

    @rpc
    def set_config(self, patch: dict[str, Any], save: bool = False) -> dict[str, Any]:
        """Change how arms are held, all or nothing; returns ``get_config()``.

        ``patch`` maps arm ids to ``ArmConfigPatch`` dicts. Live (``save``
        False) it takes gains only: kp 0 floats the joint with kd damping
        (needs gravity compensation), kp above 0 holds it with those gains,
        until the next halt. Saved, its gains (kp above 0), links, fit,
        friction, checks and notes are merged into each arm's calibration
        file, which is then applied, dropping every live change. Any bad
        entry raises ``ValueError`` naming every bad entry, and nothing
        changes. A save that fails puts back the files already written; a
        live change that fails halts, undoing every live change; both raise.
        """
        if not self.config.config_writes:
            raise RuntimeError(
                f"{self._label} does not take set_config: config_writes is off; "
                "the calibration blueprints (<robot>-calibrate) turn it on"
            )
        with self._hardware_lock:
            arm = self._live_arm()
            update = self._calibration.check(arm, patch, save)
            if save:
                self._calibration.save(arm, update)
            else:
                try:
                    self._calibration.apply_live(arm, update)
                except Exception as error:
                    self._report(f"set_config failed: {type(error).__name__}: {error}")
                    self._on_loop(self._disarm_deadman)
                    self._call_halt()
                    raise
                # Live changes last only while commands stream: the deadman undoes them.
                with self._lock:
                    self._command_seq += 1
                    seq = self._command_seq
                self._on_loop(lambda: self._arm_deadman(seq))
        return self.get_config()

    def _live_arm(self) -> DamiaoArm:
        """The connected arm; call under the hardware lock."""
        if self._fault is not None:
            raise RuntimeError(self._fault)
        if self._arm is None or not self._connected:
            raise RuntimeError("Damiao robot is disconnected")
        return self._arm

    def _on_position(self, msg: JointState) -> None:
        try:
            values = joint_state_to_values(msg, (Interface.POSITION,))
        except ValueError as error:
            self._report(str(error), rejection=True)
            return
        self.command(values)

    def _on_motor_command(self, msg: DynamicJointState) -> None:
        try:
            values = dynamic_joint_state_to_values(msg)
        except ValueError as error:
            self._report(str(error), rejection=True)
            return
        self.command(values)

    def write(self, values: Values) -> None:
        if self._fault is not None:
            raise RuntimeError(self._fault)
        arm = self._arm
        if arm is None:
            raise RuntimeError("Damiao robot is inactive")
        targets: dict[str, float] = {}
        numbers: dict[str, dict[str, float]] = {}
        for name, value in values.items():
            key = Key(name)
            if key.interface == Interface.POSITION:
                targets[key.resource] = value
            else:
                numbers.setdefault(key.resource, {})[key.interface] = value
        arm.command(targets, {joint: Impedance(**each) for joint, each in numbers.items()})

    def halt(self) -> None:
        """Undo the live changes and hold every joint where it is (``DamiaoArm.hold``)."""
        if self._fault is not None or self._arm is None:
            return
        self._arm.hold()

    def _read_state(self) -> ArmReading:
        try:
            arm = self._arm
            if arm is None:
                raise RuntimeError("Damiao robot is disconnected")
            return arm.read()
        except Exception as error:
            if self._fault is None:
                self._feedback_failed(error)
            raise

    def _feedback_failed(self, error: Exception) -> None:
        self._fault = f"feedback failed: {type(error).__name__}: {error}"
        self._report(self._fault)
        arm = self._arm
        if arm is not None:
            try:
                arm.disable()
            except Exception as disable_error:
                self._report(f"{self._fault}; disable failed: {disable_error}")

    def _read_loop(self) -> None:
        period = 1.0 / self.config.state_rate_hz
        while not self._stop_reading.is_set():
            started = time.monotonic()
            try:
                with self._hardware_lock:
                    if self._arm is None or not self._connected:
                        return
                    reading = self._read_state()
                if self._stop_reading.is_set():
                    return
                self.joint_state.publish(
                    JointState(
                        ts=time.time(),
                        frame_id=self._state_frame,
                        name=[f"{self.config.source}/{name}" for name in self.joint_names],
                        position=reading.position,
                        velocity=reading.velocity,
                        effort=reading.effort,
                    )
                )
            except Exception as error:
                with self._hardware_lock:
                    if self._fault is None:
                        self._feedback_failed(error)
                return
            self._stop_reading.wait(max(0.0, period - (time.monotonic() - started)))
