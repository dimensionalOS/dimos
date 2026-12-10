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

"""An AgileX Piper arm as a connection module, over CAN with AgileX's piper_sdk.

One ``PiperConnection`` drives the arm in either of its modes:

- by default, with the arm's own joint position controller (MOVE J), and its
  gripper if on (:class:`~dimos.robot.manipulators.piper.arm.PiperPositionArm`);
- with ``mit: true``, joint by joint in MIT mode, gravity compensated, like the
  Damiao arms (:class:`~dimos.robot.manipulators.piper.arm.PiperMitArm`). Only
  this mode applies the arm's calibration file
  (:class:`~dimos.control.calibration.arm_files.CalibrationFiles`) and can be
  calibrated (``piper-calibrate``).
"""

from __future__ import annotations

from importlib import import_module
import math
from pathlib import Path
import subprocess
import threading
import time
from typing import Any

from pydantic import Field, model_validator
from reactivex.disposable import Disposable
from typing_extensions import Self

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.calibration.arm_files import CalibrationFiles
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
from dimos.robot.manipulators.piper.arm import PiperMitArm, PiperPositionArm
from dimos.robot.manipulators.piper.config import PIPER_DOF, PIPER_MIT, piper_model
from dimos.robot.manipulators.piper.sdk import PiperError

_READ_HZ = 100.0
_POSITION_ONLY = ("gripper", "speed_percent", "home", "jump_limit_s")


class PiperConfig(ConnectionConfig):
    """Where the Piper is, which mode drives it, and whether its gripper is on.

    Attributes:
        can_port: The CAN interface the arm is on, e.g. "can0".
        setup_can: Bring ``can_port`` up at 1 Mbit/s with ``can_setup.sh``
            before any module starts, unless it is up already. The script
            asks for sudo in the terminal.
        mit: Drive the arm joint by joint in MIT mode (firmware V1.5-2 or
            later), gravity compensated, with its calibration file applied;
            needed to calibrate it. Off, the arm's own position controller
            drives it.
        gripper: The gripper is on its flange. It is driven as its URDF joint
            ``gripper``, the gap between the fingers in metres. Position mode only.
        speed_percent: How fast the arm moves to each joint target, in percent
            of its top speed. Position mode only.
        home: The joint angles the arm moves to when it starts and when it
            stops, in rad, one per joint; ``None`` to leave it where it is.
            Position mode only.
        jump_limit_s: How far a joint target may be from where the joint is,
            in seconds at the joint's top speed (its URDF velocity limit). A
            target further away is refused. Position mode only.
        calibration: Which calibration to apply at start, MIT mode only. "auto"
            applies the arm's saved file when there is one, "off" none, and
            anything else is the path of one calibration file.
        config_writes: Serve ``set_config``; the calibration blueprint only.
    """

    can_port: str
    setup_can: bool = True
    mit: bool = False
    gripper: bool = False
    source: str = "arm"
    speed_percent: int = Field(default=50, ge=1, le=100)
    home: tuple[float, ...] | None = (0.0,) * PIPER_DOF
    jump_limit_s: float = 0.1
    calibration: str = Field(default="auto", min_length=1)
    config_writes: bool = False

    @model_validator(mode="after")
    def _check_mode(self) -> Self:
        if not self.can_port.strip():
            raise ValueError("CAN port must not be empty")
        if self.home is not None and len(self.home) != PIPER_DOF:
            raise ValueError(f"home gives {len(self.home)} joint angles; the Piper has {PIPER_DOF}")
        if self.mit and (given := sorted(self.model_fields_set & set(_POSITION_ONLY))):
            raise ValueError(f"{', '.join(given)}: position mode only; MIT mode takes none")
        if not self.mit and self.config_writes:
            raise ValueError("config_writes needs MIT mode: set mit: true")
        if not self.mit and self.calibration not in ("auto", "off"):
            raise ValueError("a calibration file needs MIT mode: set mit: true")
        if self.model is None:
            self.model = PIPER_MIT.model if self.mit else piper_model(self.gripper)
        if not self.joint_commands:
            joints = [*PIPER_MIT.joint_names, *(["gripper"] if self.gripper else [])]
            self.joint_commands = {name: (Interface.POSITION,) for name in joints}
        if any(interfaces != (Interface.POSITION,) for interfaces in self.joint_commands.values()):
            raise ValueError("the Piper takes position commands only")
        return self


class PiperConnection(ConnectionModule):
    """A Piper driven over CAN at ``config.can_port``, by joint targets only.

    Joint targets come in on ``position_command`` in rad; with the gripper on,
    its gap is the joint ``gripper`` (0 m closed, 0.07 m open). ``joint_state``
    goes out about 100 times a second, the gripper's gap in the same message.

    In position mode the arm is reset at start unless it already takes
    commands, its motors are turned on, and it moves to ``config.home``.
    Joint targets are refused while the latest joint reading is over 0.1 s
    old or too far from where the joints are. Once the arm reports a problem,
    stops taking commands without DimOS asking (teach mode, a power cut,
    another program) or stops reporting, it takes no command until
    ``clear_errors()``; it keeps holding its last target and its readings go
    on. Stopping moves the arm home first.

    In MIT mode (``config.mit``) it applies the arm's calibration file at
    start, serves ``get_config`` and, in the calibration blueprint,
    ``set_config``, as the Damiao arms do. A fault puts the arm in its
    emergency stop.

    Stopping, in either mode, puts the arm in its emergency stop, where it
    sinks slowly to rest: the Piper has no brakes.
    """

    config: PiperConfig
    #: The arm in MIT mode, for the calibration blueprint.
    robot = PIPER_MIT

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
        self._joints = [*PIPER_MIT.joint_names, *(["gripper"] if self.config.gripper else [])]
        self._arm: PiperMitArm | PiperPositionArm | None = None
        # Set when a reading fails; only clear_errors() clears it.
        self._fault: str | None = None
        self._state_frame = ""
        self._stop_reading = threading.Event()
        self._reader: threading.Thread | None = None
        # Guarded by _hardware_lock.
        self._calibration = CalibrationFiles(PIPER_MIT, self._label)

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
        self._start_reader()

    @rpc
    def stop(self) -> None:
        self._stop_reading.set()
        reader = self._reader
        if reader is not None and reader is not threading.current_thread():
            reader.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        super().stop()
        with self._hardware_lock:
            arm, self._arm = self._arm, None
            if arm is not None:
                arm.disable()

    @rpc
    def clear_errors(self) -> None:
        """Bring the arm up again after a fault, and let it take commands again.

        Call it once whatever stopped the arm is dealt with. An arm not taking
        commands is reset first, which turns its motors off for half a second:
        rest the arm or hold it. In MIT mode the arm comes back holding where
        it is, gravity compensated.

        Raises:
            PiperError: If the arm still takes no commands afterwards.
        """
        with self._hardware_lock:
            arm = self._arm
            if arm is None or not self._connected:
                raise PiperError("not connected")
            arm.recover()
            self._fault = None
            if self._reader is None or not self._reader.is_alive():
                self._start_reader()

    @rpc
    def get_config(self) -> dict[str, Any]:
        """How the arm is driven now: ``ArmConfigState`` as a dict, by arm id, in MIT mode;
        the module's config in position mode."""
        if not self.config.mit:
            return super().get_config()
        with self._hardware_lock:
            return self._calibration.state(
                self._mit_arm(), teach=False, deadman_timeout_s=self.config.deadman_timeout_s
            )

    @rpc
    def set_config(self, patch: dict[str, Any], save: bool = False) -> dict[str, Any]:
        """Change how the arm is held, all or nothing; returns ``get_config()``. MIT mode only.

        ``patch`` maps the arm id to an ``ArmConfigPatch`` dict. Live
        (``save`` False) gains last until the next halt; saved, they and the
        fitted masses go to the arm's calibration file, which is then
        applied. Any bad entry raises ``ValueError`` and nothing changes. A
        live change that fails halts, undoing every live change, and raises.
        """
        if not self.config.config_writes:
            raise RuntimeError(
                f"{self._label} does not take set_config: config_writes is off; "
                "the calibration blueprint (piper-calibrate) turns it on"
            )
        with self._hardware_lock:
            arm = self._mit_arm()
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

    def connect(self) -> None:
        config = self.config
        assert config.model is not None, "PiperConfig fills in the model"
        self._state_frame = self.frame(config.model.load().root_link)
        arm = self._new_arm()
        arm.connect()
        try:
            if isinstance(arm, PiperMitArm):
                # Before enable, so the first torque the motors get is the calibrated one.
                self._calibration.load(arm, config.calibration)
            arm.enable()
        except Exception:
            arm.disable()
            raise
        self._arm = arm

    def write(self, values: Values) -> None:
        if self._fault is not None:
            raise PiperError(self._fault)
        if self._arm is None:
            raise PiperError("not connected")
        prefix = f"{self.config.source}{SEPARATOR}"
        self._arm.command(
            {
                key.removeprefix(prefix).removesuffix(f"/{Interface.POSITION}"): value
                for key, value in values.items()
            }
        )

    def halt(self) -> None:
        if self._fault is None and self._arm is not None:
            self._arm.hold()

    def _new_arm(self) -> PiperMitArm | PiperPositionArm:
        config = self.config
        if config.mit:
            return PiperMitArm(PIPER_MIT, config.can_port)
        if config.home is not None:
            self._check_home(config.home)
        model = config.model
        assert model is not None, "PiperConfig fills in the model"
        top_speeds = {
            joint.name: model_limit(joint, Interface.VELOCITY).hi or 0.0
            for joint in movable_joints(model)
        }
        return PiperPositionArm(
            config.can_port,
            reach=[config.jump_limit_s * top_speeds[joint] for joint in PIPER_MIT.joint_names],
            speed_percent=config.speed_percent,
            home=config.home,
            gripper=config.gripper,
        )

    def _mit_arm(self) -> PiperMitArm:
        """The connected arm, in MIT mode; call under the hardware lock."""
        if self._fault is not None:
            raise RuntimeError(self._fault)
        if self._arm is None or not self._connected:
            raise RuntimeError(f"{self._label} is disconnected")
        if not isinstance(self._arm, PiperMitArm):
            raise RuntimeError(f"{self._label} is in position mode; this needs mit: true")
        return self._arm

    def _check_home(self, home: tuple[float, ...]) -> None:
        """Refuse a home (rad) outside the model's joint limits, before the arm is touched."""
        prefix = f"{self.config.source}{SEPARATOR}"
        for joint, angle in zip(PIPER_MIT.joint_names, home, strict=True):
            limit = self.limits[f"{prefix}{joint}/{Interface.POSITION}"]
            low = -math.inf if limit.lo is None else limit.lo
            high = math.inf if limit.hi is None else limit.hi
            if not low <= angle <= high:
                raise ValueError(
                    f"home puts {joint} at {angle} rad, outside its limits {limit.lo} to {limit.hi}"
                )

    def _start_reader(self) -> None:
        self._reader = threading.Thread(
            target=self._read_loop, daemon=True, name=f"{self.config.source}-read"
        )
        self._reader.start()

    def _fail(self, error: Exception) -> None:
        """Latch a fault from a failed reading; call under the hardware lock.

        In MIT mode the gravity torque can no longer follow the arm, so it is
        put in its emergency stop; in position mode it keeps holding its last
        target rather than sink.
        """
        self._fault = f"feedback failed: {type(error).__name__}: {error}"
        self._report(self._fault)
        arm = self._arm
        if isinstance(arm, PiperPositionArm):
            arm.latch_fault()
        elif arm is not None:
            try:
                arm.disable()
            except Exception as disable_error:
                self._report(f"{self._fault}; disable failed: {disable_error}")

    def _read_loop(self) -> None:
        period = 1.0 / _READ_HZ
        names = [f"{self.config.source}{SEPARATOR}{joint}" for joint in self._joints]
        due = time.monotonic()
        while not self._stop_reading.wait(max(0.0, due - time.monotonic())):
            due = max(due + period, time.monotonic())
            try:
                with self._hardware_lock:
                    arm = self._arm
                    if arm is None:
                        return
                    reading = arm.read()
                self.joint_state.publish(
                    JointState(
                        ts=time.time(),
                        frame_id=self._state_frame,
                        name=names,
                        position=reading.position,
                        velocity=reading.velocity,
                        effort=reading.effort,
                    )
                )
            except Exception as error:
                with self._hardware_lock:
                    if self._fault is None:
                        self._fail(error)
                    if isinstance(self._arm, PiperMitArm):
                        return
