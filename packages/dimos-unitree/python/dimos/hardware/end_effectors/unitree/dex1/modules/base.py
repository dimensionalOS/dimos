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

"""One Dex1-1 on the official service's DDS interface; no serial ownership.

An opening is 0..1. Joint feedback is the vendor finger model in meters;
motor_state preserves the actual output-shaft radians and torque. The service
does not expose motor faults or serial feedback age, so neither is inferred.
"""

from abc import abstractmethod
import asyncio
from collections.abc import AsyncIterator
import math
import threading
import time
from typing import Any, ClassVar, Literal

from pydantic import Field

from dimos.control.connection.connection_module import ConnectionConfig, ConnectionModule, Values
from dimos.control.contract.keys import Interface
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.hardware.end_effectors.unitree.dex1.model import DEX1_MODEL, DEX1_USD, FINGER_NAMES
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.assets.model import RobotModel, UsdModel


class Dex1Config(HardwareModuleConfig, ConnectionConfig):
    usd: UsdModel = DEX1_USD
    model: RobotModel | None = DEX1_MODEL
    source: str = "dex1"
    side: Literal["left", "right"]
    network_interface: str = "eth0"
    feedback_only: bool = False
    record_motor_writes: bool = False
    domain_id: int = Field(default=0, ge=0)
    joint_commands: dict[str, tuple[Interface, ...]] = {"finger_1": (Interface.POSITION,)}
    calibration: Dex1Calibration = Field(default_factory=Dex1Calibration)
    kp: float = Field(default=5.0, gt=0, le=5, allow_inf_nan=False)
    kd: float = Field(default=0.05, ge=0, le=0.05, allow_inf_nan=False)
    max_grasp_torque_nm: float = Field(default=2.0, gt=0, le=8, allow_inf_nan=False)
    motor_velocity_limit: float = Field(default=3.0, gt=0, le=5, allow_inf_nan=False)
    deadman_timeout_s: float = Field(default=0.15, gt=0, le=1, allow_inf_nan=False)
    feedback_timeout_s: float = Field(default=0.15, gt=0, le=1, allow_inf_nan=False)
    tf_frames_local: dict[str, str] = {"base_link": "dex1/base"}


class Dex1Base(HardwareModule, ConnectionModule):
    config: Dex1Config
    feedback_source: ClassVar[str] = "dds"
    position_command: In[JointState]
    gripper_command: In[Float32]
    joint_state: Out[JointState]
    motor_state: Out[JointState]
    motor_write: Out[MotorCommandArray]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._reading_lock = threading.Lock()
        self._reading: tuple[float, float, float, float] | None = None
        self._acquired: float | None = None
        self._target: tuple[float, float] | None = None
        self._estopped = False

    def receive_motor(self, q: float, dq: float, tau: float, *, stamp: float | None = None) -> None:
        if not all(math.isfinite(value) for value in (q, dq, tau)) or (
            stamp is not None and not math.isfinite(stamp)
        ):
            return
        with self._reading_lock:
            self._reading = (q, dq, tau, time.monotonic())
            self._acquired = stamp

    def write(self, values: Values) -> None:
        if self.config.feedback_only:
            raise RuntimeError("Dex1 is configured for feedback only")
        if self._estopped:
            raise RuntimeError("Dex1 emergency stop is latched; restart the stack")
        now = time.monotonic()
        with self._reading_lock:
            reading = self._reading
        if reading is None or now - reading[3] > self.config.feedback_timeout_s:
            raise RuntimeError("Dex1 feedback is absent or stale")
        requested = self.config.calibration.motor_position(
            values[f"{self.config.source}/finger_1/position"]
        )
        calibration = self.config.calibration
        if not calibration.command_closed_rad <= requested <= calibration.command_open_rad:
            raise ValueError("Dex1 target is outside the configured output-shaft limits")
        previous, elapsed = (
            (reading[0], 0.02)
            if self._target is None
            else (self._target[0], min(now - self._target[1], self.config.deadman_timeout_s))
        )
        # Reversing across the actual shaft angle starts immediately from measured q
        # instead of unwinding stale windup error against an obstruction.
        if (requested - reading[0]) * (previous - reading[0]) < 0.0:
            previous = reading[0]
        step = self.config.motor_velocity_limit * elapsed
        target = previous + max(-step, min(step, requested - previous))
        # Clamp PD tracking error so holding a rigid object stays within continuous
        # torque limits instead of tripping the M4010 stall/overcurrent fault.
        max_error = self.config.max_grasp_torque_nm / self.config.kp
        target = max(reading[0] - max_error, min(reading[0] + max_error, target))
        target = max(calibration.command_closed_rad, min(calibration.command_open_rad, target))
        self._send(target, self.config.kp, self.config.kd)
        self._target = (target, now)

    @abstractmethod
    def _send(self, q: float, kp: float, kd: float) -> None:
        """Send an output-shaft target and gains; zero gains remove effort."""

    def _record_write(self, stamp: float, q: float, kp: float, kd: float) -> None:
        """Output-shaft radians after rate limiting. Publish outside the hardware write."""
        self._on_loop(
            lambda: self.motor_write.publish(
                MotorCommandArray(timestamp=stamp, q=[q], kp=[kp], kd=[kd])
            )
        )

    def halt(self) -> None:
        self._target = None
        if self.config.feedback_only:
            return
        # The vendor service ignores DDS mode. Zero every effort term now;
        # its own 1 s subscriber timeout subsequently switches to BRAKE.
        self._send(0.0, 0.0, 0.0)

    @rpc
    def set_estop(self, estopped: bool) -> bool:
        """Latch zero effort and reject further targets until the stack restarts."""
        with self._hardware_lock:
            if not estopped:
                if self._estopped:
                    raise RuntimeError("Dex1 emergency stop is latched; restart the stack")
                return True
            self._estopped = True
            self.halt()
        return True

    async def handle_gripper_command(self, message: Float32) -> None:
        if self.config.feedback_only:
            return
        motor = self.config.calibration.opening_position(message.data)
        self.command(
            {
                f"{self.config.source}/finger_1/position": self.config.calibration.finger_position(
                    motor
                )
            }
        )

    async def handle_position_command(self, message: JointState) -> None:
        if self.config.feedback_only:
            return
        expected = f"{self.config.source}/finger_1"
        if list(message.name) != [expected] or len(message.position) != 1:
            raise ValueError(f"Dex1 commands need exactly one position for {expected}")
        self.command({f"{expected}/position": float(message.position[0])})

    async def main(self) -> AsyncIterator[None]:
        publishing = asyncio.create_task(self._publish_readings())
        try:
            yield
        finally:
            publishing.cancel()
            await asyncio.gather(publishing, return_exceptions=True)

    def feedback(self, after: float) -> tuple[float, JointState, JointState] | None:
        """One shaft sample and its corresponding two-finger projection."""
        with self._reading_lock:
            reading, stamp = self._reading, self._acquired
        if reading is None or reading[3] <= after:
            return None
        q, dq, tau, captured = reading
        if stamp is None:
            stamp = time.time() - (time.monotonic() - captured)
        source = self.config.source
        calibration = self.config.calibration
        motor = JointState(
            ts=stamp, name=[f"{source}/motor"], position=[q], velocity=[dq], effort=[tau]
        )
        fingers = JointState(
            ts=stamp,
            name=[f"{source}/{name}" for name in FINGER_NAMES],
            position=[calibration.finger_position(q)] * 2,
            velocity=[dq * calibration.meters_per_radian] * 2,
        )
        return captured, motor, fingers

    async def _feedback_ticks(self) -> AsyncIterator[None]:
        while True:
            yield
            await asyncio.sleep(0.02)

    async def _publish_readings(self) -> None:
        previous = 0.0
        async for _ in self._feedback_ticks():
            sample = self.feedback(previous)
            if sample:
                previous, motor, fingers = sample
                stamp = motor.ts
                self.motor_state.publish(motor)
                self.joint_state.publish(fingers)
                edges = self.tf_usd.moving_transforms(
                    {
                        f"{name}_joint": position
                        for name, position in zip(FINGER_NAMES, fingers.position, strict=True)
                    }
                )
                self.tf.publish(TFMessage(*self._usd_edges_as_namespaced_transforms(edges, stamp)))
            if not previous or time.monotonic() - previous > self.config.feedback_timeout_s:
                with self._hardware_lock:
                    if self._target is not None:
                        self.halt()

    @rpc
    def dex1_status(self) -> dict[str, Any]:
        with self._reading_lock:
            reading = self._reading
        age = None if reading is None else time.monotonic() - reading[3]
        return {
            "side": self.config.side,
            "estopped": self._estopped,
            "feedback_source": self.feedback_source,
            "feedback_age_s": age,
            "feedback_fresh": age is not None and age <= self.config.feedback_timeout_s,
            "motor_fault": None,
            "serial_feedback_age_s": None,
            "motor_position_rad": None if reading is None else reading[0],
        }
