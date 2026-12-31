# Copyright 2025-2026 Dimensional Inc.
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

"""G1 low-level DDS Module: rt/lowstate (sub) + rt/lowcmd (pub), unitree_hg IDL.

Streams: joint_state (Out[JointState]), imu (Out[Imu]),
position_command (In[JointState]), motor_command (In[MotorCommandArray]). 29 motors, ordering from
make_humanoid_joints("g1") (left leg -> right leg -> waist -> left arm -> right arm).
"""

from __future__ import annotations

from collections.abc import AsyncIterator
from dataclasses import dataclass
from functools import partial
import hashlib
import math
import os
import threading
from threading import Thread
import time
from typing import TYPE_CHECKING, Annotated, Any, ClassVar, Literal

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.utils.generic import high_rate_worker_gc, pin_worker, set_worker_nice

if TYPE_CHECKING:
    from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.connection.connection_module import ConnectionConfig, ConnectionModule
from dimos.control.contract.convert import joint_state_to_values, motor_command_to_values
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import PD_INTERFACES
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.String import String
from dimos.robot.assets.model import RobotModel
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL, G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import (
    DAMPING_KD,
    FEEDBACK_TIMEOUT_SECONDS,
    JOINT_VELOCITY_LIMIT,
    G1ControlError,
    check_joint_velocities,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Unitree SDK sentinels meaning "no command" for that DOF.
POS_STOP: float = 2.146e9
VEL_STOP: float = 16000.0

_NUM_MOTORS = 29
_NUM_MOTOR_SLOTS = 35  # G1 hg LowCmd has 35 slots; only 29 are used
# Default mode_machine for the 29-DOF G1 gear variant. Users can override
# G1WholeBodyConnectionConfig.mode_machine for other firmware/hardware
# variants.
_MODE_MACHINE_G1: int = 5

# Joint names sourced from the canonical helper. Order matches the motor index
# convention above. The model and command encoder use this same name -> motor-index mapping.
assert len(G1_JOINT_NAMES) == _NUM_MOTORS


def _imu_from_unitree_wxyz(
    quaternion: tuple[float, float, float, float],
    gyroscope: tuple[float, float, float],
    accelerometer: tuple[float, float, float],
    *,
    frame_id: str,
    ts: float,
) -> Imu:
    _w, x, y, z = quaternion
    return Imu(
        orientation=Quaternion(x, y, z, _w),
        angular_velocity=Vector3(*gyroscope),
        linear_acceleration=Vector3(*accelerometer),
        frame_id=frame_id,
        ts=ts,
    )


_Gain = Annotated[float, Field(ge=0.0, allow_inf_nan=False)]


class G1WholeBodyConnectionConfig(ConnectionConfig):
    source: str = "g1"
    model: RobotModel | None = G1_JOINT_MODEL
    joint_commands: dict[str, tuple[Interface, ...]] = {
        name: (Interface.POSITION,) for name in G1_JOINT_NAMES
    }
    kp: tuple[_Gain, ...] = Field(default=(40.0,) * _NUM_MOTORS, min_length=29, max_length=29)
    kd: tuple[_Gain, ...] = Field(default=(3.0,) * _NUM_MOTORS, min_length=29, max_length=29)
    feedback_timeout_s: float = Field(default=FEEDBACK_TIMEOUT_SECONDS, gt=0.0, allow_inf_nan=False)
    joint_velocity_limit: float = Field(default=JOINT_VELOCITY_LIMIT, gt=0.0, allow_inf_nan=False)
    network_interface: str = Field(default="")
    feedback_cpu: int | None = None
    writer_cpu: int | None = None
    release_sport_mode: bool = True
    record_motor_writes: bool = False
    record_motor_telemetry: bool = False
    commissioning: Literal["shadow", "supported_stand", "operator"] | None = None
    publish_rate_hz: float = Field(default=500.0, gt=0.0, allow_inf_nan=False)
    # DDS command refresh and feedback decoding have different timing needs.
    # Keep the writer at firmware rate without forcing Python to deserialize
    # and forward every LowState sample at that rate as well.
    feedback_rate_hz: float = Field(default=500.0, gt=0.0, allow_inf_nan=False)
    frame_id: str = "g1_pelvis"
    mode_machine: int = _MODE_MACHINE_G1
    # Stiffness soft-start on taking low-level control: the first commands go
    # out with full damping (kd) but kp and tau scaled in over this window,
    # mirroring the remote's damp -> lock-stand feel. Full commanded stiffness
    # in the very first frame slams the robot from wherever it hangs to the
    # commanded pose. 0 disables.
    soft_start_seconds: float = Field(default=3.0, ge=0.0, allow_inf_nan=False)


@dataclass(frozen=True)
class G1LowStateSnapshot:
    """Motor and IMU data copied from one G1 LowState frame.

    Attributes:
        positions: Motor positions for the 29 controllable G1 motors.
        velocities: Motor velocities for the 29 controllable G1 motors.
        efforts: Estimated motor torques for the 29 controllable G1 motors.
        quaternion: IMU orientation in Unitree/MuJoCo w,x,y,z order.
        gyroscope: IMU angular velocity in rad/s.
        accelerometer: IMU linear acceleration in m/s^2.
    """

    positions: list[float]
    velocities: list[float]
    efforts: list[float]
    quaternion: tuple[float, float, float, float]
    gyroscope: tuple[float, float, float]
    accelerometer: tuple[float, float, float]


@dataclass(frozen=True)
class G1MotorTelemetry:
    """One accepted hardware LowState in G1_JOINT_NAMES order.

    ts is the host reception time shared with joint_state and imu. Preserve
    the firmware tick, both temperature channels and raw status bits. Keeping
    the measured motion and torque here makes the frame self-contained even
    when a recorder misses a separate joint_state message.
    """

    ts: float
    tick: int
    mode_machine: int
    mode_pr: int
    q: tuple[float, ...]
    dq: tuple[float, ...]
    tau_est: tuple[float, ...]
    mode: tuple[int, ...]
    motorstate: tuple[int, ...]
    temperature: tuple[tuple[int, int], ...]
    vol: tuple[float, ...]

    @classmethod
    def from_low_state(cls, ts: float, frame: LowState_) -> G1MotorTelemetry:
        motors = frame.motor_state[:_NUM_MOTORS]
        return cls(
            ts=ts,
            tick=frame.tick,
            mode_machine=frame.mode_machine,
            mode_pr=frame.mode_pr,
            q=tuple(m.q for m in motors),
            dq=tuple(m.dq for m in motors),
            tau_est=tuple(m.tau_est for m in motors),
            mode=tuple(m.mode for m in motors),
            motorstate=tuple(m.motorstate for m in motors),
            temperature=tuple((m.temperature[0], m.temperature[1]) for m in motors),
            vol=tuple(m.vol for m in motors),
        )


@dataclass(frozen=True)
class G1MotorWrite:
    """First successful driver publication per PD command, joined by source stamp and SHA-256.

    Times are host Unix seconds. The SDK return is not a motor acknowledgement.
    """

    ts: float
    command_sha256: str
    received_ts: float
    write_start_ts: float
    write_end_ts: float
    # The driver scales stiffness and feedforward during the first hardware ramp.
    kp_tau_scale: float = 1.0
    boundary: str = "dds"

    @classmethod
    def from_command(
        cls,
        command: MotorCommandArray,
        received: float,
        started: float,
        finished: float,
        *,
        scale: float = 1.0,
        boundary: str = "dds",
    ) -> G1MotorWrite:
        return cls(
            command.timestamp,
            hashlib.sha256(command.lcm_encode()).hexdigest(),
            received,
            started,
            finished,
            scale,
            boundary,
        )


class G1WholeBodyConnection(ConnectionModule):
    """G1 humanoid Module - owns the DDS connection in its own worker."""

    dedicated_worker: ClassVar[bool] = True
    config: G1WholeBodyConnectionConfig

    position_command: In[JointState]
    motor_command: In[MotorCommandArray]
    motor_preview: In[MotorCommandArray]
    motor_write: Out[G1MotorWrite]
    motor_telemetry: Out[G1MotorTelemetry]
    joint_state: Out[JointState]
    imu: Out[Imu]
    g1_fault: Out[String]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)

        self._publisher: ChannelPublisher | None = None
        self._subscriber: ChannelSubscriber | None = None
        self._low_cmd: LowCmd_ | None = None
        self._low_state: LowState_ | None = None
        self._state_received_at = float("-inf")
        self._state_stamp = 0.0
        self._crc: CRC | None = None
        # mode_machine: resolved from config at start(). We log a one-shot
        # warning if the first LowState disagrees, which is the early signal
        # that this robot variant needs a different configured value.
        self._mode_machine: int | None = None
        self._mode_machine_verified: bool = False
        self._reported_mode_machine: int | None = None
        # The pump owns the mutable SDK packet. Keep encoding and DDS I/O
        # outside the short state lock used by feedback and target callbacks.
        self._writer_lock = threading.Lock()
        self._dds_lock = threading.Lock()
        self._pending_stamp: float | None = None
        self._max_admission_age = 0.0
        self._stop_event = threading.Event()
        self._publish_thread: Thread | None = None
        self._command_thread: Thread | None = None
        self._last_feedback_tick: int | None = None
        self._targets: tuple[float, ...] | None = None
        self._pd_values: tuple[tuple[float, float, float, float], ...] | None = None
        self._encoded_targets: tuple[float, ...] | None = None
        self._first_write: tuple[MotorCommandArray, float] | None = None
        self._unique_writes = 0
        self._max_write_age = 0.0
        self._command_frames_sent = 0
        self._deliveries = 0
        self._last_delivery = -math.inf
        self._last_source_stamp = -math.inf
        self._max_source_gap = 0.0
        self._late_deliveries = 0
        self._max_delivery_gap = 0.0
        self._max_delivery_age = 0.0
        self._missed_deadlines = 0
        self._invalid_deliveries = 0
        self._stand_deadline = -math.inf
        self._stand_command_stamp = math.inf
        self._command_received_at = float("-inf")
        self._fault_reason: str | None = None
        # Soft-start clock, armed by the first motor command after start().
        self._soft_start_t0: float | None = None
        self._soft_start_done = False

    @rpc
    def start(self) -> None:
        super().start()
        # The command transport already has a dedicated, serialized receiver
        # and a one-message queue. Never requeue it behind body TF on asyncio.
        if self.config.commissioning == "shadow":
            self.register_disposable(
                Disposable(self.motor_preview.subscribe(self._on_motor_preview))
            )
            return
        self.register_disposable(Disposable(self.motor_command.subscribe(self._on_motor_command)))
        if self.config.commissioning:
            return
        self.register_disposable(
            Disposable(
                self.position_command.subscribe(
                    lambda msg: self.command(joint_state_to_values(msg, (Interface.POSITION,)))
                )
            )
        )

    def _measure_delivery(self, command: MotorCommandArray) -> float:
        # Receipt is independent of the recorder and of the 500 Hz DDS refresh.
        # Never update command ownership or the watchdog from these counters.
        received = time.monotonic()
        wall_time = time.time()
        age = wall_time - command.timestamp
        with self._dds_lock:
            if self._deliveries:
                gap = received - self._last_delivery
                self._max_source_gap = max(
                    self._max_source_gap, command.timestamp - self._last_source_stamp
                )
                if gap > 0.04:
                    self._late_deliveries += 1
                self._max_delivery_gap = max(self._max_delivery_gap, gap)
                if gap >= self.config.deadman_timeout_s:
                    self._missed_deadlines += 1
            self._last_delivery = received
            self._last_source_stamp = command.timestamp
            self._max_delivery_age = max(self._max_delivery_age, age)
            self._deliveries += 1
            if not 0 <= age <= 0.04:
                self._invalid_deliveries += 1

        return wall_time

    def _on_motor_preview(self, command: MotorCommandArray) -> None:
        """Exercise the same decoder and joint limits without a DDS writer or grant."""
        if self.config.commissioning != "shadow":
            return
        self._measure_delivery(command)
        if self._validate_own_command(motor_command_to_values(command, G1_JOINT_NAMES)) is None:
            with self._dds_lock:
                self._invalid_deliveries += 1

    def _on_motor_command(self, command: MotorCommandArray) -> None:
        if self.config.commissioning == "shadow":
            return
        received = self._measure_delivery(command)
        if self.config.commissioning == "supported_stand":
            # A queued or replayed packet cannot claim the initial grant,
            # or keep a previously accepted posture alive indefinitely.
            with self._dds_lock:
                age = time.time() - command.timestamp
                self._max_admission_age = max(self._max_admission_age, age)
                if not command.timestamp > self._stand_command_stamp:
                    self._latch_fault_locked(
                        "Unauthorized or stale standing target (timestamp order)"
                    )
                    return
                if not 0 <= age <= 0.04:
                    self._latch_fault_locked(
                        f"Rejected stale standing target ({age * 1000:.1f} ms)"
                    )
                    return
                self._stand_command_stamp = command.timestamp
        values = motor_command_to_values(command, G1_JOINT_NAMES)
        if self.config.record_motor_writes or self.config.commissioning == "operator":
            self._dispatch_command(values, partial(self.write, receipt=(command, received)))
        else:
            self.command(values)

    async def main(self) -> AsyncIterator[None]:
        with high_rate_worker_gc():
            yield

    def connect(self) -> None:
        if self.config.feedback_cpu is not None:
            pin_worker(self.config.feedback_cpu)
            set_worker_nice(-10)
        if self._fault_reason is not None:
            raise G1ControlError("G1 damping stop is latched; restart the stack")
        self._stop_event.clear()
        self._encoded_targets = None
        self._first_write = None
        self._state_received_at = float("-inf")
        self._mode_machine_verified = False
        self._reported_mode_machine = None
        self._last_feedback_tick = None
        self._stand_deadline = -math.inf
        self._stand_command_stamp = math.inf
        if (
            self.config.commissioning in ("shadow", "supported_stand")
            and self.config.release_sport_mode
        ):
            raise G1ControlError("Commissioning cannot release the vendor controller")
        if self.config.commissioning == "supported_stand" and (
            self.config.soft_start_seconds < 3
            or self.config.joint_commands != {name: PD_INTERFACES for name in G1_JOINT_NAMES}
        ):
            raise G1ControlError("Supported standing requires 29 PD targets and a soft start")
        # Lazy SDK imports - file must import cleanly outside the [unitree-dds] extra.
        from unitree_sdk2py.core.channel import (
            ChannelFactoryInitialize,
            ChannelPublisher,
            ChannelSubscriber,
        )
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC

        nic = self.config.network_interface
        logger.info(f"Initializing DDS (G1 wholebody) interface={nic!r}...")
        try:
            if nic:
                ChannelFactoryInitialize(0, nic)
            else:
                ChannelFactoryInitialize(0)
        except Exception as e:
            # Idempotent - already initialised by a sibling participant is fine.
            logger.debug(f"ChannelFactoryInitialize raised (likely already init'd): {e}")

        if self.config.commissioning != "shadow":
            self._publisher = ChannelPublisher("rt/lowcmd", LowCmd_)
            self._publisher.Init()

        # Passive subscriber - Read() per tick from the publish loop.  The
        # callback variant (Init(self._on_low_state, 10)) doesn't fire
        # reliably under cyclonedds on macOS, which used to leave us
        # blocked here forever waiting for a first LowState.
        self._subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self._subscriber.Init(None, 0)
        self._crc = CRC()
        if self.config.commissioning == "shadow":
            self._mode_machine = int(self.config.mode_machine)
            self._start_feedback()
            return

        # POS_STOP/VEL_STOP + zero gains so the robot can't twitch pre-command.
        self._low_cmd = unitree_hg_msg_dds__LowCmd_()
        self._low_cmd.mode_pr = 0  # PR (pitch/roll) mode
        # mode_machine is a static value for a given robot variant.
        self._mode_machine = int(self.config.mode_machine)
        self._low_cmd.mode_machine = self._mode_machine
        for i in range(_NUM_MOTOR_SLOTS):
            self._low_cmd.motor_cmd[i].mode = 0x01  # enable
            self._low_cmd.motor_cmd[i].q = POS_STOP
            self._low_cmd.motor_cmd[i].kp = 0
            self._low_cmd.motor_cmd[i].dq = VEL_STOP
            self._low_cmd.motor_cmd[i].kd = 0
            self._low_cmd.motor_cmd[i].tau = 0

        if self.config.release_sport_mode:
            logger.info("Releasing sport mode...")
            self._release_sport_mode()
        else:
            logger.info("Skipping sport mode release (release_sport_mode=False)")

        logger.info("G1WholeBodyConnection connected", mode_machine=self._mode_machine)

        # Fresh soft-start every time control is (re)acquired.
        self._soft_start_t0 = None
        self._soft_start_done = False

        self._start_feedback()
        self._command_thread = Thread(
            target=self._command_loop, name="g1-command-writer", daemon=True
        )
        self._command_thread.start()
        if self.config.writer_cpu is not None:
            tid = self._command_thread.native_id
            assert tid is not None
            os.sched_setaffinity(tid, {self.config.writer_cpu})  # type: ignore[attr-defined]  # Linux

    def _start_feedback(self) -> None:
        self._publish_thread = Thread(
            target=self._publish_loop, name="g1-wholebody-pump", daemon=True
        )
        self._publish_thread.start()

    @rpc
    def prepare_supported_stand(self) -> None:
        """Check exclusive ownership on operator activation, without releasing sport mode.

        Accept the first complete posture command only within the connection
        watchdog interval. No motor packet is sent by this call.
        """
        if self.config.commissioning != "supported_stand":
            raise G1ControlError("Launch in supported stand commissioning mode first")
        self._release_sport_mode(check_only=True)
        with self._dds_lock:
            now = time.monotonic()
            if (
                self._fault_reason
                or self._low_state is None
                or self._command_frames_sent
                or not self._mode_machine_verified
                or now - self._state_received_at >= self.config.feedback_timeout_s
            ):
                raise G1ControlError("Supported stand requires fresh, verified idle body feedback")
            self._stand_deadline = now + min(0.1, self.config.deadman_timeout_s)
            self._stand_command_stamp = time.time()

    @rpc
    def stop(self) -> None:
        super().stop()
        self._stop_event.set()
        if self._publish_thread is not None and self._publish_thread.is_alive():
            self._publish_thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            self._publish_thread = None

        if self._command_thread is not None:
            self._command_thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            self._command_thread = None

        # Leave the last accepted firmware command in damping on shutdown.
        try:
            with self._writer_lock:
                self._send_damping_locked()
        except (OSError, RuntimeError) as error:
            logger.warning("Final G1 damping command failed", error=str(error))

        # Close DDS endpoints explicitly - GC-based cleanup races with in-flight
        # callbacks and segfaults on process exit (mirrors the Go2 adapter).
        if self._subscriber is not None:
            try:
                self._subscriber.Close()
            except (OSError, RuntimeError) as e:
                logger.warning(f"ChannelSubscriber Close raised: {e}")
        if self._publisher is not None:
            try:
                self._publisher.Close()
            except (OSError, RuntimeError) as e:
                logger.warning(f"ChannelPublisher Close raised: {e}")

        self._publisher = None
        self._subscriber = None
        self._low_cmd = None
        self._low_state = None
        self._mode_machine = None
        self._crc = None

        logger.info("G1WholeBodyConnection disconnected")

    def _drain_low_state(self) -> bool:
        """Pull the freshest LowState frame off the subscriber and stash it."""
        sub = self._subscriber
        if sub is None:
            return False
        fresh = sub.Read()
        stamp = time.time()
        if fresh is None:
            return False
        # A corrupt frame cannot renew a watchdog or contribute to a preview.
        # Verify the checksum outside the command writer's lock.
        if self.config.commissioning and (self._crc is None or self._crc.Crc(fresh) != fresh.crc):
            with self._dds_lock:
                self._latch_fault_locked("LowState CRC mismatch")
            return False
        with self._dds_lock:
            if fresh.tick == self._last_feedback_tick:
                return False
            if self.config.commissioning and self._last_feedback_tick is not None:
                # The firmware's unsigned tick wraps. Never re-stamp an older
                # packet after a reset as a new independent measurement.
                if (int(fresh.tick) - self._last_feedback_tick) % (1 << 32) >= 1 << 31:
                    self._latch_fault_locked("G1 feedback clock went backwards")
                    return False
            try:
                check_joint_velocities(
                    [float(fresh.motor_state[i].dq) for i in range(_NUM_MOTORS)],
                    self.config.joint_velocity_limit,
                )
                values = [float(fresh.motor_state[i].q) for i in range(_NUM_MOTORS)]
                values.extend(fresh.imu_state.quaternion)
                values.extend(fresh.imu_state.gyroscope)
                if self.config.commissioning:
                    self._reported_mode_machine = int(fresh.mode_machine)
                    if self._reported_mode_machine != self._mode_machine and (
                        self._mode_machine_verified or self.config.commissioning != "operator"
                    ):
                        raise G1ControlError(
                            f"LowState mode_machine {self._reported_mode_machine}, "
                            f"configured {self._mode_machine}. Verify the G1 variant"
                        )
                    if fresh.mode_pr != 0:
                        raise G1ControlError("Expected pitch/roll ankle feedback for Holosoma")
                    for i, name in enumerate(G1_JOINT_NAMES):
                        code = fresh.motor_state[i].motorstate
                        if code:
                            raise G1ControlError(f"LowState {name} motor {i} reports {code:#x}")
                    values.extend(fresh.imu_state.accelerometer)
                    values.extend(fresh.motor_state[i].tau_est for i in range(_NUM_MOTORS))
                    if abs(math.hypot(*fresh.imu_state.quaternion) - 1) > 0.001:
                        raise G1ControlError("Invalid standing IMU orientation")
                if not all(math.isfinite(value) for value in values):
                    raise G1ControlError("non-finite robot feedback")
            except G1ControlError as error:
                self._latch_fault_locked(str(error))
                if self.config.commissioning:
                    return False
            self._last_feedback_tick = int(fresh.tick)
            self._low_state = fresh
            self._state_stamp = stamp
            self._state_received_at = time.monotonic()
        self._verify_mode_machine_once(fresh)
        if self.config.record_motor_telemetry:
            # Capture this exact DDS frame, not the latest one when the callback
            # runs. Do the copying and serialization off the feedback thread.
            self._on_loop(
                lambda: self.motor_telemetry.publish(G1MotorTelemetry.from_low_state(stamp, fresh))
            )
        return True

    def _verify_mode_machine_once(self, sample: LowState_) -> None:
        """Adopt the firmware-reported mode_machine if it differs from config.

        Commands with a wrong mode_machine are silently rejected, and the
        reported value varies per boot on some G1 units, so the configured
        value is only a default until the first LowState tells us the truth.
        """
        if self._mode_machine_verified:
            return
        self._mode_machine_verified = True
        actual = int(sample.mode_machine)
        if actual != self._mode_machine:
            logger.warning(
                "mode_machine mismatch; adopting the firmware-reported value "
                "(commands with the configured one would be silently rejected).",
                configured=self._mode_machine,
                reported=actual,
            )
            with self._dds_lock:
                self._mode_machine = actual

    def _snapshot_motor_imu(self) -> G1LowStateSnapshot | None:
        """Return the latest real motor/IMU sample, or None before first LowState."""
        with self._dds_lock:
            ls = self._low_state
            if ls is None:
                return None
            return G1LowStateSnapshot(
                positions=[float(ls.motor_state[i].q) for i in range(_NUM_MOTORS)],
                velocities=[float(ls.motor_state[i].dq) for i in range(_NUM_MOTORS)],
                efforts=[float(ls.motor_state[i].tau_est) for i in range(_NUM_MOTORS)],
                quaternion=(
                    float(ls.imu_state.quaternion[0]),
                    float(ls.imu_state.quaternion[1]),
                    float(ls.imu_state.quaternion[2]),
                    float(ls.imu_state.quaternion[3]),
                ),
                gyroscope=(
                    float(ls.imu_state.gyroscope[0]),
                    float(ls.imu_state.gyroscope[1]),
                    float(ls.imu_state.gyroscope[2]),
                ),
                accelerometer=(
                    float(ls.imu_state.accelerometer[0]),
                    float(ls.imu_state.accelerometer[1]),
                    float(ls.imu_state.accelerometer[2]),
                ),
            )

    def _publish_motor_state_and_imu(
        self, now: float, frame_id: str, sample: G1LowStateSnapshot
    ) -> None:
        self.joint_state.publish(
            JointState(
                ts=now,
                frame_id=frame_id,
                name=G1_JOINT_NAMES,
                position=sample.positions,
                velocity=sample.velocities,
                effort=sample.efforts,
            )
        )
        # Unitree reports quaternions as (w,x,y,z); Imu/Quaternion stores (x,y,z,w).
        self.imu.publish(
            _imu_from_unitree_wxyz(
                sample.quaternion,
                sample.gyroscope,
                sample.accelerometer,
                frame_id=frame_id,
                ts=now,
            )
        )

    def _publish_loop(self) -> None:
        period = 1.0 / self.config.feedback_rate_hz
        next_tick = time.perf_counter()
        frame_id = self.config.frame_id

        while not self._stop_event.is_set():
            try:
                fresh = self._drain_low_state()
                sample = self._snapshot_motor_imu() if fresh else None
            except Exception:
                logger.exception("G1 feedback pump failed")
                with self._dds_lock:
                    self._latch_fault_locked("feedback pump failed")
                return
            if sample is not None:
                self._publish_motor_state_and_imu(
                    now=self._state_stamp, frame_id=frame_id, sample=sample
                )

            next_tick += period
            sleep_for = next_tick - time.perf_counter()
            if sleep_for > 0:
                self._stop_event.wait(sleep_for)
            else:
                next_tick = time.perf_counter()

    def _soft_start_scale(self, now: float) -> float:
        """Stiffness scale in [0, 1] for this command frame. Caller holds the lock."""
        duration = self.config.soft_start_seconds
        if duration <= 0.0:
            return 1.0
        if self._soft_start_t0 is None:
            self._soft_start_t0 = now
            logger.info(
                "Soft-start: full damping now, stiffness ramping in",
                duration_seconds=duration,
            )
        scale = min(1.0, (now - self._soft_start_t0) / duration)
        if scale >= 1.0 and not self._soft_start_done:
            self._soft_start_done = True
            logger.info("Soft-start complete - full commanded stiffness")
        return scale

    def write(
        self, values: dict[str, float], *, receipt: tuple[MotorCommandArray, float] | None = None
    ) -> None:
        if self.config.commissioning == "shadow":
            raise G1ControlError("Shadow mode has no G1 command writer")
        keys = [f"{name}/position" for name in G1_JOINT_NAMES]
        if not all(key in values for key in keys):
            raise ValueError("G1 requires a complete 29-joint position command")
        uses_pd = any(
            Interface.KP in interfaces for interfaces in self.config.joint_commands.values()
        )
        if uses_pd and not all(
            f"{name}/{field}" in values for name in G1_JOINT_NAMES for field in PD_INTERFACES
        ):
            raise ValueError("G1 motor_command requires all 29 complete PD targets")
        pd_values = tuple(
            (
                values.get(f"{name}/velocity", 0.0),
                values.get(f"{name}/kp", self.config.kp[i]),
                values.get(f"{name}/kd", self.config.kd[i]),
                values.get(f"{name}/effort", 0.0),
            )
            for i, name in enumerate(G1_JOINT_NAMES)
        )
        with self._dds_lock:
            if self._fault_reason is not None:
                raise G1ControlError(self._fault_reason)
            if (
                self.config.commissioning == "supported_stand"
                and not self._command_frames_sent
                and time.monotonic() >= self._stand_deadline
            ):
                raise G1ControlError("Missing or expired stand activation")
            if (
                self._low_state is None
                or time.monotonic() - self._state_received_at > self.config.feedback_timeout_s
            ):
                raise ValueError("G1 requires fresh measured low-state before commanding motors")
            if self._low_cmd is None or self._publisher is None or self._crc is None:
                raise RuntimeError("G1 DDS is not connected")
            targets = tuple(values[key] for key in keys)
            if self.config.commissioning == "supported_stand":
                for i, (q, (dq, kp, kd, tau)) in enumerate(zip(targets, pd_values, strict=True)):
                    measured = self._low_state.motor_state[i]
                    if (
                        not all(math.isfinite(x) for x in (q, dq, kp, kd, tau))
                        or kp <= 0
                        or kd <= 0
                        or abs(measured.dq) > 0.5
                        or (
                            not self._command_frames_sent
                            and (abs(q - measured.q) > 0.03 or dq != 0 or tau != 0)
                        )
                    ):
                        raise G1ControlError(f"Unsafe supported-stand target at motor {i}")
            self._targets = targets
            self._pd_values = pd_values
            self._command_received_at = time.monotonic()
            self._first_write = receipt
            if self.config.commissioning == "supported_stand" and self._command_thread is not None:
                self._pending_stamp = self._stand_command_stamp
        # Never drive the SDK from the incoming message handler in addition
        # to the refresh thread. Synchronous connections have no pump.
        if self._command_thread is None:
            self._publish_latest_command(self._command_received_at)

    def _send_targets_locked(
        self,
        now: float,
        targets: tuple[float, ...],
        pd_values: tuple[tuple[float, float, float, float], ...] | None,
    ) -> None:
        assert self._low_cmd is not None and self._publisher is not None and self._crc is not None
        assert self._mode_machine is not None
        # write() creates a new target tuple for every complete PD command,
        # even when only a gain changed. The writer alone mutates the SDK packet.
        # A refresh of an unchanged packet needs neither repacking nor a new CRC.
        scale = self._soft_start_scale(now)
        if targets is not self._encoded_targets or self._low_cmd.mode_machine != self._mode_machine:
            self._low_cmd.mode_machine = self._mode_machine
            for i, target in enumerate(targets):
                motor = self._low_cmd.motor_cmd[i]
                velocity, kp, kd, effort = (
                    pd_values[i]
                    if pd_values is not None
                    else (0.0, self.config.kp[i], self.config.kd[i], 0.0)
                )
                motor.q, motor.dq = target, velocity
                motor.kp, motor.kd, motor.tau = kp * scale, kd, effort * scale
            self._low_cmd.crc = self._crc.Crc(self._low_cmd)
            self._encoded_targets = targets if scale == 1.0 else None
        with self._dds_lock:
            # A later target or a stop can win while we prepare the packet.
            if self._targets is not targets or self._fault_reason is not None:
                return
            if self._pending_stamp is not None:
                age = time.time() - self._pending_stamp
                if not 0 <= age <= 0.04:
                    self._latch_fault_locked(
                        f"Rejected stale target before DDS ({age * 1000:.1f} ms)"
                    )
                    return
                self._pending_stamp = None
            if not self._check_deadlines_locked(time.monotonic()):
                return
            receipt, self._first_write = self._first_write, None
        started = time.time() if receipt is not None else 0.0
        try:
            if self._publisher.Write(self._low_cmd) is False:
                raise G1ControlError("DDS writer rejected G1 command")
        except Exception:
            with self._dds_lock:
                self._latch_fault_locked("motor command publication failed")
            raise
        finished = time.time() if receipt is not None else 0.0
        with self._dds_lock:
            self._command_frames_sent += 1
            if receipt is not None:
                self._unique_writes += 1
                self._max_write_age = max(self._max_write_age, finished - receipt[0].timestamp)
        if receipt is not None:
            # Hashing and recording stay off the writer thread.
            command, received = receipt
            self._on_loop(
                lambda: self.motor_write.publish(
                    G1MotorWrite.from_command(command, received, started, finished, scale=scale)
                )
            )

    def _check_deadlines_locked(self, now: float) -> bool:
        if self._targets is not None and self._fault_reason is None:
            if now - self._command_received_at >= self.config.deadman_timeout_s:
                self._latch_fault_locked("motor command timeout")
            elif now - self._state_received_at >= self.config.feedback_timeout_s:
                self._latch_fault_locked("robot feedback timeout")
        return self._fault_reason is None

    def _publish_latest_command(self, now: float) -> None:
        """Refresh DDS independently of inference. Stale targets latch damping."""
        with self._writer_lock:
            with self._dds_lock:
                healthy = self._check_deadlines_locked(now)
                targets, pd = self._targets, self._pd_values
            if not healthy:
                self._send_damping_locked()
            elif targets is not None:
                self._send_targets_locked(now, targets, pd)

    def _command_loop(self) -> None:
        period = 1.0 / self.config.publish_rate_hz
        next_at = time.monotonic()
        last_report = 0.0
        while not self._stop_event.is_set():
            now = time.monotonic()
            try:
                self._publish_latest_command(now)
            except Exception:
                # DDS may recover. Keep retrying damping, never the old target.
                with self._dds_lock:
                    self._latch_fault_locked("motor command publication failed")
            with self._dds_lock:
                fault = self._fault_reason
            if fault is not None and now - last_report >= 0.5:
                try:
                    self.g1_fault.publish(String(fault))
                except Exception:
                    logger.exception("G1 fault status publication failed")
                last_report = now
            next_at = max(next_at + period, time.monotonic())
            self._stop_event.wait(max(0.0, next_at - time.monotonic()))

    def _latch_fault_locked(self, reason: str) -> None:
        if self._fault_reason is None:
            self._fault_reason = reason
            self._targets = None
            self._report(f"G1 damping stop latched; restart required: {reason}")

    def _send_damping_locked(self) -> None:
        if self.config.commissioning and not self._command_frames_sent:
            return
        if self._low_cmd is None or self._crc is None or self._publisher is None:
            return
        self._encoded_targets = None
        self._low_cmd.mode_machine = self._mode_machine
        for i in range(_NUM_MOTORS):
            motor = self._low_cmd.motor_cmd[i]
            motor.q, motor.dq = POS_STOP, 0.0
            motor.kp, motor.kd, motor.tau = 0.0, DAMPING_KD, 0.0
        self._low_cmd.crc = self._crc.Crc(self._low_cmd)
        self._publisher.Write(self._low_cmd)

    def halt(self) -> None:
        """Latch damping: new targets cannot resume control until the stack restarts."""
        with self._dds_lock:
            self._latch_fault_locked("connection halted")
        with self._writer_lock:
            self._send_damping_locked()

    @rpc
    def command_stream_status(self) -> dict[str, Any]:
        """DDS target-delivery diagnostics; times are local receipt ages."""
        with self._dds_lock:
            now = time.monotonic()
            return {
                "commissioning": self.config.commissioning,
                "configured_mode_machine": self.config.mode_machine,
                "reported_mode_machine": self._reported_mode_machine,
                "mode_machine_verified": self._mode_machine_verified,
                "last_feedback_tick": self._last_feedback_tick,
                "configured_rate_hz": self.config.publish_rate_hz,
                "feedback_rate_hz": self.config.feedback_rate_hz,
                "frames_sent": self._command_frames_sent,
                "pd_commands_written": self._unique_writes,
                "max_command_to_dds_ms": self._max_write_age * 1000,
                "deliveries": self._deliveries,
                "last_delivery_age_ms": (now - self._last_delivery) * 1000
                if self._deliveries
                else None,
                "max_delivery_gap_ms": self._max_delivery_gap * 1000,
                "max_transport_age_ms": self._max_delivery_age * 1000,
                "max_admission_age_ms": self._max_admission_age * 1000,
                "max_source_gap_ms": self._max_source_gap * 1000,
                "delivery_gaps_over_40ms": self._late_deliveries,
                "delivery_timeouts": self._missed_deadlines,
                "invalid_deliveries": self._invalid_deliveries,
                "latest_command_age_ms": (now - self._command_received_at) * 1000
                if math.isfinite(self._command_received_at)
                else None,
                "feedback_age_ms": (now - self._state_received_at) * 1000
                if math.isfinite(self._state_received_at)
                else None,
                "fault_reason": self._fault_reason,
            }

    def _release_sport_mode(self, *, check_only: bool = False) -> None:
        """Loop ReleaseMode until MotionSwitcher reports no active controller.

        Bails early if the first CheckMode reports nothing active.  That
        matters for back-to-back ``dimos run`` invocations: the first run
        already released sport mode, so on a clean second start there's
        nothing to release.  Calling ReleaseMode anyway opens a window
        where motor controllers are mid-handoff while we're already
        publishing rt/lowcmd, which has been observed to cause horrible
        mechanical noise from the gearboxes.
        """
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient,
        )

        msc = MotionSwitcherClient()
        msc.SetTimeout(5.0)
        msc.Init()

        # CheckMode returns (status, None) - or (status, {"name": ""}) on
        # some firmwares - once nothing is active.  Treat both as "already
        # released" and return without poking ReleaseMode.
        status, result = msc.CheckMode()
        if status != 0:
            raise G1ControlError(f"Cannot verify Unitree controller ownership: CheckMode={status}")
        if check_only:
            if not isinstance(result, dict) or result.get("name") != "":
                raise G1ControlError("Cannot commission while another controller may be active")
            return
        if not result or not result.get("name"):
            logger.info("Sport mode already released - skipping ReleaseMode")
            return

        deadline = time.monotonic() + 15.0
        while result and result.get("name"):
            if time.monotonic() >= deadline:
                raise G1ControlError("Unitree controller did not release within 15 seconds")
            status, _ = msc.ReleaseMode()
            if status != 0:
                raise G1ControlError(f"Unitree controller release failed: ReleaseMode={status}")
            status, result = msc.CheckMode()
            if status != 0:
                raise G1ControlError(
                    f"Cannot confirm Unitree controller release: CheckMode={status}"
                )
            time.sleep(1)

        logger.info("Sport mode released - low-level control active")
