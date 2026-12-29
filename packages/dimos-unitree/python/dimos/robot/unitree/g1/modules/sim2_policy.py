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

"""Example policy host for testing sim2's two independent data contracts.

Uses the existing GR00T task unchanged. This is a simulation demonstration,
not a replacement connection, coordinator, or hardware firmware emulator.
"""

import math
import threading
import time
from typing import Any

import numpy as np
from pydantic import Field

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.components import make_humanoid_joints
from dimos.control.task import CoordinatorState, JointStateSnapshot, SensorStateSnapshot
from dimos.control.tasks.g1_groot_wbc_task.g1_groot_wbc_task import (
    G1_GROOT_KD,
    G1_GROOT_KP,
    G1GrootWBCTask,
    G1GrootWBCTaskConfig,
)
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.modules.sim2_scene import desk_model
from dimos.sim2.description import SceneConfig, joint_paths
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.pacing import Waker
from dimos.utils.data import LfsPath
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

JOINTS = tuple(n + "_joint" for n in make_humanoid_joints("g1"))
POLICY = G1GrootWBCTaskConfig(
    balance_onnx=LfsPath("305ed4b8538cb8083d91518e687b184b/groot/balance.onnx"),
    walk_onnx=LfsPath("305ed4b8538cb8083d91518e687b184b/groot/walk.onnx"),
    joint_names=list(JOINTS[:15]),
    all_joint_names=list(JOINTS),
    auto_arm=True,
    default_ramp_seconds=0,
    decimation=1,
)


class G1PolicyConfig(SceneConfig):
    # GR00T steps at 50 Hz, on wall time.
    period_ns: int = 20_000_000
    command_ttl_ns: int = 100_000_000
    # The real G1 connection's feedback_timeout_s: a joint state or IMU sample older than this (from its stamp) is not stepped on.
    reading_timeout_s: float = Field(
        default_factory=lambda: G1WholeBodyConnectionConfig.model_fields[
            "feedback_timeout_s"
        ].default
    )


class G1PolicyModule(Module):
    """GR00T on a wall-clock tick from the latest joint state and IMU sample; stale or non-finite readings hold the last targets."""

    _simulation: SimModule
    config: G1PolicyConfig
    imu: In[Imu]
    joint_state: In[JointState]
    cmd_vel: In[Twist]
    actions: Out[ActionCommand]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._task = G1GrootWBCTask("groot_wbc", POLICY)
        self._lock = threading.RLock()
        self._velocity = np.zeros(3)
        self._until = 0.0
        self._joints: JointState | None = None
        self._imu: Imu | None = None
        self._clock_id: str | None = None
        self._arm_targets = np.array(POLICY.default_positions_29[15:])
        # The last targets stepped and the reading stamp they came from, held while readings are stale.
        self._targets: tuple[np.ndarray, int] | None = None
        self._sequence: int | None = None
        self.inferences = 0
        self.ticks = 0
        self.holds = 0
        self._holding = ""
        self._stopping = threading.Event()
        self._walker: threading.Thread | None = None
        self._walk_started = time.monotonic()

    @rpc
    def build(self) -> None:
        """Load the policy before any module starts advancing physics."""
        super().build()
        if self.config.period_ns <= 0 or self.config.command_ttl_ns < self.config.period_ns:
            raise ValueError("command TTL must cover a positive policy period")
        if not math.isfinite(self.config.reading_timeout_s) or self.config.reading_timeout_s <= 0:
            raise ValueError("reading timeout must be finite and positive")
        self._clock_id = self._simulation.simulation_config()["sim_clock_id"]
        scene = self.config.scene if self.config.scene is not None else desk_model()
        if not isinstance(scene, UsdModel):
            raise ValueError("G1PolicyModule requires its robot USD for joint names and limits")
        paths = joint_paths(scene)
        self._joint_ids = tuple(paths[name] for name in JOINTS)
        joints = {joint.name: joint for joint in scene.joints}
        self._lower = np.array([joints[n].lower for n in JOINTS], dtype=float)
        self._upper = np.array([joints[n].upper for n in JOINTS], dtype=float)

        self._task.start()
        self._task.reset_runtime_state(reactivate=True)

    @rpc
    def start(self) -> None:
        super().start()
        self._walk_started = time.monotonic()
        self._walker = threading.Thread(target=self._walk, name="g1-policy", daemon=True)
        self._walker.start()

    async def handle_cmd_vel(self, twist: Twist) -> None:
        self.move(twist)

    @rpc
    def move(self, twist: Twist, duration: float = 0.3) -> None:
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not np.isfinite((*values, duration)).all() or duration <= 0:
            raise ValueError("finite velocity and positive duration required")
        with self._lock:
            self._velocity = np.clip(values, [-0.5, -0.3, -0.6], [0.5, 0.3, 0.6])
            self._until = time.monotonic() + duration

    @rpc
    def arm_joint(self, name: str, position: float) -> None:
        index = JOINTS.index(name)
        if index < 15 or not self._lower[index] <= position <= self._upper[index]:
            raise ValueError("select an arm joint and a position within its model limits")
        with self._lock:
            self._arm_targets[index - 15] = position

    async def handle_joint_state(self, sample: JointState) -> None:
        with self._lock:
            self._joints = sample

    async def handle_imu(self, sample: Imu) -> None:
        with self._lock:
            self._imu = sample

    def _walk(self) -> None:
        """One act() per period of wall time; a tick that came late skips the ones it missed."""
        period = self.config.period_ns / 1e9
        due = time.monotonic()
        waker = Waker(self._stopping)
        try:
            while not waker.wait(due - time.monotonic()):
                try:
                    action = self.act(time.time_ns())
                except Exception:
                    # Thread boundary: a failed step stops walking, as a raising handler stopped it before.
                    logger.exception("G1 policy step failed; it stops walking")
                    return
                if action is not None:
                    self.actions.publish(action)
                due += period
                late = time.monotonic() - due
                if late >= 0:
                    due += math.ceil(late / period) * period
        finally:
            waker.close()

    def _readings(self, now_ns: int) -> tuple[JointState, Imu] | str:
        """The joint state and IMU sample to step on now, or why it cannot step."""
        joints, imu = self._joints, self._imu
        if joints is None or imu is None:
            return "no joint state and IMU sample yet"
        age = now_ns / 1e9 - min(joints.ts, imu.ts)
        if not age <= self.config.reading_timeout_s:
            return f"its readings are {age * 1e3:.0f} ms old"
        if not set(self._joint_ids) <= set(joints.name):
            return "its joint state lacks a G1 joint"
        q, w, a = imu.orientation, imu.angular_velocity, imu.linear_acceleration
        imu_values = (q.x, q.y, q.z, q.w, w.x, w.y, w.z, a.x, a.y, a.z)
        if not np.isfinite(np.r_[joints.position, joints.velocity, imu_values]).all():
            return "a reading is not finite"
        if imu.orientation_covariance[0] < 0:
            return "GR00T requires an attitude estimate or explicitly ideal orientation"
        return joints, imu

    def act(self, now_ns: int) -> ActionCommand | None:
        """One policy step at wall time ``now_ns`` on the latest readings; their last targets while it cannot step."""
        with self._lock:
            if self._clock_id is None:
                raise ValueError("policy must be built before control")
            self.ticks += 1
            readings = self._readings(now_ns)
            if isinstance(readings, str):
                self.holds += 1
                if not self._holding:
                    logger.warning("G1 policy holding its last targets", reason=readings)
                self._holding = readings
                if self._targets is None:
                    return None
                return self._command(*self._targets, now_ns)
            self._holding = ""
            joints, imu = readings
            positions = self._infer(joints, imu, now_ns)
            if positions is None:
                return None
            self._targets = positions, round(min(joints.ts, imu.ts) * 1e9)
            return self._command(*self._targets, now_ns)

    def _infer(self, joints: JointState, imu: Imu, now_ns: int) -> np.ndarray | None:
        now = now_ns / 1e9
        velocity = (
            self._velocity if time.monotonic() < self._until else np.zeros_like(self._velocity)
        )
        self._task.set_velocity_command(
            float(velocity[0]), float(velocity[1]), float(velocity[2]), t_now=now
        )
        q, w, a = imu.orientation, imu.angular_velocity, imu.linear_acceleration
        state = CoordinatorState(
            joints=JointStateSnapshot(
                joint_positions={
                    name: joints.position[joints.name.index(path)]
                    for name, path in zip(JOINTS, self._joint_ids, strict=True)
                },
                joint_velocities={
                    name: joints.velocity[joints.name.index(path)]
                    for name, path in zip(JOINTS, self._joint_ids, strict=True)
                },
                timestamp=now,
            ),
            sensors=SensorStateSnapshot(
                readings={
                    "g1/imu": {
                        "qw": q.w,
                        "qx": q.x,
                        "qy": q.y,
                        "qz": q.z,
                        "gx": w.x,
                        "gy": w.y,
                        "gz": w.z,
                        "ax": a.x,
                        "ay": a.y,
                        "az": a.z,
                    }
                }
            ),
            t_now=now,
            dt=self.config.period_ns / 1e9,
        )
        result = self._task.compute(state)
        if result is None or result.positions is None:
            return None
        self.inferences += 1
        targets: np.ndarray = np.clip(
            np.r_[result.positions, self._arm_targets], self._lower, self._upper
        )
        return targets

    def _command(self, positions: np.ndarray, based_on_ns: int, now_ns: int) -> ActionCommand:
        """Targets that apply now (their readings' stamp has passed in the world) and hold for the command TTL."""
        assert self._clock_id is not None
        tick = now_ns // self.config.period_ns
        self._sequence = tick if self._sequence is None else max(self._sequence + 1, tick)
        joint_commands = [
            JointCommand(
                header=Header(stamp=Time(sec=now_ns // 10**9, nsec=now_ns % 10**9)),
                joint_names_length=len(JOINTS),
                joint_names=list(self._joint_ids),
                interface_name=interface,
                values_length=len(JOINTS),
                values=list(values),
            )
            for interface, values in (
                ("position", positions),
                ("velocity", [0.0] * len(JOINTS)),
                ("kp", G1_GROOT_KP),
                ("kd", G1_GROOT_KD),
                ("effort", [0.0] * len(JOINTS)),
            )
        ]
        return ActionCommand(
            header=SampleHeader(
                clock_id=self._clock_id,
                epoch=0,
                time_ns=now_ns,
                source_id=self.config.instance_name or "g1/groot",
                sequence=self._sequence,
            ),
            based_on_time_ns=based_on_ns,
            apply_at_ns=based_on_ns,
            valid_until_ns=max(now_ns, based_on_ns) + self.config.command_ttl_ns,
            joint_commands_length=len(joint_commands),
            joint_commands=joint_commands,
        )

    @rpc
    def status(self) -> dict[str, Any]:
        with self._lock:
            elapsed = time.monotonic() - self._walk_started
            return {
                "inferences": self.inferences,
                "ticks": self.ticks,
                "holds": self.holds,
                "holding": self._holding,
                "rate_hz": self.ticks / elapsed if elapsed > 0 else 0.0,
                **self._task.state_snapshot(),
            }

    @rpc
    def stop(self) -> None:
        self._stopping.set()
        if self._walker is not None:
            self._walker.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        self._task.stop()
        super().stop()
