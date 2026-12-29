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

from collections.abc import Iterable
import math
import threading
import time
from typing import Any

import numpy as np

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
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.modules.sim2_scene import desk_model
from dimos.sim2.description import SceneConfig, joint_paths
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.state import entity_ids, hashed_id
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


class EntityIds:
    """A command producer's path -> id map, learned from the complete packets of the world it commands."""

    def __init__(self) -> None:
        self.ids: dict[str, int] = {}
        self._identity: tuple[int, int, int, int] | None = None

    def learn(self, state: WorldState) -> None:
        """Take the ids of ``state``'s producer, once per (clock, epoch, source, model revision)."""
        header = state.header
        identity = header.clock_id, header.epoch, header.source_id, state.model_revision
        if not state.incremental and identity != self._identity:
            self.ids = entity_ids(state)
            self._identity = identity

    def resolve(self, paths: Iterable[str]) -> list[int] | None:
        """The ids of ``paths``, or None before a packet naming all of them."""
        try:
            return [self.ids[path] for path in paths]
        except KeyError:
            return None


class G1PolicyConfig(SceneConfig):
    period_ns: int = 20_000_000
    command_ttl_ns: int = 100_000_000


class G1PolicyModule(Module):
    _simulation: SimModule
    config: G1PolicyConfig
    # Only physics-time measurements can set the command validity window.
    sim_imu: In[Imu]
    sim_joint_state: In[JointState]
    # The simulated world, for the joint ids its commands address.
    observations: In[WorldState]
    cmd_vel: In[Twist]
    actions: Out[ActionCommand]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._task = G1GrootWBCTask("groot_wbc", POLICY)
        self._lock = threading.RLock()
        self._velocity = np.zeros(3)
        self._until = 0.0
        self._identity = -1
        self._last_action: ActionCommand | None = None
        self._joints: dict[int, JointState] = {}
        self._imus: dict[int, Imu] = {}
        self._clock_id: int | None = None
        self._ids = EntityIds()
        self._arm_targets = np.array(POLICY.default_positions_29[15:])
        self.inferences = 0
        self._missed_samples = 0
        self._next_warning = 0.0

    @rpc
    def build(self) -> None:
        """Load the policy before any module starts advancing physics."""
        super().build()
        if self.config.period_ns <= 0 or self.config.command_ttl_ns < self.config.period_ns:
            raise ValueError("command TTL must cover a positive policy period")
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

    async def handle_observations(self, sample: WorldState) -> None:
        with self._lock:
            self._ids.learn(sample)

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

    async def handle_sim_joint_state(self, sample: JointState) -> None:
        self._receive(sample)

    async def handle_sim_imu(self, sample: Imu) -> None:
        self._receive(sample)

    def _control_time(self, stamp: float) -> int | None:
        if not math.isfinite(stamp) or stamp < 0:
            return None
        period = self.config.period_ns
        boundary = round(stamp * 1e9 / period) * period
        # Standard DimOS messages use float seconds; codecs may truncate one ns.
        tolerance_ns = 2 + math.ulp(stamp) * 1e9
        return boundary if abs(stamp * 1e9 - boundary) <= tolerance_ns else None

    def _receive(self, sample: JointState | Imu) -> None:
        identity = self._control_time(sample.ts)
        if identity is None:
            return
        with self._lock:
            if identity < self._identity:
                return
            if identity == self._identity:
                return
            if isinstance(sample, JointState):
                self._joints[identity] = sample
            else:
                self._imus[identity] = sample
            if identity in self._joints and identity in self._imus:
                missed = (identity - self._identity) // self.config.period_ns - 1
                if self._identity >= 0 and missed > 0:
                    self._missed_samples += missed
                    now = time.monotonic()
                    if now >= self._next_warning:
                        logger.warning("G1 policy missed sensor acquisitions", missed=missed)
                        self._next_warning = now + 5.0
                action = self.compute(self._joints.pop(identity), self._imus.pop(identity))
                if action is not None:
                    self.actions.publish(action)
            # Bounded join; old samples can never satisfy a later boundary.
            self._joints = {k: v for k, v in self._joints.items() if k >= identity}
            self._imus = {k: v for k, v in self._imus.items() if k >= identity}

    def compute(self, joints: JointState, imu: Imu) -> ActionCommand | None:
        with self._lock:
            identity = self._control_time(joints.ts)
            if identity is None or identity != self._control_time(imu.ts):
                raise ValueError(
                    "policy requires joint and IMU measurements at the same acquisition"
                )
            if self._clock_id is None:
                raise ValueError("policy must be built before control")
            if identity < self._identity:
                return None
            if identity == self._identity:
                return self._last_action
            now = identity / 1e9
            velocity = self._velocity if time.monotonic() < self._until else np.zeros(3)
            self._task.set_velocity_command(
                float(velocity[0]), float(velocity[1]), float(velocity[2]), t_now=now
            )
            if imu.orientation_covariance[0] < 0:
                raise ValueError(
                    "GR00T requires an attitude estimate or explicitly ideal orientation"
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
            positions = np.clip(
                np.r_[result.positions, self._arm_targets], self._lower, self._upper
            )
            joint_ids = self._ids.resolve(self._joint_ids)
            if joint_ids is None:
                return None
            self._last_action = ActionCommand(
                header=SampleHeader(
                    clock_id=self._clock_id,
                    epoch=0,
                    time_ns=identity,
                    source_id=hashed_id(self.config.instance_name or "g1/groot"),
                    sequence=identity // self.config.period_ns,
                ),
                based_on_time_ns=identity,
                apply_at_ns=identity,
                valid_until_ns=identity + self.config.command_ttl_ns,
                joint_commands_length=5,
                joint_commands=[
                    JointCommand(
                        interface_name=interface,
                        joint_ids_length=len(joint_ids),
                        joint_ids=joint_ids,
                        values_length=len(joint_ids),
                        values=list(values),
                    )
                    for interface, values in (
                        ("position", positions),
                        ("velocity", [0.0] * len(JOINTS)),
                        ("kp", G1_GROOT_KP),
                        ("kd", G1_GROOT_KD),
                        ("effort", [0.0] * len(JOINTS)),
                    )
                ],
            )
            self._identity = identity
            self.inferences += 1
            return self._last_action

    @rpc
    def status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "inferences": self.inferences,
                "missed_samples": self._missed_samples,
                **self._task.state_snapshot(),
            }

    @rpc
    def stop(self) -> None:
        self._task.stop()
        super().stop()
