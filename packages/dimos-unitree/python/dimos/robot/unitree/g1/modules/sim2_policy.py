# Copyright 2026-2027 Dimensional Inc.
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
from itertools import chain
import math
import threading
from typing import Any

import numpy as np
from pydantic import Field
from reactivex.disposable import Disposable

from dimos.control.components import make_humanoid_joints
from dimos.control.task import CoordinatorState, JointStateSnapshot, SensorStateSnapshot
from dimos.control.tasks.g1_groot_wbc_task.g1_groot_wbc_task import (
    G1_GROOT_KD,
    G1_GROOT_KP,
    G1GrootWBCTask,
    G1GrootWBCTaskConfig,
    g1_legs_waist,
)
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.modules.sim2_scene import desk_model
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.description import SceneConfig, joint_paths
from dimos.sim2.state import entity_paths, hashed_id, unix_time
from dimos.utils.data import LfsPath
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

JOINTS = tuple(n + "_joint" for n in make_humanoid_joints("g1"))
# The legs and waist GR00T drives; JOINTS lists them first, then the arms it leaves to arm_joint().
POLICY_JOINTS = [n + "_joint" for n in g1_legs_waist]
FIRST_ARM_JOINT = len(POLICY_JOINTS)


class EntityIds:
    """A command producer's path -> id map, learned from the complete packets of the world it commands."""

    def __init__(self) -> None:
        self.ids: dict[str, int] = {}
        self._identity: int | None = None

    def learn(self, state: WorldState) -> None:
        """Take the ids of ``state``'s producer, once per model revision."""
        if not state.incremental and state.model_revision != self._identity:
            self.ids = {path: entity for entity, path in entity_paths(state).items()}
            self._identity = state.model_revision

    def resolve(self, paths: Iterable[str]) -> list[int] | None:
        """The ids of ``paths``, or None before a packet naming all of them."""
        try:
            return [self.ids[path] for path in paths]
        except KeyError:
            return None


class G1PolicyConfig(SceneConfig):
    # GR00T's control period (it was trained at 50 Hz): change it only for a policy trained at another rate.
    period_ns: int = 20_000_000
    # How long the simulator keeps applying a command: raise it if commands arrive late and the robot goes limp, lower it so a stalled policy stops sooner.
    command_ttl_ns: int = 100_000_000
    # Fastest (forward m/s, lateral m/s, yaw rad/s) a move asks of GR00T: lower it for a cautious demo, raise it only as far as the walk policy was trained.
    max_velocity: tuple[float, float, float] = (0.5, 0.3, 0.6)
    # Seconds one cmd_vel message keeps the robot walking: it must outlast the sender's period, and is how far the robot walks after the sender stops.
    cmd_vel_hold_s: float = 0.3
    # GR00T's balance and walk checkpoints (LFS data names): point them at another checkpoint to try it.
    balance_onnx: str = "305ed4b8538cb8083d91518e687b184b/groot/balance.onnx"
    walk_onnx: str = "305ed4b8538cb8083d91518e687b184b/groot/walk.onnx"
    # Seconds the policy ramps from the current pose to its own when armed: the sim starts in the policy's pose, so none; raise it for a gentler start.
    ramp_seconds: float = Field(default=0.0, ge=0)
    # Ticks per inference: the policy runs on every acquisition at period_ns, so 1; raise it only to run inference less often than it is fed.
    decimation: int = Field(default=1, ge=1)


class G1PolicyModule(Module):
    config: G1PolicyConfig
    # Readings at the policy's rate, which set the command validity window.
    sim_imu: In[Imu]
    sim_joint_state: In[JointState]
    # The simulated world, for the joint ids its commands address.
    observations: In[WorldState]
    cmd_vel: In[Twist]
    # Each message is the simulator starting a run, whose time starts over.
    epoch: In[Int32]
    actions: Out[SimActions]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        policy = G1GrootWBCTaskConfig(
            balance_onnx=LfsPath(self.config.balance_onnx),
            walk_onnx=LfsPath(self.config.walk_onnx),
            joint_names=POLICY_JOINTS,
            all_joint_names=list(JOINTS),
            auto_arm=True,
            default_ramp_seconds=self.config.ramp_seconds,
            decimation=self.config.decimation,
        )
        self._task = G1GrootWBCTask("groot_wbc", policy)
        self._lock = threading.RLock()
        self._velocity = np.zeros_like(self.config.max_velocity)
        # A move's duration (s), until the next policy period starts its clock; then when it stops, in the readings' time.
        self._hold: float | None = None
        self._until = -math.inf
        self._identity = -1
        self._joints: dict[int, JointState] = {}
        self._imus: dict[int, Imu] = {}
        self._ids = EntityIds()
        self._arm_targets = np.array(policy.default_positions_29[FIRST_ARM_JOINT:])
        self.inferences = 0
        self._missed_samples = 0
        # The missed-acquisition warning logs once per run; later misses only count here.
        self._warned_missed = False
        self._repeated_warnings = 0

    @rpc
    def build(self) -> None:
        """Load the policy before any module starts advancing physics."""
        super().build()
        if self.config.period_ns <= 0 or self.config.command_ttl_ns < self.config.period_ns:
            raise ValueError("command TTL must cover a positive policy period")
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
        # Each reading stream keeps only its latest unhandled sample, as a handle_ method would.
        for readings in (self.sim_joint_state, self.sim_imu):
            self.process_observable(readings.pure_observable(), self._receive)
        self.register_disposable(Disposable(self.cmd_vel.subscribe(self.move)))

    async def handle_observations(self, sample: WorldState) -> None:
        with self._lock:
            self._ids.learn(sample)

    async def handle_epoch(self, _run: Int32) -> None:
        with self._lock:
            self._identity = -1
            self._warned_missed = False
            self._joints.clear()
            self._imus.clear()
            # A new run's clock starts again from zero, so a walk timed in the old one ends.
            self._until = -math.inf

    @rpc
    def move(self, twist: Twist, duration: float | None = None) -> None:
        """Walk at ``twist`` (within max_velocity) for ``duration`` seconds (by default cmd_vel_hold_s; math.inf until the next move)."""
        hold = self.config.cmd_vel_hold_s if duration is None else duration
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not np.isfinite(values).all() or not hold > 0:
            raise ValueError("finite velocity and positive duration required")
        limit = np.array(self.config.max_velocity)
        with self._lock:
            self._velocity = np.clip(values, -limit, limit)
            self._hold = hold

    @rpc
    def arm_joint(self, name: str, position: float) -> None:
        index = JOINTS.index(name)
        if index < FIRST_ARM_JOINT or not self._lower[index] <= position <= self._upper[index]:
            raise ValueError("select an arm joint and a position within its model limits")
        with self._lock:
            self._arm_targets[index - FIRST_ARM_JOINT] = position

    def _control_time(self, stamp: float) -> int | None:
        """The start of the policy period a reading's wall-clock stamp falls in; a joint state and IMU read from one sample share it."""
        if not math.isfinite(stamp) or stamp < 0:
            return None
        period = self.config.period_ns
        return int(stamp * NS_PER_SECOND) // period * period

    async def _receive(self, sample: JointState | Imu) -> None:
        identity = self._control_time(sample.ts)
        if identity is None:
            return
        with self._lock:
            if identity <= self._identity:
                return
            if isinstance(sample, JointState):
                self._joints[identity] = sample
            else:
                self._imus[identity] = sample
            if identity in self._joints and identity in self._imus:
                missed = (identity - self._identity) // self.config.period_ns - 1
                if self._identity >= 0 and missed > 0:
                    self._missed_samples += missed
                    if self._warned_missed:
                        self._repeated_warnings += 1
                    else:
                        logger.warning("G1 policy missed sensor acquisitions", missed=missed)
                        self._warned_missed = True
                action = self._compute(
                    identity, self._joints.pop(identity), self._imus.pop(identity)
                )
                if action is not None:
                    self.actions.publish(action)
            # Bounded join: a period already acted on, or older than a command lasts, can never be acted on.
            newest = max(chain(self._joints, self._imus, (identity,)))
            horizon = max(self._identity, newest - self.config.command_ttl_ns)
            self._joints = {k: v for k, v in self._joints.items() if k > horizon}
            self._imus = {k: v for k, v in self._imus.items() if k > horizon}

    def _compute(self, identity: int, joints: JointState, imu: Imu) -> SimActions | None:
        """The command for the policy period starting at ``identity``, or None until the world's joint ids are known."""
        # Before the ids are known no command can be sent, so GR00T's history must not advance either.
        joint_ids = self._ids.resolve(self._joint_ids)
        if joint_ids is None:
            return None
        if imu.orientation_covariance[0] < 0:
            raise ValueError("GR00T requires an attitude estimate or explicitly ideal orientation")
        now = identity / NS_PER_SECOND
        # Timed in the readings' own clock: the simulator's, which need not keep pace with the wall.
        if self._hold is not None:
            self._until, self._hold = now + self._hold, None
        walking = now < self._until
        velocity = self._velocity if walking else np.zeros_like(self._velocity)
        self._task.set_velocity_command(
            float(velocity[0]), float(velocity[1]), float(velocity[2]), t_now=now
        )
        orientation, angular_velocity, acceleration = (
            imu.orientation,
            imu.angular_velocity,
            imu.linear_acceleration,
        )
        rows = {path: row for row, path in enumerate(joints.name)}
        state = CoordinatorState(
            joints=JointStateSnapshot(
                joint_positions={
                    name: joints.position[rows[path]]
                    for name, path in zip(JOINTS, self._joint_ids, strict=True)
                },
                joint_velocities={
                    name: joints.velocity[rows[path]]
                    for name, path in zip(JOINTS, self._joint_ids, strict=True)
                },
                timestamp=now,
            ),
            sensors=SensorStateSnapshot(
                readings={
                    "g1/imu": {
                        "qw": orientation.w,
                        "qx": orientation.x,
                        "qy": orientation.y,
                        "qz": orientation.z,
                        "gx": angular_velocity.x,
                        "gy": angular_velocity.y,
                        "gz": angular_velocity.z,
                        "ax": acceleration.x,
                        "ay": acceleration.y,
                        "az": acceleration.z,
                    }
                }
            ),
            t_now=now,
            dt=self.config.period_ns / NS_PER_SECOND,
        )
        result = self._task.compute(state)
        if result is None or result.positions is None:
            return None
        positions = np.clip(np.r_[result.positions, self._arm_targets], self._lower, self._upper)
        self._identity = identity
        self.inferences += 1
        return SimActions(
            timestamp=unix_time(identity),
            source_id=hashed_id(self.config.instance_name or "g1/groot"),
            apply_at_ns=identity,
            duration_ns=self.config.command_ttl_ns,
            joint_commands_length=len(joint_ids),
            joint_commands=[
                JointCommand(
                    joint_id=joint, position=position, velocity=0.0, effort=0.0, kp=kp, kd=kd
                )
                for joint, position, kp, kd in zip(
                    joint_ids, positions, G1_GROOT_KP, G1_GROOT_KD, strict=True
                )
            ],
        )

    @rpc
    def status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "inferences": self.inferences,
                "missed_samples": self._missed_samples,
                "repeated_warnings": self._repeated_warnings,
                **self._task.state_snapshot(),
            }

    @rpc
    def stop(self) -> None:
        self._task.stop()
        super().stop()
