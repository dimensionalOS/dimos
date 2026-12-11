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

"""Simulation-only R1 Pro servo and three-wheel steering controller.

Consumes ordinary encoder measurements and emits sim2's atomic motor actions.
Base commands are body-frame vx/vy/yaw-rate; no root-pose teleportation is used.
"""

import math
import threading
import time
from typing import Any

import numpy as np

from dimos.control.contract.convert import dynamic_joint_state_to_values
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.control_msgs.DynamicJointState import DynamicJointState
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.assets.model import RobotModel
from dimos.robot.galaxea.r1pro.joylo import JoyloConfig, torso_step
from dimos.robot.galaxea.r1pro.sim.config import (
    COMMAND_TTL_NS,
    CONTROL_PERIOD_NS,
    HOME,
    JOINTS,
    KD,
    KP,
    MODEL,
    SERVO_JOINTS,
    UPPER_JOINTS,
    UPPER_RATES,
)
from dimos.robot.galaxea.r1pro.sim.dynamics import UpperBodyServo
from dimos.robot.galaxea.r1pro.sim.model import (
    FINGER_JOINTS,
    FINGER_SPEED_M_S,
    FINGER_TRAVEL_M,
    STEER_JOINTS,
    TORSO_LINK_LENGTHS,
    WHEEL_RADIUS,
)
from dimos.sim2.module import SimModule


def steer_targets(
    vx: float, vy: float, wz: float, x: float, y: float, current: float
) -> tuple[float, float]:
    """Choose the shortest legal steering move, reversing wheel direction if needed."""
    wheel_x, wheel_y = vx - wz * y, vy + wz * x
    speed = math.hypot(wheel_x, wheel_y)
    if speed < 1e-6:
        return current, 0.0
    angle = math.atan2(wheel_y, wheel_x)
    reverse = (angle + 2 * math.pi) % (2 * math.pi) - math.pi
    target, sign = min(((angle, 1.0), (reverse, -1.0)), key=lambda row: abs(row[0] - current))
    # Do not drive sideways while steering into alignment.
    velocity = sign * speed / WHEEL_RADIUS * max(0.0, math.cos(target - current))
    return target, velocity


class R1ProSimControlConfig(ModuleConfig):
    simulation: str = "SimModule"
    model: RobotModel = MODEL
    upper_command_joints: tuple[str, ...] = UPPER_JOINTS
    coordinator_torso: bool = False


class R1ProSimControl(Module):
    config: R1ProSimControlConfig
    joint_state: In[JointState]
    cmd_vel: In[Twist]
    torso_height_command: In[Float32]
    upper_command: In[JointState]
    upper_motor_command: In[DynamicJointState]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]
    actions: Out[ActionCommand]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.RLock()
        self._clock = ""
        self._last_ns = -1
        self._last_action: ActionCommand | None = None
        self._velocity = np.zeros(3)
        self._ramped_velocity = np.zeros(3)
        self._until = 0.0
        self._torso_axis = 0.0
        self._torso_until = 0.0
        self._torso_active = False
        self._targets = np.array((*HOME, 0.0, 0.0, 0.0, 0.0))
        self._ramped_targets = self._targets.copy()
        self._target_rates = np.array(UPPER_RATES + (FINGER_SPEED_M_S,) * 4)
        self._limits: dict[str, tuple[float, float]] = {}
        self._arm_drive: dict[str, float] = {}
        self._drive_deadline = 0.0
        self._servo: UpperBodyServo | None = None
        self._height_config = JoyloConfig(torso_link_lengths=TORSO_LINK_LENGTHS)
        self._wheel_positions: list[tuple[float, float]] = []
        self._steer_limits: dict[str, tuple[float, float]] = {}

    @rpc
    def build(self) -> None:
        super().build()
        simulation = RPCClient.remote(SimModule, self.config.simulation, rpc=self.rpc)
        try:
            self._clock = simulation.simulation_config()["sim_clock_id"]
        finally:
            simulation.stop_rpc_client()
        self._load_model()

    def _load_model(self) -> None:
        model = self.config.model.load()
        joints = {joint.name: joint for joint in model.joints}
        for name in SERVO_JOINTS:
            joint = joints[name]
            assert joint.lower is not None and joint.upper is not None
            self._limits[name] = (joint.lower, joint.upper)
        self._wheel_positions = [
            (joints[name].origin_xyz[0], joints[name].origin_xyz[1]) for name in STEER_JOINTS
        ]
        for name in STEER_JOINTS:
            joint = joints[name]
            assert joint.lower is not None and joint.upper is not None
            self._steer_limits[name] = (joint.lower, joint.upper)
        self._servo = UpperBodyServo(model)

    @rpc
    def move(self, twist: Twist, duration: float = 0.3) -> None:
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not np.isfinite((*values, duration)).all() or not 0 < duration <= 10:
            raise ValueError("finite velocity and duration in (0, 10] seconds required")
        with self._lock:
            self._velocity[:] = np.clip(values, [-0.4, -0.4, -0.5], [0.4, 0.4, 0.5])
            self._until = time.monotonic() + duration

    @rpc
    def set_joint(self, name: str, position: float) -> None:
        if (
            name not in self._limits
            or not self._limits[name][0] <= position <= self._limits[name][1]
        ):
            raise ValueError("upper-body joint target outside model limits")
        with self._lock:
            self._targets[SERVO_JOINTS.index(name)] = position

    @rpc
    def home(self) -> None:
        with self._lock:
            self._targets[: len(UPPER_JOINTS)] = HOME
            self._velocity[:] = 0
            self._until = 0
            self._torso_axis = 0
            self._torso_until = 0
            self._torso_active = False

    async def handle_cmd_vel(self, command: Twist) -> None:
        self.move(command)

    async def handle_torso_height_command(self, command: Float32) -> None:
        """Positive input raises the body; release/timeout holds the reached height."""
        if self.config.coordinator_torso:
            return
        if not math.isfinite(command.data) or not -1 <= command.data <= 1:
            raise ValueError("torso height input must be finite and in [-1, 1]")
        with self._lock:
            self._torso_axis = command.data
            self._torso_until = time.monotonic() + 0.3
            self._torso_active |= command.data != 0

    def _set_gripper(self, side: str, opening: float) -> None:
        if not math.isfinite(opening) or not 0 <= opening <= 1:
            raise ValueError("gripper opening must be in [0, 1]")
        with self._lock:
            for finger, sign in ((1, 1), (2, -1)):
                name = f"r1pro/{side}_gripper_finger_joint{finger}"
                self._targets[SERVO_JOINTS.index(name)] = sign * opening * FINGER_TRAVEL_M

    async def handle_left_gripper_command(self, command: Float32) -> None:
        self._set_gripper("left", command.data)

    async def handle_right_gripper_command(self, command: Float32) -> None:
        self._set_gripper("right", command.data)

    async def handle_upper_command(self, command: JointState) -> None:
        with self._lock:
            self._set_upper_positions(dict(zip(command.name, command.position, strict=True)))

    def _set_upper_positions(self, positions: dict[str, float]) -> None:
        for name, position in positions.items():
            if (
                name not in self._limits
                or not self._limits[name][0] <= position <= self._limits[name][1]
            ):
                raise ValueError("upper-body joint target outside model limits")
        for name, position in positions.items():
            if name in self.config.upper_command_joints and name not in FINGER_JOINTS:
                self._targets[SERVO_JOINTS.index(name)] = position

    async def handle_upper_motor_command(self, command: DynamicJointState) -> None:
        values = dynamic_joint_state_to_values(command)
        if not all(map(math.isfinite, values.values())):
            raise ValueError("Upper-body motor command must be finite")
        positions = {n: values[f"{n}/position"] for n in UPPER_JOINTS if f"{n}/position" in values}
        with self._lock:
            self._set_upper_positions(positions)
            self._arm_drive = values
            self._drive_deadline = time.monotonic() + COMMAND_TTL_NS * 1e-9

    def compute(self, sample: JointState) -> ActionCommand | None:
        period = CONTROL_PERIOD_NS
        if not math.isfinite(sample.ts) or sample.ts < 0:
            return None
        now = round(sample.ts * 1e9)
        with self._lock:
            if not self._clock or len(self._wheel_positions) != 3:
                raise RuntimeError("controller has not received its model and clock")
            if now < self._last_ns:
                return None
            if now == self._last_ns:
                return self._last_action
            measured = dict(zip(sample.name, sample.position, strict=True))
            elapsed = period if self._last_ns < 0 else now - self._last_ns
            if elapsed > COMMAND_TTL_NS:
                # Physics has held after expiry. Resume interpolation from measured pose.
                assert self._servo is not None
                self._servo.initialized = False
                self._ramped_targets = np.array([measured[n] for n in SERVO_JOINTS])
                self._ramped_velocity[:] = 0
                elapsed = period
            dt = elapsed / 1e9
            if self._torso_active:
                axis = self._torso_axis if time.monotonic() < self._torso_until else 0.0
                self._targets[:4] = torso_step(
                    self._targets[:4].tolist(),
                    axis,
                    0.0,
                    dt,
                    [self._limits[n] for n in UPPER_JOINTS[:4]],
                    self._height_config,
                )
            desired = self._velocity if time.monotonic() < self._until else np.zeros(3)
            self._ramped_velocity += np.clip(desired - self._ramped_velocity, -0.4 * dt, 0.4 * dt)
            assert self._servo is not None
            measured_upper = np.array([measured[name] for name in UPPER_JOINTS])
            if self._arm_drive and time.monotonic() >= self._drive_deadline:
                self._targets[4:18] = measured_upper[4:]
                self._arm_drive.clear()
                self._servo.initialized = False
            upper_positions, upper_velocity, kp, kd, effort = self._servo.motor_targets(
                self._targets[:18], measured_upper, self._arm_drive, dt
            )
            self._ramped_targets[:18] = upper_positions
            self._ramped_targets[18:] += np.clip(
                self._targets[18:] - self._ramped_targets[18:],
                -self._target_rates[18:] * dt,
                self._target_rates[18:] * dt,
            )
            steering, wheels = [], []
            for name, (x, y) in zip(STEER_JOINTS, self._wheel_positions, strict=True):
                target, velocity = steer_targets(
                    float(self._ramped_velocity[0]),
                    float(self._ramped_velocity[1]),
                    float(self._ramped_velocity[2]),
                    x,
                    y,
                    measured[name],
                )
                # Soft physical stops can allow a measured angle just outside
                # the legal command range, especially while holding still.
                lower, upper = self._steer_limits[name]
                steering.append(min(upper, max(lower, target)))
                wheels.append(velocity)
            positions = [*self._ramped_targets, *steering, 0.0, 0.0, 0.0]
            velocities = [*upper_velocity, *([0.0] * 7), *wheels]
            rows = [
                ("position", positions),
                ("velocity", velocities),
                ("kp", [*kp, *KP[18:]]),
                ("kd", [*kd, *KD[18:]]),
                ("effort", [*effort, *([0.0] * (len(JOINTS) - 18))]),
            ]
            action = ActionCommand(
                header=SampleHeader(
                    clock_id=self._clock,
                    epoch=0,
                    time_ns=now,
                    source_id="r1pro/servo",
                    sequence=now,
                ),
                based_on_time_ns=now,
                apply_at_ns=now,
                valid_until_ns=now + COMMAND_TTL_NS,
                joint_commands_length=len(rows),
                joint_commands=[
                    JointCommand(
                        joint_names_length=len(JOINTS),
                        joint_names=list(JOINTS),
                        interface_name=interface,
                        values_length=len(values),
                        values=list(values),
                    )
                    for interface, values in rows
                ],
            )
            self._last_ns, self._last_action = now, action
            return action

    async def handle_joint_state(self, sample: JointState) -> None:
        action = self.compute(sample)
        if action is not None:
            self.actions.publish(action)
