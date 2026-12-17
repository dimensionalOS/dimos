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

"""Synchronous G1 feedback and actuator I/O in an isolated MuJoCo evaluation.

The production coordinator and both Dex drivers still own the control outputs.
Only the clock, worker scheduling and delivery via local transports change.
"""

from collections.abc import Mapping, Sequence
from contextlib import ExitStack
from functools import partial
from typing import TYPE_CHECKING, Any
from unittest.mock import PropertyMock, patch

import numpy as np

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.tick_loop import TickLoop
from dimos.hardware.end_effectors.unitree.dex1.model import FINGER_NAMES
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.motion_reference import JOINT_NAMES
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets

if TYPE_CHECKING:
    from dimos.evals.agents.g1_tracker import State


def body_command(command: MotorCommandArray) -> JointTargets:
    """Apply the full policy PD command on the next physics interval."""
    return JointTargets(
        "main",
        JOINT_NAMES,
        position=tuple(command.q),
        velocity=tuple(command.dq),
        effort=tuple(command.tau),
        kp=tuple(command.kp),
        kd=tuple(command.kd),
    )


def _read_hand(hand: Dex1Sim, _: Any) -> None:
    hand._read_motor()


def _hand_state(hand: Dex1Sim, stamp: float) -> JointState:
    """Sample both finger joints at the same physics time as body feedback."""
    names, rows = hand._world.joints(hand.namespace)
    readings = dict(zip(names, rows, strict=True))
    fingers = [readings[f"{name}_joint"] for name in FINGER_NAMES]
    return JointState(
        ts=stamp,
        name=[f"{hand.config.source}/{name}" for name in FINGER_NAMES],
        position=[float(row[0]) for row in fingers],
        velocity=[float(row[1]) for row in fingers],
    )


def finger_targets(commands: Mapping[str, Sequence[JointState]]) -> dict[str, float]:
    """Check both position outputs before applying either on the physics clock."""
    targets: dict[str, float] = {}
    for side in ("left", "right"):
        issued = commands.get(side, ())
        if len(issued) != 1:
            raise ValueError(f"Expected one {side} gripper command, got {len(issued)}")
        msg = issued[0]
        name = f"{side}_dex1/finger_1"
        if list(msg.name) != [name] or len(msg.position) != 1 or not np.isfinite(msg.position[0]):
            raise ValueError(f"Malformed gripper command for {name}")
        targets[f"{name}/position"] = float(msg.position[0])
    return targets


def proprioception(state: "State", stamp: float, pelvis_frame: str) -> tuple[JointState, Imu]:
    """Encoder and IMU channels only. Neither carries world translation or velocity."""
    joints = JointState(
        ts=stamp, name=G1_JOINT_NAMES, position=state.q.tolist(), velocity=state.dq.tolist()
    )
    imu = Imu(
        ts=stamp,
        frame_id=pelvis_frame,
        orientation=Quaternion(*state.quat[[1, 2, 3, 0]]),
        angular_velocity=Vector3(*state.gyro),
    )
    return joints, imu


class BodyFeedback:
    """Drive the production Sim2 body sensor path on the evaluator's acquisition clock.

    Only the IMU and encoder ports are bound. Odometry and support observations
    are deliberately absent from the controller-side interface.
    """

    def __init__(self, resources: ExitStack, body: G1BodySim, backend: MujocoBackend) -> None:
        self._body = body
        self._joints: list[JointState] = []
        self._imu: list[Imu] = []
        for port in ("joint_state", "imu", "observations"):
            body.set_transport(port, LocalTransport())
        resources.callback(body.joint_state.subscribe(self._joints.append))
        resources.callback(body.imu.subscribe(self._imu.append))
        body._world.on_frame(lambda _: body._publish_reading(body._imu_in_body))
        body._world.subscribe(body.observations, backend.snapshot)

    def read(self, observation: WorldState, stamp: float) -> tuple[JointState, Imu]:
        self._joints.clear()
        self._imu.clear()
        self._body.observations.transport.publish(observation)
        if len(self._joints) != 1 or len(self._imu) != 1:
            raise ValueError("Incomplete or duplicated simulated low-state capture")
        joints, imu = self._joints[0], self._imu[0]
        if max(abs(joints.ts - stamp), abs(imu.ts - stamp)) > 1e-6:
            raise ValueError("Low-state capture time disagrees with its acquisition")
        return joints, imu


class SteppedG1:
    """One sensor snapshot, one coordinator tick, one validated pair of gripper commands."""

    def __init__(
        self,
        resources: ExitStack,
        backend: MujocoBackend | None,
        coordinator: G1Dex1MotorCoordinator,
    ) -> None:
        self.coordinator = coordinator
        self.stamp = 10.0
        # The evaluator runs in its own process. Restore clocks even if
        # a partial deployment or a measurement raises an exception.
        resources.enter_context(patch("time.perf_counter", self.seconds))
        resources.enter_context(patch("time.monotonic", self.seconds))
        resources.enter_context(patch.object(TickLoop, "start"))
        resources.enter_context(
            patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
        )
        resources.callback(coordinator.stop)
        for port in [*coordinator.inputs, *coordinator.outputs]:
            coordinator.set_transport(port, LocalTransport())
        self._commands: list[MotorCommandArray] = []
        resources.callback(coordinator.g1_motor_command.subscribe(self._commands.append))
        coordinator.start()
        self._hands: list[Dex1Sim] = []
        self._hand_commands: dict[str, list[JointState]] = {"left": [], "right": []}
        for side, state_port, command_port in (
            ("left", coordinator.left_dex1_joint_state, coordinator.left_dex1_position_command),
            ("right", coordinator.right_dex1_joint_state, coordinator.right_dex1_position_command),
        ):
            resources.callback(command_port.subscribe(self._hand_commands[side].append))
            if backend is None:
                # A sensor-only recording can run the exact same controller
                # with no plant, driver, command destination or hardware.
                continue
            hand = Dex1Sim(
                instance_name=f"main/{side}_hand/dex1sim",
                side=side,
                source=f"{side}_dex1",
                attached_to=f"{side}_hand",
            )
            resources.callback(hand.stop)
            for port in [*hand.inputs, *hand.outputs]:
                hand.set_transport(port, LocalTransport())
            hand._world.on_frame(partial(_read_hand, hand))
            hand._world.subscribe(hand.observations, backend.snapshot)
            resources.callback(
                hand.actions.subscribe(
                    lambda message: backend.apply_action(
                        message.joint_commands, message.cbor_commands
                    )
                )
            )
            resources.callback(hand.joint_state.subscribe(state_port.transport.publish))
            self._hands.append(hand)

    def seconds(self) -> float:
        return self.stamp

    def feedback(self, state: "State", odom: Odometry) -> None:
        """Publish the same joint, IMU and odometry inputs as one body frame."""
        self.stamp = odom.ts
        self.publish_sensors(*proprioception(state, odom.ts, odom.child_frame_id), odom)

    def publish_sensors(self, joints: JointState, imu: Imu, odom: Odometry | None) -> None:
        self.coordinator.g1_joint_state.transport.publish(joints)
        self.coordinator.g1_imu.transport.publish(imu)
        if odom is not None:
            self.coordinator.g1_odom.transport.publish(odom)

    def hands(self, observation: WorldState, *, measured: bool = False) -> dict[str, JointState]:
        motors: dict[str, JointState] = {}
        for hand in self._hands:
            hand.observations.transport.publish(observation)
            if measured:
                sample = hand.feedback(float("-inf"))
                if sample is None:
                    raise ValueError(f"No {hand.config.side} Dex1 feedback")
                _, motor, fingers = sample
                motors[hand.config.side] = motor
                hand.motor_state.publish(motor)
                hand.joint_state.publish(fingers)
            else:
                hand.joint_state.publish(_hand_state(hand, self.stamp))
            self._hand_commands[hand.config.side].clear()
        return motors

    def recorded_hands(self, left: JointState, right: JointState) -> None:
        """Supply the observed fingers of a recording to a driverless coordinator."""
        if self._hands:
            raise RuntimeError("Cannot replace live simulated hand feedback")
        self.coordinator.left_dex1_joint_state.transport.publish(left)
        self.coordinator.right_dex1_joint_state.transport.publish(right)
        for pending in self._hand_commands.values():
            pending.clear()

    def tick(self) -> MotorCommandArray | None:
        self._commands.clear()
        loop = self.coordinator._tick_loop
        assert loop is not None
        loop._tick()
        if len(self._commands) > 1:
            raise ValueError("Multiple body commands on a single coordinator tick")
        return self._commands[0] if self._commands else None

    def write_hands(self, *, required: bool = True) -> dict[str, float]:
        """An idle driver can be silent. Partial or duplicate writes always fail."""
        if not required and not any(self._hand_commands.values()):
            return {}
        targets = finger_targets(self._hand_commands)
        for hand in self._hands:
            key = f"{hand.config.source}/finger_1/position"
            hand.write({key: targets[key]})
        return targets
