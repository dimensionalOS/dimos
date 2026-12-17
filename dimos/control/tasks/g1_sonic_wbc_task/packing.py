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

"""Translate task-space packing requests into native SONIC planner and encoder inputs."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import TaskConfig
from dimos.control.sonic.sonic_pipeline import (
    ONNX_TO_DDS,
    SONIC_KD,
    SONIC_KP,
    UPPER_BODY_ONNX_INDICES,
)
from dimos.control.task import CoordinatorState, JointCommandOutput, ResourceClaim
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import (
    G1SonicWBCTask,
    G1SonicWBCTaskConfig,
    SonicControlState,
)
from dimos.hardware.end_effectors.unitree.dex1.gripper_target import GripperTarget
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.motion_reference import (
    CONTROL_RATE,
    FloatArray,
    KeypointPoses,
    MotionWristRetargeter,
    MotorTargets,
)
from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory, WorldTrajectory
from dimos.robot.unitree.g1.packing import PackingCandidate, PackingProgram
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command
from dimos.spec.actions import Action, ActionContext, ActionResult

_WIRE = ONNX_TO_DDS[UPPER_BODY_ONNX_INDICES]


class SonicPackingTask(G1SonicWBCTask):
    """Use the ordinary 29-motor SONIC control step and own the two Dex1 outputs."""

    def __init__(
        self,
        name: str,
        config: G1SonicWBCTaskConfig,
        connections: Mapping[str, ConnectionSource],
        priority: int,
    ) -> None:
        super().__init__(name, config, connections[config.source], priority)
        self.lock = self._control_lock
        self.grippers = [
            GripperTarget(name, connections[name]) for name in ("left_dex1", "right_dex1")
        ]
        self._calibration = Dex1Calibration()
        self.odom: Odometry | None = None
        self.kinematics = KeypointKinematics()
        self.ik = MotionWristRetargeter()
        self.packing: PackingActions | None = None
        self.execution: ProgramExecution | None = None
        self._trajectory: WorldTrajectory | FivePointTrajectory | None = None
        self._start_time = 0.0
        self._lift: WorldTrajectory | None = None
        self._route_error = np.zeros(2)
        self._stance = np.zeros(2)
        self._velocity = np.zeros(2)
        self._integral = np.zeros(2)
        self._carry_height = 0.0
        self._carry_up = np.array([0.0, 0.0, 1.0])
        self.wire = self._default_29[_WIRE].copy()
        self.drive = np.zeros(3)
        self._travel = np.column_stack((self._position_lower, self._position_upper))
        self._effort_limits = self._limits(Interface.EFFORT)
        self._velocity_limits = self._limits(Interface.VELOCITY)
        self._motor_fields: MotorTargets | None = None

    def _limits(self, interface: Interface) -> FloatArray:
        bounds = (
            self._connection.command_limit(joint, interface) for joint in self._joint_names_list
        )
        return np.array([(limit.lo, limit.hi) for limit in bounds], dtype=float)

    @property
    def default_q(self) -> FloatArray:
        return self._default_29.astype(np.float64)

    def bind_packing(self, actions: PackingActions) -> None:
        self.packing = actions

    def claim(self) -> ResourceClaim:
        body = super().claim()
        return replace(body, joints=body.joints.union(g.joint for g in self.grippers))

    def on_odometry(self, msg: Odometry, t_now: float) -> None:
        with self.lock:
            self.odom = msg

    def _pose(self) -> KeypointPoses:
        if self.odom is None:
            raise ValueError("Waiting for the survey registration")
        return self.kinematics.world(
            self._cached_q_29.astype(np.float64),
            np.asarray(tuple(self.odom.position)),
            np.asarray(tuple(self.odom.orientation))[[3, 0, 1, 2]],
        )

    def _begin(self, program: PoseProgram) -> ProgramExecution:
        assert self.packing and self.odom
        self._trajectory = None
        self._lift = None
        self.ik.reset(np.clip(self._cached_q_29, self.ik.lower, self.ik.upper))
        self.execution = ProgramExecution(
            program,
            self.odom.frame_id,
            time.perf_counter(),
            self.packing.digest,
            maximum_duration=program.maximum_duration,
        )
        return self.execution

    def action_context(self) -> ActionContext:
        with self.lock:
            assert self.packing
            reason = self.fault_reason
            if self._control_state != SonicControlState.CONTROL or self._dry_run:
                reason = reason or "Activate SONIC before starting a task"
            elif self.odom is None:
                reason = "Waiting for survey registration"
            elif self._webxr is not None and self._webxr.mode != "planner":
                reason = "Return control to the planner"
            elif self.execution and self.execution.running and self.execution is self.packing.home:
                reason = "Returning arms home"
            elif (
                self._cmd.any() and time.perf_counter() - self._last_cmd_time <= self.config.timeout
            ):
                reason = "Release drive before starting an action"
            return self.packing.context(
                time.perf_counter(), reason, None if reason else self._pose()
            )

    def start_action(self, action: Action, revision: str) -> ActionResult:
        with self.lock:
            assert self.packing
            self.action_context().resolve(action, revision)
            program = self.packing.prepare(action, time.perf_counter(), self._pose())
            self.packing.execution = self._begin(program)
            result = self.packing.current
            assert result
            return result

    def cancel_action(self, action_id: str) -> ActionResult:
        with self.lock:
            assert self.packing
            result = self.packing.current
            if not result or result.id != action_id:
                raise ValueError("Unknown packing action")
            if result.state == "running":
                self.stop_motion()
            result = self.packing.current
            assert result
            return result

    def arm_home_status(self) -> dict[str, Any]:
        with self.lock:
            run = self.packing.home if self.packing else None
            if not run or run is not self.execution:
                return {"state": "idle"}
            status: dict[str, Any] = {"id": run.execution_id, "phase": run.program.phase}
            if run.running:
                return {**status, "state": "moving", "detail": run.program.wait_reason}
            if run.state == "cancelled":
                return {**status, "state": "cancelled", "reason": run.reason}
            return {**status, "state": "reached"}

    def home_arms(self) -> dict[str, Any]:
        with self.lock:
            assert self.packing
            if self.packing.home and self.packing.home.running:
                return self.arm_home_status()
            actual = self._pose()
            self.stop_motion()
            program = self.packing.prepare_home(
                time.perf_counter(),
                actual,
                actual,
                self.kinematics.local(self.default_q),
                0.25,
                1.0,
            )
            self.packing.start_home(self._begin(program))
            return self.arm_home_status()

    def cancel_arm_home(self, execution_id: str | None = None) -> dict[str, Any]:
        with self.lock:
            run = self.packing.home if self.packing else None
            if run and run.running and (execution_id is None or execution_id == run.execution_id):
                self.stop_motion()
            return self.arm_home_status()

    def _release_motion(self, reason: str) -> None:
        if self.execution:
            self.execution.cancel(reason, time.perf_counter())
        self._trajectory = None
        self.drive.fill(0)
        self._motor_fields = None
        if self._pipeline is not None:
            if self.execution and self.execution.program.phase == "carry":
                self._policy.set_base_height(-1.0)
            self._policy.set_upper_body_wire17(None, None)

    def stop_motion(self) -> None:
        with self.lock:
            self._release_motion("Operator stopped motion")
            super().stop_motion()

    def on_twist_command(self, msg: Twist, t_now: float) -> None:
        with self.lock:
            if msg.linear.x or msg.linear.y or msg.angular.z:
                self._release_motion("Operator selected walk")
            super().on_twist_command(msg, t_now)

    def _hand(self, side: int, msg: Float32) -> None:
        with self.lock:
            value = float(msg.data)
            self._calibration.opening_position(value)
            hand = self.grippers[side]
            if hand.manual_opening != value:
                if self.execution and self.execution.running:
                    self.stop_motion()
                hand.manual_opening = hand.opening = value

    def on_left_gripper(self, message: Float32, t_now: float) -> None:
        self._hand(0, message)

    def on_right_gripper(self, message: Float32, t_now: float) -> None:
        self._hand(1, message)

    def can_command(self) -> bool:
        # The first motor command releases the simulated G1 from its mount.
        # Echoing an unarmed sensor reading would release it without balance.
        return self._control_state != SonicControlState.UNARMED and super().can_command()

    def can_command_gripper(self, source: str) -> bool:
        return (
            self.can_command()
            and not self._dry_run
            and any(g.name == source and g.connection.ready_for_control() for g in self.grippers)
        )

    def compute(self, state: CoordinatorState) -> list[JointCommandOutput] | None:
        with self.lock:
            body = super().compute(state)
            if body is None:
                return None
            assert isinstance(body, JointCommandOutput)
            if (
                self._motor_fields
                and self._control_state == SonicControlState.CONTROL
                and not self._dry_run
            ):
                body.efforts = self._motor_fields.tau.tolist()
                body.velocities = self._motor_fields.dq.tolist()
            return [
                body,
                *(
                    g.command(self._calibration)
                    for g in self.grippers
                    if self.can_command_gripper(g.name)
                ),
            ]

    def _policy_positions(self, targets: FloatArray, imu: dict[str, float]) -> FloatArray:
        self._motor_fields = None
        if not (self.packing and self.execution and self.execution.running):
            return super()._policy_positions(targets, imu)
        # Keep the torque requested by the frozen decoder. Clipping a PD
        # equilibrium alone can discard the torque supporting extended arms.
        zero = np.zeros_like(targets, dtype=float)
        kp, kd = np.asarray(SONIC_KP), np.asarray(SONIC_KD)
        q, dq, tau = bounded_pd_command(
            targets.astype(float),
            zero,
            kp,
            kd,
            zero,
            self._travel,
            self._velocity_limits,
            self._effort_limits,
        )
        output = MotorTargets(q, dq, tau, kp, kd)
        if self.packing.support:
            output = self.packing.support.command(
                output,
                self._cached_q_29.astype(float),
                self._cached_dq_29.astype(float),
                np.array([imu[k] for k in ("qw", "qx", "qy", "qz")]),
                self._travel,
                self._effort_limits,
            )
        self._motor_fields = output
        return output.q

    def _compute_policy(self, t_now: float, imu: dict[str, float]) -> list[float] | None:
        if self._control_state == SonicControlState.CONTROL and self.packing and self.execution:
            if self._webxr and self._webxr.mode != "planner":
                self._release_motion("Operator selected WebXR")
            if self.execution.running:
                self._advance(t_now)
        return super()._compute_policy(t_now, imu)

    def _advance(self, now: float) -> None:
        assert self.packing and self.execution
        actual = self._pose()
        update = self.execution.advance(now, actual)
        if self.execution.state == "cancelled":
            if self.execution.program.phase == "carry":
                self._policy.set_base_height(-1.0)
            super().set_velocity_command(0, 0, 0, now)
            return
        if update is not None:
            start = actual
            if self._trajectory is not None:
                current = self._trajectory.window(now - self._start_time, [0])
                start = KeypointPoses(current.positions[0], current.orientations[0])
            self._trajectory = (
                update.trajectory(start)
                if update.walk
                else WorldTrajectory(
                    start, update.target.positions, update.target.orientations, update.duration
                )
            )
            self._start_time = now
        program = self.execution.program
        if program.controls_grippers:
            for hand, opening in zip(self.grippers, program.openings, strict=True):
                hand.opening = opening
        if self._trajectory is None:
            return
        reference = self._trajectory.window(now - self._start_time, [0])
        position = actual.positions[0]
        inv = Rotation.from_quat(actual.orientations[0], scalar_first=True).inv()
        points = reference.positions[0]
        turns = Rotation.from_quat(reference.orientations[0], scalar_first=True)
        wrists = inv.apply(points[4:6] - position)
        wrist_quat = (inv * turns[4:6]).as_quat(scalar_first=True)
        posture = self.default_q
        if isinstance(program, PackingProgram) and program.loading:
            posture[14] = np.deg2rad(program.policy.bottle_lean_deg)
        if isinstance(program, PackingProgram) and not program.loading:
            # Honor the torso pose too. Solving both hands from an upright
            # waist straightens the elbows at the rim, so the redundant
            # shoulder and wrist angles can swap branches on descent.
            posture[14] = (inv * turns[1]).as_euler("xyz")[1]
            if program.phase in (
                "tote_lift",
                "hold",
                "carry",
                "center",
                "place",
                "tote_release",
                "withdraw",
                "rest",
            ):
                if update is not None and program.phase in (
                    "tote_lift",
                    "center",
                    "place",
                    "withdraw",
                ):
                    assert self.ik.previous is not None
                    start = self.kinematics.local(self.ik.previous)
                    self._lift = _grasp_segment(start, program, update.duration, inv)
                assert self._lift is not None
                elapsed = (
                    now - self._start_time
                    if program.phase in ("tote_lift", "center", "place", "withdraw")
                    else self._lift.duration
                )
                local = self._lift.window(elapsed, [0])
                wrists = local.positions[0, 4:6]
                wrist_quat = local.orientations[0, 4:6]
                if program.phase == "carry":
                    # Apply the vertical component of the two-hand gait in
                    # gravity coordinates, retaining the relative pinch.
                    up = inv.apply([0.0, 0.0, 1.0])
                    if update is not None:
                        self._carry_up = up
                        self._carry_height = float(position[2])
                    gain = program.policy.level_gain
                    axis = np.cross(self._carry_up, up)
                    correction = Rotation.from_rotvec(gain * axis)
                    rise = points[4, 2] - self._trajectory.positions[0, 4, 2]
                    rise += gain * (self._carry_height - position[2])
                    wrists = correction.apply(wrists) + rise * up
                    wrist_quat = (
                        correction * Rotation.from_quat(wrist_quat, scalar_first=True)
                    ).as_quat(scalar_first=True)
                chest = Rotation.from_quat(local.orientations[0, 1], scalar_first=True)
                posture[14] = chest.as_euler("xyz")[1]
                target_xyz, target_q = reference.positions.copy(), reference.orientations.copy()
                target_xyz[0, 4:6] = position + inv.inv().apply(wrists)
                target_q[0, 4:6] = (
                    inv.inv() * Rotation.from_quat(wrist_quat, scalar_first=True)
                ).as_quat(scalar_first=True)
                reference = replace(reference, positions=target_xyz, orientations=target_q)
        self.packing.tracking = (reference, actual)
        # Empty-handed approach is a base move. Keep the last arm pose
        # on the torso instead of reaching back for the starting wrist poses.
        if program.phase != "align":
            # A world-frame torso target is a soft IK objective. Project it
            # into the waist's URDF range before solving the two arms. The
            # measured pelvis pitch can change during an otherwise fixed hold.
            posture[14] = np.clip(posture[14], self.ik.lower[14], self.ik.upper[14])
            solved = self.ik.solve(
                posture,
                wrists,
                wrist_quat,
                continuity_m_per_rad=self.packing.candidate.continuity_m_per_rad,
            )
            self.wire = solved[_WIRE].astype(np.float32)
        self._policy.set_upper_body_wire17(self.wire, None)
        self.drive.fill(0)
        if program.phase == "carry":
            # The planner integrates its heading command. Reapplying measured
            # yaw lag as a rate on every tick creates a second integrator.
            assert isinstance(program, PackingProgram)
            policy = program.policy
            self._policy.set_base_height(policy.planner_height_m)
            lead = round(policy.drive_preview_s * CONTROL_RATE)
            ahead = self._trajectory.window(now - self._start_time, [lead])
            facing = Rotation.from_quat(ahead.orientations[0, 0], scalar_first=True)
            # The planner already generates the foot swings. Follow the
            # route of the stance centre without adding a second pelvis sway.
            goal = ahead.positions[0, 2:4, :2].mean(axis=0)
            feet = actual.positions[2:4, :2].mean(axis=0)
            # The velocity of the reference stance over the preview
            # interval anticipates the next stride through the turn.
            feedforward = None
            if lead and policy.drive_feedforward:
                route = (goal - points[2:4, :2].mean(axis=0)) * CONTROL_RATE / lead
                feedforward = policy.drive_feedforward * route
            self._steer(
                policy,
                actual,
                goal - feet,
                facing,
                update is not None,
                feedforward=feedforward,
            )
            # Finish with the gait's double-support hold. Continuing to
            # command the moving pelvis during the hold induces another step.
            if now - self._start_time >= policy.walk.walking_seconds:
                self.drive.fill(0)
        elif program.phase == "center":
            self._policy.set_base_height(-1.0)
        elif (
            isinstance(program, PackingProgram)
            and program.phase == "align"
            and now < program.reference_end
        ):
            # The sparse pickup reference contains synthetic foot swings
            # and lateral weight shifts. SONIC supplies its own. Track the
            # final stance in the planner frame, not the swaying torso.
            end = program.stages[program.index].target
            target = end.positions[2, :2]
            facing = Rotation.from_quat(end.orientations[2], scalar_first=True)
            self._steer(
                program.policy,
                actual,
                target - position[:2],
                facing,
                update is not None,
                integral_gain=program.policy.approach_integral_gain,
            )
        super().set_velocity_command(self.drive[0], self.drive[1], self.drive[2], now)

    def _steer(
        self,
        policy: PackingCandidate,
        actual: KeypointPoses,
        delta: FloatArray,
        facing: Rotation,
        reset: bool,
        *,
        integral_gain: float = 0.0,
        feedforward: FloatArray | None = None,
    ) -> None:
        """Follow one survey-frame route in the planner's integrated heading frame."""
        feet = actual.positions[2:4, :2].mean(axis=0)
        if reset:
            self._stance[:] = feet
            self._velocity.fill(0)
            self._integral.fill(0)
            self._route_error[:] = delta
        # The ankle midpoint measures progress without the pelvis sway.
        # Estimate how far the current stride will travel before the next.
        alpha = 1.0 / (1 + CONTROL_RATE * policy.drive_smoothing_s)
        change = alpha * (feet - self._stance)
        self._stance += change
        self._velocity += alpha * (CONTROL_RATE * change - self._velocity)
        self._route_error += alpha * (delta - self._route_error)
        correction = self._route_error - policy.drive_brake_s * self._velocity
        self._integral += integral_gain * correction / CONTROL_RATE
        yaw = Rotation.from_quat(actual.orientations[0], scalar_first=True).as_euler("xyz")[2]
        to_planner = Rotation.from_euler("z", -(yaw + self._policy.planner_yaw_offset))
        command = policy.drive_gain * correction + self._integral
        if feedforward is not None:
            command += feedforward
        velocity = to_planner.apply([*command, 0.0])
        self.drive[:2] = np.clip(velocity[:2], -0.45, 0.45)
        self.drive[2] = np.clip(2 * (to_planner * facing).as_euler("xyz")[2], -1.0, 1.0)


def _grasp_segment(
    start: KeypointPoses, program: PackingProgram, duration: float, inv: Rotation
) -> WorldTrajectory:
    """Move the pair of wrists together from the last published grasp.

    The walking plan describes a path for the pelvis. The hands stay in the
    robot frame during walking and use the measured landing error at arrival.
    """
    goal = start.positions[[4, 5, 1]]
    q = start.orientations[[4, 5, 1]]
    policy = program.policy
    if program.phase == "tote_lift":
        goal[:2] += [-policy.lift_inset_m, 0.0, policy.lift_m]
        wrist_turns = Rotation.from_quat(q[:2], scalar_first=True)
        level = Rotation.from_euler("y", -policy.level_deg, degrees=True)
        roll = Rotation.from_euler(
            "x", [[-policy.pickup_roll_deg], [policy.pickup_roll_deg]], degrees=True
        )
        q[:2] = (level * wrist_turns * roll).as_quat(scalar_first=True)
        goal[:2, 1] += [policy.pickup_spread_m, -policy.pickup_spread_m]
        lean = policy.upright_deg
    elif program.phase in ("center", "place"):
        goal[:2] += inv.apply(program.placement_shift)
        lean = policy.landing_lean_deg
    else:
        goal[:2] += inv.apply([0.0, 0.0, 0.179])
        lean = policy.upright_deg
    q[2] = Rotation.from_euler("y", lean, degrees=True).as_quat(scalar_first=True)
    return WorldTrajectory(start, goal, q, duration)


def create_task(cfg: TaskConfig, connections: Mapping[str, ConnectionSource]) -> SonicPackingTask:
    config = G1SonicWBCTaskConfig.model_validate({**cfg.params, "joint_names": cfg.joint_names})
    return SonicPackingTask(cfg.name, config, connections, cfg.priority)
