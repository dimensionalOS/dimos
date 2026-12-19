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

"""Semantic action, gripper and route ownership shared by the G1 packing controllers."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import replace
import threading
import time
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.carry import pitch_about_grip
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.manipulation import PoseProgram, ProgramExecution
from dimos.robot.unitree.g1.motion_reference import (
    CONTROL_RATE,
    FloatArray,
    KeypointPoses,
    SparseReference,
)
from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory, WorldTrajectory
from dimos.robot.unitree.g1.packing import PackingCandidate, PackingProgram
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.pickup_policy import (
    PickupCommand,
    PickupRequest,
    PickupResponse,
)
from dimos.robot.unitree.g1.tote_walk import PlantedFeet
from dimos.robot.unitree.g1.visual_motion import (
    PHASES,
    SCALE,
    MotionObservation,
    MotionUpdate,
    context,
    steer,
)
from dimos.spec.actions import Action, ActionContext, ActionResult


class PickupGuidance:
    """Hold only the current pick's decision. Interpolate between camera updates."""

    def __init__(self, submit: Callable[[PickupRequest], None]) -> None:
        self.submit = submit
        self.command = PickupCommand()
        self.execution_id = ""
        self.attempt = ""
        self.motion: MotionUpdate | None = None
        self.applied = np.zeros(len(SCALE))
        self.decisions = 0

    def reset(self, execution_id: str, opening: float) -> None:
        self.execution_id = execution_id
        self.command = PickupCommand(opening=opening)
        self.decisions = 0

    def receive(self, response: PickupResponse) -> None:
        if response.execution_id != self.execution_id:
            return
        if response.motion is not None:
            self.motion = response.motion
        if response.decision > self.decisions:
            self.command.apply(response)
            self.decisions = response.decision

    def begin_attempt(self, key: str, opening: float) -> None:
        self.attempt = key
        self.reset(key, opening)
        self.applied.fill(0)
        self.motion = None

    def track(
        self,
        program: PackingProgram,
        wrists: FloatArray,
        turns: FloatArray,
        inverse: Rotation,
        pitch: float,
    ) -> tuple[float, float | None]:
        """Interpolate the neural reference on the control clock around the active pinch."""
        settings = program.policy.visual_motion
        assert settings is not None
        if self.motion is not None:
            goal = self.motion.action * SCALE * settings.gain
            self.applied += (goal - self.applied) / 5.0
        survey_to_pelvis = inverse * program.feedback.site.frame.rotation.inv()
        steer(wrists, turns, program.hand, survey_to_pelvis, self.applied)
        aperture = None
        if program.phase in ("over", "lower", "release", "clear"):
            initial = (
                self.command.opening if program.phase == "lower" else program.openings[program.hand]
            )
            aperture = float(np.clip(initial + self.applied[6], 0.0, 1.0))
        return float(pitch + self.applied[5]), aperture

    def step(
        self,
        program: PackingProgram,
        now: float,
        actual: KeypointPoses,
        reference: SparseReference,
        progress: float,
    ) -> None:
        motion = None
        settings = program.policy.visual_motion
        if settings is not None and program.phase in PHASES:
            frame = program.feedback.site.frame
            stock = program.stock
            assert stock is not None and stock.bottle is not None
            hand_index = 4 + program.hand
            measured = frame.rotation.apply(actual.positions[[0, hand_index]]) + frame.origin
            target = frame.rotation.apply(reference.positions[0, hand_index]) + frame.origin
            state = context(
                program.phase,
                program.hand,
                measured[0],
                measured[1],
                target,
                stock.bottle,
                stock.insertion,
            )
            motion = MotionObservation(settings.sha256, self.attempt, program.phase, state)
        if motion is not None or program.phase in ("lower", "close", "set"):
            (hand,) = program.feedback._fresh_hands(now, hand=program.hand)
            self.submit(
                PickupRequest(
                    execution_id=self.execution_id,
                    progress=progress,
                    aperture=program._pickup_opening,
                    shaft=float(hand.position[0]),
                    effort=float(hand.effort[0]),
                    is_closing=program.phase == "close",
                    placing=program.phase == "set",
                    hand=program.hand,
                    wrist_led=program.wrist_led,
                    pocket_xy_m=program.pocket_xy_m if program.phase == "set" else None,
                    actual=actual,
                    reference=reference,
                    surface=program.feedback.site.source.height,
                    motion=motion,
                )
            )
        if program.phase not in ("over", "move", "retract"):
            self.command.smooth()


class PackingControl(ABC):
    """Turn a measured action into a planner drive and two pelvis-relative wrist goals.

    Derived tasks own observation encoding, planning, inference and PD gains.
    The grasp path, action receipts and both Dex1 commands stay identical.
    """

    guidance: PickupGuidance | None = None

    @property
    @abstractmethod
    def _encoder_q(self) -> FloatArray: ...

    def __init__(self, lock: threading.RLock) -> None:
        self.lock = lock
        self.odom: Odometry | None = None
        self.kinematics = KeypointKinematics()
        self.packing: PackingActions | None = None
        self.execution: ProgramExecution | None = None
        self._trajectory: WorldTrajectory | FivePointTrajectory | None = None
        self._start_time = 0.0
        self._lift: WorldTrajectory | None = None
        self._departure = np.zeros(2)
        self._departure_yaw = 0.0
        self._route_error = np.zeros(2)
        self._stance = np.zeros(2)
        self._velocity = np.zeros(2)
        self._integral = np.zeros(2)
        self._carry_height = 0.0
        self._carry_up = np.array([0.0, 0.0, 1.0])
        self.drive = np.zeros(3)

    @property
    @abstractmethod
    def default_q(self) -> FloatArray: ...

    @abstractmethod
    def stop_motion(self) -> None: ...

    @abstractmethod
    def _opening(self, side: int, value: float) -> None: ...

    @abstractmethod
    def _blocking_reason(self) -> str | None: ...

    @abstractmethod
    def _grasp_origin(self) -> KeypointPoses: ...

    @abstractmethod
    def _planner_heading(self, actual: KeypointPoses) -> float: ...

    @abstractmethod
    def _track_wrists(
        self, wrists: FloatArray, wrist_quat: FloatArray, pitch: float, yaw: float | None = None
    ) -> None: ...

    def bind_packing(self, actions: PackingActions) -> None:
        self.packing = actions

    def on_odometry(self, msg: Odometry, t_now: float) -> None:
        with self.lock:
            self.odom = msg

    def _pose(self) -> KeypointPoses:
        return self._world(self.kinematics.local(self._encoder_q))

    def _world(self, local: KeypointPoses) -> KeypointPoses:
        if self.odom is None:
            raise ValueError("Waiting for the survey registration")
        return self.kinematics.to_world(
            local,
            np.asarray(tuple(self.odom.position)),
            np.asarray(tuple(self.odom.orientation))[[3, 0, 1, 2]],
        )

    def _begin(self, program: PoseProgram) -> ProgramExecution:
        assert self.packing and self.odom
        self._trajectory = None
        self._lift = None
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
            reason = self._blocking_reason()
            if reason is None:
                if self.odom is None:
                    reason = "Waiting for survey registration"
                elif (
                    self.execution
                    and self.execution.running
                    and self.execution is self.packing.home
                ):
                    reason = "Returning arms home"
            return self.packing.context(
                time.perf_counter(), reason, None if reason else self._pose()
            )

    def start_action(self, action: Action, revision: str) -> ActionResult:
        with self.lock:
            assert self.packing
            self.action_context().resolve(action, revision)
            program = self.packing.prepare(action, time.perf_counter(), self._pose())
            run = self.packing.execution
            if run is None or run.program is not program:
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

    def _cancel_packing(self, reason: str) -> None:
        if self.execution:
            self.execution.cancel(reason, time.perf_counter())
        self._trajectory = None
        self.drive.fill(0)

    def _advance_program(self, now: float) -> None:
        assert self.packing and self.execution
        measured = self.kinematics.local(self._encoder_q)
        actual = self._world(measured)
        program = self.execution.program
        pickup = program if isinstance(program, PackingProgram) and program.loading else None
        # The upright crown servo has no sideways target. Those reaches use
        # the learned barrel pose with measured wrist tracking throughout.
        policy = self.guidance
        if pickup and pickup.stock and pickup.stock.side_grasp:
            policy = None
        if (
            pickup is not None
            and policy is not None
            and pickup.phase == "lower"
            and pickup._refinements == 0
            and self.execution.last_tick is not None
            and self.execution.last_tick < pickup.reference_end
        ):
            # Change only progress along the active descent. Both controller
            # time and observation ages remain on the original clock.
            delay = policy.command.delay(now - self._start_time, now - self.execution.last_tick)
            self._start_time += delay
            pickup.reference_end += delay
        update = self.execution.advance(now, actual)
        if self.execution.state == "cancelled":
            self.drive.fill(0)
            return
        # Recovery starts at the measured hand. Its clear target already
        # includes the servo displacement at the missed pinch.
        backing_out = pickup is not None and pickup.recovery is not None and pickup.phase == "clear"
        if backing_out:
            policy = None
        if update is not None:
            start = actual
            if self._trajectory is not None and not backing_out:
                current = self._trajectory.window(now - self._start_time, [0])
                start = KeypointPoses(current.positions[0], current.orientations[0])
            if isinstance(update.walk, PlantedFeet):
                # The landing correction comes from a new view of the rim.
                # Time it from the actual end of the published crossing, just
                # as for the other reaches, before building the planted path.
                program = self.execution.program
                stage = replace(program.stages[program.index], target=update.target)
                move = stage.from_pose(start, 0.25, 1.0)
                update = replace(update, duration=move.duration)
                program.reference_end = now + move.duration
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
            for side, opening in enumerate(program.openings):
                self._opening(side, opening)
        if self._trajectory is None:
            return
        reference = self._trajectory.window(now - self._start_time, [0])
        position = actual.positions[0]
        inv = Rotation.from_quat(actual.orientations[0], scalar_first=True).inv()
        points = reference.positions[0]
        turns = Rotation.from_quat(reference.orientations[0], scalar_first=True)
        wrists = inv.apply(points[4:6] - position)
        wrist_quat = (inv * turns[4:6]).as_quat(scalar_first=True)
        response = None
        attitude = None
        progress = 0.0
        if isinstance(program, PackingProgram):
            response = (
                program.policy.bottle_feedback if program.loading else program.policy.rim_feedback
            )
        yaw = None
        pitch = float(self.default_q[14])
        if isinstance(program, PackingProgram) and program.loading:
            pitch = np.deg2rad(program.policy.bottle_lean_deg)
        if isinstance(program, PackingProgram) and not program.loading:
            # Honor the torso pose too. Solving both hands from an upright
            # waist straightens the elbows at the rim, so the redundant
            # shoulder and wrist angles can swap branches on descent.
            pitch = (inv * turns[1]).as_euler("xyz")[1]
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
                response = None
                if program.phase not in ("withdraw", "rest"):
                    response = program.policy.carry_feedback
                    attitude = program.policy.carry_attitude
                moving = program.phase in ("tote_lift", "center", "place", "withdraw")
                view = program.policy.inspection if program.phase == "rest" else None
                if update is not None:
                    if view is not None:
                        site = program.feedback.site
                        pose = site.frame.task(actual)
                        direction = program.placement_goal - pose.positions[0, :2]
                        relative = (
                            Rotation.from_quat(pose.orientations[0], scalar_first=True)
                            .inv()
                            .apply([*direction, 0.0])
                        )
                        self._lift = view.trajectory(
                            self._grasp_origin(), relative, update.duration
                        )
                    elif moving:
                        self._lift = _grasp_segment(
                            self._grasp_origin(), program, update.duration, inv
                        )
                assert self._lift is not None
                elapsed = (
                    now - self._start_time if moving or view is not None else self._lift.duration
                )
                progress = elapsed / self._lift.duration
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
                _, pitch, chest_yaw = chest.as_euler("xyz")
                if view is not None:
                    yaw = float(chest_yaw)
                target_xyz, target_q = reference.positions.copy(), reference.orientations.copy()
                target_xyz[0, 4:6] = position + inv.inv().apply(wrists)
                target_q[0, 4:6] = (
                    inv.inv() * Rotation.from_quat(wrist_quat, scalar_first=True)
                ).as_quat(scalar_first=True)
                reference = replace(reference, positions=target_xyz, orientations=target_q)
        self.packing.tracking = (reference, actual)
        if pickup is not None and policy is not None:
            if pickup.policy.visual_motion is not None:
                if update is not None and pickup.phase == "over" and pickup._refinements == 0:
                    policy.begin_attempt(
                        f"{self.execution.execution_id}-reach-{pickup.attempt}",
                        pickup._pickup_opening,
                    )
                if pickup.phase in ("over", "move", "retract"):
                    policy.step(pickup, now, actual, reference, 0.0)
            if update is not None and pickup.phase == "lower" and pickup._refinements == 0:
                key = self.execution.execution_id
                if pickup.attempt > 1:
                    key = f"{key}-attempt-{pickup.attempt}"
                policy.reset(key, pickup._pickup_opening)
            if update is not None and pickup.phase == "set" and pickup._refinements == 0:
                policy.reset(f"{self.execution.execution_id}-set", pickup._pickup_opening)
            if pickup.phase in ("move", "retract"):
                # Keep the lateral correction until the hand is clear.
                # Remove it along the same spline as the horizontal transit.
                fraction = min(1.0, (now - self._start_time) / self._trajectory.duration)
                blend = fraction**3 * (10 + fraction * (-15 + 6 * fraction))
                wrists[pickup.hand] += (1.0 - blend) * inv.apply(policy.command.offset)
            elif pickup.phase in ("set", "release", "clear"):
                fraction = min(1.0, (now - self._start_time) / self._trajectory.duration)
                policy.step(pickup, now, actual, reference, fraction)
                wrists[pickup.hand] += inv.apply(policy.command.offset)
            elif pickup.phase == "open":
                wrists[pickup.hand] += inv.apply(policy.command.offset)
            elif pickup.phase in ("lower", "close", "lift"):
                progress = (
                    1.0
                    if pickup.phase == "lower" and pickup._refinements
                    else min(1.0, (now - self._start_time) / self._trajectory.duration)
                )
                policy.step(pickup, now, actual, reference, progress)
                wrists[pickup.hand] += inv.apply(policy.command.offset)
                if pickup.phase == "close":
                    pickup.observe_close(policy.command.opening)
                if pickup.phase != "lift":
                    self._opening(pickup.hand, policy.command.opening)
        # Empty-handed approach is a base move. Keep the last arm pose
        # on the torso instead of reaching back for the starting wrist poses.
        if not isinstance(program, PackingProgram) or program.phase != "align":
            if isinstance(program, PackingProgram):
                if program.phase in ("tote_lower", "tote_close"):
                    wrists += inv.apply(program.rim_offset)
                if attitude is not None and attitude.reference == "gravity":
                    wrists, wrist_quat = program.wrist_correction.level(
                        measured, inv.inv(), wrists, wrist_quat
                    )
                if response is not None:
                    wrists, wrist_quat = program.wrist_correction.apply(
                        response, measured, wrists, wrist_quat
                    )
                if program.phase == "lower" and not program._refinements:
                    fraction = (now - self._start_time) / self._trajectory.duration
                    wrists[program.hand] += inv.apply(program.approach_arc(fraction))
                if attitude is not None:
                    wrists, wrist_quat = attitude.trim(program.phase, progress, wrists, wrist_quat)
                if program.phase == "carry" and program.carry_pitch is not None:
                    trim = program.carry_pitch.step(
                        actual.orientations, program.reference_end - now
                    )
                    wrists, wrist_quat = pitch_about_grip(wrists, wrist_quat, trim)
            if (
                pickup is not None
                and policy is not None
                and pickup.policy.visual_motion is not None
                and pickup.phase in PHASES
            ):
                pitch, aperture = policy.track(pickup, wrists, wrist_quat, inv, pitch)
                if aperture is not None:
                    self._opening(pickup.hand, aperture)
            self._track_wrists(wrists, wrist_quat, pitch, yaw)
        self.drive.fill(0)
        if program.phase == "carry":
            assert isinstance(program, PackingProgram)
            assert isinstance(self._trajectory, FivePointTrajectory)
            self._carry_drive(
                program.policy, actual, self._trajectory, now - self._start_time, update is not None
            )
        elif (
            isinstance(program, PackingProgram)
            and program.phase == "align"
            and now < program.reference_end
        ):
            # The sparse pickup reference contains synthetic foot swings
            # and lateral weight shifts. The planner supplies its own. Track the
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

    def _carry_drive(
        self,
        policy: PackingCandidate,
        actual: KeypointPoses,
        trajectory: FivePointTrajectory,
        elapsed: float,
        reset: bool,
    ) -> None:
        """Track the aisle path using the planner's own strides and yaw integrator."""
        feet = actual.positions[2:4, :2].mean(axis=0)
        pivot = policy.pivot
        feedforward = None
        translating = True
        if pivot is None:
            # Preview the stance centre, leaving pelvis sway to the WBC.
            lead = round(policy.drive_preview_s * CONTROL_RATE)
            ahead = trajectory.window(elapsed, [lead])
            facing = Rotation.from_quat(ahead.orientations[0, 0], scalar_first=True)
            goal = ahead.positions[0, 2:4, :2].mean(axis=0)
            if lead and policy.drive_feedforward:
                now = trajectory.window(elapsed, [0]).positions[0, 2:4, :2].mean(axis=0)
                feedforward = policy.drive_feedforward * ((goal - now) * CONTROL_RATE / lead)
        else:
            if reset:
                self._departure = feet
                self._departure_yaw = self._planner_heading(actual)
            end = trajectory.positions[-1, 2:4, :2].mean(axis=0)
            final = Rotation.from_quat(trajectory.orientations[-1, 0].copy(), scalar_first=True)
            # OpposingTables turns clockwise. Measure the actual entry heading
            # once, since reapplying IMU lag as a yaw rate integrates it twice.
            arc = (self._departure_yaw - final.as_euler("xyz")[2]) % (2 * np.pi)
            since_turn = elapsed - pivot.initial_hold_s
            angle = (
                arc * np.clip(since_turn * pivot.turn_rate_rad_s / arc, 0.0, 1.0) if arc else 0.0
            )
            facing = Rotation.from_euler("z", self._departure_yaw - angle)
            start = pivot.advance_start_s
            if start is None:
                start = arc / pivot.turn_rate_rad_s + pivot.turn_settle_s
            advance = since_turn - start
            translating = advance >= 0 and (
                pivot.advance_settle_s is None or advance < pivot.advance_s + pivot.advance_settle_s
            )
            progress = np.clip((advance + policy.drive_preview_s) / pivot.advance_s, 0.0, 1.0)
            goal, velocity = pivot.path(self._departure, end, float(progress))
            if 0.0 < progress < 1.0:
                feedforward = policy.drive_feedforward * velocity
        self._steer(policy, actual, goal - feet, facing, reset, feedforward=feedforward)
        if not translating:
            self.drive[:2] = 0
        elif pivot and pivot.forward_only:
            self.drive[1] = 0
        # The final double-support hold must not initiate another step.
        if elapsed >= policy.walk.walking_seconds:
            self.drive.fill(0)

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
        to_planner = Rotation.from_euler("z", -self._planner_heading(actual))
        command = policy.drive_gain * correction + self._integral
        if feedforward is not None:
            command += feedforward
        velocity = to_planner.apply([*command, 0.0])
        self.drive[:2] = np.clip(velocity[:2], -0.45, 0.45)
        self.drive[2] = np.clip(2 * (to_planner * facing).as_euler("xyz")[2], -1.0, 1.0)


class PackingReference(PackingControl):
    """Produce controller-independent wrist, grip and locomotion requests from feedback."""

    def __init__(self, actions: PackingActions) -> None:
        super().__init__(threading.RLock())
        self.bind_packing(actions)
        self._state: BodyState | None = None
        self._openings = [0.0, 0.0]
        self._wrists: FloatArray | None = None
        self._wrist_quat: FloatArray | None = None
        self._pitch = 0.0
        self._yaw: float | None = None
        self._stop_requested = False

    def observe(self, state: BodyState) -> None:
        with self.lock:
            if self._state and self._state.generation != state.generation:
                self._cancel_packing(state.cancelled_reason or "Operator took control")
                self._stop_requested = False
            self._state = state
            self.odom = state.odom
            if not self.execution or not self.execution.running:
                self._openings[:] = state.openings

    @property
    def _encoder_q(self) -> FloatArray:
        assert self._state
        return self._state.encoder_q

    @property
    def default_q(self) -> FloatArray:
        assert self._state
        return self._state.default_q

    def _blocking_reason(self) -> str | None:
        return (
            self._state.blocking_reason if self._state else "Activate SONIC before starting a task"
        )

    def _opening(self, side: int, value: float) -> None:
        self._openings[side] = value

    def stop_motion(self) -> None:
        if self.execution and self.execution.running:
            self._cancel_packing("Operator stopped motion")
            self._stop_requested = True

    def _grasp_origin(self) -> KeypointPoses:
        assert self._state is not None and self._state.previous_q is not None
        return self.kinematics.local(self._state.previous_q)

    def _planner_heading(self, actual: KeypointPoses) -> float:
        assert self._state
        yaw = Rotation.from_quat(actual.orientations[0], scalar_first=True).as_euler("xyz")[2]
        return float(yaw + self._state.planner_yaw_offset)

    def _track_wrists(
        self, wrists: FloatArray, wrist_quat: FloatArray, pitch: float, yaw: float | None = None
    ) -> None:
        self._wrists, self._wrist_quat = wrists, wrist_quat
        self._pitch, self._yaw = pitch, yaw

    def step(self, now: float) -> BodyTarget | None:
        with self.lock:
            run = self.execution
            if run is None or (not run.running and not self._stop_requested):
                return None
            assert self._state and self.packing
            self._wrists = self._wrist_quat = None
            # A rejected measurement ends the skill with zero drive and the last
            # wrist pose held. Only an explicit stop releases the arms to the planner.
            release = self._stop_requested and not run.running
            self._stop_requested = False
            if run.running:
                self._advance_program(now)
            candidate = self.packing.candidate
            height = None
            if run.program.phase == "carry":
                height = candidate.planner_height_m if run.running else -1.0
            elif run.program.phase == "center":
                height = -1.0
            return BodyTarget(
                generation=self._state.generation,
                execution_id=run.execution_id,
                drive=self.drive.copy(),
                height=height,
                wrists=self._wrists,
                wrist_quat=self._wrist_quat,
                pitch=self._pitch,
                yaw=self._yaw,
                continuity_m_per_rad=candidate.continuity_m_per_rad,
                openings=(self._openings[0], self._openings[1]),
                gravity=candidate.support == "gravity",
                running=run.running,
                cancelled_reason=run.reason if release else None,
            )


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
