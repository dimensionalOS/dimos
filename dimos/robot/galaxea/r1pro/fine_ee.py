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

"""Fine end-effector mode: each Joy-Con moves its own arm's tool by small amounts.

With L/R released the stick tilts the tool about its tip and the left/right face
buttons roll it, and the up/down face buttons make that arm's steps and speeds
bigger or smaller. With L/R held the stick moves the tool along its own axis and
the four face buttons step it sideways. Directions follow the wrist camera image.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math

import numpy as np
from numpy.typing import NDArray
import pink
from scipy.spatial.transform import Rotation

from dimos.control.tasks.pose_target_ik import PoseTargetIKTaskConfig
from dimos.manipulation.planning.kinematics.config import PinkKinematicsConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.galaxea.r1pro.teleop_ik import R1ProPinkPoseTargetSolver
from dimos.teleop.joycon.mapping import JoyConReading, apply_deadzone
from dimos.utils.transform_utils import matrix_to_pose, pose_to_matrix

SIDES = ("left", "right")
ARM_JOINTS = tuple(f"r1pro/{side}_arm_joint{j}" for side in SIDES for j in range(1, 8))
# The fingertip frames FineEE adds to the model and steers, one per arm.
FRAMES = tuple(f"{side}_gripper_tip" for side in SIDES)
# Joy-Con labels per side (left, right): the hold button, and the face buttons
# for up, down, left and right.
HOLD = ("L", "R")
FACE = (("up", "down", "left", "right"), ("X", "B", "Y", "A"))

# The teleop arm IK's tuning, with no push away from joint limits: near home the
# wrist is close enough to a limit that the push would fight the tool pose. The
# tips' costs are set every tick from _COSTS.
_PINK = PinkKinematicsConfig(
    dt=0.01,
    posture_cost=0.05,
    joint_limit_posture_margin=0.0,
    lm_damping=0.01,
    gain=0.25,
)
# Tip (position, orientation) costs. Where a joint limit stops the tool, the
# part the mode locks wins: the tip's position while tilting (L/R released),
# the tool's orientation while moving the tip (L/R held).
_COSTS = {False: (30.0, 2.0), True: (8.0, 8.0)}

Vector = tuple[float, float, float]


@dataclass(frozen=True)
class FineEEConfig:
    """Rates, steps and directions of fine EE mode.

    Attributes:
        tip_offset_m: Fingertips' distance from the gripper_link origin along ``forward``, m.
        tilt_rate_rad_s: Tilt speed at full stick, rad/s.
        axial_rate_m_s: Speed along the tool axis at full stick, m/s.
        roll_step_rad: Roll per face-button press, rad.
        side_step_m: Sideways step per face-button press, m.
        deadzone: Stick deflection (0..1) that counts as centred.
        max_lead_m: Furthest the tip target may run ahead of the solved tip, m.
        max_lead_rad: Largest angle the tool target may run ahead of the solved tool, rad.
        scales: Step sizes the up/down face buttons choose from, smallest first; each arm
            starts at 1.0. The size multiplies that arm's tilt and axial rates, roll and
            side steps, and its max leads.
        forward: Tool approach direction in the gripper_link frame (into the camera scene).
        image_up: Direction that is up in the wrist camera image, in the gripper_link frame.
        image_right: Direction that is right in the wrist camera image, in the gripper_link frame.
    """

    tip_offset_m: float = 0.078
    tilt_rate_rad_s: float = math.radians(5.0)
    axial_rate_m_s: float = 0.01
    roll_step_rad: float = math.radians(1.0)
    side_step_m: float = 0.001
    deadzone: float = 0.15
    max_lead_m: float = 0.005
    max_lead_rad: float = math.radians(3.0)
    scales: tuple[float, ...] = (0.2, 1.0, 5.0)
    # Sign conventions. The D405 joint in the URDF (rpy 2.4435 0 -1.5708 on
    # gripper_link) puts the camera's x (image right) on -y and its y (image
    # down) mostly on -x; flip a vector here if the robot moves the other way.
    forward: Vector = (0.0, 0.0, -1.0)
    image_up: Vector = (1.0, 0.0, 0.0)
    image_right: Vector = (0.0, -1.0, 0.0)

    def __post_init__(self) -> None:
        axes = np.array([self.forward, self.image_up, self.image_right], dtype=np.float64)
        if not np.allclose(axes @ axes.T, np.eye(3), atol=1e-6):
            raise ValueError("forward, image_up and image_right must be perpendicular unit vectors")
        if 1.0 not in self.scales or list(self.scales) != sorted(set(self.scales)):
            raise ValueError(f"scales must be increasing and contain 1.0, got {self.scales}")


def move_tip(
    tip: NDArray[np.float64],
    reading: JoyConReading,
    presses: frozenset[str],
    face: tuple[str, str, str, str],
    hold: str,
    dt: float,
    config: FineEEConfig,
    scale: float,
) -> NDArray[np.float64]:
    """Return the tool tip pose after one tick of one Joy-Con's input.

    Args:
        tip: Tip pose, 4x4, in the robot's world frame (m); axes are gripper_link's.
        reading: The Joy-Con now: stick in -1..1 (+x right, +y down) and the labels held.
        presses: Labels that went down this tick.
        face: This Joy-Con's face-button labels for up, down, left, right.
        hold: This Joy-Con's label that locks orientation while held.
        dt: Time since the last tick, s.
        config: Rates, steps and directions.
        scale: Multiplies the rates and steps in ``config`` (1.0 uses them as they are).
    """
    forward, up, right = (
        np.asarray(v, dtype=np.float64)
        for v in (config.forward, config.image_up, config.image_right)
    )
    stick_right = apply_deadzone(reading.stick[0], config.deadzone)
    stick_up = -apply_deadzone(reading.stick[1], config.deadzone)
    step_up, step_down, step_left, step_right = (float(label in presses) for label in face)
    moved = tip.copy()
    if hold in reading.pressed:
        along = forward * stick_up * config.axial_rate_m_s * dt
        side = (up * (step_up - step_down) + right * (step_right - step_left)) * config.side_step_m
        moved[:3, 3] += tip[:3, :3] @ (along + side) * scale
    else:
        # Tilt turns forward toward up or right; roll turns up toward right.
        tilt = (stick_up * np.cross(forward, up) + stick_right * np.cross(forward, right)) * (
            config.tilt_rate_rad_s * dt
        )
        roll = np.cross(up, right) * (step_right - step_left) * config.roll_step_rad
        moved[:3, :3] = tip[:3, :3] @ Rotation.from_rotvec((tilt + roll) * scale).as_matrix()
    return moved


def _bounded(
    moved: NDArray[np.float64],
    target: NDArray[np.float64],
    solved: NDArray[np.float64],
    config: FineEEConfig,
    scale: float,
) -> NDArray[np.float64]:
    """Take the moved target's position and rotation unless they run away from the solved pose.

    A part that would end up further than the allowed lead from the solved pose,
    and further than it already is, keeps its old value: a tool stopped by a
    joint limit stops its target too. ``scale`` multiplies the allowed leads.
    """
    # The leads grow with the step size: a 5 mm or 5 degree click would otherwise
    # exceed them and be dropped, and at 5x stick speed so would the solver's lag.
    max_lead_m, max_lead_rad = config.max_lead_m * scale, config.max_lead_rad * scale

    def distance(pose: NDArray[np.float64]) -> float:
        return float(np.linalg.norm(pose[:3, 3] - solved[:3, 3]))

    def angle(pose: NDArray[np.float64]) -> float:
        return float(
            np.linalg.norm(Rotation.from_matrix(solved[:3, :3].T @ pose[:3, :3]).as_rotvec())
        )

    bounded = target.copy()
    if distance(moved) <= max(max_lead_m, distance(target)):
        bounded[:3, 3] = moved[:3, 3]
    if angle(moved) <= max(max_lead_rad, angle(target)):
        bounded[:3, :3] = moved[:3, :3]
    return bounded


class _ToolSolver(R1ProPinkPoseTargetSolver):
    """The teleop arm solver with each tip's costs set per tick by ``hold``."""

    hold = (False, False)

    def _before_solve(
        self, tasks: Mapping[str, pink.Task], configuration: pink.Configuration, dt: float
    ) -> None:
        for frame, hold in zip(FRAMES, self.hold, strict=True):
            position_cost, orientation_cost = _COSTS[hold]
            tasks[f"frame/{frame}"].set_position_cost(position_cost)
            tasks[f"frame/{frame}"].set_orientation_cost(orientation_cost)


class FineEE:
    """Both arms' tools under Joy-Con control, solved to arm joint targets.

    Owns its own IK solver: construct once, call ``begin`` at every entry into
    fine mode, then ``step`` every tick.

    Args:
        robot_model: The teleop arm IK's model (the 2025 URDF within the connection's limits).
        config: Rates, steps and directions.
    """

    def __init__(self, robot_model: RobotModelConfig, config: FineEEConfig | None = None) -> None:
        self.config = config or FineEEConfig()
        self._joint_names = tuple(robot_model.joint_names)
        x, y, z = (v * self.config.tip_offset_m for v in self.config.forward)
        model = robot_model.model
        for side, frame in zip(SIDES, FRAMES, strict=True):
            model = model.with_fixed_frame(frame, f"{side}_gripper_link", xyz=(x, y, z))
        self._solver = _ToolSolver(
            PoseTargetIKTaskConfig(
                joint_names=ARM_JOINTS,
                robot_model=robot_model.model_copy(update={"model": model}),
                target_frames=FRAMES,
                pink=_PINK,
                max_joint_velocity_rad_s=1.0,
            )
        )
        self._joints: dict[str, float] = {}
        self._targets: list[NDArray[np.float64]] = []
        self._solved: list[NDArray[np.float64]] = []
        # Per arm, the index of its step size in config.scales; begin keeps it.
        self._scale_index = [self.config.scales.index(1.0)] * 2

    @property
    def scale(self) -> tuple[float, float]:
        """Left and right arm's step size: what their rates and steps are multiplied by."""
        return self.config.scales[self._scale_index[0]], self.config.scales[self._scale_index[1]]

    def begin(self, entry_joints: Mapping[str, float]) -> None:
        """Start from these joint targets: the tools stay where they put them.

        Args:
            entry_joints: Angle of every joint of the model (torso and both arms), rad.
                The torso stays at these angles for the whole session.
        """
        self._joints = {name: float(entry_joints[name]) for name in self._joint_names}
        self._solver.reset()
        self._solver.set_posture_reference({name: self._joints[name] for name in ARM_JOINTS})
        self._solved = self._tips()
        self._targets = [tip.copy() for tip in self._solved]

    def step(
        self,
        readings: tuple[JoyConReading, JoyConReading],
        presses: tuple[frozenset[str], frozenset[str]],
        dt: float,
        frozen: tuple[bool, bool] = (False, False),
    ) -> dict[str, float]:
        """Move the tools by one tick of Joy-Con input; return the 14 arm joint targets (rad).

        Args:
            readings: Left and right Joy-Con now.
            presses: Left and right labels that went down this tick.
            dt: Time since the last tick, s.
            frozen: Per arm, True keeps that tool's target where it is and ignores its Joy-Con.
        """
        if not self._joints:
            raise RuntimeError("FineEE.step called before begin")
        for i in range(2):
            if frozen[i]:
                continue
            if HOLD[i] not in readings[i].pressed:
                bigger, smaller = (FACE[i][k] in presses[i] for k in (0, 1))
                last = len(self.config.scales) - 1
                self._scale_index[i] = min(max(self._scale_index[i] + bigger - smaller, 0), last)
            scale = self.config.scales[self._scale_index[i]]
            moved = move_tip(
                self._targets[i], readings[i], presses[i], FACE[i], HOLD[i], dt, self.config, scale
            )
            self._targets[i] = _bounded(
                moved, self._targets[i], self._solved[i], self.config, scale
            )
        self._solver.hold = (
            HOLD[0] in readings[0].pressed and not frozen[0],
            HOLD[1] in readings[1].pressed and not frozen[1],
        )
        targets = {}
        for frame, tip in zip(FRAMES, self._targets, strict=True):
            pose = matrix_to_pose(tip)
            targets[frame] = PoseStamped(position=pose.position, orientation=pose.orientation)
        command = self._solver.step(targets, self._state(), dt)
        if command is None:
            raise RuntimeError("FineEE solver was reset during a step")
        self._joints.update(zip(command.name, command.position, strict=True))
        self._solved = self._tips()
        return {name: self._joints[name] for name in ARM_JOINTS}

    def _state(self) -> JointState:
        return JointState(name=list(self._joints), position=list(self._joints.values()))

    def _tips(self) -> list[NDArray[np.float64]]:
        poses = self._solver.frame_poses(self._state(), FRAMES)
        return [pose_to_matrix(poses[frame]) for frame in FRAMES]
