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

"""Experimental G1 tote reference program for the existing Global task API.

This is a candidate artifact contract and a pure reference generator, not a
controller or a blueprint. It cannot change the plant, reset the robot, modify
weights or alter evaluation gates. Poses are wrist links, never guessed TCPs.
Physical completion must be judged separately from completion of these stages.
"""

from typing import Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.manipulation.grasping.rim import RimApproach
from dimos.manipulation.grasping.tote import SMALL_SIZE
from dimos.robot.unitree.g1.manipulation import (
    COUNTER_DURATION,
    ObjectObservation,
    PoseProgram,
    PoseStage,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.motion_reference import KeypointPoses, keypoint_arrays
from dimos.robot.unitree.g1.motion_trajectory import refine_wrist_poses
from dimos.robot.unitree.g1.tote_walk import PickupSteps, ToteWalk

StageName = Literal[
    "align",
    "open_grip",
    "clear_rim",
    "withdraw",
    "raise",
    "approach",
    "reach",
    "lower",
    "close",
    "lift",
    "walk",
    "carry",
    "preplace",
    "place",
    "release",
    "retract",
    "settle",
]
Vector = tuple[FiniteFloat, FiniteFloat, FiniteFloat]
MIN_ALIGNMENT_CLEARANCE = 0.005  # metres to the lowest collision point


class ToteTransport(BaseModel):
    """Finite apartment aisle route; the environment still owns the destination.

    Placement offsets are frozen reference calibration from development trials,
    not measured TCPs or permission to change placement acceptance thresholds.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    retreat: FiniteFloat = Field(default=0.3, ge=0.2, le=0.5)
    aisle_y: FiniteFloat = Field(default=1.3, ge=1.1, le=1.5)
    speed: FiniteFloat = Field(default=0.08, ge=0.02, le=0.15)
    segment_length: FiniteFloat = Field(default=0.25, ge=0.1, le=0.3)
    minimum_segment_seconds: FiniteFloat = Field(default=3.0, ge=1.5, le=3.0)
    carry_settle_seconds: FiniteFloat = Field(default=0.5, ge=0.0, le=1.5)
    wrist_raise: FiniteFloat = Field(default=0.26, ge=0.1, le=0.3)
    torso_raise: FiniteFloat = Field(default=0.06, ge=0, le=0.1)
    placement_wrist_offsets: tuple[Vector, Vector]
    placement_torso_forward: FiniteFloat = Field(default=0.06, ge=0, le=0.1)
    restore_pickup_grasp: bool = False

    @model_validator(mode="after")
    def bounded_placement(self) -> Self:
        if any(np.linalg.norm(offset) > 0.6 for offset in self.placement_wrist_offsets):
            raise ValueError("Placement references must remain within 60 cm of the destination")
        return self


class ToteFeedback(BaseModel):
    """Physical evidence required before advancing a transfer."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    grasp_force: FiniteFloat = Field(default=1.0, gt=0, le=10)
    grasp_dwell: FiniteFloat = Field(default=0.2, ge=0.1, le=1)
    gate_timeout: FiniteFloat = Field(default=3.0, ge=1, le=5)
    lost_grasp_timeout: FiniteFloat = Field(default=0.15, ge=0.1, le=0.5)
    lift_clearance: FiniteFloat = Field(default=0.05, ge=0.03, le=0.1)
    displaced_target: FiniteFloat = Field(default=0.03, ge=0.01, le=0.05)
    # A rim needs both open jaws seated before closing. Older exploratory
    # candidates did not qualify their wrist placement and remain replayable.
    seating_tolerance_m: FiniteFloat | None = Field(default=None, ge=0.005, le=0.02)


class ToteCandidate(BaseModel):
    """Versioned, bounded parameters for one declared empty-tote experiment.

    Lengths are metres. Pitch/roll and object_pitch_lift are degrees;
    torso_pitch and orientation correction bounds are radians. The initial
    robot state, destination, mass and collision geometry belong to the task.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    schema_version: Literal[1] = 1
    name: str = "baseline"
    hypothesis: str = ""
    variant: Literal["global_mocap"] = "global_mocap"
    grasp_x: FiniteFloat = Field(default=0.15, ge=0.05, le=0.4)
    half_width: FiniteFloat = Field(default=0.143, ge=0.05, le=0.25)
    grasp_height: FiniteFloat = Field(default=0.35, ge=0.2, le=0.45)
    pitch: FiniteFloat = Field(default=90, ge=0, le=90)
    roll: Literal[0, 180] = 0
    clear_height: FiniteFloat = Field(default=1.15, ge=0.9, le=1.4)
    clear_x_shift: FiniteFloat = Field(default=0, ge=-0.3, le=0.1)
    pickup_steps: PickupSteps | None = None
    torso_shift: Vector = (-0.16, 0, 0)
    torso_pitch: FiniteFloat = Field(default=0, ge=-0.2, le=0.4)
    # Extra pitch per metre of rise that cannot be supplied by standing taller.
    # Zero retains the original reference trajectory.
    reach_pitch_rad_per_m: FiniteFloat = Field(default=0, ge=0, le=1.5)
    lift_shift: Vector = (0.03, 0, 0.12)
    object_pitch_lift: FiniteFloat = Field(default=0, ge=0, le=45)
    lift_pivot_height: FiniteFloat = Field(default=0.1, ge=0.05, le=0.2)
    object_lift_z: FiniteFloat = Field(default=0.17, ge=0.1, le=0.25)
    raise_seconds: FiniteFloat = Field(default=4, ge=3, le=8)
    close_seconds: FiniteFloat = Field(default=2, ge=1, le=3)
    release_seconds: FiniteFloat = Field(default=2, ge=1, le=3)
    lift_seconds: FiniteFloat = Field(default=3, ge=2, le=8)
    settle_seconds: FiniteFloat = Field(default=0.5, ge=0.3, le=1.5)
    feedback_gain: FiniteFloat = Field(default=0, ge=0, le=1)
    max_corrections: int = Field(default=0, ge=0, le=3)
    max_offset: FiniteFloat = Field(default=0.08, gt=0, le=0.12)
    max_angle_offset: FiniteFloat = Field(default=0.2, gt=0, le=0.4)
    persistent_feedback: bool = False
    correction_seconds: FiniteFloat = Field(default=1, ge=0.5, le=3)
    feedback_stages: tuple[StageName, ...] = ("lower", "lift", "carry", "place")
    transport: ToteTransport | None = None
    walk: ToteWalk | None = None
    feedback: ToteFeedback | None = None
    # A missing depth policy keeps the older, lateral-only action menu.
    # An explicit zero permits depth with no torso pitch adjustment.
    table_reach_fraction: FiniteFloat | None = Field(default=None, ge=0.0, le=1.0)
    table_alignment_height: FiniteFloat | None = Field(default=None, ge=0.02, le=0.06)

    def for_rims(self, size: Vector) -> Self:
        """Preserve each calibrated wrist-to-rim transform on a level, symmetric load.

        The grasp sites are centered along the two long walls. Width moves
        each site by half the difference, height raises both by the full
        difference. The long dimension only affects the swept footprint.
        """
        if size == SMALL_SIZE:
            return self
        _, width, height = size
        rise = height - SMALL_SIZE[2]
        return type(self).model_validate(
            {
                **self.model_dump(),
                "half_width": self.half_width + (width - SMALL_SIZE[1]) / 2,
                "grasp_height": self.grasp_height + rise,
                "clear_height": self.clear_height + max(0.0, rise),
            }
        )

    def for_table(self) -> Self:
        """Use this artifact for a local transfer without its route to the counter."""
        if self.transport is not None or self.feedback is None:
            raise ValueError("A local table transfer requires feedback and no waypoint transport")
        return self.model_copy(update={"walk": None})

    @model_validator(mode="after")
    def bounded_translations(self) -> Self:
        if np.linalg.norm(self.torso_shift) > 0.3 or np.linalg.norm(self.lift_shift) > 0.3:
            raise ValueError("Torso and lift translations must remain within 30 cm")
        if self.table_alignment_height is not None and (
            self.feedback is None
            or not self.persistent_feedback
            or "preplace" not in self.feedback_stages
            or self.feedback_gain <= 0
            or self.max_corrections == 0
            or self.object_pitch_lift
        ):
            raise ValueError("Table alignment requires a level lift and persistent object feedback")
        if self.pickup_steps is not None and self.feedback is None:
            raise ValueError("Stepping into the grasp requires object and contact observations")
        if self.lift_shift[2] <= 0:
            raise ValueError("Lift translation must rise")
        if self.walk is not None and (self.transport is not None or self.feedback is None):
            raise ValueError("Walking needs contact feedback and replaces the waypoint transport")
        if (
            self.walk is not None
            and (self.walk.descent_drift_per_m is not None or self.walk.torso_yaw_gain)
            and not self.persistent_feedback
        ):
            raise ValueError("Compensated descent must retain the fitted grasp through release")
        if len(set(self.feedback_stages)) != len(self.feedback_stages):
            raise ValueError("Feedback stages must be distinct")
        return self


def placement_from_carry(
    robot: KeypointPoses,
    object_pose: KeypointPoses,
    destination: KeypointPoses,
) -> tuple[PoseStage, ...]:
    """Apartment diagnostic: continue a measured grasp to the existing counter.

    All inputs are simultaneous world poses; robot uses the native six-body
    ordering. Both wrists retain their measured object-relative transforms.
    This bounded task reference is not collision planning or a general skill.
    The caller must enforce contact/support feedback through ToteProgram.
    """
    keypoint_arrays(robot.positions, robot.orientations, (6,), "carrying robot")
    keypoint_arrays(object_pose.positions, object_pose.orientations, (1,), "carried object")
    keypoint_arrays(destination.positions, destination.orientations, (1,), "destination")
    origin = object_pose.positions[0]
    if (
        np.linalg.norm(destination.positions[0, :2] - origin[:2]) > 2.0
        or not 0 <= destination.positions[0, 2] + 0.10 - origin[2] <= 0.35
    ):
        raise ValueError(
            "Counter continuation requires a nearby destination and at most 35 cm lift"
        )
    rotation = Rotation.from_quat(object_pose.orientations[0], scalar_first=True)
    local_wrists = rotation.inv().apply(robot.positions[4:6] - origin)
    local_rotations = rotation.inv() * Rotation.from_quat(
        robot.orientations[4:6], scalar_first=True
    )
    torso_position = robot.positions[1].copy()
    torso_rotation = Rotation.from_quat(robot.orientations[1], scalar_first=True)
    stages: list[PoseStage] = []

    def stage(
        name: StageName,
        position: NDArray[np.float64],
        attitude: Rotation,
        duration: float,
        opening: float = 0.0,
    ) -> None:
        target = KeypointPoses(
            np.vstack((position + attitude.apply(local_wrists), torso_position)),
            np.vstack(
                (
                    (attitude * local_rotations).as_quat(scalar_first=True),
                    torso_rotation.as_quat(scalar_first=True),
                )
            ),
        )
        stages.append(PoseStage(name, target, duration, opening))

    carried = origin.copy()
    carried[2] = max(origin[2], destination.positions[0, 2] + 0.10)
    torso_position[2] += 0.03
    stage("carry", carried, rotation, 4.0)
    # Counter is approached along +Y. Turn about the measured pelvis before
    # translating, with the tote and both wrists as one rigid assembly.
    root = robot.positions[0]
    yaw = Rotation.from_quat(robot.orientations[0], scalar_first=True).as_euler("xyz")[2]
    angle = float(np.arctan2(np.sin(np.pi / 2 - yaw), np.cos(np.pi / 2 - yaw)))
    torso_initial = torso_position.copy()
    torso_attitude = torso_rotation
    pivot = np.r_[root[:2], 0.0]
    turned = carried.copy()
    turn = Rotation.identity()
    count = max(1, int(np.ceil(abs(angle) / (np.pi / 8))))
    for fraction in np.linspace(0, 1, count + 1)[1:]:
        turn = Rotation.from_euler("z", fraction * angle)
        turned = pivot + turn.apply(carried - pivot)
        torso_position = pivot + turn.apply(torso_initial - pivot)
        torso_rotation = turn * torso_attitude
        stage("carry", turned, turn * rotation, 3.0)
    shift = destination.positions[0] - turned
    shift[2] = 0.0
    torso_initial = torso_position.copy()
    count = max(1, int(np.ceil(np.linalg.norm(shift[:2]) / 0.2)))
    for fraction in np.linspace(0, 1, count + 1)[1:]:
        torso_position = torso_initial + fraction * shift
        stage("carry", turned + fraction * shift, turn * rotation, 3.0)
    final_rotation = Rotation.from_quat(destination.orientations[0], scalar_first=True)
    stage("place", destination.positions[0], final_rotation, 4.0)
    stage("release", destination.positions[0], final_rotation, 2.0, 1.0)
    stage("retract", destination.positions[0] + [0, 0, 0.15], final_rotation, 3.0, 1.0)
    stage("settle", destination.positions[0] + [0, 0, 0.15], final_rotation, 1.5, 1.0)
    return tuple(stages)


def pickup_stages(
    candidate: ToteCandidate,
    initial: KeypointPoses,
    object_pose: KeypointPoses,
    *,
    approach: RimApproach | None = None,
) -> tuple[PoseStage, ...]:
    """Build finite wrist/torso goals from a frozen observation in one world frame.

    The original experiment faces world -X. A local pickup can approach
    either end of the rim pair from the selected support edge. Object pose is
    measured at preparation; it is not repeatedly chased during contact. A
    tilted lift rotates both wrists rigidly around the declared object-relative
    pivot and restores the original orientation for placement. Wrist references
    and pivot must be calibrated for the environment's actual tote geometry.
    """
    keypoint_arrays(initial.positions, initial.orientations, (6,), "initial robot")
    keypoint_arrays(object_pose.positions, object_pose.orientations, (1,), "object")
    origin = object_pose.positions[0]
    object_rotation = Rotation.from_quat(object_pose.orientations[0], scalar_first=True)
    if approach is not None and (candidate.walk or candidate.transport):
        raise ValueError("An object-relative grasp cannot inherit a fixed carry route")
    edge = Rotation.from_euler("z", approach.yaw if approach else 0.0)
    if approach and approach.reverse:
        # The two lips are symmetric. Swap ends in the wrist targets only.
        # The observed object and its eventual release retain their real pose.
        object_rotation = object_rotation * Rotation.from_euler("z", np.pi)
    grasp = origin + object_rotation.apply(
        [
            [candidate.grasp_x, -candidate.half_width, candidate.grasp_height],
            [candidate.grasp_x, candidate.half_width, candidate.grasp_height],
        ]
    )
    orientations = initial.orientations[[4, 5, 1]].copy()
    tool = (
        object_rotation
        * Rotation.from_euler("z", np.pi)
        * Rotation.from_euler("y", candidate.pitch, degrees=True)
        * Rotation.from_euler("x", candidate.roll, degrees=True)
    )
    orientations[:2] = tool.as_quat(scalar_first=True)
    torso_orientation = (
        Rotation.from_quat(orientations[2], scalar_first=True)
        * Rotation.from_euler("y", candidate.torso_pitch)
    ).as_quat(scalar_first=True)
    clear = initial.positions[[4, 5, 1]].copy()
    clearance = candidate.clear_height
    if approach:
        clearance = max(clearance, float(grasp[:, 2].max()) + 0.13)
    clear[:2, 2] = clearance
    # The fingertips hang below a worktop in the neutral pose. An
    # interactive approach raises them first, then extends over the edge.
    if approach is None:
        clear[:2] += edge.apply([candidate.clear_x_shift, 0, 0])
    advanced = clear + edge.apply(candidate.torso_shift)
    if candidate.pickup_steps is not None:
        # Raise the arms for high surfaces. The torso stays within the
        # standing reach of the legs, independent of worktop height.
        reach = candidate.pickup_steps.reach
        if approach:
            # Leave clearance for the G1 hip at the physical lip.
            reach = candidate.pickup_steps.reach_at(approach.depth)
        desired = origin + edge.apply([reach, 0, 0.09])
        pitch = candidate.torso_pitch
        if approach:
            excess = max(0.0, float(desired[2]) - 0.822)
            desired[2] = min(desired[2], 0.822)
            pitch = min(0.4, pitch + candidate.reach_pitch_rad_per_m * excess)
        advanced += desired - advanced[2]
        torso_orientation = (edge * Rotation.from_euler("ZY", [np.pi, pitch])).as_quat(
            scalar_first=True
        )
    if approach:
        # Bring the raised grippers forward on the way in, with room for
        # the tracker to settle before the descent onto the two rims.
        advanced[:2] += edge.apply([candidate.clear_x_shift, 0, 0])
    above = advanced.copy()
    above[:2] = grasp
    above[:2, 2] = clearance
    lowered = above.copy()
    lowered[:2] = grasp
    lifted = lowered.copy()
    lifted[:2] += edge.apply(candidate.lift_shift)
    lift_orientations = orientations.copy()
    if candidate.object_pitch_lift:
        turn = Rotation.from_euler("y", candidate.object_pitch_lift, degrees=True)
        centre = origin + object_rotation.apply([0, 0, candidate.lift_pivot_height])
        lifted[:2] = (
            centre + turn.apply(lowered[:2] - centre) + np.array([0, 0, candidate.object_lift_z])
        )
        lift_orientations[:2] = (
            turn * Rotation.from_quat(orientations[:2], scalar_first=True)
        ).as_quat(scalar_first=True)
    travel = float(np.max(np.linalg.norm(advanced - clear, axis=1)))
    # Quintic interpolation peaks at 1.875 times the mean speed.
    advance_seconds = max(3.0, travel * 1.875 / 0.235) if approach else 3.0
    definitions: list[tuple[StageName, NDArray[np.float64], float, float]] = [
        ("raise", clear, candidate.raise_seconds, 1),
        ("approach", advanced, advance_seconds, 1),
        ("reach", above, 3, 1),
        ("lower", lowered, 2, 1),
        ("close", lowered, candidate.close_seconds, 0),
        ("lift", lifted, candidate.lift_seconds, 0),
    ]
    stages = []
    for name, positions, duration, opening in definitions:
        quat = (lift_orientations if name == "lift" else orientations).copy()
        if name != "raise":
            quat[2] = torso_orientation
        stages.append(PoseStage(name, KeypointPoses(positions.copy(), quat), duration, opening))
    return tuple(stages)


def _local_stages(
    pickup: tuple[PoseStage, ...], offset: NDArray[np.float64], release_seconds: float
) -> tuple[PoseStage, ...]:
    """Append a transfer to the measured pickup, retaining the chosen stance."""
    lift = pickup[-1].target
    lower = next(stage.target for stage in pickup if stage.name == "lower")
    carried = KeypointPoses(lift.positions + offset, lift.orientations)
    placed = KeypointPoses(lower.positions + offset, lower.orientations)
    raised = placed.positions.copy()
    raised[:2, 2] += 0.15
    clear = KeypointPoses(raised, placed.orientations)
    return (
        *pickup,
        PoseStage("carry", carried, 3, 0),
        PoseStage("place", placed, 3, 0),
        PoseStage("release", placed, release_seconds, 1),
        PoseStage("retract", clear, 3, 1),
        PoseStage("settle", clear, 1.5, 1),
    )


def tote_stages(
    candidate: ToteCandidate,
    initial: KeypointPoses,
    object_pose: KeypointPoses,
    destination_offset: NDArray[np.float64],
    *,
    destination_orientation: NDArray[np.float64] | None = None,
) -> tuple[PoseStage, ...]:
    """Compose the requested offline transfer from the same pickup as the operator."""
    if destination_offset.shape != (3,) or not np.isfinite(destination_offset).all():
        raise ValueError("Destination must be a finite world translation")
    pickup = pickup_stages(candidate, initial, object_pose)
    origin = object_pose.positions[0]
    if candidate.walk is not None:
        if destination_orientation is None:
            raise ValueError("Walking to the counter requires its target orientation")
        destination = KeypointPoses(
            (origin + destination_offset)[None], destination_orientation[None]
        )
        return _walking_stages(
            candidate.walk, pickup, object_pose, destination, candidate.release_seconds
        )
    if candidate.transport is not None:
        return _transport_stages(candidate.transport, pickup, origin, origin + destination_offset)
    return _local_stages(pickup, destination_offset, candidate.release_seconds)


def table_stages(
    candidate: ToteCandidate,
    initial: KeypointPoses,
    source: KeypointPoses,
    destination: NDArray[np.float64],
) -> tuple[PoseStage, ...]:
    """Plan a local transfer in the observed orientation, including its release gates.

    Use the same torso reach and object feedback for a saved action and a
    scored trial. An optional goal quaternion must never select the controller.
    """
    if candidate.walk is not None or candidate.transport is not None or candidate.feedback is None:
        raise ValueError("Use a local table candidate with contact feedback")
    return _table_transfer(
        candidate, pickup_stages(candidate, initial, source), source, destination
    )


def _table_transfer(
    candidate: ToteCandidate,
    pickup: tuple[PoseStage, ...],
    source: KeypointPoses,
    destination: NDArray[np.float64],
) -> tuple[PoseStage, ...]:
    if destination.shape != (3,) or not np.isfinite(destination).all():
        raise ValueError("Table destination must be one finite point")
    offset = destination - source.positions[0]
    base = _local_stages(pickup, offset, candidate.release_seconds)
    if np.linalg.norm(offset) <= 0.035:
        return base
    if np.linalg.norm(offset[:2]) > 0.19 or abs(offset[2]) > 0.015:
        raise ValueError("Placement falls outside the pickup table strip")
    lift = pickup[-1].target
    # The torso translates halfway to the new spot. For a deeper reach
    # lean the shoulders (248 mm above the tracked torso) and share the
    # remaining bearing with the arms. Preserve both world wrist goals.
    torso_position = lift.positions[2] + 0.5 * offset
    orientations = lift.orientations.copy()
    if candidate.table_reach_fraction and offset[0] < 0:
        shoulder_travel = -0.5 * float(offset[0]) * candidate.table_reach_fraction
        pitch = np.arcsin(min(shoulder_travel / 0.248, np.sin(0.20)))
        torso = Rotation.from_quat(orientations[2], scalar_first=True)
        # Fade out the turn with the lean at the edge of a lateral move.
        # Outside the forward half-plane there is no useful heading target.
        delta = torso.inv().apply(destination - torso_position)
        yaw = 0.0
        if delta[0] > 0:
            yaw = float(np.clip(0.5 * np.arctan2(delta[1], delta[0]), -pitch, pitch))
        orientations[2] = (torso * Rotation.from_euler("ZY", [yaw, pitch])).as_quat(
            scalar_first=True
        )
    hover_height = 0.085
    result = list(pickup)
    transfer = base[len(pickup) :]
    for stage in transfer:
        adjusted = stage.target.orientations.copy()
        adjusted[2] = orientations[2]
        pos = stage.target.positions.copy()
        pos[2] = torso_position
        goal = None
        if stage.name in ("carry", "place"):
            target = source.positions.copy() + offset
            if stage.name == "carry":
                target[0, 2] += hover_height
            goal = KeypointPoses(target, source.orientations)
        if stage.name == "place" and candidate.table_alignment_height is not None:
            # Split the commanded stroke at the same fraction as the remaining
            # object travel. Re-align in free space before first contact.
            height = candidate.table_alignment_height
            intermediate = pos.copy()
            intermediate[:2] += height / hover_height * (transfer[0].target.positions[:2] - pos[:2])
            result.append(
                PoseStage(
                    "preplace",
                    KeypointPoses(intermediate, adjusted),
                    2.0,
                    0.0,
                    KeypointPoses(
                        (destination + np.array([0.0, 0.0, height]))[None], source.orientations
                    ),
                )
            )
        result.append(
            PoseStage(
                stage.name,
                KeypointPoses(pos, adjusted),
                stage.duration,
                stage.opening,
                goal,
            )
        )
    return tuple(result)


def _walking_stages(
    walk: ToteWalk,
    base: tuple[PoseStage, ...],
    pickup: KeypointPoses,
    destination: KeypointPoses,
    release_seconds: float,
) -> tuple[PoseStage, ...]:
    """Rotate the calibrated grasp into the destination frame for final approach."""
    keypoint_arrays(destination.positions, destination.orientations, (1,), "destination")
    end = destination.positions[0]
    turn = (
        Rotation.from_quat(destination.orientations[0], scalar_first=True)
        * Rotation.from_quat(pickup.orientations[0], scalar_first=True).inv()
    )
    lower = next(stage.target for stage in base if stage.name == "lower")
    wrists = turn.apply(lower.positions[:2] - pickup.positions[0]) + end
    torso = np.r_[walk.stance_at(end), lower.positions[2, 2] + 0.012]
    rotations = (turn * Rotation.from_quat(lower.orientations, scalar_first=True)).as_quat(
        scalar_first=True
    )
    lift = next(i for i, stage in enumerate(base) if stage.name == "lift")
    stages = list(base[: lift + 1])
    approach: tuple[tuple[StageName, float, float, float], ...] = (
        ("walk", walk.hover_clearance, walk.duration, 0.0),
        ("carry", walk.hover_clearance, 2.5, 0.0),
        ("place", 0.0, walk.descent_seconds, 0.0),
        ("release", 0.0, release_seconds, 1.0),
        ("retract", 0.15, 3.0, 1.0),
        ("settle", 0.15, 1.5, 1.0),
    )
    for name, height, duration, opening in approach:
        # The place gate must confirm support before the fingers start to
        # open. Move both wrists up together as the pads separate so that
        # the hand bases and the inner pads can clear the lip.
        shift = (
            np.asarray(walk.release_offset, dtype=np.float64)
            if name == "release"
            else np.array([0.0, 0.0, height])
        )
        body = torso if name == "walk" else torso + np.array([0.0, walk.torso_advance, 0.0])
        hand_shift = shift.copy()
        if name in ("place", "release"):
            hand_shift[2] += walk.touchdown_relief
        goal = KeypointPoses(np.vstack((wrists + hand_shift, body)), rotations)
        object_goal = (
            KeypointPoses((end + shift)[None], destination.orientations)
            if name in ("carry", "place")
            else None
        )
        stages.append(PoseStage(name, goal, duration, opening, object_goal))
    return tuple(stages)


def _transport_stages(
    config: ToteTransport,
    base: tuple[PoseStage, ...],
    source: NDArray[np.float64],
    destination: NDArray[np.float64],
) -> tuple[PoseStage, ...]:
    """Carry through the existing aisle, turn, lower, release and retract."""
    stages = list(base)
    lift = stages[-1].target
    anchor = lift.positions[2].copy()
    current = lift.positions.copy()
    orientation = lift.orientations.copy()

    def move(goal: NDArray[np.float64], seconds: float) -> None:
        nonlocal current
        count = max(
            1, int(np.ceil(np.max(np.linalg.norm(goal - current, axis=1)) / config.segment_length))
        )
        start = current.copy()
        for index in range(1, count + 1):
            target = start + (goal - start) * (index / count)
            stages.append(
                PoseStage(
                    "carry",
                    KeypointPoses(target, orientation.copy()),
                    max(config.minimum_segment_seconds, seconds / count),
                    0,
                )
            )
        current = goal.copy()

    for x, y in (
        (anchor[0] + config.retreat, anchor[1]),
        (anchor[0] + config.retreat, config.aisle_y),
        (destination[0], config.aisle_y),
    ):
        delta = np.array([x - current[2, 0], y - current[2, 1], 0.0])
        move(current + delta, float(np.linalg.norm(delta)) / config.speed)
    high = current.copy()
    high[:2, 2] += config.wrist_raise
    high[2, 2] += config.torso_raise
    move(high, 5.0)
    pivot, before = current[2].copy(), current.copy()
    before_rotation = Rotation.from_quat(orientation, scalar_first=True)
    for angle in np.linspace(-np.pi / 8, -np.pi / 2, 4):
        turn = Rotation.from_euler("z", angle)
        current = pivot + turn.apply(before - pivot)
        orientation = (turn * before_rotation).as_quat(scalar_first=True)
        stages.append(PoseStage("carry", KeypointPoses(current.copy(), orientation.copy()), 3.0, 0))
    torso_xy = np.array([destination[0], destination[1] - (anchor[0] - source[0])])
    approach = current.copy()
    approach[:, :2] += torso_xy - current[2, :2]
    move(approach, float(np.linalg.norm(approach[2] - current[2])) / config.speed)
    placed = current.copy()
    placed[:2] = destination + np.asarray(config.placement_wrist_offsets)
    placed[2, 1] += config.placement_torso_forward
    if config.restore_pickup_grasp:
        lower = next(stage.target for stage in base if stage.name == "lower")
        placed = lower.positions.copy()
        placed[:2] = destination + turn.apply(placed[:2] - source)
        placed[2, :2] = torso_xy
        placed[2, 2] = anchor[2]
        orientation = (turn * Rotation.from_quat(lower.orientations, scalar_first=True)).as_quat(
            scalar_first=True
        )
    final_stages: tuple[tuple[StageName, float, float], ...] = (
        ("place", 5.0, 0.0),
        ("release", 2.0, 1.0),
        ("retract", 3.0, 1.0),
        ("settle", 1.5, 1.0),
    )
    for name, duration, opening in final_stages:
        target = placed.copy()
        if name in ("retract", "settle"):
            target[:2, 2] += 0.15
        stages.append(PoseStage(name, KeypointPoses(target, orientation.copy()), duration, opening))
    return tuple(stages)


class ToteProgram(PoseProgram):
    """Step a finite program using observed wrists and an explicit monotonic clock.

    The caller sends returned updates through move_to_world_targets, writes
    ``opening`` to the existing grippers and retains normal activation/stop
    ownership. This class cannot arm, reset, change gains or publish actuators.
    A completed program is not proof of physical task success.
    """

    def __init__(
        self,
        candidate: ToteCandidate,
        stages: tuple[PoseStage, ...],
        *,
        object_position: tuple[float, float, float] | None = None,
    ) -> None:
        super().__init__(stages, settle_seconds=candidate.settle_seconds)
        self.candidate = candidate
        self.corrections = 0
        self.goal: KeypointPoses | None = None
        self.endpoint: KeypointPoses | None = None
        if candidate.feedback is not None and object_position is None:
            raise ValueError("Feedback transfer requires its observed initial object position")
        self.object_position = object_position
        self._holding_since: float | None = None
        self._lost_since: float | None = None
        # Set only on a Place action. The action owner measures elapsed
        # support from distinct camera captures, never from policy ticks.
        self.release_dwell_s: float | None = None
        self.stop_after: StageName | None = None
        self.carried = False
        self._short_approach = False

    def correct(self, now: float, pose: KeypointPoses) -> ReferenceUpdate | None:
        # Keep the feet in the reach reference when the tracker stopped
        # short. Wrist feedback alone cannot correct a missed final step.
        steps = self.candidate.pickup_steps
        if self.phase == "approach" and self.goal and steps and now >= self.reference_end:
            stance = steps.stance(self.goal)
            ankles = pose.positions[2:4, :2].mean(axis=0)
            self._short_approach = (stance.center - ankles) @ stance.forward > 0.06
        return None

    @property
    def maximum_duration(self) -> float:
        return (
            COUNTER_DURATION
            if self.candidate.transport or self.candidate.walk
            else super().maximum_duration
        )

    def carry_to(self, walk: ToteWalk, source: KeypointPoses, destination: KeypointPoses) -> None:
        """Attach the separately selected route to the already verified grasp."""
        if not self.waiting or self.phase != "lift" or self.carried:
            raise ValueError("No verified load at the start of this route")
        self.stages = _walking_stages(
            walk, self.stages, source, destination, self.candidate.release_seconds
        )
        self.candidate = self.candidate.model_copy(update={"walk": walk})
        self.resume(stop_after="carry")

    def place_on_table(self, source: KeypointPoses, destination: NDArray[np.float64]) -> None:
        """Continue the existing pickup at an adjacent reviewed mark."""
        if not self.waiting or self.phase != "lift" or self.carried:
            raise ValueError("The original grasp is no longer at the pickup stance")
        self.stages = _table_transfer(
            self.candidate, self.stages[: self.index + 1], source, destination
        )
        self.resume()

    def put_back(self, source: KeypointPoses) -> None:
        """Reverse the lift at the original stance, preserving its grasp corrections."""
        if not self.waiting or self.phase != "lift" or self.carried:
            raise ValueError("The original grasp is no longer at the pickup stance")
        lower = next(stage.target for stage in self.stages if stage.name == "lower")
        raised = lower.positions.copy()
        raised[:2, 2] += 0.15
        clear = KeypointPoses(raised, lower.orientations)
        self.candidate = self.candidate.for_table()
        self.stages = (
            *self.stages[: self.index + 1],
            PoseStage("place", lower, self.candidate.lift_seconds, 0, source),
            PoseStage("release", lower, self.candidate.release_seconds, 1),
            PoseStage("retract", clear, 3.0, 1),
            PoseStage("settle", clear, 1.5, 1),
        )
        self.resume()

    def land(
        self,
        previous: KeypointPoses,
        observed: ObjectObservation,
        destination: KeypointPoses,
        *,
        descent: ToteWalk | None,
    ) -> None:
        """Descend from the last issued wrist targets and the current measured grasp."""
        if not self.carried or not self.waiting or observed.object_orientation is None:
            raise ValueError("No suspended tote to place")
        goal, quat = destination.positions[0], destination.orientations[0]
        origin = np.asarray(observed.object_position)
        turn = (
            Rotation.from_quat(quat, scalar_first=True)
            * Rotation.from_quat(observed.object_orientation, scalar_first=True).inv()
        )
        indices = [4, 5, 1]
        pos, rot = previous.positions[indices], previous.orientations[indices]
        hold = KeypointPoses(pos.copy(), rot.copy())
        pos[:2] = goal + turn.apply(pos[:2] - origin)
        rot[:2] = (turn * Rotation.from_quat(rot[:2], scalar_first=True)).as_quat(scalar_first=True)
        height = self.candidate.table_alignment_height or 0.045
        drop = origin[2] - goal[2] - height
        if descent is not None and 0 < drop <= descent.hover_clearance:
            # The first descent to hover moves the tote forward before
            # feedback can centre it. Reuse the calibrated drift for this
            # part of the drop. Keep the operator's object goal fixed.
            pos[:2, :2] += descent.descent_correction(np.array([0.0, 0.0, -drop]))
        raised = pos.copy()
        raised[:2, 2] += 0.15
        hover = pos.copy()
        hover[:2, 2] += height
        aligned = KeypointPoses(
            destination.positions + np.array([0, 0, height]), destination.orientations
        )
        # Discard both the old world path and its wrist correction. The
        # walking targets already include the complete corrected grasp.
        self.candidate = self.candidate.for_table()
        self.stages = (
            PoseStage("carry", hold, 1.0, 0),
            PoseStage("preplace", KeypointPoses(hover, rot), 2.0, 0, aligned),
            PoseStage("place", KeypointPoses(pos, rot), 2.5, 0, destination),
            PoseStage("release", KeypointPoses(pos, rot), self.candidate.release_seconds, 1),
            PoseStage("retract", KeypointPoses(raised, rot), 3.0, 1),
            PoseStage("settle", KeypointPoses(raised, rot), 1.5, 1),
        )
        self.index = 0
        self.goal = self.endpoint = None
        self.resume()

    def resume(self, *, stop_after: StageName | None = None) -> None:
        """Continue a verified boundary without discarding the active grasp or wrist corrections."""
        if not self.waiting or self.done:
            raise ValueError("No verified boundary is waiting for a choice")
        if stop_after is not None and not any(
            s.name == stop_after for s in self.stages[self.index + 1 :]
        ):
            raise ValueError("The requested boundary is not ahead of this phase")
        self.stop_after = stop_after
        self.waiting = False

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        self._check_tick(now, observed_wrists)
        if self.candidate.feedback is not None:
            self._observe(now, observation)
        if self.done or self.waiting:
            return None
        if (
            self.goal is not None
            and self.endpoint is not None
            and self.phase in self.candidate.feedback_stages
            and self.candidate.feedback_gain > 0
            and self.corrections < self.candidate.max_corrections
            and now >= self.reference_end + 0.3
            and settled
        ):
            correction = self._correct(observed_wrists, observation)
            if correction is not None:
                self.endpoint = correction
                self.corrections += 1
                self.reference_end = now + self.candidate.correction_seconds
                return ReferenceUpdate(correction, self.candidate.correction_seconds, True)
        settle_seconds = (
            self.candidate.transport.carry_settle_seconds
            if self.phase == "carry" and self.candidate.transport is not None
            else self.candidate.settle_seconds
        )
        if self.index >= 0 and now < self.reference_end + settle_seconds:
            return None
        if self.candidate.feedback is not None:
            self.wait_reason = self._unmet(now, observation)
            tolerance = self.candidate.feedback.seating_tolerance_m
            if self.phase == "lower" and tolerance is not None and not self.wait_reason:
                # Feedback may arrive too late for the nominal settling window.
                # Continue to offer corrections while waiting, never close on
                # elapsed time alone, and charge this to the same gate timeout.
                wrist_error = self._wrist_error(observed_wrists)
                if wrist_error > tolerance:
                    self.wait_reason = (
                        f"Seat both jaws before closing. Wrist error {wrist_error * 1000:.1f} mm, "
                        f"limit {tolerance * 1000:g} mm"
                    )
            if self.wait_reason:
                if now > self.reference_end + self.candidate.feedback.gate_timeout:
                    raise ValueError(
                        f"{self.phase}: {self.wait_reason}. Physical progress gate timed out, holding pose"
                    )
                return None
        if self.index >= 0 and self.stop_after == self.phase:
            self.waiting = True
            return None
        self.index += 1
        if self.done:
            return None
        stage = self.stages[self.index]
        target = stage.target
        if stage.name == "walk":
            if self.candidate.walk is None:
                raise ValueError("Missing walking reference")
            # The task starts from the last issued poses and measured feet.
            # Pickup wrist biases are in the old frame and end with the walk.
            self.goal = stage.target
            self.endpoint = None
            self.reference_end = now + stage.duration
            return ReferenceUpdate(target, stage.duration, walk=self.candidate.walk)
        if (
            self.candidate.persistent_feedback
            and self.goal is not None
            and self.endpoint is not None
        ):
            position = target.positions.copy()
            position[:2] += self.endpoint.positions[:2] - self.goal.positions[:2]
            rotation = target.orientations.copy()
            bias = (
                Rotation.from_quat(self.endpoint.orientations[:2], scalar_first=True)
                * Rotation.from_quat(self.goal.orientations[:2], scalar_first=True).inv()
            )
            rotation[:2] = (bias * Rotation.from_quat(rotation[:2], scalar_first=True)).as_quat(
                scalar_first=True
            )
            walk = self.candidate.walk
            if walk is not None and stage.name in ("place", "release", "retract", "settle"):
                # Retain the adjusted reach and yaw until the fingers are clear.
                position[2, :2] = self.endpoint.positions[2, :2]
                rotation[2] = self.endpoint.orientations[2]
            # A direct reversal of the lift already has the measured grasp
            # correction. Correct a horizontal move only after a real transfer.
            table = (
                walk is None
                and stage.object_goal is not None
                and self.stages[self.index - 1].name != "lift"
            )
            if stage.name == "place" and (
                table or (walk is not None and walk.descent_drift_per_m is not None)
            ):
                if observation is None or stage.object_goal is None:
                    raise ValueError("Placement requires an observed tote and destination")
                # Use the measured remaining hover error for both wrists.
                # Only the long walk has a calibrated lateral drift model.
                error, _ = self._object_error(stage.object_goal, observation)
                position[:2, :2] += error[:2] if walk is None else walk.descent_correction(error)
                offsets = np.linalg.norm(position[:2] - stage.target.positions[:2], axis=1)
                if np.max(offsets) > self.candidate.max_offset:
                    raise ValueError("Descent correction exceeds configured grasp bounds")
            target = KeypointPoses(position, rotation)
        self.goal = stage.target
        self.endpoint = target
        self.corrections = 0
        self.reference_end = now + stage.duration
        return ReferenceUpdate(
            target,
            stage.duration,
            walk=self.candidate.pickup_steps
            if stage.name == "approach" or (stage.name == "reach" and self._short_approach)
            else None,
        )

    def _wrist_error(self, wrists: KeypointPoses) -> float:
        assert self.goal is not None
        return float(np.max(np.linalg.norm(wrists.positions - self.goal.positions[:2], axis=1)))

    def _correct(
        self, wrists: KeypointPoses, observation: ObjectObservation | None
    ) -> KeypointPoses | None:
        assert self.goal is not None and self.endpoint is not None
        obj = self.stages[self.index].object_goal
        gain = self.candidate.feedback_gain
        if obj is None:
            feedback = self.candidate.feedback
            tolerance = feedback.seating_tolerance_m if feedback and self.phase == "lower" else None
            if self._wrist_error(wrists) <= (tolerance or 0.01):
                return None
            return refine_wrist_poses(
                self.goal,
                self.endpoint,
                wrists,
                gain=gain,
                max_position_offset=self.candidate.max_offset,
                max_orientation_offset=self.candidate.max_angle_offset,
            )
        # While holding the tote, use the observed object error. Correcting
        # each wrist independently can pry the grippers off opposite rims.
        assert observation is not None
        if self.phase == "place" and observation.supported():
            return None
        if self.phase == "preplace" and (
            not observation.clear_of_support() or observation.clearance < MIN_ALIGNMENT_CLEARANCE
        ):
            return None
        delta, rotation = self._object_error(obj, observation)
        if self.carried and self.phase == "place":
            # A corner can be within pose tolerance while both hands
            # still bear the load. Ease through the remaining millimetres
            # only while support is missing, never open on pose alone.
            delta[2] = min(delta[2] - 0.004, -0.003)
        elif np.linalg.norm(delta) <= 0.006 and rotation.magnitude() <= 0.05:
            return None
        change = Rotation.from_rotvec(gain * rotation.as_rotvec())
        pos = self.endpoint.positions.copy()
        pivot = obj.positions[0]
        pos[:2] = pivot + gain * delta + change.apply(pos[:2] - pivot)
        quat = self.endpoint.orientations.copy()
        proposed = change * Rotation.from_quat(quat[:2], scalar_first=True)
        desired = Rotation.from_quat(self.goal.orientations[:2], scalar_first=True)
        if (
            np.max(np.linalg.norm(pos[:2] - self.goal.positions[:2], axis=1))
            > self.candidate.max_offset
            or np.max((proposed * desired.inv()).magnitude()) > self.candidate.max_angle_offset
        ):
            raise ValueError("Placement correction exceeds configured grasp bounds")
        quat[:2] = proposed.as_quat(scalar_first=True)
        walk = self.candidate.walk
        if walk is not None and walk.torso_position_gain and self.phase == "carry":
            # The same wrist target can be out of reach after a short final
            # stride or overshoot after a long one. Share the observed error
            # with the torso, bounded relative to the original hover.
            origin = self.goal.positions[2, :2]
            offset = pos[2, :2] - origin + walk.torso_position_gain * gain * delta[:2]
            pos[2, :2] = origin + offset / max(1.0, float(np.linalg.norm(offset)) / 0.035)
        if walk is not None and walk.torso_yaw_gain and self.phase == "carry":
            # Share a bounded fraction of the heading correction with the torso.
            heading = (proposed * desired.inv()).as_rotvec()[0, 2]
            yaw = Rotation.from_euler("z", np.clip(walk.torso_yaw_gain * heading, -0.15, 0.15))
            body = Rotation.from_quat(self.goal.orientations[2], scalar_first=True)
            quat[2] = (yaw * body).as_quat(scalar_first=True)
        return KeypointPoses(pos, quat)

    @staticmethod
    def _object_error(
        goal: KeypointPoses, observed: ObjectObservation
    ) -> tuple[NDArray[np.float64], Rotation]:
        if observed.object_orientation is None:
            raise ValueError("Counter placement requires an observed object orientation")
        _, quat = keypoint_arrays(
            np.asarray(observed.object_position)[None],
            np.asarray(observed.object_orientation)[None],
            (1,),
            "observed tote",
        )
        target = Rotation.from_quat(goal.orientations[0], scalar_first=True)
        measured = Rotation.from_quat(quat[0], scalar_first=True)
        return goal.positions[0] - observed.object_position, target * measured.inv()

    def _observe(self, now: float, observation: ObjectObservation | None) -> None:
        config = self.candidate.feedback
        assert config is not None
        if observation is None or not 0 <= now - observation.time <= 0.1:
            raise ValueError("Feedback transfer requires fresh object/contact observations")
        values = (
            *observation.object_position,
            *observation.finger_forces,
            *((observation.support_force,) if observation.support_force is not None else ()),
            observation.clearance,
        )
        if (
            len(observation.object_position) != 3
            or len(observation.finger_forces) != 2
            or not np.isfinite(values).all()
            or min(observation.finger_forces) < 0
        ):
            raise ValueError("Invalid object/contact observation")
        if self.candidate.walk is not None:
            if observation.object_orientation is None:
                raise ValueError("Walking requires an observed object orientation")
            keypoint_arrays(
                np.asarray(observation.object_position)[None],
                np.asarray(observation.object_orientation)[None],
                (1,),
                "observed tote",
            )
        holding = min(observation.finger_forces) >= config.grasp_force
        self._holding_since = (
            (now if self._holding_since is None else self._holding_since) if holding else None
        )
        if (
            (self.waiting and self.phase == "lift")
            or self.phase in ("walk", "carry", "preplace")
            or (self.phase == "place" and not observation.supported())
        ):
            self._lost_since = (
                None if holding else now if self._lost_since is None else self._lost_since
            )
            if self._lost_since is not None and now - self._lost_since >= config.lost_grasp_timeout:
                left, right = observation.finger_forces
                raise ValueError(
                    f"Lost bilateral grasp during {self.phase}. L {left:.1f} N, R {right:.1f} N"
                    f" after {now - self._lost_since:.2f} s, holding pose"
                )
        else:
            self._lost_since = None
        if self.phase == "clear_rim":
            if not observation.supported(6) or max(observation.finger_forces) > 0.5:
                raise ValueError("Support or open grip lost while clearing the rim")
            if (
                np.linalg.norm(np.asarray(observation.object_position) - self.object_position)
                > 0.01
            ):
                raise ValueError("Tote shifted while clearing the rim")
        if self.phase in ("align", "open_grip", "withdraw", "raise", "approach", "reach", "lower"):
            if (
                np.linalg.norm(np.asarray(observation.object_position) - self.object_position)
                > config.displaced_target
            ):
                raise ValueError("Object moved before grasp; re-observe and prepare a new transfer")

    def _unmet(self, now: float, observation: ObjectObservation | None) -> str | None:
        """One source of truth for both the transition gate and the operator's reason."""
        config = self.candidate.feedback
        assert config is not None and observation is not None
        if (
            self.phase == "settle"
            and self.release_dwell_s is not None
            and self.release_dwell_s < 1.0
        ):
            return f"Confirming hands-free support ({self.release_dwell_s:.2f} of 1.00 s)"
        holding = (
            self._holding_since is not None and now - self._holding_since >= config.grasp_dwell
        )
        if self.phase in ("open_grip", "clear_rim"):
            if not observation.supported(6):
                return "Need stable support before withdrawing the hands"
            if max(observation.finger_forces) > 0.5:
                return "Waiting for both grippers to stop pinching the tote"
            easing = (
                self.phase == "open_grip"
                and self.index + 1 < len(self.stages)
                and self.stages[self.index + 1].name == "clear_rim"
            )
            force = observation.robot_force
            if force is None and observation.jaws_open is None:
                return "Waiting for contact observations"
            if force is not None and (not np.isfinite(force) or force < 0):
                return "Waiting for contact observations"
            if not observation.released and not easing:
                return "Waiting for both hands to clear the tote"
        goal = self.stages[self.index].object_goal if self.index >= 0 else None
        loaded = self.phase in ("walk", "lift", "preplace") or (
            self.phase == "carry" and goal is not None
        )
        if (self.phase == "close" or loaded) and not holding:
            left, right = observation.finger_forces
            return f"Grip L {left:.1f} N, R {right:.1f} N. Need {config.grasp_force:g} N each for {config.grasp_dwell:.2f} s"
        if self.phase == "lift" and observation.clearance < config.lift_clearance:
            return f"Clearance {observation.clearance * 1000:.0f} mm below {config.lift_clearance * 1000:.0f} mm minimum"
        if loaded and not observation.clear_of_support():
            return f"Still supported ({observation.support_detail}), waiting for clearance"
        if self.phase == "preplace" and observation.clearance < MIN_ALIGNMENT_CLEARANCE:
            return "Tote corner too close to the support for alignment"
        if goal is not None:
            error, rotation = self._object_error(goal, observation)
            horizontal = float(np.linalg.norm(error[:2]))
            if horizontal > 0.025:
                return f"Target miss {1000 * horizontal:.1f} mm, limit 25 mm"
            if rotation.magnitude() > 0.14:
                return f"Orientation error {rotation.magnitude():.3f} rad, limit 0.14 rad"
            if self.phase in ("carry", "preplace") and abs(error[2]) > 0.025:
                return f"Height error {1000 * abs(error[2]):.1f} mm, limit 25 mm"
        if self.phase == "place" and not observation.supported():
            return f"Waiting for support, currently {observation.support_detail}"
        return None
