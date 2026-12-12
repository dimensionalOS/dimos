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

from dataclasses import dataclass
from typing import Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.control.holosoma.policy import KeypointPoses, keypoint_arrays
from dimos.control.holosoma.reference import refine_wrist_poses

StageName = Literal[
    "raise",
    "approach",
    "reach",
    "lower",
    "close",
    "lift",
    "carry",
    "place",
    "release",
    "retract",
    "settle",
]
Vector = tuple[FiniteFloat, FiniteFloat, FiniteFloat]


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
    half_width: FiniteFloat = Field(default=0.143, ge=0.1, le=0.25)
    grasp_height: FiniteFloat = Field(default=0.35, ge=0.2, le=0.45)
    pitch: FiniteFloat = Field(default=90, ge=0, le=90)
    roll: Literal[0, 180] = 0
    clear_height: FiniteFloat = Field(default=1.15, ge=0.9, le=1.4)
    clear_x_shift: FiniteFloat = Field(default=0, ge=-0.3, le=0.1)
    torso_shift: Vector = (-0.16, 0, 0)
    torso_pitch: FiniteFloat = Field(default=0, ge=-0.2, le=0.4)
    lift_shift: Vector = (0.03, 0, 0.12)
    object_pitch_lift: FiniteFloat = Field(default=0, ge=0, le=45)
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

    @model_validator(mode="after")
    def bounded_translations(self) -> Self:
        if np.linalg.norm(self.torso_shift) > 0.3 or np.linalg.norm(self.lift_shift) > 0.3:
            raise ValueError("Torso and lift translations must remain within 30 cm")
        if self.lift_shift[2] <= 0:
            raise ValueError("Lift translation must rise")
        if len(set(self.feedback_stages)) != len(self.feedback_stages):
            raise ValueError("Feedback stages must be distinct")
        return self


@dataclass(frozen=True)
class ToteStage:
    name: StageName
    target: KeypointPoses
    duration: float
    opening: float


def tote_stages(
    candidate: ToteCandidate,
    initial: KeypointPoses,
    object_pose: KeypointPoses,
    destination_offset: NDArray[np.float64],
) -> tuple[ToteStage, ...]:
    """Build finite wrist/torso goals from a frozen observation in one world frame.

    The declared scenario faces the robot along world -x. Object pose noise is
    measured at preparation; it is not repeatedly chased during contact. A
    tilted lift rotates both wrists rigidly around the tote's geometric centre
    (10 cm above its bottom) and restores the original orientation for placement.
    This candidate family is for the declared 40 x 30 x 20 cm empty tote only.
    """
    keypoint_arrays(initial.positions, initial.orientations, (6,), "initial robot")
    keypoint_arrays(object_pose.positions, object_pose.orientations, (1,), "object")
    if destination_offset.shape != (3,) or not np.isfinite(destination_offset).all():
        raise ValueError("Destination must be a finite world translation")
    origin = object_pose.positions[0]
    object_rotation = Rotation.from_quat(object_pose.orientations[0], scalar_first=True)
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
    clear[:2, 2] = candidate.clear_height
    clear[:2, 0] += candidate.clear_x_shift
    advanced = clear + np.asarray(candidate.torso_shift)
    above = advanced.copy()
    above[:2] = grasp
    above[:2, 2] = candidate.clear_height
    lowered = above.copy()
    lowered[:2] = grasp
    lifted = lowered.copy()
    lifted[:2] += np.asarray(candidate.lift_shift)
    lift_orientations = orientations.copy()
    if candidate.object_pitch_lift:
        turn = Rotation.from_euler("y", candidate.object_pitch_lift, degrees=True)
        centre = origin + np.array([0, 0, 0.1])
        lifted[:2] = (
            centre + turn.apply(lowered[:2] - centre) + np.array([0, 0, candidate.object_lift_z])
        )
        lift_orientations[:2] = (
            turn * Rotation.from_quat(orientations[:2], scalar_first=True)
        ).as_quat(scalar_first=True)
    carried = lifted + destination_offset
    placed = lowered + destination_offset
    retracted = placed.copy()
    retracted[:2, 2] += 0.15
    definitions: list[tuple[StageName, NDArray[np.float64], float, float]] = [
        ("raise", clear, candidate.raise_seconds, 1),
        ("approach", advanced, 3, 1),
        ("reach", above, 3, 1),
        ("lower", lowered, 2, 1),
        ("close", lowered, candidate.close_seconds, 0),
        ("lift", lifted, candidate.lift_seconds, 0),
        ("carry", carried, 3, 0),
        ("place", placed, 3, 0),
        ("release", placed, candidate.release_seconds, 1),
        ("retract", retracted, 3, 1),
        ("settle", retracted, 1.5, 1),
    ]
    stages = []
    for name, positions, duration, opening in definitions:
        quat = (lift_orientations if name in ("lift", "carry") else orientations).copy()
        if name != "raise":
            quat[2] = torso_orientation
        stages.append(ToteStage(name, KeypointPoses(positions.copy(), quat), duration, opening))
    return tuple(stages)


@dataclass(frozen=True)
class ToteReferenceUpdate:
    target: KeypointPoses
    duration: float
    correction: bool = False


class ToteProgram:
    """Step a finite program using observed wrists and an explicit monotonic clock.

    The caller sends returned updates through move_to_world_targets, writes
    ``opening`` to the existing grippers and retains normal activation/stop
    ownership. This class cannot arm, reset, change gains or publish actuators.
    A completed program is not proof of physical task success.
    """

    def __init__(self, candidate: ToteCandidate, stages: tuple[ToteStage, ...]) -> None:
        if not stages:
            raise ValueError("A tote program requires stages")
        for stage in stages:
            keypoint_arrays(stage.target.positions, stage.target.orientations, (3,), stage.name)
            if (
                not np.isfinite(stage.duration)
                or stage.duration <= 0
                or stage.opening not in (0, 1)
            ):
                raise ValueError(
                    "Stages require positive finite durations and open/closed grippers"
                )
        self.candidate = candidate
        self.stages = stages
        self.index = -1
        self.reference_end = 0.0
        self.corrections = 0
        self.goal: KeypointPoses | None = None
        self.endpoint: KeypointPoses | None = None
        self._previous_time = -float("inf")

    @property
    def done(self) -> bool:
        return self.index == len(self.stages)

    @property
    def phase(self) -> str:
        return (
            "prepare" if self.index < 0 else "done" if self.done else self.stages[self.index].name
        )

    @property
    def opening(self) -> float:
        return 1.0 if self.index < 0 or self.done else self.stages[self.index].opening

    def step(
        self, now: float, observed_wrists: KeypointPoses, *, settled: bool
    ) -> ToteReferenceUpdate | None:
        if not np.isfinite(now) or now < self._previous_time:
            raise ValueError("Program clock must be finite and monotonic")
        keypoint_arrays(
            observed_wrists.positions, observed_wrists.orientations, (2,), "observed wrists"
        )
        self._previous_time = now
        if self.done:
            return None
        if (
            self.goal is not None
            and self.endpoint is not None
            and self.phase in self.candidate.feedback_stages
            and self.candidate.feedback_gain > 0
            and self.corrections < self.candidate.max_corrections
            and now >= self.reference_end + 0.3
            and settled
            and np.max(np.linalg.norm(observed_wrists.positions - self.goal.positions[:2], axis=1))
            > 0.01
        ):
            self.endpoint = refine_wrist_poses(
                self.goal,
                self.endpoint,
                observed_wrists,
                gain=self.candidate.feedback_gain,
                max_position_offset=self.candidate.max_offset,
                max_orientation_offset=self.candidate.max_angle_offset,
            )
            self.corrections += 1
            # A correction starts when accepted, not at a nominal phase offset.
            # A late settling observation must not truncate the new trajectory.
            self.reference_end = now + self.candidate.correction_seconds
            return ToteReferenceUpdate(self.endpoint, self.candidate.correction_seconds, True)
        if self.index >= 0 and now < self.reference_end + self.candidate.settle_seconds:
            return None
        self.index += 1
        if self.done:
            return None
        stage = self.stages[self.index]
        target = stage.target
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
            target = KeypointPoses(position, rotation)
        self.goal = stage.target
        self.endpoint = target
        self.corrections = 0
        self.reference_end = now + stage.duration
        return ToteReferenceUpdate(target, stage.duration)
