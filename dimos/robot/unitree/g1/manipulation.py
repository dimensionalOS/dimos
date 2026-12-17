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

"""Finite G1 wrist and torso programs executed by the existing Holosoma control task."""

from dataclasses import dataclass, field, replace
from typing import Any, Literal
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.motion_reference import KeypointPoses, keypoint_arrays
from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory, WorldTrajectory
from dimos.robot.unitree.g1.tote_walk import OpposingTables, PickupSteps, PlantedFeet, ToteWalk

MAX_TICK_GAP = 0.15
MAX_DURATION = 60.0
COUNTER_DURATION = 150.0


@dataclass(frozen=True)
class ObjectObservation:
    """Current object/contact evidence in the program's clock and world frame.

    For contact instrumentation, forces are in N. The RGB-D path estimates pad
    loading from motor effort. It can classify support from height and motion,
    but cannot measure table force. None is never treated as zero force.
    """

    time: float
    object_position: tuple[float, float, float]
    finger_forces: tuple[float, float]
    support_force: float | None
    clearance: float
    object_orientation: tuple[float, float, float, float] | None = None
    robot_force: float | None = None
    visual_support: Literal["resting", "clear", "unknown"] = "unknown"
    jaws_open: bool | None = None

    @property
    def released(self) -> bool:
        """A low motor effort alone is ambiguous during motion or an empty closure."""
        if self.robot_force is not None:
            return 0 <= self.robot_force <= 0.5
        return self.jaws_open is True and max(self.finger_forces) <= 0.5

    @property
    def measured_support(self) -> float:
        """Force-specific tasks and the independent grader require a force reading."""
        if self.support_force is None:
            raise ValueError("This operation requires measured support force")
        return self.support_force

    def supported(self, minimum_n: float = 1.0) -> bool:
        if self.support_force is None:
            return self.visual_support == "resting"
        return self.support_force >= minimum_n

    def clear_of_support(self) -> bool:
        if self.support_force is None:
            return self.visual_support == "clear"
        return self.support_force <= 0.5

    @property
    def support_detail(self) -> str:
        if self.support_force is None:
            return f"{self.visual_support} (vision)"
        return f"{self.support_force:.1f} N"


@dataclass(frozen=True)
class PoseStage:
    name: str
    target: KeypointPoses
    duration: float
    opening: float
    object_goal: KeypointPoses | None = None

    def from_pose(self, start: KeypointPoses, linear: float, angular: float) -> "PoseStage":
        """Lengthen the move when a new start or work height needs more travel."""
        move = WorldTrajectory(start, self.target.positions, self.target.orientations, 1.0)
        return replace(
            self,
            duration=max(
                self.duration,
                move.peak_linear_speed / min(0.22, linear * 0.95),
                move.peak_angular_speed / min(0.85, angular * 0.95),
            ),
        )


@dataclass(frozen=True)
class ReferenceUpdate:
    target: KeypointPoses
    duration: float
    correction: bool = False
    walk: ToteWalk | OpposingTables | PickupSteps | PlantedFeet | None = None

    def trajectory(self, start: KeypointPoses) -> FivePointTrajectory:
        if isinstance(self.walk, (PickupSteps, PlantedFeet)):
            return self.walk.reference(start, self.target, self.duration)
        if self.walk is None:
            raise ValueError("This stage only commands the wrists and torso")
        return self.walk.reference(start, self.target.positions[2, :2])


class PoseProgram:
    """Issue a sequence of reference targets. The action owner verifies the physical effect."""

    controls_grippers = True

    def __init__(self, stages: tuple[PoseStage, ...], *, settle_seconds: float) -> None:
        if not np.isfinite(settle_seconds) or settle_seconds < 0:
            raise ValueError("A pose program requires a nonnegative finite settling time")
        if not stages:
            raise ValueError("A pose program requires stages")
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
        self.stages = stages
        self.index = -1
        self.reference_end = 0.0
        self.settle_seconds = settle_seconds
        self._previous_time = -float("inf")
        self.wait_reason: str | None = None
        self.waiting = False

    @property
    def maximum_duration(self) -> float:
        return MAX_DURATION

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

    @property
    def openings(self) -> tuple[float, float]:
        """Normalized left and right targets. Bimanual stages move together."""
        return (self.opening, self.opening)

    def _check_tick(self, now: float, observed_wrists: KeypointPoses) -> None:
        if not np.isfinite(now) or now < self._previous_time:
            raise ValueError("Program clock must be finite and monotonic")
        keypoint_arrays(
            observed_wrists.positions, observed_wrists.orientations, (2,), "observed wrists"
        )
        self._previous_time = now

    def correct(self, now: float, pose: KeypointPoses) -> ReferenceUpdate | None:
        """Optionally refine a body target from the measured full pose before advancing."""
        return None

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        self._check_tick(now, observed_wrists)
        if self.done or (self.index >= 0 and now < self.reference_end + self.settle_seconds):
            return None
        self.index += 1
        if self.done:
            return None
        stage = self.stages[self.index]
        self.reference_end = now + stage.duration
        return ReferenceUpdate(stage.target, stage.duration)


@dataclass
class ProgramExecution:
    program: PoseProgram
    frame_id: str
    started_at: float
    candidate_sha256: str
    maximum_duration: float = MAX_DURATION
    execution_id: str = field(default_factory=lambda: uuid.uuid4().hex)
    state: Literal["running", "completed", "cancelled"] = "running"
    reason: str | None = None
    last_tick: float | None = None
    last_wrists: KeypointPoses | None = None
    finished_at: float | None = None
    observation: ObjectObservation | None = field(default=None, init=False)
    corrected: bool = field(default=False, init=False)
    choice_seconds: float = field(default=0.0, init=False)

    def __post_init__(self) -> None:
        if self.maximum_duration not in (MAX_DURATION, COUNTER_DURATION):
            raise ValueError("Execution requires a declared task duration")

    @property
    def running(self) -> bool:
        return self.state == "running"

    def cancel(self, reason: str, now: float) -> None:
        if self.state == "running":
            self.state = "cancelled"
            self.reason = reason
            self.finished_at = now

    def advance(self, now: float, keypoints: KeypointPoses) -> ReferenceUpdate | None:
        self.corrected = False
        if self.state != "running":
            return None
        # A verified grasp can span several operator choices. Charge active
        # motion, corrections and gate waits to the same finite budget. Only
        # credit continuously monitored time at an explicit choice boundary.
        # Neither the control clock nor the object/contact clock is paused.
        if self.program.waiting and self.last_tick is not None:
            interval = now - self.last_tick
            if 0 < interval <= MAX_TICK_GAP:
                self.choice_seconds += interval
        if now - self.started_at - self.choice_seconds > self.maximum_duration:
            self.cancel("Program exceeded its declared active wall-time limit", now)
            return None
        wrists = KeypointPoses(keypoints.positions[4:6], keypoints.orientations[4:6])
        settled = False
        if self.last_tick is not None and self.last_wrists is not None:
            elapsed = now - self.last_tick
            if not 0 < elapsed <= MAX_TICK_GAP:
                self.cancel("Control clock paused or moved backwards", now)
                return None
            linear = np.linalg.norm(wrists.positions - self.last_wrists.positions, axis=1) / elapsed
            angular = (
                Rotation.from_quat(self.last_wrists.orientations, scalar_first=True).inv()
                * Rotation.from_quat(wrists.orientations, scalar_first=True)
            ).magnitude() / elapsed
            settled = bool(np.all(linear < 0.03) and np.all(angular < 0.1))
        self.last_tick, self.last_wrists = now, wrists
        try:
            update = self.program.correct(now, keypoints)
            if update is None:
                update = self.program.step(
                    now, wrists, settled=settled, observation=self.observation
                )
            self.corrected = bool(update and update.correction)
        except ValueError as error:
            # An infeasible task reference cancels this program. The caller
            # retains its normal policy hold instead of latching a motor fault.
            self.cancel(str(error), now)
            return None
        if self.program.done:
            self.state = "completed"
            self.finished_at = now
            self.reason = "Reference program finished; physical success requires task observations"
        return update

    def status(self, now: float) -> dict[str, Any]:
        return {
            "execution_id": self.execution_id,
            "state": self.state,
            "phase": self.program.phase,
            "reason": self.reason,
            "elapsed_s": (self.finished_at if self.finished_at is not None else now)
            - self.started_at,
            "frame_id": self.frame_id,
            "candidate_sha256": self.candidate_sha256,
            "maximum_duration_s": self.maximum_duration,
            "choice_wait_s": self.choice_seconds,
            "awaiting_choice": self.running and self.program.waiting,
            "opening": self.program.opening,
            "openings": self.program.openings,
            "physical_success": None,
        }
