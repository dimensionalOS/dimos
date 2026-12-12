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

"""Finite tote execution state owned by the existing whole-body control task.

This changes references only. The coordinator retains arbitration, hardware
publication and emergency stop. Program completion is not physical success.
"""

from dataclasses import dataclass, field
from typing import Any, Literal
import uuid

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import KeypointPoses, finite, quaternion
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteObservation,
    ToteProgram,
    ToteReferenceUpdate,
    ToteStage,
    tote_stages,
)

# The qualified task frame and root placement. A different approach is another
# task to evaluate, not an implicit locomotion plan hidden in this executor.
TASK_OBJECT = np.array([-0.47, 0.08, 0.72])
TASK_ROOT = np.array([0.12, 0.08, 0.77])
MAX_ENTRY_DISTANCE = 0.08
MAX_ENTRY_ANGLE = 0.15
MAX_TICK_GAP = 0.15
MAX_DURATION = 60.0
COUNTER_DURATION = 150.0
TASK_COUNTER = np.array([-0.91, 2.56, 0.9125])


def prepare_transfer(
    candidate: ToteCandidate,
    initial: KeypointPoses,
    root_position: NDArray[np.float64],
    root_orientation: NDArray[np.float64],
    object_pose: list[float],
    destination_offset: list[float],
    task_frame_pose: list[float] | None = None,
) -> ToteProgram:
    """Resolve the evaluated program into a gravity-aligned observation frame.

    The tote is observed once before contact. Only planar frame changes are
    allowed; size, table height and the robot-to-tote entry must still match
    the qualified empty-tote setup. The caller supplies [xyz, qw, qx, qy, qz].
    """
    pose = finite(np.asarray(object_pose, dtype=np.float64), (7,), "tote pose")
    orientation = Rotation.from_quat(quaternion(pose[3:], "tote orientation"), scalar_first=True)
    if np.linalg.norm(orientation.apply([0.0, 0.0, 1.0]) - [0, 0, 1]) > 0.05:
        raise ValueError("Tote must start upright on its support")
    if candidate.transport is not None:
        if task_frame_pose is None:
            raise ValueError(
                "Counter carry requires the apartment task frame pose in the observation frame"
            )
        frame = finite(np.asarray(task_frame_pose), (7,), "task frame pose")
        rotation = Rotation.from_quat(
            quaternion(frame[3:], "task frame orientation"), scalar_first=True
        )
        if np.linalg.norm(rotation.apply([0.0, 0.0, 1.0]) - [0, 0, 1]) > 1e-6:
            raise ValueError("The apartment task frame must preserve gravity")
        translation = frame[:3]
        local_pose = rotation.inv().apply(pose[:3] - translation)
        if np.any(np.abs(local_pose - TASK_OBJECT) > 0.03):
            raise ValueError("Tote is outside the evaluated apartment pickup region")
        if (rotation.inv() * orientation).magnitude() > 0.05:
            raise ValueError("Tote orientation is outside the evaluated pickup region")
    else:
        yaw = float(orientation.as_euler("zyx")[0])
        rotation = Rotation.from_euler("z", yaw)
        translation = pose[:3] - rotation.apply(TASK_OBJECT)
        if abs(translation[2]) > 0.03:
            raise ValueError("Tote support height differs from the qualified setup")
    root = rotation.inv().apply(root_position - translation)
    heading_error = (
        Rotation.from_euler("z", np.pi).inv()
        * rotation.inv()
        * Rotation.from_quat(root_orientation, scalar_first=True)
    ).magnitude()
    if np.linalg.norm(root - TASK_ROOT) > MAX_ENTRY_DISTANCE or heading_error > MAX_ENTRY_ANGLE:
        raise ValueError("Position the robot at the qualified tote approach before execution")
    offset = finite(np.asarray(destination_offset, dtype=np.float64), (3,), "destination offset")
    task_offset = rotation.inv().apply(offset)
    expected_offset = (
        TASK_COUNTER - rotation.inv().apply(pose[:3] - translation)
        if candidate.transport
        else np.array([0, 0.16, 0])
    )
    if not np.allclose(task_offset, expected_offset, atol=0.005, rtol=0):
        raise ValueError(
            "Destination differs from the declared counter"
            if candidate.transport
            else "This artifact is qualified for a 16 cm lateral table transfer"
        )
    local_initial = KeypointPoses(
        rotation.inv().apply(initial.positions - translation),
        (rotation.inv() * Rotation.from_quat(initial.orientations, scalar_first=True)).as_quat(
            scalar_first=True
        ),
    )
    local_object = KeypointPoses(
        rotation.inv().apply(pose[None, :3] - translation),
        (rotation.inv() * orientation).as_quat(scalar_first=True)[None],
    )
    stages = tote_stages(candidate, local_initial, local_object, task_offset)
    return ToteProgram(
        candidate,
        tuple(
            ToteStage(
                stage.name,
                KeypointPoses(
                    rotation.apply(stage.target.positions) + translation,
                    (
                        rotation * Rotation.from_quat(stage.target.orientations, scalar_first=True)
                    ).as_quat(scalar_first=True),
                ),
                stage.duration,
                stage.opening,
            )
            for stage in stages
        ),
    )


@dataclass
class ToteExecution:
    program: ToteProgram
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
    observation: ToteObservation | None = field(default=None, init=False)
    corrected: bool = field(default=False, init=False)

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

    def advance(self, now: float, keypoints: KeypointPoses) -> ToteReferenceUpdate | None:
        self.corrected = False
        if self.state != "running":
            return None
        if now - self.started_at > self.maximum_duration:
            self.cancel("Program exceeded its declared wall-time limit", now)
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
            update = self.program.step(now, wrists, settled=settled, observation=self.observation)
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
            "opening": self.program.opening,
            "physical_success": None,
        }
