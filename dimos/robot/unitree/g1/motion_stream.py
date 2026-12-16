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

"""Asynchronous learned reference planning under the existing control-task clock.

Only kinematic references cross this boundary. Tasks retain actuator ownership,
policy history, input leases, freshness and emergency-stop handling.
"""

from concurrent.futures import Future, ThreadPoolExecutor
import math
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.control.sonic.motion_planner import SonicMotionPlanner, quat_lerp
from dimos.control.sonic.planner_module import SonicPlannerSpec
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.robot.unitree.g1.motion_reference import MotionWristRetargeter

_LEAD_FRAMES = 2
_BLEND_FRAMES = 8


class LearnedMotionStream:
    """One planner job at a time; step never waits for a future.

    Call reset on reference entry, then step once per 50 Hz policy tick. Planner
    results are aligned to their generation frame, not their arrival frame.
    Wrist constraints use current targets and independent preview state, so a
    future lookahead never advances the current-frame retargeting history.
    """

    def __init__(
        self, path: Path, *, cpu_simulation: bool, planner: SonicPlannerSpec | None = None
    ) -> None:
        # A composed tracker submits only an RPC here. Standalone replay can
        # run the identical model locally without a module graph.
        self._generate = (
            planner.plan_locomotion
            if planner is not None
            else SonicMotionPlanner(path, cpu_simulation=cpu_simulation).generate
        )
        self.wrists = MotionWristRetargeter()
        self.preview = MotionWristRetargeter(preview=True)
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="g1-reference")
        self.future: Future[NDArray[np.float32]] | None = None
        self.epoch = 0
        self.job_epoch = 0
        self.job_start = 0
        self.job_time = 0.0
        self.job_moving = False
        self.plan_moving = False
        self.plan: NDArray[np.float64] | None = None
        self.plan_start = 0
        self.entry_pose: NDArray[np.float64] | None = None
        self.floor_z = 0.0
        self.frame = 0
        self.requested_at = -100
        self.blend_end = 0
        self.bounded_plans = 0
        self.last_projection: dict[str, Any] | None = None
        self.command = np.zeros(3)
        self.planned_command = np.zeros(3)
        self.heading = 0.0
        self.needs_plan = True
        self.wrist_targets: tuple[NDArray[Any], NDArray[Any]] | None = None
        self.planner_ms = 0.0
        self.closed = False

    def warm_up(self, pose: NDArray[np.float64]) -> None:
        """Run the first two CUDA calls on the planner thread before starting control.

        As in SonicPipeline, exercise cached allocations too. No warmup
        trajectory participates in a subsequent operator reference.
        """
        context = np.tile(pose, (4, 1))
        for _ in range(2):
            self.executor.submit(
                self._generate,
                context,
                mode=0,
                movement=np.zeros(3),
                facing=np.array([1.0, 0.0, 0.0]),
                speed=0.0,
            ).result()

    def close(self) -> None:
        self.invalidate()
        self.executor.shutdown(wait=True, cancel_futures=True)
        self.closed = True

    def invalidate(self) -> None:
        """Reject pending results after mode/episode changes without starting another worker."""
        self.epoch += 1
        self.plan = None

    def reset(
        self,
        qpos: NDArray[Any],
        *,
        held: NDArray[np.float64] | None = None,
        floor_z: float = 0.0,
    ) -> None:
        """Start at the measured root with the joint trajectory already being tracked.

        Under load measured joints differ from the reference. Feeding that
        error back as a new target would apply it twice. The first plan blends
        from the held pose. Only SONIC uses height relative to the floor.
        """
        qpos = np.asarray(qpos, dtype=np.float64)
        if qpos.shape != (36,) or not np.isfinite(qpos).all():
            raise ValueError("Reference entry needs one finite G1 root/joint pose")
        if abs(np.linalg.norm(qpos[3:7]) - 1) > 1e-3:
            raise ValueError("Reference entry needs a unit WXYZ root quaternion")
        initial = qpos if held is None else held
        self.wrists.reset(initial[7:])
        self.preview.reset(initial[7:])
        self.epoch += 1
        self.entry_pose = np.concatenate((qpos[:7], held[7:])) if held is not None else None
        self.floor_z = floor_z
        self.plan = np.tile(initial, (64, 1))
        self.plan_start = self.frame = 0
        self.plan_moving = False
        self.requested_at = -100
        self.blend_end = 0
        self.bounded_plans = 0
        self.last_projection = None
        self.command[:] = 0
        self.planned_command[:] = 0
        w, x, y, z = qpos[3:7]
        self.heading = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.needs_plan = True
        self.wrist_targets = None

    def set_wrists(self, positions: NDArray[Any], orientations: NDArray[Any]) -> None:
        positions = np.asarray(positions, dtype=np.float64).reshape(-1, 3)[:2]
        orientations = np.asarray(orientations, dtype=np.float64).reshape(-1, 4)[:2]
        if (
            positions.shape != (2, 3)
            or orientations.shape != (2, 4)
            or not np.isfinite(positions).all()
            or not np.isfinite(orientations).all()
            or not np.all(np.abs(np.linalg.norm(orientations, axis=1) - 1) <= 1e-3)
        ):
            raise ValueError("Wrist targets need two finite poses with unit WXYZ quaternions")
        self.wrist_targets = positions.copy(), orientations.copy()

    def _sample(self, frame: float) -> NDArray[np.float64]:
        assert self.plan is not None
        index = min(max(frame - self.plan_start, 0), len(self.plan) - 1)
        lo, hi = int(index), min(int(index) + 1, len(self.plan) - 1)
        alpha = index - lo
        if alpha == 0:
            return np.array(self.plan[lo], dtype=np.float64, copy=True)
        result = (1 - alpha) * self.plan[lo] + alpha * self.plan[hi]
        result[3:7] = quat_lerp(self.plan[lo, 3:7], self.plan[hi, 3:7], alpha)
        return np.asarray(result, dtype=np.float64)

    def _bound_reference(self, plan: NDArray[np.float64]) -> None:
        """Project the generated trajectory before lookahead, differencing and reuse."""
        joints = plan[:, 7:]
        bounded = np.clip(joints, self.wrists.lower, self.wrists.upper)
        if np.array_equal(joints, bounded):
            return
        # A prediction farther outside the model than a joint can travel in
        # one 50 Hz frame is not a small overshoot. Never mask corrupt plans.
        excess = np.abs(joints - bounded)
        relative = excess * 50 / self.wrists.velocity_limit
        row, col = np.unravel_index(relative.argmax(), relative.shape)
        name = G1_JOINT_NAMES[col]
        value, limit = float(joints[row, col]), float(bounded[row, col])
        if relative[row, col] > 1:
            raise G1ControlError(
                f"Invalid planner pose at frame {self.frame + row}: {name} "
                f"{value:.6f} rad exceeds limit {limit:.6f} rad by more than one frame of travel"
            )
        self.bounded_plans += 1
        self.last_projection = {
            "frame": int(self.frame + row),
            "joint": name,
            "predicted_rad": value,
            "limit_rad": limit,
        }
        joints[:] = bounded

    def _receive(self, now: float) -> None:
        if self.future is None:
            return
        if now - self.job_time >= 1.0:
            raise G1ControlError("Reference planner inference timeout")
        if not self.future.done():
            return
        future, self.future = self.future, None
        if self.job_epoch != self.epoch:
            self.needs_plan = True
            return
        try:
            poses = np.asarray(future.result(), dtype=np.float64)
        except Exception as error:
            raise G1ControlError("Reference planner inference failed") from error
        if (
            poses.ndim != 2
            or poses.shape[1] != 36
            or len(poses) < 2
            or not np.isfinite(poses).all()
        ):
            raise G1ControlError("Reference planner returned an invalid dense trajectory")
        if not np.all(np.abs(np.linalg.norm(poses[:, 3:7], axis=1) - 1) <= 1e-3):
            raise G1ControlError("Reference planner returned invalid root orientations")
        offset = self.job_start - self.frame
        count = offset + len(poses)
        if count <= 1:
            raise G1ControlError("Reference planner returned an already expired trajectory")
        # Blend the overlap in one operation. This runs on the 50 Hz control
        # thread, including when a late plan starts inside the old window.
        assert self.plan is not None
        indices = np.arange(count)
        old = self.plan[np.clip(self.frame - self.plan_start + indices, 0, len(self.plan) - 1)]
        new = poses[np.maximum(0, indices - offset)]
        new[:, 2] += self.floor_z
        self.entry_pose = None
        # Shortest-arc interpolation as in SONIC's quat_lerp.
        opposite = np.sum(old[:, 3:7] * new[:, 3:7], axis=1) < 0
        new[opposite, 3:7] *= -1
        alpha = np.clip((indices - max(0, offset)) / _BLEND_FRAMES, 0, 1)[:, None]
        merged = (1 - alpha) * old + alpha * new
        rotations = merged[:, 3:7]
        rotations[:] = (rotations / np.linalg.norm(rotations, axis=1, keepdims=True)).astype(
            np.float32
        )
        self._bound_reference(merged)
        self.blend_end = max(self.frame, self.job_start) + _BLEND_FRAMES
        self.plan, self.plan_start = merged, self.frame
        self.plan_moving = self.job_moving
        self.planner_ms = (now - self.job_time) * 1000

    def _submit(self, now: float) -> None:
        if self.future is not None:
            return
        self.job_start = self.frame + _LEAD_FRAMES
        context = (
            np.tile(self.entry_pose, (4, 1))
            if self.entry_pose is not None
            else np.asarray([self._sample(self.job_start + i * 50 / 30) for i in range(4)])
        )
        context[:, 2] -= self.floor_z
        speed = float(np.linalg.norm(self.command[:2]))
        cosine, sine = math.cos(self.heading), math.sin(self.heading)
        vx, vy, _ = self.command
        movement = (
            np.array([cosine * vx - sine * vy, sine * vx + cosine * vy, 0]) / speed
            if speed > 0.05
            else np.zeros(3)
        )
        self.job_epoch, self.job_time = self.epoch, now
        self.job_moving = bool(self.command.any())
        self.future = self.executor.submit(
            self._generate,
            context,
            mode=1 if speed > 0.05 else 0,
            movement=movement,
            facing=np.array([cosine, sine, 0]),
            speed=float(np.clip(speed, 0.1, 0.6)) if speed > 0.05 else 0.0,
        )
        self.requested_at = self.frame
        self.planned_command[:] = self.command
        self.needs_plan = False

    def step(self, command: NDArray[Any], *, horizon: int, now: float) -> NDArray[np.float64]:
        """Return current through horizon+1 reference frames, retaining held wrist goals.

        An extra endpoint permits forward differences at the furthest requested
        native lookahead. Stopping drive requests an idle motion; it does not
        freeze a walking pose or reset either tracker's inference history.
        """
        if self.closed or self.plan is None:
            raise G1ControlError("Learned reference stream has not been initialized")
        command = np.asarray(command, dtype=np.float64)
        if (
            command.shape != (3,)
            or not np.isfinite(command).all()
            or not np.isfinite(now)
            or horizon < 0
        ):
            raise ValueError("Reference command, horizon and timestamp must be valid")
        if self.command.any() and not command.any():
            # A pending moving plan cannot overwrite an accepted stop request.
            self.epoch += 1
            self.needs_plan = True
        # Compare against the last request, as in SonicPipeline.set_velocity.
        # Replanning every tick on stick jitter or frame-transform roundoff
        # keeps blending an unfinished step into the next prediction.
        delta = np.abs(command - self.planned_command)
        if (
            max(delta[:2]) > 0.05
            or delta[2] > 0.1
            or bool(command[2]) != bool(self.planned_command[2])
            or (np.linalg.norm(command[:2]) > 0.05)
            != (np.linalg.norm(self.planned_command[:2]) > 0.05)
        ):
            self.needs_plan = True
        self.command[:] = command
        self.heading += command[2] * 0.02
        self._receive(now)
        remaining = self.plan_start + len(self.plan) - 1 - self.frame
        # Repeatedly conditioning on a half-blended turn makes predicted
        # ankle roll drift. Coalesce stick changes through the blend, even
        # for late results. Stop and entry from idle always take priority.
        interval = 15 if command[2] else 20
        refresh = self.frame - self.requested_at >= interval or remaining < horizon + 20
        blending = self.plan_moving and command.any() and self.frame < self.blend_end
        if not blending and (self.needs_plan or (command.any() and refresh)):
            self._submit(now)
        if self.plan_moving and remaining < horizon + 1:
            raise G1ControlError("Moving reference horizon exhausted before replanning completed")
        result = np.asarray([self._sample(self.frame + i) for i in range(horizon + 2)])
        if self.wrist_targets is not None:
            result[0, 7:] = self.wrists.solve(result[0, 7:], *self.wrist_targets)
            self.preview.reset(result[0, 7:])
            for index in range(1, len(result)):
                result[index, 7:] = self.preview.solve(result[index, 7:], *self.wrist_targets)
        else:
            self.wrists.reset(result[0, 7:])
        self.frame += 1
        return result

    def status(self, now: float, *, world_frame: str | None = None) -> dict[str, Any]:
        return {
            "source": "learned SONIC locomotion + waist/arm wrist constraints"
            if self.wrist_targets is not None
            else "learned SONIC locomotion",
            "reference_frame": world_frame
            or "planner chart; nominal entry height, not measured localization",
            "frame": self.frame,
            "epoch": self.epoch,
            "planning": self.future is not None,
            "planning_age_ms": (now - self.job_time) * 1000 if self.future is not None else None,
            "last_plan_latency_ms": self.planner_ms,
            "planned_velocity": self.planned_command.tolist(),
            "bounded_plans": self.bounded_plans,
            "rejected_wrist_solves": self.wrists.rejected_solves,
            "rejected_preview_wrist_solves": self.preview.rejected_solves,
            "last_projection": self.last_projection,
            "remaining_frames": max(0, self.plan_start + len(self.plan) - self.frame)
            if self.plan is not None
            else 0,
            "wrist_position_error_m": self.wrists.position_error_m.tolist()
            if self.wrist_targets is not None
            else None,
            "wrist_orientation_error_rad": self.wrists.orientation_error_rad.tolist()
            if self.wrist_targets is not None
            else None,
        }
