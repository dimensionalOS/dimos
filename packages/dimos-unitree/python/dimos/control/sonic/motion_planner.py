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

"""The released SONIC locomotion planner as a dense reference source.

This boundary is shared with SonicPipeline. It produces kinematic root/joint
poses, not SONIC tokens or actuator commands. A consuming tracker retains its
own gains, history, observations and action scaling. Inference is synchronous:
call it during preparation or from the reference worker, never a control tick.
It owns no robot connection, simulator, clock, executor or command authority.
"""

from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.control.sonic.models import MODEL_FILES, verify
from dimos.control.sonic.sonic_onnx_runtime import (
    create_sonic_session,
    prepare_sonic_onnx_runtime,
)
from dimos.robot.unitree.g1.control_safety import G1ControlError


def quat_lerp(q0: NDArray[Any], q1: NDArray[Any], t: float) -> NDArray[np.float32]:
    """SONIC's shortest-arc normalized interpolation, with WXYZ quaternions."""
    q0 = np.asarray(q0, dtype=np.float64)
    q1 = np.asarray(q1, dtype=np.float64)
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = (1.0 - t) * q0 + t * q1
    n = np.linalg.norm(q)
    return (q / n if n > 1e-10 else q0).astype(np.float32)


def planner_inputs(
    context: NDArray[Any],
    mode: int,
    move_dir: NDArray[Any],
    face_dir: NDArray[Any],
    target_vel: float,
    height: float,
    *,
    seed: int = 42,
) -> dict[str, NDArray[Any]]:
    """Encode four 30 Hz context poses in G1 DDS order and world directions.

    Context columns are XYZ metres, WXYZ, then 29 joint positions in radians.
    Height/speed retain the released planner's -1 default sentinel. Direction
    vectors and context share one planner frame; there is no hidden alignment.
    """
    context = np.asarray(context, dtype=np.float32)
    move = np.asarray(move_dir, dtype=np.float32)
    face = np.asarray(face_dir, dtype=np.float32)
    return {
        "context_mujoco_qpos": context.reshape(1, 4, 36).copy(),
        "target_vel": np.array([target_vel], dtype=np.float32),
        "mode": np.array([mode], dtype=np.int64),
        "movement_direction": move.reshape(1, 3).copy(),
        "facing_direction": face.reshape(1, 3).copy(),
        "random_seed": np.array([seed], dtype=np.int64),
        "has_specific_target": np.zeros((1, 1), dtype=np.int64),
        "specific_target_positions": np.zeros((1, 4, 3), dtype=np.float32),
        "specific_target_headings": np.zeros((1, 4), dtype=np.float32),
        "allowed_pred_num_tokens": np.array([[1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0]], dtype=np.int64),
        "height": np.array([height], dtype=np.float32),
    }


def validate_planner_result(result: list[Any]) -> tuple[NDArray[Any], int]:
    """Reject corrupt predictions before interpolation can normalize them."""
    if len(result) != 2:
        raise G1ControlError("planner returned an invalid output count")
    qpos = np.asarray(result[0])
    if qpos.ndim == 3 and qpos.shape[0] == 1:
        qpos = qpos[0]
    if qpos.ndim != 2 or qpos.shape[1] != 36:
        raise G1ControlError("planner returned an invalid motion shape")
    count = np.asarray(result[1])
    if count.size != 1 or not np.issubdtype(count.dtype, np.integer):
        raise G1ControlError("planner returned an invalid frame count")
    frames = int(count.item())
    if frames < 2:
        raise G1ControlError("planner returned fewer than two frames")
    if frames > len(qpos):
        raise G1ControlError("planner frame count exceeds its motion buffer")
    if not np.isfinite(qpos[:frames]).all():
        raise G1ControlError("non-finite planner output")
    norms = np.linalg.norm(qpos[:frames, 3:7].astype(np.float64), axis=1)
    if not np.all(np.abs(norms - 1.0) <= 1e-3):
        raise G1ControlError("planner returned non-unit root quaternions")
    return qpos, frames


def resample_qpos(qpos: NDArray[Any], frames: int) -> NDArray[np.float32]:
    """Use SONIC's 30→50 Hz sampling and terminal extension, retaining DDS order."""
    qpos, frames = validate_planner_result([qpos, np.array([frames])])
    count = max(2, int(frames / 30.0 * 50.0))
    result = np.empty((count, 36), dtype=np.float32)
    for frame in range(count):
        source = frame / 50.0 * 30.0
        first = min(int(source), frames - 1)
        second = min(first + 1, frames - 1)
        alpha = (source - first) if first < frames - 1 else 0.0
        result[frame, :3] = (1 - alpha) * qpos[first, :3] + alpha * qpos[second, :3]
        result[frame, 3:7] = quat_lerp(qpos[first, 3:7], qpos[second, 3:7], alpha)
        result[frame, 7:] = (1 - alpha) * qpos[first, 7:] + alpha * qpos[second, 7:]
    return result


class SonicMotionPlanner:
    """Load only the pinned locomotion planner; no encoder/decoder is created."""

    def __init__(self, path: Path, *, cpu_simulation: bool = False) -> None:
        verify(path, MODEL_FILES["planner_sonic.onnx"])
        if not cpu_simulation:
            prepare_sonic_onnx_runtime()
        self.session = create_sonic_session(
            "planner", path, allow_cpu_shape_ops=True, cpu_simulation=cpu_simulation
        )

    def generate(
        self,
        context: NDArray[Any],
        *,
        mode: int,
        movement: NDArray[Any],
        facing: NDArray[Any],
        speed: float,
        height: float = -1.0,
        seed: int = 42,
    ) -> NDArray[np.float32]:
        """Return 50 Hz dense XYZ/WXYZ/DDS-joint references in the context frame."""
        context = np.asarray(context, dtype=np.float32)
        if context.shape != (4, 36) or not np.isfinite(context).all():
            raise ValueError("Planner context must contain four finite G1 poses")
        if not np.all(np.abs(np.linalg.norm(context[:, 3:7], axis=1) - 1) <= 1e-3):
            raise ValueError("Planner context requires unit WXYZ root quaternions")
        move = np.asarray(movement, dtype=np.float32)
        face = np.asarray(facing, dtype=np.float32)
        if (
            move.shape != (3,)
            or face.shape != (3,)
            or not np.isfinite(move).all()
            or not np.isfinite(face).all()
            or not np.isfinite([speed, height]).all()
        ):
            raise ValueError("Planner commands must be finite with three-component directions")
        inputs = planner_inputs(context, mode, movement, facing, speed, height, seed=seed)
        poses, count = validate_planner_result(self.session.run(None, inputs))
        return resample_qpos(poses, count)
