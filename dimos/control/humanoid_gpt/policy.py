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

"""Humanoid-GPT inference with the upstream non-privileged deployment contract.

Adapted from GalaxyGeneralRobotics/Humanoid-GPT (Apache-2.0), revision
9f9e7b74: tracking/infer_utils.py, projects/transformer/infer_utils.py and
deploy/walk_policy.py. No simulation, viewer, DDS or training runtime is started.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import ACTION_SCALE, DEFAULT_QPOS, POLICY_DT

FloatArray = NDArray[np.float32]
Provider = Literal["CPUExecutionProvider", "CUDAExecutionProvider", "TensorrtExecutionProvider"]


def rotation(quaternion_wxyz: NDArray[Any]) -> Rotation:
    q = np.asarray(quaternion_wxyz, dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1) > 0.01:
        raise ValueError("Expected a finite unit quaternion in WXYZ order")
    return Rotation.from_quat(q, scalar_first=True)


def yaw(quaternion_wxyz: NDArray[Any]) -> float:
    matrix = rotation(quaternion_wxyz).as_matrix()
    return float(np.arctan2(matrix[1, 0], matrix[0, 0]))


def session(path: Path, provider: Provider) -> ort.InferenceSession:
    if provider not in ort.get_available_providers():
        raise RuntimeError(f"Requested Humanoid-GPT provider unavailable: {provider}")
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    result = ort.InferenceSession(str(path), sess_options=options, providers=[provider])
    if result.get_providers()[0] != provider:
        raise RuntimeError("Humanoid-GPT inference provider silently changed")
    return result


@dataclass(frozen=True)
class Reference:
    """Full robot reference; root WXYZ and joint angles in Unitree DDS order.

    Velocities are [angular XYZ, linear XYZ] in the yaw-aligned gravity view.
    """

    qpos: FloatArray
    root_velocity: FloatArray

    @classmethod
    def from_qpos(cls, qpos: NDArray[Any], previous: NDArray[Any] | None = None) -> "Reference":
        q = np.asarray(qpos, dtype=np.float32)
        if q.shape != (36,) or not np.isfinite(q).all():
            raise ValueError("Humanoid-GPT reference needs 36 finite qpos values")
        r = rotation(q[3:7])
        velocity = np.zeros(6, dtype=np.float32)
        if previous is not None:
            old = rotation(previous[3:7])
            velocity[:3] = old.apply((old.inv() * r).as_rotvec()) / POLICY_DT
            velocity[3:] = (q[:3] - previous[:3]) / POLICY_DT
            view_inv = Rotation.from_euler("z", -yaw(q[3:7]))
            velocity[:3] = view_inv.apply(velocity[:3])
            velocity[3:] = view_inv.apply(velocity[3:])
        return cls(q.copy(), velocity)


class Tracker:
    """136-value observations, correct Transformer history, and scaled DDS targets."""

    def __init__(self, path: Path, provider: Provider = "CPUExecutionProvider") -> None:
        self.session = session(path, provider)
        inputs = self.session.get_inputs()
        if len(inputs) != 1 or inputs[0].name != "obs" or inputs[0].shape[-1] != 136:
            raise ValueError("Unsupported Humanoid-GPT observation contract")
        shape = inputs[0].shape
        if len(shape) == 3 and not isinstance(shape[1], int):
            raise ValueError("Transformer history length must be fixed")
        self.history_len = shape[1] if len(shape) == 3 and isinstance(shape[1], int) else 1
        if len(shape) not in (2, 3) or self.history_len < 1:
            raise ValueError("Unsupported Humanoid-GPT history shape")
        self._sequence = len(shape) == 3
        self.reset()

    def reset(self) -> None:
        self.last_action = np.zeros(29, dtype=np.float32)
        self.history: FloatArray | None = None

    @staticmethod
    def action_from_target(target: NDArray[Any]) -> FloatArray:
        """Express an issued DDS-order position target in the trained action units."""
        target = np.asarray(target, dtype=np.float32)
        if target.shape != (29,) or not np.isfinite(target).all():
            raise ValueError("Issued target requires 29 finite joint positions")
        return np.asarray((target - DEFAULT_QPOS[7:]) / ACTION_SCALE, dtype=np.float32)

    def prime_history(self, observations: NDArray[Any], previous_target: NDArray[Any]) -> None:
        """Initialize from a complete, chronological observed control history.

        The caller supplies exactly history_len observations from preceding
        ticks. Row k contains feedback observed before command k and the target
        issued at k-1 expressed in action units. No inference, repetition, or synthetic
        motion is performed here. The next step appends its fresh observation.
        Compatibility of a different controller's history requires evaluation.
        """
        history = np.asarray(observations, dtype=np.float32)
        if history.shape != (self.history_len, 136) or not np.isfinite(history).all():
            raise ValueError("Priming requires a complete finite HGPT observation history")
        action = self.action_from_target(previous_target)
        self.history = history.copy()
        self.last_action = action.copy()

    def observation(
        self,
        q: FloatArray,
        dq: FloatArray,
        quat: NDArray[Any],
        gyro: FloatArray,
        current: Reference,
        next_reference: Reference,
        root_xy: NDArray[Any] | None = None,
        *,
        previous_target: NDArray[Any] | None = None,
    ) -> FloatArray:
        actual = rotation(quat)
        heading = yaw(quat)
        ref = next_reference.qpos
        gravity = -actual.as_matrix()[2]
        ref_gravity = -rotation(ref[3:7]).as_matrix()[2]
        delta_yaw = yaw(current.qpos[3:7]) - heading
        xy = current.qpos[:2] - (np.zeros(2) if root_xy is None else root_xy)
        xy = Rotation.from_euler("z", -heading).apply([*xy, 0.0])[:2]
        obs = np.concatenate(
            (
                gyro,
                gravity,
                q - DEFAULT_QPOS[7:],
                dq,
                self.last_action
                if previous_target is None
                else self.action_from_target(previous_target),
                ref[7:] - DEFAULT_QPOS[7:],
                ref[2:3],
                ref_gravity,
                next_reference.root_velocity,
                [np.cos(delta_yaw), np.sin(delta_yaw)],
                xy,
            )
        ).astype(np.float32)
        if obs.shape != (136,) or not np.isfinite(obs).all():
            raise ValueError("Invalid Humanoid-GPT observation")
        return np.asarray(obs, dtype=np.float32)

    def step(
        self,
        q: FloatArray,
        dq: FloatArray,
        quat: NDArray[Any],
        gyro: FloatArray,
        current: Reference,
        next_reference: Reference,
        root_xy: NDArray[Any] | None = None,
    ) -> FloatArray:
        obs = self.observation(q, dq, quat, gyro, current, next_reference, root_xy)
        if self.history is None:
            self.history = np.repeat(obs[None], self.history_len, axis=0)
        else:
            self.history[:-1] = self.history[1:]
            self.history[-1] = obs
        inputs = self.history[None] if self._sequence else obs[None]
        action = self.session.run(["continuous_actions"], {"obs": inputs})[0][0]
        if action.shape != (29,) or not np.isfinite(action).all():
            raise ValueError("Invalid Humanoid-GPT action")
        self.last_action[:] = action
        return np.asarray(DEFAULT_QPOS[7:] + action * ACTION_SCALE, dtype=np.float32)


class Walker:
    """Upstream 73-value walk observation and phase clock, without policy changes."""

    def __init__(self, path: Path, provider: Provider = "CPUExecutionProvider") -> None:
        self.session = session(path, provider)
        self.reset()

    def reset(self) -> None:
        self.last_action = np.zeros(12, dtype=np.float32)
        self.phase = np.array([0.0, np.pi])
        self.step_count = 0
        self.stop_at = 0
        self.moving = 0.0
        self.last_has_velocity = False

    def observation(
        self,
        q: FloatArray,
        dq: FloatArray,
        quat: NDArray[Any],
        gyro: FloatArray,
        command: FloatArray,
    ) -> FloatArray:
        indices = [*range(19), 22, 23, 24, 25]
        return np.concatenate(
            (
                gyro,
                -rotation(quat).as_matrix()[2],
                (q - DEFAULT_QPOS[7:])[indices],
                dq[indices],
                self.last_action,
                [self.moving],
                command,
                [0.05],
                np.cos(self.phase),
                np.sin(self.phase),
            )
        ).astype(np.float32)

    def step(
        self,
        q: FloatArray,
        dq: FloatArray,
        quat: NDArray[Any],
        gyro: FloatArray,
        command: FloatArray,
    ) -> FloatArray:
        obs = self.observation(q, dq, quat, gyro, command)
        if obs.shape != (73,) or not np.isfinite(obs).all():
            raise ValueError("Invalid walk observation")
        action = self.session.run(["continuous_actions"], {"obs": obs[None]})[0][0]
        if action.shape != (12,) or not np.isfinite(action).all():
            raise ValueError("Invalid walk action")
        target = DEFAULT_QPOS[7:].copy()
        target[:12] += 0.5 * action
        self.last_action[:] = action
        has_velocity = bool(np.linalg.norm(command) > 0.2)
        if self.last_has_velocity and not has_velocity:
            self.stop_at = self.step_count + 50
        self.moving = float(has_velocity or self.step_count <= self.stop_at)
        self.phase = (
            (self.phase + 2 * np.pi * POLICY_DT * 1.2 + np.pi) % (2 * np.pi) - np.pi
            if self.moving
            else np.zeros(2)
        )
        if has_velocity and not self.last_has_velocity:
            self.phase = np.array([0.0, np.pi])
        self.last_has_velocity = has_velocity
        self.step_count += 1
        return target
