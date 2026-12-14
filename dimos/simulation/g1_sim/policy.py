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

"""The G1 walking policy: pelvis velocities, joint state, a velocity command and a gait clock in, joint targets out."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort

from dimos.utils.data import get_data

JOINTS = 29
OBSERVATIONS = 103
# the policy acts at 50 Hz
CONTROL_DT = 0.02
# the gait clock's rate in the policy's reference player, inside the 1.25 to 1.5 Hz it trained on
GAIT_HZ = 1.5
PHASE_STEP = 2 * np.pi * GAIT_HZ * CONTROL_DT
LEG = [-0.312, 0.0, 0.0, 0.669, -0.363, 0.0]
WAIST = [0.0, 0.0, 0.073]
LEFT_ARM = [0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0]
RIGHT_ARM = [0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0]


@dataclass(frozen=True)
class Proprioception:
    """What the policy senses: velocities and gravity at the pelvis IMU, joints in motor order."""

    linear_velocity: NDArray[np.float64]
    angular_velocity: NDArray[np.float64]
    gravity: NDArray[np.float64]
    joint_position: NDArray[np.float64]
    joint_velocity: NDArray[np.float64]


class G1Policy:
    """MuJoCo Playground's G1 joystick actor. On a zero command it keeps stepping and creeps forward."""

    default_pose = np.array(LEG + LEG + WAIST + LEFT_ARM + RIGHT_ARM)
    action_scale = 0.5

    def __init__(self, path: Path) -> None:
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self._session = ort.InferenceSession(
            str(path.expanduser()), options, providers=["CPUExecutionProvider"]
        )
        (inputs,), (outputs,) = self._session.get_inputs(), self._session.get_outputs()
        if inputs.shape != [1, OBSERVATIONS] or outputs.shape != [1, JOINTS]:
            raise ValueError(
                f"{path} is not a G1 actor with obs[1,{OBSERVATIONS}] and actions[1,{JOINTS}]"
            )
        self._input = inputs.name
        self.reset()

    @classmethod
    def load(cls) -> G1Policy:
        return cls(get_data("mujoco_sim") / "unitree_g1_policy.onnx")

    def reset(self) -> None:
        self._last_action = np.zeros(JOINTS)
        # one clock per foot, half a stride apart
        self._phase = np.array([0.0, np.pi])

    def act(self, obs: Proprioception, command: NDArray[np.float64]) -> NDArray[np.float64]:
        """Joint position targets for a (vx, vy, vyaw) command."""
        raw = np.concatenate(
            [
                obs.linear_velocity,
                obs.angular_velocity,
                obs.gravity,
                command,
                obs.joint_position - self.default_pose,
                obs.joint_velocity,
                self._last_action,
                np.cos(self._phase),
                np.sin(self._phase),
            ]
        )
        (out,) = self._session.run(None, {self._input: raw.astype(np.float32)[None, :]})
        action = out[0].astype(np.float64)
        self._last_action = action
        self._phase = np.fmod(self._phase + PHASE_STEP + np.pi, 2 * np.pi) - np.pi
        targets: NDArray[np.float64] = self.default_pose + action * self.action_scale
        return targets
