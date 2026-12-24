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
"""The M20's open locomotion policy (the vendor's sdk_deploy actor): its readings and a velocity command in, leg position and wheel velocity targets out."""

import math
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

LEGS = ("fl", "fr", "hl", "hr")
# The policy's joints in its own order, as the M20's USD names them less "_joint": the legs' first, then the wheels.
_LEG_JOINT_NAMES = tuple(f"{leg}_{part}" for leg in LEGS for part in ("hipx", "hipy", "knee"))
M20_POLICY_JOINTS = _LEG_JOINT_NAMES + tuple(f"{leg}_wheel" for leg in LEGS)
LEG_JOINTS = len(_LEG_JOINT_NAMES)
# Gyro, gravity and command (3 each), then each joint's offset, velocity and last action.
OBSERVATIONS = 3 * 3 + 3 * len(M20_POLICY_JOINTS)


class M20Policy:
    """The sdk_deploy actor with the training contract it reads: default pose, scales and gains."""

    default_pose = np.array([0.0, -0.3, 0.6] * 2 + [0.0, 0.3, -0.6] * 2 + [0.0] * 4)
    kp = np.array([80.0] * LEG_JOINTS + [0.0] * 4)
    kd = np.array([2.0] * LEG_JOINTS + [0.6] * 4)
    action_scale = np.array([0.125, 0.25, 0.25] * 4 + [5.0] * 4)
    angular_velocity_scale = 0.25
    joint_velocity_scale = 0.05

    def __init__(self, path: Path, action_clip: float = math.inf) -> None:
        # Each raw action is clipped to +-action_clip before it is kept as the next step's last action (the real controller's runners clip).
        self._action_clip = action_clip
        # Imported here: onnxruntime is the extra `onnx`, and the blueprints load without it.
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self._session = ort.InferenceSession(
            str(path.expanduser()), options, providers=["CPUExecutionProvider"]
        )
        (inputs,), (outputs,) = self._session.get_inputs(), self._session.get_outputs()
        actions = len(M20_POLICY_JOINTS)
        if inputs.shape != [1, OBSERVATIONS] or outputs.shape != [1, actions]:
            raise ValueError(
                f"{path} is not an M20 actor with obs[1,{OBSERVATIONS}] and actions[1,{actions}]"
            )
        self._input = inputs.name
        self._last_action = np.zeros(actions)

    def act(
        self,
        command: NDArray[np.float64],
        gyro: NDArray[np.float64],
        gravity: NDArray[np.float64],
        position: NDArray[np.float64],
        velocity: NDArray[np.float64],
    ) -> NDArray[np.float64]:
        """The 12 leg position targets then 4 wheel velocity targets for a (vx, vy, wz) command, joints in the policy's order."""
        offsets = position - self.default_pose
        # The wheels' angles are not observed.
        offsets[LEG_JOINTS:] = 0.0
        observation = np.concatenate(
            [
                gyro * self.angular_velocity_scale,
                gravity,
                command,
                offsets,
                velocity * self.joint_velocity_scale,
                self._last_action,
            ]
        )
        (out,) = self._session.run(None, {self._input: observation.astype(np.float32)[None, :]})
        action = np.clip(out[0].astype(np.float64), -self._action_clip, self._action_clip)
        self._last_action = action
        return np.asarray(self.default_pose + action * self.action_scale)
