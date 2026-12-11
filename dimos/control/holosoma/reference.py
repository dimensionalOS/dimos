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

"""World-aligned sparse targets for Global tracking, without inverse kinematics."""

from collections.abc import Sequence
import math

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import (
    CONTROL_RATE,
    FloatArray,
    KeypointPoses,
    SparseReference,
    finite,
    keypoint_arrays,
    quaternion,
)


class GlobalReference:
    """A prescribed torso and two wrist targets riding on one planar reference.

    The torso starts at measured robot FK. Headset input only changes calibrated
    wrist targets; it is not measured torso or pelvis tracking. Walking moves
    the anchor without resetting those targets or the policy's history.
    """

    def __init__(
        self, local: KeypointPoses, root_position: FloatArray, root_orientation: FloatArray
    ) -> None:
        positions, orientations = keypoint_arrays(
            local.positions, local.orientations, (6,), "initial robot keypoints"
        )
        self.local_positions = positions.copy()
        self.local_orientations = orientations.copy()
        self.position = finite(root_position, (3,), "reference root position").copy()
        self.rotation = Rotation.from_quat(
            quaternion(root_orientation, "reference root orientation"), scalar_first=True
        )

    def set_three_point(self, positions: FloatArray, orientations: FloatArray) -> None:
        """Set calibrated pelvis-relative left wrist, right wrist and torso poses."""
        pos, quat = keypoint_arrays(positions, orientations, (3,), "three-point targets")
        self.local_positions[[4, 5, 1]] = pos
        self.local_orientations[[4, 5, 1]] = quat

    def _project(self, command: FloatArray, duration: float) -> tuple[FloatArray, Rotation]:
        command = finite(command, (3,), "planar velocity")
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("Reference duration must be finite and nonnegative")
        turn = command[2] * duration
        matrix = self.rotation.as_matrix()
        yaw = math.atan2(matrix[1, 0], matrix[0, 0])
        # Exact constant body-velocity integration, including simultaneous turns.
        delta = np.array([command[0], command[1], 0.0]) * duration * np.sinc(turn / (2 * np.pi))
        position = self.position + Rotation.from_euler("z", yaw + turn / 2).apply(delta)
        rotation = Rotation.from_euler("z", turn) * self.rotation
        return position, rotation

    def advance(self, command: FloatArray, dt: float) -> None:
        self.position, self.rotation = self._project(command, dt)

    def window(self, command: FloatArray, offsets: Sequence[int]) -> SparseReference:
        """Predict the same planar command over the model's declared lookahead."""
        positions, orientations = [], []
        local_rotation = Rotation.from_quat(self.local_orientations, scalar_first=True)
        for offset in offsets:
            position, rotation = self._project(command, offset / CONTROL_RATE)
            positions.append(rotation.apply(self.local_positions) + position)
            orientations.append((rotation * local_rotation).as_quat(scalar_first=True))
        return SparseReference("three_point", np.asarray(positions), np.asarray(orientations))
