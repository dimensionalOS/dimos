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

"""Reference filtering and alignment from Humanoid-GPT's deployment path.

Adapted from tracking/infer_utils.py and deploy/play_track.py, Apache-2.0,
GalaxyGeneralRobotics/Humanoid-GPT revision 9f9e7b74.
"""

from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.policy import rotation, yaw


def prepare_clip(qpos: NDArray[Any], robot_quat: NDArray[Any]) -> NDArray[np.float32]:
    """Smooth a 50 Hz clip and align its first root XY/yaw with the robot."""
    frames = np.asarray(qpos, dtype=np.float32)
    if (
        frames.ndim != 2
        or frames.shape[1] != 36
        or not len(frames)
        or not np.isfinite(frames).all()
    ):
        raise ValueError("Motion needs finite root and 29-joint poses")
    for frame in frames:
        rotation(frame[3:7])
    result = frames.copy()
    for i in range(1, len(frames)):
        current = frames[i].copy()
        if np.dot(result[i - 1, 3:7], current[3:7]) < 0:
            current[3:7] *= -1
        result[i] = 0.8 * result[i - 1] + 0.2 * current
        result[i, 3:7] /= np.linalg.norm(result[i, 3:7])
    correction = Rotation.from_euler("z", yaw(robot_quat) - yaw(result[0, 3:7]))
    delta = result[:, :3] - result[0, :3]
    result[:, :2] = correction.apply(delta)[:, :2]
    result[:, 3:7] = (correction * Rotation.from_quat(result[:, 3:7], scalar_first=True)).as_quat(
        scalar_first=True
    )
    return result
