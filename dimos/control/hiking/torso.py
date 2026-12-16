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

"""Recover Hiking's torso measurements from the G1 pelvis IMU and waist encoders."""

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.spatial.transform import Rotation


def _vector(values: ArrayLike, size: int, name: str) -> NDArray[np.float64]:
    vector = np.asarray(values, dtype=np.float64)
    if vector.shape != (size,) or not np.isfinite(vector).all():
        raise ValueError(f"{name} must contain {size} finite values in one dimension")
    return vector


def torso_imu(
    pelvis_wxyz: ArrayLike,
    pelvis_gyro: ArrayLike,
    joint_positions: ArrayLike,
    joint_velocities: ArrayLike,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Return torso angular velocity in rad/s and the unit down vector in torso axes.

    Use a synchronized pelvis-to-world WXYZ quaternion, pelvis-frame gyro, and
    29 measured joint positions and velocities in Unitree motor order (rad and
    rad/s), before any policy-specific reordering or sign changes.
    """
    quat = _vector(pelvis_wxyz, 4, "Pelvis quaternion")
    gyro = _vector(pelvis_gyro, 3, "Pelvis gyro")
    q = _vector(joint_positions, 29, "G1 positions")
    dq = _vector(joint_velocities, 29, "G1 velocities")
    if abs(np.linalg.norm(quat) - 1) > 0.001:
        raise ValueError("Pelvis quaternion must have unit norm")

    gravity: NDArray[np.float64] = Rotation.from_quat(quat, scalar_first=True).apply(
        [0.0, 0.0, -1.0], inverse=True
    )
    # Waist yaw (Z), roll (X), pitch (Y). Rotate into each child frame before
    # adding the child's own joint rate along the local hinge axis.
    for motor, axis in ((12, 2), (13, 0), (14, 1)):
        rotation_vector = np.zeros(3)
        rotation_vector[axis] = -q[motor]
        child_from_parent = Rotation.from_rotvec(rotation_vector).as_matrix()
        gravity = child_from_parent @ gravity
        gyro = child_from_parent @ gyro
        gyro[axis] += dq[motor]
    return gyro, gravity
