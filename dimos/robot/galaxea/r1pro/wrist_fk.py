# Copyright 2025-2026 Dimensional Inc.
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

"""Analytic FK for the two wrist sites of the SHA-pinned run45 plant.

The torso is shared. Each arm has a fixed shoulder mount, seven zero-pivot
hinges and a translated gripper body with an identity wrist site. Translations
are parent-local metres; angles are radians in joints.UPPER_BODY_JOINTS order.
No URDF, meshes, ROS or MuJoCo are loaded by this module.
"""

import numpy as np

_TORSO = np.array([(-0.079032, 0, 0.34865), (0, 0, 0.35), (0, 0, 0.35), (0, -0.0010063, 0.075322)])
_LEFT = np.array(
    [
        (0, 0.0735, 0),
        (0.025012, 0.081265, 0),
        (-0.025012, 0, -0.1155),
        (0, 0.035065, -0.1945),
        (0, -0.035065, -0.095),
        (0, -0.028, -0.16305),
        (0.0295, 0.028, 0),
    ]
)
_RIGHT = np.array(
    [
        (0, -0.0735, 0),
        (0.023988, -0.081265, 0),
        (-0.023988, 0, -0.1155),
        (0, 0.035058, -0.1945),
        (0, -0.035058, -0.095),
        (0, 0.028001, -0.16305),
        (0.0295, -0.028001, 0),
    ]
)
_MOUNTS = np.array([(-0.00047402, 0.097235, 0.32738), (-0.00061101, -0.097235, 0.32738)])
_WRIST = np.array([-0.0295, 0, -0.1637])
# Both mounts use the same wxyz quaternion (1, 0, 0, z), normalized by MuJoCo.
_Z = -0.000352205
_C, _S = (1 - _Z**2) / (1 + _Z**2), (2 * _Z) / (1 + _Z**2)
_MOUNT_ROT = np.array([[_C, -_S, 0], [_S, _C, 0], [0, 0, 1]])

# Matrix entries for the canonical-axis hinges, indexed into one vectorized
# sin/cos evaluation. Index 18 is the constant 1, index 19 the constant 0.
_AXES = (1, 1, 1, 2, 1, 0, 2, 1, 2, 1, 0, 1, 0, 2, 1, 2, 1, 0)
_SIGNS = np.ones(18)
_SIGNS[2] = -1  # torso_joint3 is about -Y


def _matrix_indices():
    indices = np.full((18, 3, 3), 19, dtype=np.intp)
    for j, axis in enumerate(_AXES):
        a, b = (axis + 1) % 3, (axis + 2) % 3
        indices[j, axis, axis] = 18
        indices[j, a, a] = indices[j, b, b] = j
        indices[j, b, a], indices[j, a, b] = 20 + j, 38 + j
    return indices


_ROT_INDEX = _matrix_indices()


def _chain(p, r, offsets, rotations):
    for offset, hinge in zip(offsets, rotations, strict=True):
        p = p + r @ offset
        r = r @ hinge
    return p, r


def wrist_fk(q, root):
    """Return ((left_position, left_rotation), (right_position, right_rotation)).

    ``root`` is the world-from-base (3-vector, 3x3 matrix), as returned by
    ``unpack_pose``. The output uses the same world frame.
    """
    q = np.asarray(q, dtype=np.float64)
    if q.shape != (18,) or not np.isfinite(q).all():
        raise ValueError("Expected 18 finite R1 Pro joint positions")
    sin = np.sin(q) * _SIGNS
    rotations = np.concatenate((np.cos(q), [1, 0], sin, -sin))[_ROT_INDEX]
    p, r = _chain(root[0], root[1], _TORSO, rotations[:4])
    shoulder_r = r @ _MOUNT_ROT
    left_p, left_r = _chain(p + r @ _MOUNTS[0], shoulder_r, _LEFT, rotations[4:11])
    right_p, right_r = _chain(p + r @ _MOUNTS[1], shoulder_r, _RIGHT, rotations[11:18])
    return (left_p + left_r @ _WRIST, left_r), (right_p + right_r @ _WRIST, right_r)
