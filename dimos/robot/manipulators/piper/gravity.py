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

"""Pure-NumPy analytical gravity compensation and forward kinematics for AgileX Piper.

Kinematics and link inertial parameters come directly from AgileX's official
``piper_description.urdf``. The gravity torque vector ``tau(q) = dU(q)/dq`` is
computed exactly via the geometric Jacobian of each link center of mass, with an
optional wrist payload (gripper, camera, and hand-guiding handles) attached to
``link6``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np
from numpy.typing import NDArray

GRAVITY = np.array([0.0, 0.0, -9.80665], dtype=np.float64)

# Per-joint kinematics from AgileX piper_description.urdf:
# (xyz, rpy, axis, mass_kg, com_local_m)
_JOINTS: tuple[
    tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
        float,
        tuple[float, float, float],
    ],
    ...,
] = (
    (
        (0.0, 0.0, 0.123),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        0.71,
        (0.000121504734057468, 0.000104632162460536, -0.00438597309559853),
    ),
    (
        (0.0, 0.0, 0.0),
        (1.5708, -0.1359, -3.1416),
        (0.0, 0.0, 1.0),
        1.17,
        (0.198666145229743, -0.010926924140076, 0.00142121714502687),
    ),
    (
        (0.28503, 0.0, 0.0),
        (0.0, 0.0, -1.7939),
        (0.0, 0.0, 1.0),
        0.50,
        (-0.0202737662122021, -0.133914995944595, -0.000458682652737356),
    ),
    (
        (-0.021984, -0.25075, 0.0),
        (1.5708, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        0.38,
        (-9.66635791618542e-05, 0.000876064475651083, -0.00496880904640868),
    ),
    (
        (0.0, 0.0, 0.0),
        (-1.5708, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        0.383,
        (4.10554118924211e-05, -0.0566486692356075, -0.0037205791677906),
    ),
    (
        (0.000088259, -0.091, 0.0),
        (1.5708, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        0.507,
        (-0.00016443055226824458, 0.0000715730966469428, 0.047218534516765286),
    ),
)

_DEFAULT_TORQUE_SCALE = (1.0, 1.08, 1.0, 1.0, 1.0, 1.0)
_DEFAULT_FLOAT_KD = (0.05, 0.0, 0.0, 0.0, 0.0, 0.0)


def _rot_rpy(roll: float, pitch: float, yaw: float) -> NDArray[np.float64]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def _rot_axis_angle(axis: NDArray[np.float64], angle: float) -> NDArray[np.float64]:
    k = axis / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    kx, ky, kz = float(k[0]), float(k[1]), float(k[2])
    skew = np.array([[0.0, -kz, ky], [kz, 0.0, -kx], [-ky, kx, 0.0]], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + s * skew + (1.0 - c) * (skew @ skew)


@dataclass(frozen=True)
class PiperGravityConfig:
    """Calibration parameters for Piper MIT-mode gravity compensation.

    Attributes:
        payload_mass_kg: Extra mass mounted on ``link6`` (gripper, camera, handles).
        payload_com_m: Center of mass of the extra payload in ``link6`` frame (m).
        torque_scale: Per-joint multiplier on analytical gravity torques.
        torque_bias_nm: Per-joint additive torque bias (N·m).
        float_kd: Per-joint MIT damping gains during hand-guiding float mode.
        max_torque_nm: Safety clamp on commanded gravity torque magnitude (N·m).
    """

    payload_mass_kg: float = 0.25
    payload_com_m: tuple[float, float, float] = (0.0, 0.0, 0.06)
    torque_scale: tuple[float, float, float, float, float, float] = _DEFAULT_TORQUE_SCALE
    torque_bias_nm: tuple[float, float, float, float, float, float] = (0.0,) * 6
    float_kd: tuple[float, float, float, float, float, float] = _DEFAULT_FLOAT_KD
    max_torque_nm: float = 12.0
    base_gravity: tuple[float, float, float] = field(default=(0.0, 0.0, -9.80665))


class PiperGravityModel:
    """Exact gravity torque and forward kinematics model for the 6-DoF Piper."""

    def __init__(self, config: PiperGravityConfig | None = None) -> None:
        self.config = config or PiperGravityConfig()
        self._g = np.asarray(self.config.base_gravity, dtype=np.float64)
        self._scale = np.asarray(self.config.torque_scale, dtype=np.float64)
        self._bias = np.asarray(self.config.torque_bias_nm, dtype=np.float64)
        self._payload_com = np.asarray(self.config.payload_com_m, dtype=np.float64)
        self._r_fixed = [_rot_rpy(*rpy) for _, rpy, _, _, _ in _JOINTS]
        self._p_fixed = [np.asarray(xyz, dtype=np.float64) for xyz, _, _, _, _ in _JOINTS]
        self._axes = [np.asarray(ax, dtype=np.float64) for _, _, ax, _, _ in _JOINTS]
        self._masses = [mass for _, _, _, mass, _ in _JOINTS]
        self._coms = [np.asarray(com, dtype=np.float64) for _, _, _, _, com in _JOINTS]

    def _frames(
        self, q: NDArray[np.float64]
    ) -> tuple[list[NDArray[np.float64]], list[NDArray[np.float64]], list[NDArray[np.float64]]]:
        r_cur = np.eye(3, dtype=np.float64)
        p_cur = np.zeros(3, dtype=np.float64)
        origins: list[NDArray[np.float64]] = []
        axes_w: list[NDArray[np.float64]] = []
        rotations: list[NDArray[np.float64]] = []
        for i in range(6):
            p_cur = p_cur + r_cur @ self._p_fixed[i]
            r_cur = r_cur @ self._r_fixed[i]
            ax_w = r_cur @ self._axes[i]
            r_cur = r_cur @ _rot_axis_angle(self._axes[i], float(q[i]))
            origins.append(p_cur.copy())
            axes_w.append(ax_w)
            rotations.append(r_cur.copy())
        return origins, axes_w, rotations

    def potential_energy(self, q: NDArray[np.float64]) -> float:
        """Gravitational potential energy U(q) in Joules (excluding torque scale/bias)."""
        q_arr = np.asarray(q, dtype=np.float64)
        origins, _, rotations = self._frames(q_arr)
        energy = 0.0
        for i in range(6):
            com_w = origins[i] + rotations[i] @ self._coms[i]
            energy -= self._masses[i] * float(np.dot(self._g, com_w))
        if self.config.payload_mass_kg > 0.0:
            payload_w = origins[5] + rotations[5] @ self._payload_com
            energy -= self.config.payload_mass_kg * float(np.dot(self._g, payload_w))
        return energy

    def raw_gravity_torque(self, q: NDArray[np.float64]) -> NDArray[np.float64]:
        """Unscaled analytical gravity torque ``dU/dq`` in N·m for the 6 arm joints."""
        q_arr = np.asarray(q, dtype=np.float64)
        origins, axes_w, rotations = self._frames(q_arr)
        tau = np.zeros(6, dtype=np.float64)
        bodies: list[tuple[int, float, NDArray[np.float64]]] = [
            (i, self._masses[i], origins[i] + rotations[i] @ self._coms[i]) for i in range(6)
        ]
        if self.config.payload_mass_kg > 0.0:
            bodies.append(
                (5, self.config.payload_mass_kg, origins[5] + rotations[5] @ self._payload_com)
            )
        for link_idx, mass, com_w in bodies:
            force = mass * self._g
            for j in range(link_idx + 1):
                r_vec = com_w - origins[j]
                jac_col = np.cross(axes_w[j], r_vec)
                tau[j] -= float(np.dot(force, jac_col))
        return tau

    def gravity_torque(self, q: NDArray[np.float64]) -> NDArray[np.float64]:
        """Calibrated, safety-clamped gravity-compensation torque in N·m."""
        tau = self.raw_gravity_torque(q) * self._scale + self._bias
        lim = float(self.config.max_torque_nm)
        return np.clip(tau, -lim, lim)

    def end_effector_pose(
        self, q: NDArray[np.float64], tip_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Return ``(position_m, rotation_3x3)`` of ``link6`` plus optional local ``tip_offset_m``."""
        q_arr = np.asarray(q, dtype=np.float64)
        origins, _, rotations = self._frames(q_arr)
        rot = rotations[5]
        pos = origins[5] + rot @ np.asarray(tip_offset_m, dtype=np.float64)
        return pos, rot
