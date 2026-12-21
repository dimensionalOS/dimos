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

from collections.abc import Sequence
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
    cos_roll, sin_roll = math.cos(roll), math.sin(roll)
    cos_pitch, sin_pitch = math.cos(pitch), math.sin(pitch)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    rot_x = np.array(
        [[1.0, 0.0, 0.0], [0.0, cos_roll, -sin_roll], [0.0, sin_roll, cos_roll]],
        dtype=np.float64,
    )
    rot_y = np.array(
        [[cos_pitch, 0.0, sin_pitch], [0.0, 1.0, 0.0], [-sin_pitch, 0.0, cos_pitch]],
        dtype=np.float64,
    )
    rot_z = np.array(
        [[cos_yaw, -sin_yaw, 0.0], [sin_yaw, cos_yaw, 0.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    return rot_z @ rot_y @ rot_x


def _rot_axis_angle(axis: NDArray[np.float64], angle: float) -> NDArray[np.float64]:
    unit_axis = axis / np.linalg.norm(axis)
    cos_angle, sin_angle = math.cos(angle), math.sin(angle)
    axis_x, axis_y, axis_z = float(unit_axis[0]), float(unit_axis[1]), float(unit_axis[2])
    skew = np.array(
        [[0.0, -axis_z, axis_y], [axis_z, 0.0, -axis_x], [-axis_y, axis_x, 0.0]],
        dtype=np.float64,
    )
    return np.eye(3, dtype=np.float64) + sin_angle * skew + (1.0 - cos_angle) * (skew @ skew)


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

    def __post_init__(self) -> None:
        if not math.isfinite(self.max_torque_nm) or self.max_torque_nm < 0.0:
            raise ValueError(f"max_torque_nm must be finite and >= 0.0, got {self.max_torque_nm}")
        if not math.isfinite(self.payload_mass_kg) or self.payload_mass_kg < 0.0:
            raise ValueError(
                f"payload_mass_kg must be finite and >= 0.0, got {self.payload_mass_kg}"
            )
        if len(self.payload_com_m) != 3 or not all(
            math.isfinite(coord) for coord in self.payload_com_m
        ):
            raise ValueError(
                f"payload_com_m must contain 3 finite values, got {self.payload_com_m}"
            )
        if len(self.base_gravity) != 3 or not all(
            math.isfinite(component) for component in self.base_gravity
        ):
            raise ValueError(f"base_gravity must contain 3 finite values, got {self.base_gravity}")
        if len(self.torque_scale) != 6 or any(
            not math.isfinite(scale) or scale < 0.0 for scale in self.torque_scale
        ):
            raise ValueError(
                f"torque_scale must contain 6 finite values >= 0.0, got {self.torque_scale}"
            )
        if len(self.torque_bias_nm) != 6 or not all(
            math.isfinite(bias) for bias in self.torque_bias_nm
        ):
            raise ValueError(
                f"torque_bias_nm must contain 6 finite values, got {self.torque_bias_nm}"
            )
        if len(self.float_kd) != 6 or any(
            not math.isfinite(gain) or gain < 0.0 for gain in self.float_kd
        ):
            raise ValueError(f"float_kd must contain 6 finite values >= 0.0, got {self.float_kd}")


class PiperGravityModel:
    """Exact gravity torque and forward kinematics model for the 6-DoF Piper."""

    def __init__(self, config: PiperGravityConfig | None = None) -> None:
        self.config = config or PiperGravityConfig()
        self._gravity = np.asarray(self.config.base_gravity, dtype=np.float64)
        self._scale = np.asarray(self.config.torque_scale, dtype=np.float64)
        self._bias = np.asarray(self.config.torque_bias_nm, dtype=np.float64)
        self._payload_com = np.asarray(self.config.payload_com_m, dtype=np.float64)
        self._rot_fixed: list[NDArray[np.float64]] = []
        self._pos_fixed: list[NDArray[np.float64]] = []
        self._axes: list[NDArray[np.float64]] = []
        self._masses: list[float] = []
        self._coms: list[NDArray[np.float64]] = []
        for xyz, rpy, axis, mass, com_local in _JOINTS:
            self._rot_fixed.append(_rot_rpy(*rpy))
            self._pos_fixed.append(np.asarray(xyz, dtype=np.float64))
            self._axes.append(np.asarray(axis, dtype=np.float64))
            self._masses.append(mass)
            self._coms.append(np.asarray(com_local, dtype=np.float64))

    def _frames(
        self, joint_angles: NDArray[np.float64]
    ) -> tuple[list[NDArray[np.float64]], list[NDArray[np.float64]], list[NDArray[np.float64]]]:
        rot_cur = np.eye(3, dtype=np.float64)
        pos_cur = np.zeros(3, dtype=np.float64)
        origins: list[NDArray[np.float64]] = []
        axes_world: list[NDArray[np.float64]] = []
        rotations: list[NDArray[np.float64]] = []
        for joint_index in range(6):
            pos_cur = pos_cur + rot_cur @ self._pos_fixed[joint_index]
            rot_cur = rot_cur @ self._rot_fixed[joint_index]
            axis_world = rot_cur @ self._axes[joint_index]
            rot_cur = rot_cur @ _rot_axis_angle(
                self._axes[joint_index], float(joint_angles[joint_index])
            )
            origins.append(pos_cur.copy())
            axes_world.append(axis_world)
            rotations.append(rot_cur.copy())
        return origins, axes_world, rotations

    def potential_energy(self, joint_angles: NDArray[np.float64] | Sequence[float]) -> float:
        """Gravitational potential energy U(q) in Joules (excluding torque scale/bias)."""
        angles = np.asarray(joint_angles, dtype=np.float64)
        origins, _axes_world, rotations = self._frames(angles)
        energy = 0.0
        for joint_index in range(6):
            com_world = origins[joint_index] + rotations[joint_index] @ self._coms[joint_index]
            energy -= self._masses[joint_index] * float(np.dot(self._gravity, com_world))
        if self.config.payload_mass_kg > 0.0:
            payload_world = origins[5] + rotations[5] @ self._payload_com
            energy -= self.config.payload_mass_kg * float(np.dot(self._gravity, payload_world))
        return energy

    def raw_gravity_torque(
        self, joint_angles: NDArray[np.float64] | Sequence[float]
    ) -> NDArray[np.float64]:
        """Unscaled analytical gravity torque ``dU/dq`` in N·m for the 6 arm joints."""
        angles = np.asarray(joint_angles, dtype=np.float64)
        origins, axes_world, rotations = self._frames(angles)
        torques = np.zeros(6, dtype=np.float64)
        bodies: list[tuple[int, float, NDArray[np.float64]]] = [
            (
                link_index,
                self._masses[link_index],
                origins[link_index] + rotations[link_index] @ self._coms[link_index],
            )
            for link_index in range(6)
        ]
        if self.config.payload_mass_kg > 0.0:
            bodies.append(
                (5, self.config.payload_mass_kg, origins[5] + rotations[5] @ self._payload_com)
            )
        for link_index, mass, com_world in bodies:
            force = mass * self._gravity
            for joint_index in range(link_index + 1):
                lever_arm = com_world - origins[joint_index]
                jacobian_col = np.cross(axes_world[joint_index], lever_arm)
                torques[joint_index] -= float(np.dot(force, jacobian_col))
        return torques

    def gravity_torque(
        self, joint_angles: NDArray[np.float64] | Sequence[float]
    ) -> NDArray[np.float64]:
        """Calibrated, safety-clamped gravity-compensation torque in N·m."""
        torques = self.raw_gravity_torque(joint_angles) * self._scale + self._bias
        torque_limit = float(self.config.max_torque_nm)
        return np.clip(torques, -torque_limit, torque_limit)

    def end_effector_pose(
        self,
        joint_angles: NDArray[np.float64] | Sequence[float],
        tip_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Return ``(position_m, rotation_3x3)`` of ``link6`` plus optional local ``tip_offset_m``."""
        angles = np.asarray(joint_angles, dtype=np.float64)
        origins, _axes_world, rotations = self._frames(angles)
        rot = rotations[5]
        pos = origins[5] + rot @ np.asarray(tip_offset_m, dtype=np.float64)
        return pos, rot
