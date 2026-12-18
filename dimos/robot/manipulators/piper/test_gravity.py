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

from __future__ import annotations

import numpy as np
import pytest

from dimos.robot.manipulators.piper.gravity import PiperGravityConfig, PiperGravityModel


@pytest.mark.parametrize("payload_mass_kg", [0.0, 0.25, 0.6])
def test_raw_gravity_torque_matches_numerical_gradient_of_potential_energy(
    payload_mass_kg: float,
) -> None:
    model = PiperGravityModel(
        PiperGravityConfig(payload_mass_kg=payload_mass_kg, payload_com_m=(0.01, -0.02, 0.06))
    )
    rng = np.random.default_rng(42)
    step_rad = 1e-6
    for _sample_index in range(10):
        joint_angles = rng.uniform(-1.2, 1.2, size=6)
        analytic = model.raw_gravity_torque(joint_angles)
        numeric = np.zeros(6, dtype=np.float64)
        for joint_index in range(6):
            delta_angles = np.zeros(6, dtype=np.float64)
            delta_angles[joint_index] = step_rad
            numeric[joint_index] = (
                model.potential_energy(joint_angles + delta_angles)
                - model.potential_energy(joint_angles - delta_angles)
            ) / (2.0 * step_rad)
        np.testing.assert_allclose(analytic, numeric, atol=1e-6, rtol=1e-6)


def test_joint1_gravity_torque_is_zero_for_vertical_gravity() -> None:
    model = PiperGravityModel()
    joint_angles = np.array([0.4, 1.2, -0.8, 0.3, 0.5, -0.7], dtype=np.float64)
    assert abs(model.raw_gravity_torque(joint_angles)[0]) < 1e-12


def test_calibrated_torque_applies_scale_bias_and_clamp() -> None:
    cfg = PiperGravityConfig(
        torque_scale=(2.0, 2.0, 2.0, 2.0, 2.0, 2.0),
        torque_bias_nm=(0.5, 0.0, 0.0, 0.0, 0.0, 0.0),
        max_torque_nm=1.0,
    )
    model = PiperGravityModel(cfg)
    joint_angles = np.array([0.0, 1.5, -0.2, 0.0, 0.0, 0.0], dtype=np.float64)
    torques = model.gravity_torque(joint_angles)
    assert np.all(np.abs(torques) <= 1.0 + 1e-12)
    assert pytest.approx(torques[0], abs=1e-9) == 0.5


def test_end_effector_pose_returns_proper_rotation_and_tip_offset() -> None:
    model = PiperGravityModel()
    joint_angles = np.array([0.1, 1.1, -0.9, 0.2, 0.4, -0.3], dtype=np.float64)
    base_tip_pos, rot = model.end_effector_pose(joint_angles)
    offset_tip_pos, rot_tip = model.end_effector_pose(joint_angles, tip_offset_m=(0.0, 0.0, 0.14))
    np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-12)
    assert pytest.approx(np.linalg.det(rot), abs=1e-12) == 1.0
    np.testing.assert_allclose(rot, rot_tip, atol=1e-12)
    assert pytest.approx(float(np.linalg.norm(offset_tip_pos - base_tip_pos)), abs=1e-12) == 0.14


@pytest.mark.parametrize("bad_max_torque", [-0.1, -12.0, float("nan"), float("inf"), float("-inf")])
def test_gravity_config_rejects_negative_or_non_finite_max_torque(bad_max_torque: float) -> None:
    with pytest.raises(ValueError, match="max_torque_nm"):
        PiperGravityConfig(max_torque_nm=bad_max_torque)


def test_gravity_config_allows_zero_max_torque_and_rejects_invalid_limits() -> None:
    zero_model = PiperGravityModel(PiperGravityConfig(max_torque_nm=0.0))
    torques = zero_model.gravity_torque(np.array([0.0, 1.2, -0.5, 0.0, 0.0, 0.0], dtype=np.float64))
    np.testing.assert_array_equal(torques, np.zeros(6, dtype=np.float64))

    with pytest.raises(ValueError, match="payload_mass_kg"):
        PiperGravityConfig(payload_mass_kg=-0.1)
    with pytest.raises(ValueError, match="payload_mass_kg"):
        PiperGravityConfig(payload_mass_kg=float("nan"))
    with pytest.raises(ValueError, match="torque_scale"):
        PiperGravityConfig(torque_scale=(1.0, -0.5, 1.0, 1.0, 1.0, 1.0))
    with pytest.raises(ValueError, match="torque_scale"):
        PiperGravityConfig(torque_scale=(1.0, float("inf"), 1.0, 1.0, 1.0, 1.0))
    with pytest.raises(ValueError, match="float_kd"):
        PiperGravityConfig(float_kd=(0.05, -0.01, 0.0, 0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="torque_bias_nm"):
        PiperGravityConfig(torque_bias_nm=(0.0, float("nan"), 0.0, 0.0, 0.0, 0.0))
