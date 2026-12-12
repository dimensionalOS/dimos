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

from dataclasses import replace

import mujoco
import numpy as np
import pytest

from dimos.evals.environments.lib.gait import (
    GaitObserver,
    GaitSample,
    measure_foot_placement,
    measure_gait,
    measure_landings,
    measure_path,
)


def test_requires_completed_loaded_swing_and_reports_contact_slip() -> None:
    samples = [
        GaitSample(0.00, True, (100, 100), (0.1, 0), (0, 0)),
        GaitSample(0.02, True, (0, 100), (0, 0), (0.03, 0)),
        GaitSample(0.04, True, (0, 100), (0, 0), (0.06, 0)),
        GaitSample(0.06, True, (100, 100), (0.1, 0), (0, 0)),
        GaitSample(0.08, True, (100, 100), (0.2, 0), (0, 0)),
    ]
    result = measure_gait(samples, minimum_swing_seconds=0.04)
    assert result.loaded_steps == (1, 0)
    assert result.swing_clearance == (0.06, 0)
    assert result.loaded_slip_distance == pytest.approx((0.003, 0))
    assert result.loaded_seconds == pytest.approx(0.08)
    assert measure_gait(samples[:3]).loaded_steps == (0, 0)
    assert measure_gait(samples).loaded_steps == (0, 0)  # Brief contact chatter is not a step.
    samples[2] = replace(samples[2], loaded=False)
    assert measure_gait(samples).loaded_steps == (0, 0)


def test_missing_samples_do_not_count_as_continuous_walking() -> None:
    sample = GaitSample(0, True, (100, 100), (0, 0), (0, 0))
    with pytest.raises(ValueError, match="observations"):
        measure_gait([sample, replace(sample, time=0.1)])


def test_contact_point_velocity_distinguishes_rolling_from_sliding() -> None:
    model = mujoco.MjModel.from_xml_string("""
      <mujoco><worldbody>
        <geom type="plane" size="1 1 .1"/>
        <body name="left" pos="0 0 .049"><freejoint/><geom type="sphere" size=".05" mass="1"/></body>
        <body name="right" pos="0 .2 .049"><freejoint/><geom type="sphere" size=".05" mass="1"/></body>
      </worldbody></mujoco>
    """)
    data = mujoco.MjData(model)
    observer = GaitObserver(model, ("left", "right"), floor_z=0)
    data.qvel[0] = 0.2
    mujoco.mj_forward(model, data)
    sliding = observer.sample(data, loaded=True)
    assert sliding.normal_force[0] > 0
    assert sliding.contact_speed[0] == pytest.approx(0.2)
    data.qvel[2] = -0.37
    before = data.qpos.copy()
    mujoco.mj_step(model, data)
    strike = observer.sample(data, loaded=True, solve_start=0.0)
    assert strike.downward_speed == pytest.approx((0.37, 0), abs=1e-8)
    assert strike.time == 0 and data.time > strike.time
    data.qpos[:] = before
    data.qvel[:] = 0
    data.qvel[0] = 0.2
    # Sphere contact lies midway through the small penetration at z=-0.0005.
    data.qvel[4] = 0.2 / 0.0495
    mujoco.mj_forward(model, data)
    rolling = observer.sample(data, loaded=True)
    assert rolling.contact_speed[0] < 1e-10
    np.testing.assert_allclose(rolling.clearance, [-0.001, -0.001], atol=1e-10)


def test_path_metrics_report_raw_and_bandlimited_jerk_separately() -> None:
    t = np.arange(100) / 50
    xyz = np.column_stack([t**3, t, np.zeros_like(t)])
    m = measure_path(t, xyz)
    assert m.jerk_rms_m_s3 == pytest.approx(6)
    assert m.peak_jerk_m_s3 == pytest.approx(6)
    assert m.sample_rate_hz == pytest.approx(50)
    xyz[:, 2] = np.sin(t * 40 * np.pi) * 0.001
    noise = measure_path(t, xyz)
    assert noise.jerk_rms_m_s3 > 100
    assert noise.jerk_rms_lowpass_m_s3 < noise.jerk_rms_m_s3 / 10
    with pytest.raises(ValueError, match="uniform"):
        measure_path(np.delete(t, 11), np.delete(xyz, 11, axis=0))
    with pytest.raises(ValueError, match="Cutoff"):
        measure_path(t, xyz, cutoff_hz=25)
    with pytest.raises(ValueError, match="finite"):
        xyz[50, 0] = np.inf
        measure_path(t, xyz)


def test_planned_steps_keep_misses_and_do_not_credit_other_foot_or_contact_chatter() -> None:
    n = 50
    samples = [
        GaitSample(
            i / 50, True, (0 if 6 <= i < 12 or i == 30 else 100, 100), (0.0, 0.0), (0.032, 0.0)
        )
        for i in range(n)
    ]
    desired = np.zeros((n, 3))
    desired[5:11, 2] = 0.04
    desired[28:34, 2] = 0.04
    actual = desired.copy()
    actual[12, :2] = [0.03, -0.01]
    first, miss = measure_foot_placement(samples, 0, desired, actual, ankle_height_m=0.0)
    assert first.target_time_s == 0.22 and first.touchdown_time_s == 0.24
    assert first.error_xy_m == pytest.approx((0.03, -0.01))
    assert miss.touchdown_time_s is None and miss.error_xy_m is None
    right = measure_foot_placement(samples, 1, desired, actual, ankle_height_m=0.0)
    assert all(s.touchdown_time_s is None for s in right)
    with pytest.raises(ValueError, match="Missing"):
        measure_foot_placement(
            samples[:4] + samples[5:], 0, desired[:-1], actual[:-1], ankle_height_m=0.0
        )


def test_partial_touchdown_is_visible_even_if_final_footprint_is_exact() -> None:
    desired = np.zeros((30, 3))
    desired[5:21, 2] = 0.04
    actual = desired.copy()
    actual[10, 0] = -0.38
    samples = [
        GaitSample(
            i / 50,
            True,
            (0 if 5 <= i < 10 or 14 <= i < 20 else 695 if i == 11 else 215, 10),
            (0.0, 0.0),
            (0.027 if 5 <= i < 10 or 14 <= i < 20 else 0.0, 0.0),
        )
        for i in range(len(desired))
    ]
    (step,) = measure_foot_placement(samples, 0, desired, actual, ankle_height_m=0.0)
    assert step.touchdown_time_s == 0.40 and step.error_xy_m == (0.0, 0.0)
    assert step.extra_touchdowns_s == (0.20,) and step.peak_extra_contact_n == 695


def test_landing_integrates_solved_forces_and_keeps_shuffles_and_brief_support_loss() -> None:
    # A two-millisecond spike and a single unloaded tick would disappear
    # at control rate. The clearance is too low for a proper step.
    base = GaitSample(0, True, (0, 100), (0.12, 0), (0.005, 0), (0.28, 0))
    left = [100] + [0] * 40 + [200, 900, 0] + [100] * 25
    samples = [replace(base, time=i * 0.002, normal_force=(f, 100)) for i, f in enumerate(left)]
    assert not measure_landings(samples, 1, timestep_s=0.002)
    assert not measure_landings(samples[1:], 0, timestep_s=0.002)
    (impact,) = measure_landings(samples, 0, timestep_s=0.002)
    assert impact.time_s == pytest.approx(0.082)
    assert impact.unloaded_s == pytest.approx(0.08)
    assert impact.clearance_m == 0.005
    assert impact.downward_m_s == 0.28
    assert impact.peak_force_n == 900
    assert impact.normal_impulse_ns == pytest.approx(0.002 * (200 + 900 + 2200))
    assert impact.slip_m == pytest.approx(0.12 * 0.002 * 24)
    assert impact.support_loss_s == 0.002
    assert impact.observed_s == 0.05
    (partial,) = measure_landings(samples[:43], 0, timestep_s=0.002)
    assert partial.observed_s == 0.004
    with pytest.raises(ValueError, match="contiguous"):
        measure_landings(samples[:20] + samples[21:], 0, timestep_s=0.002)
    with pytest.raises(ValueError, match="invalid"):
        measure_landings([replace(base, downward_speed=None)], 0, timestep_s=0.002)
    with pytest.raises(ValueError, match="Invalid"):
        measure_landings(samples, 0, timestep_s=0.02)
