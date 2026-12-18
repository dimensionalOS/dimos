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

from dimos.evals.environments.lib.gait import GaitObserver, GaitSample, measure_gait


def test_requires_completed_loaded_swing_and_reports_contact_slip():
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


def test_missing_samples_do_not_count_as_continuous_walking():
    sample = GaitSample(0, True, (100, 100), (0, 0), (0, 0))
    with pytest.raises(ValueError, match="observations"):
        measure_gait([sample, replace(sample, time=0.1)])


def test_contact_point_velocity_distinguishes_rolling_from_sliding():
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
    # Sphere contact lies midway through the small penetration at z=-0.0005.
    data.qvel[4] = 0.2 / 0.0495
    mujoco.mj_forward(model, data)
    rolling = observer.sample(data, loaded=True)
    assert rolling.contact_speed[0] < 1e-10
    np.testing.assert_allclose(rolling.clearance, [-0.001, -0.001], atol=1e-10)
