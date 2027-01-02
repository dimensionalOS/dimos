# Copyright 2027 Dimensional Inc.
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

"""Excitation schedules and independent recovery on a coupled arm."""

import numpy as np
import pytest

from dimos.sysid.examples.arm import TRUTH, experiment
from dimos.sysid.excitation import Excitation, Tone, VelocitySweep
from dimos.sysid.identification import score


def test_independent_inputs_preserve_device_order_and_held_coordinates() -> None:
    plan = Excitation({"yaw": -0.5, "gripper": 0.02, "pitch": 1.0}, 25_000_000, 40)
    paths = plan.independent({"pitch": [Tone(0.1, 1)], "yaw": [Tone(-0.2, 1)]})

    for driven, column, offset in [("pitch", 2, 0.1), ("yaw", 0, -0.2)]:
        path = paths[driven]
        assert path.joint_names == ["yaw", "gripper", "pitch"]
        np.testing.assert_array_equal(
            [round(p.time_from_start * 1e9) for p in path.points], np.arange(41) * plan.period_ns
        )
        expected = np.tile([-0.5, 0.02, 1.0], (41, 1))
        times = np.arange(41) / 40
        expected[:, column] += offset * np.sin(np.pi * times) ** 2 * np.sin(2 * np.pi * times)
        np.testing.assert_allclose([p.positions for p in path.points], expected, atol=1e-14)


def test_tones_add_and_return_to_hold_even_with_nonzero_phase() -> None:
    plan = Excitation({"slide": 0.0, "hinge": 0.1}, 10_000_000, 100)
    path = plan.trajectory(
        {"slide": [Tone(0.02, 0.5), Tone(0.01, 2, np.pi / 2)], "hinge": [Tone(0.2, 1.5)]}
    )
    assert path.points[0].positions == path.points[-1].positions == [0.0, 0.1]
    assert path.points[50].positions == pytest.approx([0.03, -0.1])


def test_velocity_sweep_has_two_constant_speeds_and_returns_to_hold() -> None:
    plan = Excitation({"slide": 0.3}, 10_000_000, 200)
    path = plan.trajectory({"slide": [VelocitySweep(-0.2, ramp_s=0.1)]})
    values = np.array([p.positions[0] for p in path.points])
    np.testing.assert_allclose(values[[0, 100, -1]], [0.3, 0.12, 0.3])
    np.testing.assert_allclose(np.diff(values[10:91]) / 0.01, -0.2)
    np.testing.assert_allclose(np.diff(values[110:191]) / 0.01, 0.2)


def test_frequency_sweep_integrates_frequency_on_the_command_clock() -> None:
    plan = Excitation({"motor": 0.0}, 10_000_000, 100)
    path = plan.trajectory({"motor": [Tone(0.3, 1, sweep_hz_s=2)]})
    # At t=0.5 the ramp from 1 to 2 Hz has accumulated 0.75 cycles.
    assert path.points[50].positions == pytest.approx([-0.3])


def test_exclude_aliasing_on_the_command_clock() -> None:
    plan = Excitation({"motor": 0.0}, 20_000_000, 50)
    with pytest.raises(ValueError, match="Nyquist"):
        plan.trajectory({"motor": [Tone(0.1, 25)]})


def test_independent_sweeps_recover_six_parameters_and_predict_coupled_motion() -> None:
    fit, test = experiment()
    assert fit.rank == 6
    measured = {(p.target, p.property): p.value for p in fit.calibration.values}
    for field, (shoulder, elbow) in TRUTH.items():
        assert measured["shoulder", field] == pytest.approx(shoulder, rel=1e-3)
        assert measured["elbow", field] == pytest.approx(elbow, rel=1e-3)
    nominal = score([test])
    for name, error in score([test], fit.calibration).items():
        assert error < nominal[name] * 1e-3
