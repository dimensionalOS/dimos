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


"""Instrumented drag and signed motor effort, with independent checks."""

import pytest

from dimos.control.calibration.contact import ContactBench, JawSample, SlidingSample, fit_contact


def _bench(capture: str, loads: tuple[int, ...], offset: float = 0.0) -> ContactBench:
    return ContactBench(
        capture=capture,
        scale_kg=(0.89 + offset, 0.91 + offset),
        sliding=tuple(SlidingSample(normal_n=f, tangent_n=0.8 * f + offset) for f in loads if f),
        jaws={
            key: tuple(JawSample(force_n=f, shaft_nm=0.02 - f / gain + offset) for f in loads)
            for key, gain in (("jaw_a", 25), ("jaw_b", 50))
        },
    )


def test_different_jaws_and_out_of_sample_drift() -> None:
    calibration = _bench("first", (0, 5, 10, 20))
    check = _bench("later", (3, 7, 12), 0.02)
    fit = fit_contact(calibration, check)
    assert fit.mass_kg == pytest.approx(0.9)
    assert fit.sliding_coefficient == pytest.approx(0.8)
    assert fit.validation_drag_rmse_n == pytest.approx(0.02)
    assert fit.jaws["jaw_a"].zero_nm == pytest.approx(0.02)
    assert fit.jaws["jaw_a"].n_per_nm == pytest.approx(25)
    assert fit.jaws["jaw_b"].n_per_nm == pytest.approx(50)
    assert fit.jaws["jaw_b"].validation_rmse_n == pytest.approx(1.0)


def test_refuse_reused_sweeps_and_wrong_motor_sign() -> None:
    fit = _bench("session", (0, 2, 6))
    with pytest.raises(ValueError, match="independent"):
        fit_contact(fit, fit)
    with pytest.raises(ValueError, match="normal loads"):
        fit_contact(_bench("flat", (0, 7, 7)), fit)
    with pytest.raises(ValueError, match="load sweep"):
        fit_contact(fit, _bench("flat", (6, 6)))
    swapped = _bench("flipped", (0, 4, 8))
    swapped.jaws["jaw_a"] = tuple(
        JawSample(force_n=r.force_n, shaft_nm=-r.shaft_nm) for r in swapped.jaws["jaw_a"]
    )
    with pytest.raises(ValueError, match="negative closing"):
        fit_contact(swapped, fit)
