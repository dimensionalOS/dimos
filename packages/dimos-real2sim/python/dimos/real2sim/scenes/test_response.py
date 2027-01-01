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


import numpy as np
import pytest

from dimos.real2sim.scenes.response import CameraResponse, fit_response


@pytest.fixture
def camera() -> CameraResponse:
    return CameraResponse(
        exposure_stops=0.27,
        white_balance=(1.03, 1.0, 0.95),
        gamma=1.033,
        inverse_shoulder=0.095,
    )


def test_exposure_offset_precedes_tone_curve_and_srgb(camera: CameraResponse) -> None:
    linear = np.array([[0.001, 0.15, 0.4], [0.0005, 0.075, 0.2]])
    offsets = np.array([[-0.27], [0.73]])
    expected = [0.010604483, 0.408684239, 0.630749023]
    np.testing.assert_allclose(camera.display(linear, offsets), [expected, expected])


def test_unclipped_round_trip_and_display_saturation(camera: CameraResponse) -> None:
    linear = np.array([[0, 0.002, 0.005], [0.15, 0.2, 0.35]])
    offsets = np.zeros((2, 1))
    np.testing.assert_allclose(camera.inverse(camera.display(linear, offsets), offsets), linear)
    np.testing.assert_allclose(camera.display(np.ones_like(linear), offsets + 1), 1.0)


def test_recover_one_response_from_shaded_and_lit_pairs(camera: CameraResponse) -> None:
    linear = np.geomspace(0.0001, 0.43, 60).reshape(10, 2, 3)
    offsets = np.linspace(-0.5, 0.5, 10)[:, None, None]
    srgb = camera.display(linear, offsets)
    fitted = fit_response(linear, srgb, offsets)
    assert fitted.exposure_stops == pytest.approx(camera.exposure_stops)
    assert fitted.white_balance == pytest.approx(camera.white_balance)
    assert fitted.gamma == pytest.approx(camera.gamma)
    assert fitted.inverse_shoulder == pytest.approx(camera.inverse_shoulder)

    srgb[1] = 1.0
    robust = fit_response(linear, srgb, offsets)
    np.testing.assert_allclose(
        robust.display(linear, offsets), camera.display(linear, offsets), atol=1 / 255
    )


def test_flat_medians_do_not_identify_response() -> None:
    flat = np.full((6, 2, 3), 0.18)
    with pytest.raises(ValueError, match="do not identify"):
        fit_response(flat, flat, np.zeros((6, 1, 1)))


@pytest.mark.parametrize("balance", [(1.0, 0.9, 1.0), (0.0, 1.0, 1.0)])
def test_balance_requires_positive_gains_and_a_fixed_exposure_reference(
    balance: tuple[float, float, float],
) -> None:
    with pytest.raises(ValueError, match="green fixed at one"):
        CameraResponse(exposure_stops=0, white_balance=balance, gamma=1, inverse_shoulder=0)
