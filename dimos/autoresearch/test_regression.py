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

import numpy as np

from dimos.autoresearch.regression import damped_inverse, fit_affine, fit_response


def test_independent_outputs_and_unpenalized_bias() -> None:
    x = np.array([[-1.0], [1.0]])
    y = np.array([[0.0, 3.0], [4.0, 1.0]])
    np.testing.assert_allclose(fit_affine(x, y, penalty=2.0), [[1.0, -0.5], [2.0, 2.0]])


def test_weighted_fit_equivalent_to_repeated_observations() -> None:
    x = np.array([[1.0, 0.0], [1.0, 1.0], [2.0, 1.0]])
    y = np.array([[0.0], [1.0], [0.0]])
    ids = [0, 1, 1, 2]
    fitted = fit_affine(x, y, penalty=0.1, weights=np.array([1.0, 2.0, 1.0]))
    np.testing.assert_allclose(fitted, fit_affine(x[ids], y[ids], penalty=0.1), atol=1e-14)


def test_pair_differences_cancel_uncontrolled_motion() -> None:
    change = np.array([[0.0, 1.0], [1.0, -0.5], [1.0, 2.0]])
    model = np.array([[2.0, 3.0, -1.0], [-4.0, 0.0, 0.5]])
    drift = np.arange(9).reshape(3, 3)
    positive = drift + change @ model
    negative = drift - change @ model
    recovered = fit_response(change, (positive - negative) / 2, penalty=0.0)
    np.testing.assert_allclose(recovered, model, atol=1e-14)


def test_robust_fit_reduces_the_effect_of_a_single_discontinuous_trial() -> None:
    change = np.ones((7, 1))
    measured = np.array([1.98, 2.01, 2.0, 1.99, 2.02, 2.0, -5.0])[:, None]
    plain = fit_response(change, measured, penalty=0.0)
    robust = fit_response(change, measured, penalty=0.0, reweight=6)
    np.testing.assert_allclose(plain, [[1.0]])
    np.testing.assert_allclose(robust, [[2.0]], atol=0.01)


def test_inverse_minimizes_weighted_residual_with_redundant_controls() -> None:
    response = np.array([[2.0, 1.0], [0.0, 1.0], [0.0, 1.0]])
    scale = np.array([1.0, 0.5, 2.0])
    weight = np.array([3.0, 1.0])
    gain = damped_inverse(response, input_scale=scale, output_weight=weight, damping=0.2)
    goals = np.array([[0.0, 1.0], [1.0, 0.0], [-2.0, 0.5]])
    a = np.vstack((weight[:, None] * response.T, np.diag(0.2 / scale)))
    b = np.vstack((weight[:, None] * goals.T, np.zeros((3, 3))))
    expected = np.linalg.lstsq(a, b, rcond=None)[0].T
    np.testing.assert_allclose(goals @ gain, expected, atol=1e-13)
