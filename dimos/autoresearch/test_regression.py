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

from dimos.autoresearch.regression import damped_inverse, fit_advantage, fit_affine, fit_response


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


def test_distilled_choice_tracks_the_observation_despite_different_state_values() -> None:
    observations = np.array([[-0.4, 1.0], [0.4, 1.0]])
    rewards = np.array([[101.0, 100.0], [-4.0, -2.0]])
    model = fit_advantage(observations, rewards, groups=np.array(["a", "b"]), penalty=0.1)
    scores = np.array([[-0.25, 1.0, 1.0], [0.25, 1.0, 1.0]]) @ model
    np.testing.assert_array_equal(scores.argmax(axis=1), [0, 1])
    np.testing.assert_allclose(scores.sum(axis=1), 0.0, atol=1e-14)
    np.testing.assert_allclose(model[1], 0.0)


def test_branching_does_not_give_a_start_extra_weight() -> None:
    x = np.array([[0.7], [-0.31], [-0.15]])
    r = np.array([[0, 2], [1, 0], [3, 0]], dtype=float)
    groups = np.array(["a", "b", "c"])
    model = fit_advantage(x, r, groups=groups, penalty=1.0)
    ids = [0, 0, 1, 2, 0, 0]
    converted = fit_advantage(x[ids] * 1000, r[ids], groups=groups[ids], penalty=1.0)
    np.testing.assert_allclose(converted * [[1000], [1]], model)
