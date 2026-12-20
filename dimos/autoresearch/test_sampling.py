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

from dimos.autoresearch.sampling import SuccessGuidedSampler, elite_moments, mirrored_population


def test_pairs_explore_independent_axes_and_preserve_the_incumbent() -> None:
    center = np.array([3.2, -0.5, 0.1])
    scale = np.array([0.1, 0.2, 0.4])
    trials = mirrored_population(np.random.default_rng(42), center, scale, pairs=5)

    assert trials.shape == (11, 3)
    np.testing.assert_array_equal(trials[0], center)
    np.testing.assert_allclose(trials[1:6] - center, center - trials[6:])
    first = (trials[1:4] - center) / scale
    np.testing.assert_allclose(first @ first.T, 3 * np.eye(3), atol=1e-14)
    np.testing.assert_allclose(np.square(trials[1:4] - center).mean(axis=0), scale**2)


def test_elites_average_matched_trials_and_include_ties_at_the_boundary() -> None:
    actions = np.array([[1.0, 0.0], [1.0, 2.0], [4.0, 1.0], [9.0, 9.0]])
    rewards = np.array([[3.0, 3.0], [4.0, 0.0], [1.0, 3.0], [-4.0, 6.0]])
    center, variance = elite_moments(actions, rewards, count=2)
    np.testing.assert_allclose(center, [2.0, 1.0])
    np.testing.assert_allclose(variance, [2.0, 2.0 / 3.0])


def test_practice_follows_recent_success_and_revisits_extremes() -> None:
    sampler = SuccessGuidedSampler(3, history=2)
    np.testing.assert_allclose(sampler.probabilities(), np.full(3, 1 / 3))
    for index, outcomes in enumerate(((False, False), (False, True), (True, True))):
        for result in outcomes:
            sampler.observe(index, result)
    # Equations 1–2 at p = 0, .5, 1 with the manipulation defaults.
    edge = np.sqrt(np.sqrt(0.0001 * 1.0001) + 0.0001)
    weights = np.array([edge, np.sqrt(0.5002), edge])
    np.testing.assert_allclose(sampler.probabilities(), weights / weights.sum())
    counts = np.bincount(sampler.sample(np.random.default_rng(42), 1000))
    assert counts[1] > counts[0] > 0 and counts[1] > counts[2] > 0
    sampler.observe(0, True)
    sampler.observe(1, True)
    np.testing.assert_allclose(sampler.probabilities(), weights[[1, 0, 2]] / weights.sum())


def test_uniform_control_keeps_sampling_independent_of_performance() -> None:
    sampler = SuccessGuidedSampler(2, concentration=0)
    sampler.observe(1, True)
    np.testing.assert_allclose(sampler.probabilities(), [0.5, 0.5])
