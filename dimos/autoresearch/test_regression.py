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

from dimos.autoresearch.regression import fit_affine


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
