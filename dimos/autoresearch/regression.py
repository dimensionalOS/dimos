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

"""Learn small affine maps for action scoring or reference corrections from recorded trials."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]


def fit_affine(
    features: Array, targets: Array, *, penalty: float, weights: Array | None = None
) -> Array:
    """Weighted ridge regression, with an unregularized intercept in the last row.

    Rows are decisions, columns are features or outputs. A caller can use inverse
    episode length to keep a long trial from drowning out short failed trials.
    Targets may include offline measurements that are unavailable to the policy.
    """
    center = np.average(features, axis=0, weights=weights)
    mean = np.average(targets, axis=0, weights=weights)
    x = features - center
    y = targets - mean
    if weights is not None:
        root = np.sqrt(weights[:, None])
        x, y = x * root, y * root
    dims = x.shape[1]
    slope = np.linalg.solve(x.T @ x + penalty * np.eye(dims), x.T @ y)
    return np.vstack((slope, mean - center @ slope))


def fit_response(
    perturbations: Array, effects: Array, *, penalty: float, reweight: int = 0
) -> Array:
    """Fit the local change in outputs per change in input.

    Both matrices have one row per matched pair. Use half the difference
    between opposite perturbations, and half the corresponding difference in
    measured outputs. This removes motion already present in both trials.
    Express each input in units of its probe amplitude for isotropic ridge
    regularization. The caller owns units and differences on manifolds.

    Each optional robust iteration weights a whole trial by its vector
    residual, with the median error as the soft L1 scale.
    """
    x = np.vstack((perturbations, -perturbations))
    y = np.vstack((effects, -effects))
    response = fit_affine(x, y, penalty=penalty)[:-1]
    for _ in range(reweight):
        error = np.linalg.norm(y - x @ response, axis=1)
        scale = np.median(error)
        if scale == 0:
            break
        weights = 1.0 / np.sqrt(1.0 + (error / scale) ** 2)
        response = fit_affine(x, y, penalty=penalty, weights=weights)[:-1]
    return response


def damped_inverse(
    response: Array, *, input_scale: Array, output_weight: Array, damping: float
) -> Array:
    """Return a linear controller for a measured input-by-output response.

    For a desired change d, the row vector u = d @ controller minimizes
    ||(u @ response - d) * output_weight||² + damping² ||u / input_scale||².
    Input scales let changes in different physical units share a penalty.
    """
    scaled = input_scale[:, None] * response * output_weight
    gram = scaled @ scaled.T + damping**2 * np.eye(len(input_scale))
    inverse = np.linalg.solve(gram, scaled).T
    return np.asarray(inverse * input_scale * output_weight[:, None], dtype=np.float64)


def fit_advantage(
    observations: Array, returns: Array, *, penalty: float, groups: NDArray[np.str_]
) -> Array:
    """Distill matched trials into action scores from the pre-decision observation.

    Each row contains returns for the same menu of actions executed from
    one common state. The teacher may use information unavailable at
    inference. Subtract the row mean so the policy fits preferences, not
    the difficulty of the state. Give every independent start unit weight
    even when several decisions originate from its alternative histories.

    Normalize the observation coordinates before fitting to keep the penalty
    comparable across units. Fold the normalization into the affine map.
    Choose argmax(observation @ weights[:-1] + weights[-1]) at inference.
    """
    _, index, counts = np.unique(groups, return_inverse=True, return_counts=True)
    weight = 1.0 / counts[index]
    center = np.average(observations, axis=0, weights=weight)
    residual = observations - center
    variance = np.average(residual**2, axis=0, weights=weight)
    scale = np.sqrt(observations.shape[1] * variance)
    scale[np.ptp(observations, axis=0) == 0] = 1.0
    advantage = returns - returns.mean(axis=1, keepdims=True)
    model = fit_affine(residual / scale, advantage, penalty=penalty, weights=weight)
    model[:-1] /= scale[:, None]
    model[-1] -= center @ model[:-1]
    return model
