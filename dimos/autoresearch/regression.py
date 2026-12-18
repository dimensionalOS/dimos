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
