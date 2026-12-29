# Copyright 2025-2026 Dimensional Inc.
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
from numpy.typing import NDArray
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

STEP = 0.15  # meters
SURROUNDINGS = 1.0  # meters
GROWTH = 0.4  # share of the object's size
MAX_GROWTH = 0.3  # meters


class PointGroups:
    """Lidar points, grouped by how close they are."""

    def __init__(self, points: NDArray[np.float64]) -> None:
        self._points = points
        self._tree = cKDTree(points)
        pairs = self._tree.query_pairs(STEP, output_type="ndarray")
        links = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(len(points), len(points)))
        _, self._groups = connected_components(links, directed=False)

    def whole_object(self, seen: NDArray[np.float64]) -> NDArray[np.float64]:
        """Grow the seen points over the object."""
        size = float(np.ptp(seen[:, :2], axis=0).max())
        return self._around(seen, float(np.clip(GROWTH * size, STEP, MAX_GROWTH)))

    def surroundings(self, seen: NDArray[np.float64]) -> NDArray[np.float64]:
        """The object and what it touches."""
        return self._around(seen, SURROUNDINGS)

    def _around(self, seen: NDArray[np.float64], reach: float) -> NDArray[np.float64]:
        """Points near the seen ones, in their group."""
        _, nearest = self._tree.query(seen)
        group = np.bincount(self._groups[nearest]).argmax()
        low, high = seen.min(axis=0) - reach, seen.max(axis=0) + reach
        # The tree is faster than checking every point.
        half = float((high - low).max()) / 2
        nearby = self._tree.query_ball_point((low + high) / 2, half, p=np.inf)
        points = self._points[nearby][self._groups[nearby] == group]
        away, _ = cKDTree(seen).query(points, distance_upper_bound=reach)
        around: NDArray[np.float64] = points[np.isfinite(away)]
        return around
