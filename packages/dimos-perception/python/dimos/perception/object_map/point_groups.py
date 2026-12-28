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
REACH = 1.0  # meters


class PointGroups:
    """Lidar points, grouped by how close they are."""

    def __init__(self, points: NDArray[np.float64]) -> None:
        self._points = points
        self._tree = cKDTree(points)
        pairs = self._tree.query_pairs(STEP, output_type="ndarray")
        links = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(len(points), len(points)))
        _, self._groups = connected_components(links, directed=False)

    def around(self, object_points: NDArray[np.float64]) -> NDArray[np.float64]:
        """The nearby part of the group holding these points."""
        _, nearest = self._tree.query(object_points)
        group = np.bincount(self._groups[nearest]).argmax()
        away, _ = cKDTree(object_points).query(self._points, distance_upper_bound=REACH)
        near = np.isfinite(away)
        around: NDArray[np.float64] = self._points[near & (self._groups == group)]
        return around
