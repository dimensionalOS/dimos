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

YAWS = np.radians(np.arange(0, 90, 3))
ACROSS = np.stack([np.cos(YAWS), np.sin(YAWS)])
ALONG = np.stack([-np.sin(YAWS), np.cos(YAWS)])
STRIP = 0.1  # meters


def best_yaw(points: NDArray[np.float64]) -> float:
    """Direction the flat sides run, 0 to 90 degrees."""
    # Flat sides pile up into few strips.
    scores = _pile_up(points[:, :2] @ ACROSS) + _pile_up(points[:, :2] @ ALONG)
    return float(YAWS[scores.argmax()])


def _pile_up(distances: NDArray[np.float64]) -> NDArray[np.int64]:
    """Score each yaw by how full its strips are."""
    strips = np.floor(distances / STRIP).astype(int)
    strips -= strips.min(axis=0)
    ids = strips * len(YAWS) + np.arange(len(YAWS))
    counts = np.bincount(ids.ravel(), minlength=(strips.max() + 1) * len(YAWS))
    scores: NDArray[np.int64] = (counts.reshape(-1, len(YAWS)) ** 2).sum(axis=0)
    return scores


def mean_yaw(yaws: list[float]) -> float:
    """Average yaw, where a quarter turn changes nothing."""
    return float(np.angle(np.exp(4j * np.array(yaws)).sum()) / 4)
