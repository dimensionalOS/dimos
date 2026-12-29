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

from bisect import bisect_right

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.Transform import Transform

MIN_SAVED_MAP = 5  # keyframes
SMALLEST_MOVE = 0.001


class MapCorrection:
    """How far loop closure moved each part of the map."""

    def __init__(self) -> None:
        self._times: list[float] = []
        self._first: list[NDArray[np.float64]] = []
        self._latest: list[NDArray[np.float64]] = []
        self._start = 0
        self._moves: list[NDArray[np.float64]] = []

    def update(self, keyframes: PoseArray, ts: float) -> None:
        """Takes all keyframe poses, oldest first."""
        poses = [Transform.from_pose("", pose).to_matrix() for pose in keyframes]
        if not poses:
            return
        self._start = self._find_start(poses)
        self._latest = poses[self._start :]
        for pose in self._latest[len(self._first) :]:
            self._times.append(ts)
            self._first.append(pose)
        self._moves = [
            now @ np.linalg.inv(first) for now, first in zip(self._latest, self._first, strict=True)
        ]

    def _find_start(self, poses: list[NDArray[np.float64]]) -> int:
        """Skip a saved map, which joins in front of new keyframes."""
        after_saved_map = max(len(poses) - len(self._latest) - 1, self._start)
        if not self._latest:
            return after_saved_map
        # Most known poses are usually unchanged.
        starts = range(self._start, after_saved_map + 1)
        unchanged = [
            np.isclose(poses[start : start + len(self._latest)], self._latest, atol=SMALLEST_MOVE)
            .all(axis=(1, 2))
            .sum()
            for start in starts
        ]
        likely = [
            start for start, same in zip(starts, unchanged, strict=True) if same == max(unchanged)
        ]
        added = len(poses) - len(self._latest) - self._start
        return likely[0] if added < MIN_SAVED_MAP else likely[-1]

    def at(self, ts: float) -> NDArray[np.float64]:
        """The move for things seen at this time."""
        if not self._moves:
            return np.eye(4)
        return self._moves[max(bisect_right(self._times, ts) - 1, 0)]
