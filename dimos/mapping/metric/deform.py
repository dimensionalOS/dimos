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

"""Deformation graph for promoted objects.

Promoted fragments enter this graph. Each object is a translation-only
centroid. It always links to the pose where it was first counted. When it
was also counted at a later pose, it links there with weight alpha = 0.2
(Khronos). That second link is the odometry-consistent last-pose factor:
counting already required the depth to keep hitting the same instance.
Loop closure and absence are later.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

# Khronos last-pose factor weight.
LAST_POSE_WEIGHT = 0.2
FIRST_POSE_WEIGHT = 1.0


@dataclass(frozen=True)
class GraphEdge:
    """One object-to-pose factor. ``kind`` is ``first`` or ``last``."""

    object_id: int
    frame: int
    weight: float
    kind: str


@dataclass
class DeformationGraph:
    """Pose nodes, translation-only object nodes, and the factors between them."""

    poses: dict[int, NDArray[np.float64]] = field(default_factory=dict)
    objects: dict[int, NDArray[np.float64]] = field(default_factory=dict)
    edges: list[GraphEdge] = field(default_factory=list)

    def attach(
        self,
        object_id: int,
        centroid: NDArray[np.float64],
        first_pose: NDArray[np.float64],
        first_frame: int,
        last_pose: NDArray[np.float64],
        last_frame: int,
        *,
        last_weight: float = LAST_POSE_WEIGHT,
    ) -> None:
        """Add one promoted object. Always first-pose; last-pose when later seen."""
        if object_id < 0:
            raise ValueError("object id must be non-negative")
        if last_weight < 0:
            raise ValueError("last-pose weight must be non-negative")
        centroid = np.asarray(centroid, dtype=np.float64).reshape(3)
        first_pose = np.asarray(first_pose, dtype=np.float64)
        last_pose = np.asarray(last_pose, dtype=np.float64)
        if first_pose.shape != (4, 4) or last_pose.shape != (4, 4):
            raise ValueError("poses must be 4x4")
        if first_frame < 0:
            raise ValueError("first frame must be set")
        self.objects[int(object_id)] = np.array(centroid, copy=True)
        self._add_pose(int(first_frame), first_pose)
        self.edges.append(GraphEdge(int(object_id), int(first_frame), FIRST_POSE_WEIGHT, "first"))
        if last_frame < 0 or last_frame == first_frame:
            return
        self._add_pose(int(last_frame), last_pose)
        self.edges.append(GraphEdge(int(object_id), int(last_frame), float(last_weight), "last"))

    def _add_pose(self, frame: int, pose: NDArray[np.float64]) -> None:
        self.poses[frame] = np.array(pose, dtype=np.float64, copy=True)


def build_deformation_graph(
    items: Sequence[
        tuple[int, NDArray[np.float64], NDArray[np.float64], int, NDArray[np.float64], int]
    ],
    *,
    last_weight: float = LAST_POSE_WEIGHT,
) -> DeformationGraph:
    """Build a graph from ``(id, centroid, first_pose, first_frame, last_pose, last_frame)``."""
    graph = DeformationGraph()
    for object_id, centroid, first_pose, first_frame, last_pose, last_frame in items:
        graph.attach(
            object_id,
            centroid,
            first_pose,
            first_frame,
            last_pose,
            last_frame,
            last_weight=last_weight,
        )
    return graph
