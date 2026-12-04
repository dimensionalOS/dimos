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

from dimos.mapping.metric.deform import (
    FIRST_POSE_WEIGHT,
    LAST_POSE_WEIGHT,
    DeformationGraph,
    build_deformation_graph,
)


def test_a_promoted_object_always_links_to_the_first_pose() -> None:
    centroid = np.array([1.0, 0.0, 0.5])
    first = np.eye(4)
    graph = DeformationGraph()

    graph.attach(0, centroid, first, 0, first, 0)

    assert list(graph.objects) == [0]
    assert np.allclose(graph.objects[0], centroid)
    assert graph.edges[0].kind == "first"
    assert graph.edges[0].weight == FIRST_POSE_WEIGHT
    assert graph.edges[0].frame == 0
    assert len(graph.edges) == 1


def test_a_later_observation_adds_a_last_pose_link_with_alpha() -> None:
    centroid = np.array([2.0, 0.0, 0.5])
    first = np.eye(4)
    last = np.eye(4)
    last[0, 3] = 1.0

    graph = build_deformation_graph([(7, centroid, first, 0, last, 12)])

    kinds = [edge.kind for edge in graph.edges]
    assert kinds == ["first", "last"]
    assert graph.edges[1].weight == LAST_POSE_WEIGHT
    assert graph.edges[1].frame == 12
    assert set(graph.poses) == {0, 12}


def test_the_same_frame_does_not_add_a_second_link() -> None:
    centroid = np.array([0.0, 0.0, 0.5])
    pose = np.eye(4)

    graph = DeformationGraph()
    graph.attach(1, centroid, pose, 3, pose, 3)

    assert [edge.kind for edge in graph.edges] == ["first"]
    assert list(graph.poses) == [3]
