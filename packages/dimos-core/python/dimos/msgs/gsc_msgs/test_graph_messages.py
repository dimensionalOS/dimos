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

"""GscPGO's graph messages decode back to the wrapper with their entries."""

from __future__ import annotations

from dimos.msgs.gsc_msgs.ClosureEdgeArray import ClosureEdgeArray
from dimos.msgs.gsc_msgs.KeyframeArray import KeyframeArray
from dimos.msgs.gsc_msgs.LoopClosureEvent import LoopClosureEvent
from dimos.msgs.raw.gsc_msgs.ClosureEdge import ClosureEdge
from dimos.msgs.raw.gsc_msgs.Keyframe import Keyframe
from dimos.msgs.raw.gsc_msgs.PoseChange import PoseChange


def test_keyframes_round_trip() -> None:
    keyframe = Keyframe()
    keyframe.node_id, keyframe.ts = 4, 12.5
    keyframe.scan_max.z = 0.5
    decoded = KeyframeArray.lcm_decode(KeyframeArray(keyframes=[keyframe]).lcm_encode())
    assert isinstance(decoded, KeyframeArray)
    assert [(k.node_id, k.ts, k.scan_max.z) for k in decoded.keyframes] == [(4, 12.5, 0.5)]


def test_a_loop_closure_event_keeps_its_version_and_partners() -> None:
    change = PoseChange()
    change.node_id, change.closed_with = 2, PoseChange.CLOSED_WITH_NONE
    decoded = LoopClosureEvent.lcm_decode(
        LoopClosureEvent(version=3, changes=[change]).lcm_encode()
    )
    assert decoded.version == 3
    assert [(c.node_id, c.closed_with) for c in decoded.changes] == [(2, -1)]


def test_closure_edges_round_trip() -> None:
    edge = ClosureEdge()
    edge.source_id, edge.target_id, edge.state = 7, 1, ClosureEdge.APPLIED
    decoded = ClosureEdgeArray.lcm_decode(ClosureEdgeArray(edges=[edge, edge]).lcm_encode())
    assert [(e.source_id, e.target_id, e.state) for e in decoded.edges] == [(7, 1, 6)] * 2
