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

from unittest.mock import Mock

from dimos.packages.sim2.protocols.sim import WorldMirror, WorldObservations, WorldWriter, merged


def pose(w: WorldWriter, name: str, x: float) -> None:
    w.body_state(name, [x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0] * 6, [0.0] * 6)


def packet(w: WorldWriter) -> WorldObservations:
    a = w.end_frame((w.frame + 1) * 0.005)
    return WorldObservations.lcm_decode(a.lcm_encode())


w = WorldWriter()
w.add("tin")
w.add("g1")
pose(w, "tin", 0.0)
pose(w, "g1", 0.0)
f1 = packet(w)
mirrors = {}
for label in ("all", "drop_2", "merged_2_3", "drop_2_then_full"):
    m = WorldMirror()
    snapshots = Mock(wraps=w.snapshot)
    m.subscribe(Mock(), snapshots)
    m.apply(f1)
    mirrors[label] = (m, snapshots)
pose(w, "tin", 0.6)
pose(w, "g1", 0.01)
f2 = packet(w)
pose(w, "g1", 0.02)
f3 = packet(w)
pose(w, "tin", 0.6)
pose(w, "g1", 0.03)
f4 = packet(w)
for label, frames, x in [
    ("all", [f2, f3], 0.6),
    ("drop_2", [f3], 0.0),
    ("merged_2_3", [merged(f2, f3)], 0.6),
    ("drop_2_then_full", [f3, f4], 0.6),
]:
    m, snapshots = mirrors[label]
    for f in frames:
        m.apply(f)
    print(
        label,
        "frame",
        m.frame,
        "tin_x",
        m.entity("tin").pose[0],
        "g1_x",
        m.entity("g1").pose[0],
        "total_snapshots",
        snapshots.call_count,
    )
    assert m.entity("tin").pose[0] == x
