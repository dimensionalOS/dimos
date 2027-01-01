# Copyright 2026-2027 Dimensional Inc.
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

from functools import partial

from dimos.visualization.rerun.renderer import is_keyed_by_seq, keyed_by_seq, region_entity


def test_region_cells_unpack_from_the_seq_the_planner_packs() -> None:
    assert region_entity("world/surface_map", (-3 << 16) | (5 & 0xFFFF)) == "world/surface_map/-3_5"
    assert region_entity("world/node_edges", (7 << 16) | (-2 & 0xFFFF)) == "world/node_edges/7_-2"


def test_a_partial_of_a_keyed_renderer_is_keyed() -> None:
    @keyed_by_seq
    def keyed(msg: object) -> None: ...

    def plain(msg: object) -> None: ...

    assert is_keyed_by_seq(keyed) and is_keyed_by_seq(partial(partial(keyed)))
    assert not is_keyed_by_seq(plain) and not is_keyed_by_seq(partial(plain))
