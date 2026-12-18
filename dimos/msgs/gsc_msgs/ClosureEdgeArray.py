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

"""Closure candidates' lifecycle steps with both keyframes' positions, for drawing closure edges (GscPGO's closure_edges)."""

from __future__ import annotations

from typing import BinaryIO

from dimos.msgs.raw.gsc_msgs.ClosureEdge import ClosureEdge
from dimos.msgs.raw.gsc_msgs.ClosureEdgeArray import ClosureEdgeArray as LCMClosureEdgeArray
from dimos.msgs.raw.std_msgs.Header import Header


class ClosureEdgeArray(LCMClosureEdgeArray):  # type: ignore[misc]
    msg_name = "gsc_msgs.ClosureEdgeArray"

    def __init__(
        self,
        header: Header | None = None,
        edges: list[ClosureEdge] | None = None,
    ) -> None:
        self.header = header if header is not None else Header()
        self.edges = list(edges or [])

    @property
    def edges_length(self) -> int:
        return len(self.edges)

    @edges_length.setter
    def edges_length(self, _: int) -> None:
        pass

    @classmethod
    def lcm_decode(cls, data: bytes | BinaryIO) -> ClosureEdgeArray:
        msg = LCMClosureEdgeArray.lcm_decode(data)
        return cls(msg.header, list(msg.edges))
